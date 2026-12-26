/* SPDX-License-Identifier: MIT */
/* Host test of the quality knob (host/br_quality.h): the level presets, the overrides' precedence, the rate
 * rule against sinks' capability sets and sources, mono first at -2, the downsample-net arithmetic over the
 * measured table, and the cost report's cadence. */
#include "br_quality.h"

#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c, what)                                                                                       \
    do {                                                                                                     \
        if (!(c)) {                                                                                          \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, what);                                             \
            failures++;                                                                                      \
        }                                                                                                    \
    } while (0)

static const s3bt_codec_prefs_t defaults = {.allow_mono = true};

/* What select_sbc_from_caps (br_l2cap_avdtp.cpp) takes from a sink's capabilities: the first profile whose
 * rate and a channel mode the sink offers. Returns the rate (0: none) and sets *mono. */
static uint32_t pick(const uint8_t *profiles, uint8_t sink_rates, uint8_t sink_modes, bool *mono) {
    for (const uint8_t *p = profiles; *p; ++p)
        if ((*p & sink_rates & 0xF0u) && (*p & sink_modes & 0x0Fu)) {
            uint8_t m = *p & sink_modes & 0x0Fu;
            *mono = !(m & 0x07u);
            uint8_t r = *p & sink_rates & 0xF0u;
            return r & 0x80u ? 16000u : r & 0x40u ? 32000u : r & 0x20u ? 44100u : 48000u;
        }
    return 0;
}

static uint32_t stream_rate(int level, const s3bt_codec_prefs_t *p, uint32_t source, uint8_t sink_rates,
                            bool *mono) {
    br_quality_eff_t e = br_quality_resolve(level, p);
    uint8_t list[9];
    br_quality_profiles(&e, source, list);
    return pick(list, sink_rates, 0x0Fu, mono);
}

static void test_presets(void) {
    static const struct {
        int level;
        uint8_t ceiling, floor;
        bool mono;
    } want[] = {
        {-2, 20, 12, true}, {-1, 30, 20, false}, {0, 35, 0, false}, {1, 0, 0, false}, {2, 53, 35, false}};
    for (unsigned i = 0; i < 5; i++) {
        br_quality_eff_t e = br_quality_resolve(want[i].level, &defaults);
        CHECK(e.bitpool_max == want[i].ceiling, "level ceiling");
        CHECK(e.floor == want[i].floor, "level floor");
        CHECK(e.prefer_mono == want[i].mono, "level mono");
        CHECK(e.cpu_budget_permille == 0, "no budget by default");
        CHECK(e.lift_16k == (want[i].level == 2), "16 kHz cap lifted only at +2");
    }
    CHECK(br_quality_preset(-7)->level == -2 && br_quality_preset(9)->level == 2, "levels clamp");
}

static void test_overrides(void) {
    s3bt_codec_prefs_t p = defaults;
    p.bitpool_max = 45;
    CHECK(br_quality_resolve(-2, &p).bitpool_max == 45, "explicit ceiling wins over the level");
    CHECK(br_quality_resolve(-2, &p).floor == 12, "the level's floor stays");
    p.quality_floor_bitpool = 25;
    CHECK(br_quality_resolve(-2, &p).floor == 25, "explicit floor wins");
    p = defaults;
    p.bitpool_min = 28;
    CHECK(br_quality_resolve(-2, &p).bitpool_max == 28,
          "an explicit min above the level's ceiling raises it");
    CHECK(br_quality_resolve(-2, &p).floor == 12, "floor under the raised ceiling");
    p = defaults;
    p.quality_floor_bitpool = 40;
    CHECK(br_quality_resolve(0, &p).floor == 35, "floor held to the ceiling");
    p = defaults;
    p.allow_mono = false;
    CHECK(!br_quality_resolve(-2, &p).prefer_mono, "allow_mono false: never mono, even at -2");
    p = defaults;
    p.cpu_budget_permille = 40;
    CHECK(br_quality_resolve(1, &p).cpu_budget_permille == 40, "the advanced budget passes through");
    /* preferred_hz: tried first, even above the source. */
    bool mono;
    p = defaults;
    p.preferred_hz = 48000;
    CHECK(stream_rate(0, &p, 44100, 0x30, &mono) == 48000, "explicit preferred above the source");
    p.preferred_hz = 32000;
    CHECK(stream_rate(0, &p, 44100, 0x30, &mono) == 44100, "preferred not offered: the rule");
    CHECK(stream_rate(0, &p, 44100, 0xF0, &mono) == 32000, "preferred offered");
    /* min/max bound the rule. */
    p = defaults;
    p.max_hz = 44100;
    CHECK(stream_rate(0, &p, 48000, 0xF0, &mono) == 44100, "max_hz bounds a 48 kHz source");
    p = defaults;
    p.min_hz = 32000;
    CHECK(stream_rate(0, &p, 16000, 0xF0, &mono) == 32000, "min_hz bounds a 16 kHz source");
}

/* Sinks {44.1, 48}, {16, 32, 44.1, 48} and {16, 44.1, 48} against sources of 16, 22.05, 32, 44.1 and 48 kHz
 * at every level: the rate taken, and the rates advertised (a sink that configures the stream sees only
 * those). */
static void test_rate_rule(void) {
    static const uint8_t sinks[3] = {0x30, 0xF0, 0xB0};
    static const uint32_t sources[5] = {16000, 22050, 32000, 44100, 48000};
    /* Levels -1..+2: never above the source, its own rate when offered; 44.1 kHz when nothing lower is. */
    static const uint32_t want[5][3] = {
        {44100, 16000, 16000}, /* 16 kHz */
        {44100, 16000, 16000}, /* 22.05 kHz */
        {44100, 32000, 16000}, /* 32 kHz */
        {44100, 44100, 44100}, /* 44.1 kHz: its own rate, no conversion */
        {48000, 48000, 48000}, /* 48 kHz: its own rate */
    };
    /* Level -2 (speech): 16 kHz from 44.1/48 kHz where the sink offers it (a net gain); 32 -> 16 is a loss.
     */
    static const uint32_t want_speech[5][3] = {
        {44100, 16000, 16000}, {44100, 16000, 16000}, {44100, 32000, 16000},
        {44100, 16000, 16000}, {48000, 16000, 16000},
    };
    /* Advertised rate bits, the same for every sink. */
    static const uint8_t adv[5] = {0x80 | 0x40 | 0x20, 0x80 | 0x40 | 0x20, 0x40 | 0x80 | 0x20, 0x20, 0x10};
    static const uint8_t adv_speech[5] = {0xE0, 0xE0, 0xE0, 0x80 | 0x20, 0x80 | 0x10};
    for (int level = -2; level <= 2; level++)
        for (unsigned s = 0; s < 5; s++) {
            br_quality_eff_t e = br_quality_resolve(level, &defaults);
            uint8_t list[9];
            br_quality_profiles(&e, sources[s], list);
            uint8_t a = br_quality_advertised(list) & 0xF0u, wa = level == -2 ? adv_speech[s] : adv[s];
            if (a != wa) {
                printf("FAIL level %d source %lu: advertised %02x, want %02x\n", level,
                       (unsigned long)sources[s], a, wa);
                failures++;
            }
            CHECK((br_quality_advertised(list) & 0x0Fu) == (level == -2 ? 0x0Fu : 0x07u) ||
                      (level != -2 && (br_quality_advertised(list) & 0x0Fu) == 0x0Fu),
                  "modes advertised");
            for (unsigned k = 0; k < 3; k++) {
                bool mono = false;
                uint32_t got = stream_rate(level, &defaults, sources[s], sinks[k], &mono);
                uint32_t w = level == -2 ? want_speech[s][k] : want[s][k];
                if (got != w) {
                    printf("FAIL level %d source %lu sink %02x: %lu, want %lu\n", level,
                           (unsigned long)sources[s], sinks[k], (unsigned long)got, (unsigned long)w);
                    failures++;
                }
                CHECK(mono == (level == -2), "mono first only at -2");
                CHECK(br_quality_rate_bit(got) & a, "the rate taken is advertised");
            }
        }
    bool mono;
    CHECK(stream_rate(0, &defaults, 0, 0xF0, &mono) == 44100, "no source set counts as 44.1 kHz");
    /* A mono-only sink still connects (mono after the stereo profiles). */
    br_quality_eff_t e = br_quality_resolve(0, &defaults);
    uint8_t list[9];
    unsigned n = br_quality_profiles(&e, 44100, list);
    CHECK(n == 2 && pick(list, 0x30, 0x08, &mono) == 44100 && mono, "mono-only sink at level 0");
    s3bt_codec_prefs_t p = defaults;
    p.allow_mono = false;
    e = br_quality_resolve(0, &p);
    CHECK(br_quality_profiles(&e, 44100, list) == 1 && !pick(list, 0x30, 0x08, &mono), "no mono at all");
    CHECK((br_quality_advertised(list) & 0x0Fu) == 0x07u, "no mono advertised");
    e = br_quality_resolve(-2, &p);
    CHECK(br_quality_profiles(&e, 48000, list) == 2 && stream_rate(-2, &p, 48000, 0xF0, &mono) == 16000 &&
              !mono,
          "speech without mono: 16 kHz joint stereo");
    /* Level -2 against a sink without mono: stereo. */
    e = br_quality_resolve(-2, &defaults);
    br_quality_profiles(&e, 48000, list);
    CHECK(pick(list, 0x30, 0x01, &mono) == 48000 && !mono, "-2 falls back to joint stereo");
    /* An explicit preferred rate disables the speech target. */
    p = defaults;
    p.preferred_hz = 44100;
    CHECK(stream_rate(-2, &p, 44100, 0xF0, &mono) == 44100, "explicit preferred over the speech target");
    p = defaults;
    p.min_hz = 32000;
    CHECK(stream_rate(-2, &p, 44100, 0xF0, &mono) == 44100, "min_hz bars the speech target");
}

static void test_downsample_net(void) {
    const uint32_t sbc = BR_QUALITY_SBC_REF_INSN;
    CHECK(br_quality_rs_insn128(48000, 48000) == 0, "equal rates: no pass");
    CHECK(br_quality_rs_insn128(48000, 44100) == 4090, "table entry");
    CHECK(br_quality_downsample_net(48000, 44100, sbc) < 0, "48 -> 44.1 is a net loss");
    CHECK(br_quality_downsample_net(48000, 32000, sbc) < 0, "48 -> 32 is a net loss");
    CHECK(br_quality_downsample_net(44100, 32000, sbc) < 0, "44.1 -> 32 is a net loss");
    CHECK(br_quality_downsample_net(32000, 16000, sbc) < 0, "32 -> 16 is a net loss (2:1 path)");
    CHECK(br_quality_downsample_net(44100, 16000, sbc) > 0, "44.1 -> 16 is a net gain");
    CHECK(br_quality_downsample_net(48000, 16000, sbc) > 0, "48 -> 16 is a net gain");
    /* The model for pairs not in the table stays near the table. */
    for (unsigned i = 0; i < sizeof br_quality_rs_cost / sizeof br_quality_rs_cost[0]; i++) {
        const br_quality_rs_cost_t *c = &br_quality_rs_cost[i];
        if (c->in_hz <= c->out_hz || c->in_hz == 2 * c->out_hz)
            continue;
        uint32_t model = 700u + (uint32_t)((uint64_t)3400u * c->in_hz / c->out_hz);
        CHECK(model * 10 >= c->insn * 8 && model * 10 <= c->insn * 12, "model within 20 % of the table");
    }
    printf("net (insn/s): 48->44.1 %ld, 48->32 %ld, 48->16 %ld, 44.1->32 %ld, 44.1->16 %ld, 32->16 %ld\n",
           (long)br_quality_downsample_net(48000, 44100, sbc),
           (long)br_quality_downsample_net(48000, 32000, sbc),
           (long)br_quality_downsample_net(48000, 16000, sbc),
           (long)br_quality_downsample_net(44100, 32000, sbc),
           (long)br_quality_downsample_net(44100, 16000, sbc),
           (long)br_quality_downsample_net(32000, 16000, sbc));
}

static void test_cost_report(void) {
    br_cost_t c;
    uint16_t avg;
    br_cost_reset(&c);
    CHECK(br_cost_window(&c, 40, &avg) && avg == 40, "first window reported");
    CHECK(!br_cost_window(&c, 41, &avg), "a small move is quiet");
    CHECK(!br_cost_window(&c, 42, &avg), "still quiet");
    CHECK(br_cost_window(&c, 60, &avg) && avg == 45, "a move of 3 or more is reported");
    unsigned quiet = 0;
    while (!br_cost_window(&c, 45, &avg))
        quiet++;
    CHECK(quiet == BR_COST_PERIOD - 1, "periodic report");
    br_cost_reset(&c);
    CHECK(br_cost_window(&c, 10, &avg), "first window of the next stream");
}

int main(void) {
    test_presets();
    test_overrides();
    test_rate_rule();
    test_downsample_net();
    test_cost_report();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("quality_test: all passed\n");
    return 0;
}
