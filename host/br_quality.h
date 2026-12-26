/* SPDX-License-Identifier: MIT */
/*
 * The quality knob (s3bt_set_quality): five presets over the codec settings, the rate rule, the measured cost
 * table and the library's cost report (S3BT_EVT_COST). Plain data and functions, host-tested
 * (test/quality_test.c).
 *
 * Rate rule:
 *  - A2DP sinks must take SBC at 44.1 and 48 kHz; 16 and 32 kHz are optional.
 *  - Never above the source: the highest rate the sink offers at or below the source's, its own when the sink
 *    offers it (no conversion pass); a rate above only when the sink offers none at or below (then 44.1 kHz).
 *  - A level with a target rate below the source (speech: 16 kHz) streams at the target, when the sink offers
 *    it, only where that downsample is a net CPU gain by the table below (the resampler's pass against the
 * SBC frames saved); otherwise the source's rate. The profile list is in that order and the first profile the
 * sink offers is taken (br_l2cap_avdtp.cpp). It ends at the first rate every sink must take (44.1 or 48 kHz):
 * what the source advertises in its capabilities is exactly that list, so a sink that configures the stream
 * itself cannot pick another rate.
 *
 * The cost table below (instructions, QEMU -icount) prices each downsample:
 *   48 -> 44.1 kHz  resampler 1.41 M/s, SBC saved 0.26 M/s: net -1.15 M/s (a loss)
 *   48 -> 32        1.39 M/s against 1.06 M/s: -0.33 M/s (a loss)
 *   44.1 -> 32      1.28 M/s against 0.80 M/s: -0.48 M/s (a loss)
 *   44.1 -> 16      1.26 M/s against 1.86 M/s: +0.61 M/s (a gain, but 16 kHz speech-band audio)
 *   48 -> 16        1.37 M/s against 2.12 M/s: +0.76 M/s (likewise)
 *   32 -> 16        2.71 M/s against 1.06 M/s: -1.65 M/s (the resampler's 2:1 path is slow)
 * (SBC at 8490 instructions a joint-stereo frame, bitpool 35.) So only speech's 16 kHz target lowers a 44.1
 * or 48 kHz source; the other levels save CPU and air time through the bitpool ceiling and the floor.
 */
#pragma once

#include "s3bt.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { BR_QUALITY_MIN = -2, BR_QUALITY_MAX = 2, BR_QUALITY_DEFAULT = 0 };

/* One level's preset. bitpool_max 0: the sink's maximum. floor 0: the automatic floor (br_budget.h). */
typedef struct {
    int8_t level;
    uint8_t bitpool_max; /* the adaptive bitpool's ceiling */
    uint8_t floor;       /* the advanced CPU budget's quality floor */
    bool prefer_mono;    /* mono before stereo at each rate, when the sink offers it */
    bool lift_16k;       /* no 30 cap on the bitpool at 16 kHz */
    uint32_t target_hz;  /* a rate below the source's, taken where the downsample is a net gain (0: none) */
} br_quality_preset_t;

static const br_quality_preset_t br_quality_presets[BR_QUALITY_MAX - BR_QUALITY_MIN + 1] = {
    {-2, 20, 12, true, false, 16000}, /* speech: 16 kHz where a net gain, mono, up to 20 */
    {-1, 30, 20, false, false, 0},    /* lighter: joint stereo, up to 30 */
    {0, 35, 0, false, false, 0},      /* good: joint stereo, adaptive up to 35 (floor 30 at 44.1/48 kHz) */
    {1, 0, 0, false, false, 0},       /* high: up to the sink's maximum */
    {2, 53, 35, false, true, 0},      /* max: up to 53 where the sink and link allow, also at 16 kHz */
};

static inline const br_quality_preset_t *br_quality_preset(int level) {
    if (level < BR_QUALITY_MIN)
        level = BR_QUALITY_MIN;
    if (level > BR_QUALITY_MAX)
        level = BR_QUALITY_MAX;
    return &br_quality_presets[level - BR_QUALITY_MIN];
}

/* The settings a stream uses: the level's preset, then every nonzero field of the codec prefs in its place.
 */
typedef struct {
    uint32_t min_hz, max_hz, preferred_hz, target_hz;
    bool allow_mono, prefer_mono, lift_16k;
    uint8_t bitpool_min, bitpool_max, floor;
    uint16_t cpu_budget_permille;
} br_quality_eff_t;

static inline br_quality_eff_t br_quality_resolve(int level, const s3bt_codec_prefs_t *p) {
    const br_quality_preset_t *q = br_quality_preset(level);
    br_quality_eff_t e;
    e.min_hz = p->min_hz;
    e.max_hz = p->max_hz;
    e.preferred_hz = p->preferred_hz;
    e.target_hz = q->target_hz;
    e.allow_mono = p->allow_mono;
    e.prefer_mono = q->prefer_mono && p->allow_mono;
    e.lift_16k = q->lift_16k;
    e.bitpool_min = p->bitpool_min;
    e.bitpool_max = p->bitpool_max ? p->bitpool_max : q->bitpool_max;
    e.floor = p->quality_floor_bitpool ? p->quality_floor_bitpool : q->floor;
    e.cpu_budget_permille = p->cpu_budget_permille;
    if (e.bitpool_max && e.bitpool_min > e.bitpool_max)
        e.bitpool_max = e.bitpool_min; /* explicit min wins */
    if (e.floor && e.bitpool_max && e.floor > e.bitpool_max)
        e.floor = e.bitpool_max;
    return e;
}

/* SBC sample rates and their bits in the codec information element. */
static const uint32_t br_quality_rates[4] = {16000u, 32000u, 44100u, 48000u};
static inline uint8_t br_quality_rate_bit(uint32_t hz) {
    return hz == 16000u ? 0x80u : hz == 32000u ? 0x40u : hz == 44100u ? 0x20u : hz == 48000u ? 0x10u : 0u;
}
static inline bool br_quality_rate_ok(const br_quality_eff_t *e, uint32_t hz) {
    return (!e->min_hz || hz >= e->min_hz) && (!e->max_hz || hz <= e->max_hz);
}

static inline int32_t br_quality_downsample_net(uint32_t src_hz, uint32_t dst_hz,
                                                uint32_t sbc_insn_per_frame);
#define BR_QUALITY_SBC_REF_INSN 8490u /* joint stereo, bitpool 35 */

static inline unsigned br_quality_add_rate(uint32_t *out, unsigned n, uint32_t hz) {
    for (unsigned i = 0; i < n; i++)
        if (out[i] == hz)
            return n;
    out[n] = hz;
    return n + 1;
}

/* The sink rates in the order they are tried for a source at source_hz (0: unknown, taken as 44.1 kHz): an
 * explicit preferred_hz first; else the level's target_hz when below a source at a sink rate and the
 * downsample is a net gain; then the rates at or below the source, highest first, then those above it, lowest
 * first. The list ends at the first of 44.1 and 48 kHz (every sink takes both: nothing after it could be
 * chosen, and the list is also what is advertised). Rates outside min_hz..max_hz are left out. Returns the
 * count. */
static inline unsigned br_quality_rate_order(const br_quality_eff_t *e, uint32_t source_hz, uint32_t out[4]) {
    uint32_t all[4];
    unsigned n = 0, kept = 0;
    if (!source_hz)
        source_hz = 44100u;
    if (br_quality_rate_bit(e->preferred_hz) && br_quality_rate_ok(e, e->preferred_hz)) {
        all[n++] = e->preferred_hz;
    } else if (e->target_hz && e->target_hz < source_hz && br_quality_rate_bit(source_hz) &&
               br_quality_rate_ok(e, e->target_hz) &&
               br_quality_downsample_net(source_hz, e->target_hz, BR_QUALITY_SBC_REF_INSN) > 0) {
        all[n++] = e->target_hz;
    }
    for (int i = 3; i >= 0; i--)
        if (br_quality_rates[i] <= source_hz && br_quality_rate_ok(e, br_quality_rates[i]))
            n = br_quality_add_rate(all, n, br_quality_rates[i]);
    for (int i = 0; i < 4; i++)
        if (br_quality_rates[i] > source_hz && br_quality_rate_ok(e, br_quality_rates[i]))
            n = br_quality_add_rate(all, n, br_quality_rates[i]);
    for (unsigned i = 0; i < n; i++) {
        out[kept++] = all[i];
        if (all[i] == 44100u || all[i] == 48000u)
            break;
    }
    return kept;
}

/* The rate bits a profile list advertises (the codec capability's first octet, rates and modes). */
static inline uint8_t br_quality_advertised(const uint8_t *profiles) {
    uint8_t a = 0;
    for (; *profiles; ++profiles)
        a |= *profiles;
    return a;
}

/* The zero-terminated profile list (rate bit | channel modes) in preference order: stereo modes (joint,
 * stereo, dual) at each rate in br_quality_rate_order; with prefer_mono, mono before stereo at each rate;
 * otherwise, with allow_mono, mono at each rate after every stereo one (a mono-only sink). Returns the count
 * (up to 8). */
static inline unsigned br_quality_profiles(const br_quality_eff_t *e, uint32_t source_hz, uint8_t out[9]) {
    uint32_t rates[4];
    unsigned nr = br_quality_rate_order(e, source_hz, rates), n = 0;
    for (unsigned i = 0; i < nr; i++) {
        uint8_t bit = br_quality_rate_bit(rates[i]);
        if (e->prefer_mono)
            out[n++] = (uint8_t)(bit | 0x08u);
        out[n++] = (uint8_t)(bit | 0x07u);
    }
    if (e->allow_mono && !e->prefer_mono)
        for (unsigned i = 0; i < nr; i++)
            out[n++] = (uint8_t)(br_quality_rate_bit(rates[i]) | 0x08u);
    out[n] = 0;
    return n;
}

/* ---- The measured cost table (instructions; QEMU -icount) ---- */

enum { BR_QUALITY_MONO = 0, BR_QUALITY_STEREO = 2, BR_QUALITY_JOINT = 3 }; /* the SBC header's modes */
typedef struct {
    uint8_t mode, bitpool;
    uint16_t insn; /* one SBC frame of 128 samples */
} br_quality_sbc_cost_t;
static const br_quality_sbc_cost_t br_quality_sbc_cost[] = {
    {BR_QUALITY_JOINT, 20, 7861}, {BR_QUALITY_JOINT, 30, 8146}, {BR_QUALITY_JOINT, 35, 8490},
    {BR_QUALITY_JOINT, 43, 8803}, {BR_QUALITY_JOINT, 53, 8907}, {BR_QUALITY_STEREO, 53, 13452},
    {BR_QUALITY_MONO, 20, 7757},  {BR_QUALITY_MONO, 31, 8625},
};
typedef struct {
    uint32_t in_hz, out_hz;
    uint16_t insn; /* per 128 output frames, stereo in, stereo out */
} br_quality_rs_cost_t;
static const br_quality_rs_cost_t br_quality_rs_cost[] = {
    {48000, 44100, 4090},  {48000, 32000, 5575},  {48000, 16000, 10942}, {44100, 32000, 5128},
    {44100, 16000, 10067}, {32000, 16000, 21700}, {22050, 16000, 5128},  {16000, 44100, 3753},
    {22050, 44100, 4226},  {32000, 44100, 5003},  {44100, 48000, 5674},  {44100, 44100, 367},
};

/* The resampler per 128 output frames: the table's entry, or a model fitted to it (downsampling about
 * 700 + 3400 x in/out, upsampling about 5000); 0 at equal rates (no pass: the encoder reads in place). */
static inline uint32_t br_quality_rs_insn128(uint32_t in_hz, uint32_t out_hz) {
    if (in_hz == out_hz)
        return 0u;
    for (unsigned i = 0; i < sizeof br_quality_rs_cost / sizeof br_quality_rs_cost[0]; i++)
        if (br_quality_rs_cost[i].in_hz == in_hz && br_quality_rs_cost[i].out_hz == out_hz)
            return br_quality_rs_cost[i].insn;
    if (in_hz < out_hz)
        return 5000u;
    return 700u + (uint32_t)((uint64_t)3400u * in_hz / out_hz);
}

/* Instructions a second saved by streaming a source at src_hz (a sink rate) at dst_hz < src_hz instead:
 * the SBC frames saved minus the resampler's pass. Positive: a net CPU gain. */
static inline int32_t br_quality_downsample_net(uint32_t src_hz, uint32_t dst_hz,
                                                uint32_t sbc_insn_per_frame) {
    int64_t saved = (int64_t)(src_hz - dst_hz) * sbc_insn_per_frame / 128;
    int64_t rs = (int64_t)br_quality_rs_insn128(src_hz, dst_hz) * dst_hz / 128;
    return (int32_t)(saved - rs);
}

/* ---- The cost report (S3BT_EVT_COST) ---- */

#define BR_COST_WINDOWS 4u /* the average: about 8 s of 2 s windows */
#define BR_COST_CHANGE 3u  /* thousandths of a core the average must move to report */
#define BR_COST_PERIOD 15u /* windows (about 30 s) between reports when nothing moves */

typedef struct {
    uint16_t history[BR_COST_WINDOWS];
    uint8_t count, next, since;
    bool reported;
    uint16_t last_avg;
} br_cost_t;

static inline void br_cost_reset(br_cost_t *c) {
    c->count = c->next = c->since = 0u;
    c->reported = false;
    c->last_avg = 0u;
}

/* One window's measured cost; sets *avg and returns true when it is to be reported: the stream's first
 * window, an average moved by BR_COST_CHANGE since the last report, or BR_COST_PERIOD windows without one. */
static inline bool br_cost_window(br_cost_t *c, uint32_t permille, uint16_t *avg) {
    c->history[c->next] = permille > 0xFFFFu ? 0xFFFFu : (uint16_t)permille;
    c->next = (uint8_t)((c->next + 1u) % BR_COST_WINDOWS);
    if (c->count < BR_COST_WINDOWS)
        c->count++;
    uint32_t sum = 0u;
    for (unsigned i = 0u; i < c->count; i++)
        sum += c->history[i];
    *avg = (uint16_t)(sum / c->count);
    c->since++;
    bool moved = *avg > c->last_avg + BR_COST_CHANGE || *avg + BR_COST_CHANGE < c->last_avg;
    if (!c->reported || moved || c->since >= BR_COST_PERIOD) {
        c->reported = true;
        c->last_avg = *avg;
        c->since = 0u;
        return true;
    }
    return false;
}

#ifdef __cplusplus
}
#endif
