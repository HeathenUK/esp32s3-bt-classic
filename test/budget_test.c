/* SPDX-License-Identifier: MIT */
/* Host simulation of the CPU budget over the link's rate control (host/br_budget.h, host/br_rate.h):
 * the quality floor, the burst allowance, a sustained overrun, the floor-over report, and that link
 * loss and encoder starvation (br_starve.h) alone step below the floor. */
#include "br_budget.h"
#include "br_starve.h"
#include <stdio.h>
#include <stdlib.h>

static int failures;
#define CHECK(c, ...)                                                                                        \
    do {                                                                                                     \
        if (!(c)) {                                                                                          \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                      \
            printf(__VA_ARGS__);                                                                             \
            printf("\n");                                                                                    \
            failures++;                                                                                      \
        }                                                                                                    \
    } while (0)

/* Joint stereo, 16 blocks, 8 subbands (A2DP SBC): 4 + 4 * 8 * 2 / 8 + ceil((8 + 16 * bitpool) / 8). */
static uint16_t joint_bytes(void *ctx, uint8_t bitpool) {
    (void)ctx;
    return (uint16_t)(4u + 8u + (8u + 16u * bitpool + 7u) / 8u);
}

/* A stream at 44.1 kHz joint stereo, bitpool 2..53, started at 53 (the link has room). */
static void start(br_rate_t *r, br_budget_t *b, uint16_t budget, uint16_t burst, uint8_t floor_req) {
    br_rate_init_limited(r, 53, 2, 53, 367, 895, 3, 15, joint_bytes, NULL);
    br_budget_init(b, budget, burst, br_budget_floor(floor_req, 44100, BR_BUDGET_JOINT, 2, 53));
}

/* The cost a window measures: `base` thousandths at bitpool 53, the packet part scaled by the load. */
static uint32_t cost(const br_rate_t *r, uint32_t fixed, uint32_t packets) {
    return fixed + packets * br_rate_load(r, r->bitpool) / br_rate_load(r, 53);
}

static void test_auto_floor(void) {
    CHECK(br_budget_auto_floor(44100, BR_BUDGET_JOINT) == 30, "44.1 joint");
    CHECK(br_budget_auto_floor(48000, BR_BUDGET_STEREO) == 30, "48 stereo");
    CHECK(br_budget_auto_floor(48000, BR_BUDGET_MONO) == 16, "48 mono");
    CHECK(br_budget_auto_floor(44100, BR_BUDGET_DUAL) == 16, "44.1 dual");
    CHECK(br_budget_auto_floor(32000, BR_BUDGET_JOINT) == 26, "32 joint");
    CHECK(br_budget_auto_floor(32000, BR_BUDGET_MONO) == 14, "32 mono");
    CHECK(br_budget_auto_floor(16000, BR_BUDGET_JOINT) == 20, "16 joint");
    CHECK(br_budget_auto_floor(16000, BR_BUDGET_MONO) == 11, "16 mono");
    CHECK(br_budget_floor(0, 44100, BR_BUDGET_JOINT, 2, 25) == 25, "floor within the sink's max");
    CHECK(br_budget_floor(0, 44100, BR_BUDGET_JOINT, 35, 53) == 35, "floor within the min");
    CHECK(br_budget_floor(40, 44100, BR_BUDGET_JOINT, 2, 53) == 40, "explicit floor");
}

/* A sustained overrun steps only after BR_BUDGET_AVG_WINDOWS windows, and then one step at a time. */
static void test_sustained(void) {
    br_rate_t r;
    br_budget_t b;
    start(&r, &b, 100, 0, 0);
    br_budget_window_t w;
    for (unsigned i = 0; i + 1 < BR_BUDGET_AVG_WINDOWS; i++) {
        w = br_budget_end_window(&b, &r, 50, false, 120);
        CHECK(w.bitpool == 53 && !w.stepped, "no step before the average fills (window %u: %u)", i,
              w.bitpool);
    }
    w = br_budget_end_window(&b, &r, 50, false, 120);
    CHECK(w.stepped && w.bitpool < 53, "sustained 1.2x steps down (%u)", w.bitpool);
    uint8_t after = w.bitpool;
    w = br_budget_end_window(&b, &r, 50, false, 120);
    CHECK(w.bitpool == after, "the history restarts after a step (%u)", w.bitpool);
}

/* Windows up to 1.5x pass while the average holds; one beyond it acts at once. */
static void test_burst(void) {
    br_rate_t r;
    br_budget_t b;
    start(&r, &b, 100, 0, 0);
    br_budget_window_t w;
    for (unsigned i = 0; i < 12; i++) {
        uint32_t c = (i % 4 == 0) ? 145 : 80; /* average 96 */
        w = br_budget_end_window(&b, &r, 50, false, c);
        CHECK(w.bitpool == 53 && !w.stepped, "burst of 1.45x with the average within (window %u: %u)", i,
              w.bitpool);
    }
    w = br_budget_end_window(&b, &r, 50, false, 160);
    CHECK(w.stepped && w.bitpool < 53, "a 1.6x window steps at once (%u)", w.bitpool);
    /* A wider allowance lets 1.6x pass. */
    start(&r, &b, 100, 200, 0);
    w = br_budget_end_window(&b, &r, 50, false, 160);
    CHECK(!w.stepped && w.bitpool == 53, "burst_pct 200 lets 1.6x pass (%u)", w.bitpool);
}

/* The budget never cuts below the floor; at the floor the overrun is reported once, and the bitpool holds. */
static void test_floor(void) {
    br_rate_t r;
    br_budget_t b;
    start(&r, &b, 100, 0, 0);
    CHECK(b.floor == 30, "auto floor 30 (%u)", b.floor);
    unsigned reports = 0;
    uint16_t floor_cost = 0;
    for (unsigned i = 0; i < 200; i++) {
        /* Far over the budget whatever the bitpool: 150 fixed, 30 by packets. */
        br_budget_window_t w = br_budget_end_window(&b, &r, 50, false, cost(&r, 150, 30) * 9 / 10);
        CHECK(w.bitpool >= 30, "below the floor at window %u (%u)", i, w.bitpool);
        if (w.floor_over) {
            reports++;
            floor_cost = w.floor_cost;
        }
    }
    CHECK(r.bitpool >= 30 && br_rate_step_down(&r, r.bitpool) < 30, "ends on the floor's step (%u)",
          r.bitpool);
    CHECK(reports == 1, "floor-over reported once a stream (%u)", reports);
    CHECK(floor_cost > 100, "the floor's cost is over the budget (%u)", floor_cost);
    /* Within the budget but above it scaled to the next step: no step up past the budget. */
    start(&r, &b, 100, 0, 0);
    r.bitpool = br_rate_top_of_step(&r, 30);
    uint8_t held = r.bitpool;
    for (unsigned i = 0; i < 40; i++) {
        br_budget_end_window(&b, &r, 10, false, 99);
    }
    CHECK(r.bitpool == held, "a step up that would pass the budget is held (%u -> %u)", held, r.bitpool);
}

/* Link loss (behind / lost PCM) steps below the floor; the budget does not hold it there. */
static void test_link_loss(void) {
    br_rate_t r;
    br_budget_t b;
    start(&r, &b, 100, 0, 0);
    r.bitpool = br_rate_top_of_step(&r, 30);
    for (unsigned i = 0; i < 6; i++) {
        br_budget_end_window(&b, &r, 50, true, 50);
    }
    CHECK(r.bitpool < 30, "link loss goes below the floor (%u)", r.bitpool);
    /* Below the floor, a budget overrun neither cuts further nor blocks the link's climb back. */
    uint8_t low = r.bitpool;
    br_budget_window_t w = br_budget_end_window(&b, &r, 50, false, 400);
    CHECK(w.bitpool == low, "no budget cut below the floor (%u -> %u)", low, w.bitpool);
    start(&r, &b, 100, 0, 0);
    r.bitpool = br_rate_top_of_step(&r, 12);
    low = r.bitpool;
    for (unsigned i = 0; i < 40; i++) {
        br_budget_end_window(&b, &r, 10, false, 99);
    }
    CHECK(r.bitpool > low, "below the floor the link climbs back (%u -> %u)", low, r.bitpool);
}

/* No budget: the plain rate control. */
static void test_no_budget(void) {
    br_rate_t r, plain;
    br_budget_t b;
    start(&r, &b, 0, 0, 0);
    plain = r;
    for (unsigned i = 0; i < 50; i++) {
        bool lost = i % 17 == 3;
        uint32_t busy = (i * 37u) % 100u;
        br_budget_window_t w = br_budget_end_window(&b, &r, busy, lost, 900);
        uint8_t p = br_rate_end_window(&plain, busy, lost);
        CHECK(w.bitpool == p, "window %u: %u vs %u", i, w.bitpool, p);
    }
}

/* What counts as a starved window: overdue empties past the threshold, or a dropout; never idle or a pause.
 */
static void test_starve_detect(void) {
    br_starve_t s;
    uint32_t empties = 1000u;
    br_starve_init(&s, empties);
    /* Idle link at the media cadence: the queue is empty between packets (about 40 empties a second),
     * every pass on time. */
    for (unsigned pass = 0; pass < 200; pass++) {
        empties += 2u;
        br_starve_pass(&s, empties, true, -3000 + (int64_t)(pass % 7) * 6000);
    }
    CHECK(!br_starve_window(&s, 0u), "idle empties on time are not starvation");
    /* A paused source: the encoder pads silence on time, empties keep coming, a long gap ends it. */
    for (unsigned pass = 0; pass < 200; pass++) {
        empties += 3u;
        br_starve_pass(&s, empties, true, 10000);
    }
    CHECK(!br_starve_is_dropout(44100u, 44100u), "a 1 s pause is not a dropout");
    CHECK(!br_starve_window(&s, 0u), "a paused source is not starvation");
    /* Late but with packets queued (the radio is the bottleneck, the link's business). */
    empties += 50u;
    br_starve_pass(&s, empties, false, 200000);
    CHECK(!br_starve_window(&s, 0u), "a late pass with packets queued is not starvation");
    /* Overdue with an empty queue: two empties pass, three are starvation. */
    empties += 2u;
    br_starve_pass(&s, empties, true, BR_STARVE_SLACK_US + 1000);
    CHECK(!br_starve_window(&s, 0u), "two overdue empties pass");
    empties += 1u;
    br_starve_pass(&s, empties, true, BR_STARVE_SLACK_US + 1000);
    empties += 2u;
    br_starve_pass(&s, empties, true, BR_STARVE_SLACK_US + 20000);
    CHECK(br_starve_window(&s, 0u), "three overdue empties are starvation");
    CHECK(br_starve_is_dropout(2205u, 44100u), "a 50 ms gap is a dropout");
    CHECK(!br_starve_window(&s, 1u), "a dropout (a dry source) is not starvation");
    CHECK(s.starved_windows == 1u, "starved windows counted (%u)", s.starved_windows);
    CHECK(!br_starve_window(&s, 0u), "the next clean window is not starved");
}

/* Starvation: one step down at once, below the floor, held; the proven level forgotten; a clean run climbs
 * back. */
static void test_starvation(void) {
    br_rate_t r;
    br_budget_t b;
    start(&r, &b, 400, 0, 0); /* auto floor 30 */
    r.bitpool = br_rate_top_of_step(&r, 30);
    r.level = 53;
    uint8_t at = r.bitpool, expect = br_rate_step_down(&r, at);
    br_budget_window_t w = br_budget_decide_starved(&b, &r, 40, false, true, 100, br_budget_note(&b, 100));
    CHECK(w.starved, "the window is reported starved");
    CHECK(w.bitpool == expect && w.bitpool < b.floor,
          "starved: one step below the floor (%u -> %u, floor %u)", at, w.bitpool, b.floor);
    CHECK(r.level == 0u, "the proven level is forgotten (%u)", r.level);
    const uint8_t low = r.bitpool;
    /* Starved again: another step down. */
    w = br_budget_decide_starved(&b, &r, 40, false, true, 100, br_budget_note(&b, 100));
    CHECK(w.bitpool < low, "a second starved window steps again (%u -> %u)", low, w.bitpool);
    const uint8_t lower = r.bitpool;
    /* Clean windows: held for BR_RATE_HOLD_WINDOWS, no quick return. */
    for (unsigned i = 0; i < BR_RATE_HOLD_WINDOWS; i++) {
        w = br_budget_decide_starved(&b, &r, 20, false, false, 100, br_budget_note(&b, 100));
        CHECK(w.bitpool == lower, "clean window %u holds (%u)", i, w.bitpool);
    }
    /* Then a clean run climbs back, past the floor. */
    for (unsigned i = 0; i < 80; i++) {
        br_budget_decide_starved(&b, &r, 20, false, false, 100, br_budget_note(&b, 100));
    }
    CHECK(r.bitpool >= b.floor, "a clean run recovers to the floor or above (%u, floor %u)", r.bitpool,
          b.floor);
    /* Without a budget too: starvation is a link-style step. */
    start(&r, &b, 0, 0, 0);
    at = r.bitpool;
    w = br_budget_decide_starved(&b, &r, 40, false, true, 900, br_budget_note(&b, 900));
    CHECK(w.bitpool == br_rate_step_down(&r, at) || w.bitpool < at,
          "no budget: starved steps down (%u -> %u)", at, w.bitpool);
    /* Not starved and nothing lost: br_budget_decide and br_budget_decide_starved agree. */
    br_rate_t r2;
    br_budget_t b2;
    start(&r, &b, 300, 0, 0);
    start(&r2, &b2, 300, 0, 0);
    for (unsigned i = 0; i < 40; i++) {
        uint32_t busy = (i * 29u) % 100u, cost = 200u + (i * 53u) % 300u;
        br_budget_window_t a = br_budget_decide(&b, &r, busy, i % 13 == 5, cost, br_budget_note(&b, cost));
        br_budget_window_t c =
            br_budget_decide_starved(&b2, &r2, busy, i % 13 == 5, false, cost, br_budget_note(&b2, cost));
        CHECK(a.bitpool == c.bitpool && !c.starved, "window %u: %u vs %u", i, a.bitpool, c.bitpool);
    }
}

static void test_quality_target(void) {
    br_rate_t r;
    br_budget_t b;
    /* 11 costs 3/15 fragments per frame. With 30% busy the link can
     * sustain 35 (4/8). A 39% window limits the vote to 31 (3/7). */
    br_rate_init_limited(&r, 11, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    CHECK(br_rate_end_window(&r, 30, 0) == 11, "first window waits");
    CHECK(br_rate_end_window(&r, 39, 0) == 11, "second window waits");
    CHECK(br_rate_end_window(&r, 30, 0) == 31, "weakest vote wins (%u)", r.bitpool);
    for (int i = 0; i < 3; i++)
        br_rate_end_window(&r, 70, 0);
    CHECK(r.bitpool == 35, "reaches ceiling (%u)", r.bitpool);
    br_rate_init_limited(&r, 11, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    for (int i = 0; i < 3; i++)
        br_rate_end_window(&r, 30, 0);
    CHECK(r.bitpool == 35, "fast clean start (%u)", r.bitpool);
    br_rate_init_limited(&r, 11, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    br_budget_init(&b, 80, 0, 10);
    for (int i = 0; i < 3; i++)
        br_budget_end_window(&b, &r, 30, false, 50);
    CHECK(r.bitpool == 20, "CPU projection limits jump (%u)", r.bitpool);
    br_budget_init(&b, 80, 0, 10); /* fresh history at this rate */
    r.level = 35;
    for (int i = 0; i < 3; i++)
        br_budget_end_window(&b, &r, 40, false, 78);
    CHECK(r.bitpool == 20, "remembered quality cannot bypass CPU limit (%u)", r.bitpool);
    /* 57 permille at BP31, including 25 in PCM. BP35 projects to 62.4,
     * rather than scaling the whole cost to 66.6. */
    br_rate_init_limited(&r, 35, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    br_budget_init(&b, 65, 0, 20);
    br_rate_cut(&r, 31);
    for (int i = 0; i < 3; i++)
        br_budget_decide(&b, &r, 65, false, 57, br_budget_note_sections(&b, 57, 25));
    CHECK(r.bitpool == 35, "fixed PCM work leaves room for 35 (%u)", r.bitpool);
    br_rate_init_limited(&r, 35, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    br_budget_init(&b, 60, 0, 20);
    br_rate_cut(&r, 31);
    for (int i = 0; i < 4; i++)
        br_budget_decide(&b, &r, 65, false, 57, br_budget_note_sections(&b, 57, 25));
    CHECK(r.bitpool == 31, "recovery respects tighter budget (%u)", r.bitpool);
    br_rate_init_limited(&r, 11, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    br_rate_end_window(&r, 30, 0);
    br_rate_end_window(&r, 30, 0);
    br_rate_end_window(&r, 0, 0);
    CHECK(br_rate_end_window(&r, 30, 0) == 11, "no traffic breaks promotion");
    br_rate_end_window(&r, 30, 0);
    CHECK(br_rate_end_window(&r, 30, 1) < 11, "loss wins over an upgrade");

    /* Load windows 20-24 at BP31. 31 -> 35 costs 500/428.
     * The rounded-up peak projects to 93.5%, the mean to 89.0%. */
    unsigned steady[] = {75, 71, 77, 79, 74};
    for (int mode = 0; mode < 7; mode++) {
        br_rate_init_limited(&r, 31, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
        if (mode == 5)
            br_rate_set_limits(&r, 80, 95);
        for (unsigned i = 0; i < 5; i++) {
            unsigned busy = mode == 2 ? 77 : steady[i];
            if (i == 2 && mode == 1)
                busy = 81;
            if (i == 2 && mode == 3)
                busy = 0;
            unsigned limit = mode == 4 && i == 2 ? 490 : UINT32_MAX;
            br_rate_end_window_bounded(&r, busy, mode == 6 && i == 2, limit);
            CHECK(r.bitpool <= 31 || (mode == 0 && i == 4), "unsafe averaged promotion %d/%u", mode, i);
        }
        CHECK((r.bitpool == 35) == (mode == 0), "averaged promotion mode %d (%u)", mode, r.bitpool);
    }

    br_rate_init_limited(&r, 31, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    for (unsigned i = 0; i < 5; ++i)
        br_rate_end_window(&r, steady[i], 0);
    CHECK(r.bitpool == 35, "trial accepted");
    CHECK(br_rate_end_window(&r, 93, 1) == 31, "delivery failure ends trial");
    for (unsigned i = 0; i < 15; ++i)
        CHECK(br_rate_end_window(&r, steady[i % 5], 0) == 31, "no immediate retrial");
    for (unsigned i = 0; i < 5; ++i)
        br_rate_end_window(&r, steady[i], 0);
    CHECK(r.bitpool == 35, "fresh trial after recovery");

    /* An early return failed at 20, then BP13 was held
     * even after eight windows had enough room for BP18. */
    br_rate_init_limited(&r, 20, 2, 35, 183, 679, 5, 15, joint_bytes, NULL);
    r.since_return = 5;
    br_rate_cut(&r, 13);
    unsigned busy[] = {65, 51, 47, 56, 52, 63, 53, 44};
    for (unsigned i = 0; i < sizeof busy / sizeof busy[0]; i++) {
        unsigned bp = br_rate_end_window(&r, busy[i], 0);
        CHECK(bp == (i < 2 ? 13 : 18), "bounded second recovery at %u (%u)", i, bp);
    }
    br_rate_cut(&r, 17);
    for (int i = 0; i < 4; i++)
        CHECK(br_rate_end_window(&r, 30, 0) == 17, "one-step failure keeps cooldown");
}

int main(void) {
    test_quality_target();
    test_starve_detect();
    test_starvation();
    test_auto_floor();
    test_sustained();
    test_burst();
    test_floor();
    test_link_loss();
    test_no_budget();
    printf(failures ? "budget_test: %d failures\n" : "budget_test: all passed\n", failures);
    return failures ? 1 : 0;
}
