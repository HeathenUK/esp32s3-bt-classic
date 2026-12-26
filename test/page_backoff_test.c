/* SPDX-License-Identifier: MIT */
/* Check the page train order and backoff intervals. */
#include "page_backoff.h"
#include <stdio.h>
#include <stdlib.h>

static int fails;
#define CHECK(c)                                                                                             \
    do {                                                                                                     \
        if (!(c)) {                                                                                          \
            printf("FAIL line %d: %s\n", __LINE__, #c);                                                      \
            fails++;                                                                                         \
        }                                                                                                    \
    } while (0)
#define S(x) ((int64_t)((x) * 1000000.0))
enum { TRAIN = 10240, RELINK = 30000 };

/* Steps every 100 ms from t0 to t1 with the peer absent; returns the seconds spent paging. */
static double run(s3bt_page_backoff_t *b, int64_t t0, int64_t t1, bool on, unsigned *gaps, unsigned *n) {
    int64_t paging = 0;
    for (int64_t t = t0; t < t1; t += 100000) {
        int a = s3bt_page_backoff_step(b, t, false, on, TRAIN, RELINK);
        if (a == S3BT_PAGE_STOP) {
            unsigned g = s3bt_page_backoff_stopped(b, t, true, 30);
            if (gaps && *n < 32)
                gaps[(*n)++] = g;
        } else if (a == S3BT_PAGE_START) {
            s3bt_page_backoff_started(b, t, true, TRAIN);
        }
        if (!b->resting)
            paging += 100000;
    }
    return paging / 1e6;
}

/* The phases (of 32, against our own clock) a page train of ms sweeps: radio.c's page_hops, no clock
 * estimate. */
static uint32_t sweep(unsigned ms, unsigned half) {
    uint32_t seen = 0;
    for (uint32_t t = 0; t < ms * 16u / 5u; t += 4) {
        const unsigned sub = s3bt_page_subtrain(t, half), step = (t >> 2) & 7u;
        seen |= 1u << (((sub >> 1) * 16 + ((sub & 1u) ? (step < 4 ? step : step + 8) : step + 4)) & 31u);
    }
    return seen;
}

int main(void) {
    { /* a call's sweep: one short train is half the phases; two of the schedule's are all of them */
        s3bt_page_backoff_t p;
        CHECK(__builtin_popcount(sweep(2560, 0)) == 16);
        CHECK((sweep(2560, 0) | sweep(2560, 1)) == 0xffffffffu);
        s3bt_page_backoff_begin(&p, 0, 2560);
        CHECK(sweep(p.train_ms, p.half) == 0xffffffffu); /* the first after a command: all */
        uint32_t last = 0;
        for (int k = 0; k < 6; k++) {
            s3bt_page_backoff_stopped(&p, 0, true, 30);
            s3bt_page_backoff_started(&p, 0, true, 2560);
            CHECK(p.train_ms == 2560); /* no longer than it was */
            const uint32_t now = sweep(p.train_ms, p.half);
            if (k)
                CHECK((now | last) == 0xffffffffu);
            last = now;
        }
        s3bt_page_backoff_started(&p, 0, true, 10240);
        CHECK(sweep(p.train_ms, p.half) == 0xffffffffu && !p.half);
    }
    s3bt_page_backoff_t b;
    unsigned gaps[32], n = 0;
    /* The schedule: trains of 10.24 s, gaps 1, 2, 5, 10, 20, then 30 s. */
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    run(&b, 0, S(400), true, gaps, &n);
    const unsigned want[] = {1, 2, 5, 10, 20, 30, 30, 30};
    CHECK(n >= 8);
    for (unsigned i = 0; i < 8 && i < n; i++)
        CHECK(gaps[i] == want[i]);
    /* Steady state: 10.3 s of every 40.3 s pages. */
    double p = run(&b, S(400), S(400) + S(403), true, NULL, NULL);
    CHECK(p > 95 && p < 115);
    printf("steady state: paging %.1f s of 403 s (%.0f%%)\n", p, p * 100 / 403);
    /* Off: pages without a stop; turned off during a gap, the next step starts a train. */
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    CHECK(run(&b, 0, S(100), false, NULL, NULL) > 99.8);
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    run(&b, 0, S(10.4), true, NULL, NULL);
    CHECK(b.resting);
    CHECK(s3bt_page_backoff_step(&b, S(10.5), false, false, TRAIN, RELINK) == S3BT_PAGE_START);
    /* A link, then its loss: RELINK of paging, then the first gap again (1 s). */
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    n = 0;
    run(&b, 0, S(200), true, gaps, &n);
    CHECK(!b.resting || b.step > 3);
    while (b.resting) {
        int a = s3bt_page_backoff_step(&b, S(250), false, true, TRAIN, RELINK);
        CHECK(a == S3BT_PAGE_START);
        s3bt_page_backoff_started(&b, S(250), true, TRAIN);
    }
    CHECK(s3bt_page_backoff_step(&b, S(251), true, true, TRAIN, RELINK) == S3BT_PAGE_KEEP);
    CHECK(s3bt_page_backoff_step(&b, S(400), true, true, TRAIN, RELINK) ==
          S3BT_PAGE_KEEP);        /* live: no stop */
    s3bt_page_backoff_played(&b); /* (it had its stream) */
    CHECK(s3bt_page_backoff_step(&b, S(401), false, true, TRAIN, RELINK) ==
          S3BT_PAGE_KEEP); /* lost: relink */
    CHECK(s3bt_page_backoff_step(&b, S(430.9), false, true, TRAIN, RELINK) == S3BT_PAGE_KEEP);
    CHECK(s3bt_page_backoff_step(&b, S(431.1), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP);
    CHECK(s3bt_page_backoff_stopped(&b, S(431.1), true, 30) == 1);
    /* A refused stop leaves it paging; a refused start tries again a second later. */
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    CHECK(s3bt_page_backoff_step(&b, S(11), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP);
    CHECK(s3bt_page_backoff_stopped(&b, S(11), false, 30) == 0 && !b.resting);
    CHECK(s3bt_page_backoff_step(&b, S(11.1), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP);
    CHECK(s3bt_page_backoff_stopped(&b, S(11.1), true, 30) == 1);
    CHECK(s3bt_page_backoff_step(&b, S(12.2), false, true, TRAIN, RELINK) == S3BT_PAGE_START);
    s3bt_page_backoff_started(&b, S(12.2), false, TRAIN);
    CHECK(b.resting && s3bt_page_backoff_step(&b, S(12.5), false, true, TRAIN, RELINK) == S3BT_PAGE_KEEP);
    CHECK(s3bt_page_backoff_step(&b, S(13.3), false, true, TRAIN, RELINK) == S3BT_PAGE_START);
    /* A cap: gaps 1, 2, 5, 5, ... */
    s3bt_page_backoff_begin(&b, 0, TRAIN);
    unsigned g[6];
    for (unsigned i = 0; i < 6; i++)
        g[i] = s3bt_page_backoff_stopped(&b, 0, true, 5);
    CHECK(g[0] == 1 && g[1] == 2 && g[2] == 5 && g[3] == 5 && g[5] == 5);
    { /* a peer that answers and will not have us, hours on end: it hears from us less and less, never at once
         again */
        s3bt_page_backoff_t r;
        s3bt_page_backoff_begin(&r, 0, TRAIN);
        unsigned links = 0, gap[64] = {0};
        int64_t up = S(1), down = 0;
        bool live = false;
        for (int64_t t = 0; t < S(3600); t += 100000) {
            if (!live && up && t >= up)
                live = true, up = 0, down = t + S(2),
                links++; /* (it answers 1 s into a train, hangs up 2 s after) */
            if (live && t >= down)
                live = false;
            const int a = s3bt_page_backoff_step(&r, t, live, true, TRAIN, RELINK);
            if (a == S3BT_PAGE_STOP && links < 64)
                gap[links] = s3bt_page_backoff_stopped(&r, t, true, 30);
            else if (a == S3BT_PAGE_START)
                s3bt_page_backoff_started(&r, t, true, TRAIN), up = t + S(1);
        }
        CHECK(gap[1] == 3 && gap[2] == 15 && gap[3] == 60 && gap[4] == 300 && gap[5] == 300);
        CHECK(links >= 10 && links <= 16); /* (an hour: 1,200 as it was) */
        printf("a peer that refuses: %u links in an hour\n", links);
    }
    { /* one that played is a lost link still, paged at once; a refusal before it is forgotten */
        s3bt_page_backoff_t r;
        s3bt_page_backoff_begin(&r, 0, TRAIN);
        CHECK(s3bt_page_backoff_step(&r, S(1), true, true, TRAIN, RELINK) == S3BT_PAGE_KEEP);
        CHECK(s3bt_page_backoff_step(&r, S(2), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP &&
              r.refused == 1);
        CHECK(s3bt_page_backoff_stopped(&r, S(2), false, 30) ==
              0); /* (the controller refuses the stop: asked again, once refused all the same) */
        CHECK(s3bt_page_backoff_step(&r, S(2.1), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP &&
              r.refused == 1);
        CHECK(s3bt_page_backoff_stopped(&r, S(2.1), true, 30) == 3);
        CHECK(s3bt_page_backoff_step(&r, S(5.2), false, true, TRAIN, RELINK) == S3BT_PAGE_START);
        s3bt_page_backoff_started(&r, S(5.2), true, TRAIN);
        s3bt_page_backoff_step(&r, S(6), true, true, TRAIN, RELINK);
        s3bt_page_backoff_played(&r);
        CHECK(s3bt_page_backoff_step(&r, S(90), false, true, TRAIN, RELINK) == S3BT_PAGE_KEEP && !r.refused);
        CHECK(s3bt_page_backoff_step(&r, S(119), false, true, TRAIN, RELINK) == S3BT_PAGE_KEEP);
        CHECK(s3bt_page_backoff_step(&r, S(121), false, true, TRAIN, RELINK) == S3BT_PAGE_STOP);
        CHECK(s3bt_page_backoff_stopped(&r, S(121), true, 30) == 1);
    }
    { /* refusing, then switched off: a train unanswered, and the gaps are the absent's again */
        s3bt_page_backoff_t r;
        s3bt_page_backoff_begin(&r, 0, TRAIN);
        for (int k = 0; k < 6; k++)
            r.was_live = true, r.resting = false,
            s3bt_page_backoff_step(&r, S(1), false, true, TRAIN, RELINK),
            s3bt_page_backoff_stopped(&r, S(1), true, 30);
        CHECK(r.refused == 6 && r.rest_until_us == S(301));
        s3bt_page_backoff_started(&r, S(301), true, TRAIN);
        CHECK(s3bt_page_backoff_step(&r, S(301) + (int64_t)TRAIN * 1000, false, true, TRAIN, RELINK) ==
              S3BT_PAGE_STOP);
        CHECK(!r.refused && s3bt_page_backoff_stopped(&r, S(312), true, 30) <= 30);
    }
    printf(fails ? "page_backoff_test: %d FAILED\n" : "page_backoff_test: all passed\n", fails);
    return fails != 0;
}
