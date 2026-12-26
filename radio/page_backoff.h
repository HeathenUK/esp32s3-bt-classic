/* SPDX-License-Identifier: MIT */
/* Page trains for an absent peer (Kconfig S3BT_PAGE_BACKOFF): paging runs in
 * trains of train_ms, then stops for 1, 2, 5, 10, 20 and from then on 30 s, each at most max_gap_s. A
 * lost link pages without a gap for relink_ms first, then backs off from the
 * first gap. A link that came up and never carried a stream is not a lost one: the peer
 * answered and would not have us (it has forgotten the key and is not in its pairing mode,
 * another device holds it) -- paged again at once it chimed for ever. It rests 3, 15, 60,
 * then 300 s, till a stream starts, a command, or a train nothing answers. Turning it off during a gap pages
 * again at once. Header-only so the host test (test/page_backoff_test.c) checks exactly these; the device
 * manager (radio.c) calls step() each time it wakes while paging and does the action. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int64_t train_start_us, rest_until_us;
    unsigned train_ms, step;
    unsigned half; /* the half of the hops the train under way starts with (s3bt_page_subtrain) */
    bool resting, was_live;
    bool served;     /* the link under way has carried a stream (s3bt_page_backoff_played) */
    uint8_t refused; /* links in a row that never did */
} s3bt_page_backoff_t;

enum { S3BT_PAGE_KEEP, S3BT_PAGE_STOP, S3BT_PAGE_START };

/* BOTH HALVES OF THE HOPS. A page sweeps 32 phases, train A's 16 and train B's (Core Vol 2 Part B 8.3.2), in
 * four sub-trains of 1.28 s: 5.12 s. Our clock's phase against the peer's hardly moves (40 ppm: a phase in
 * nine hours), so a page train shorter than that, begun at the same place each time, never reaches a peer
 * whose phase is in the other half: with trains of 2.56 s, one absent peer in two for as long as the radio
 * stays on. So the first train after a command sweeps them all, and shorter ones after it begin with each
 * half in turn: as much radio time as before. */
#define S3BT_PAGE_SWEEP_MS 5120u
#define S3BT_PAGE_CALLED_MS                                                                                  \
    10240u /* (a page of ours heard: its caller pages for 5 s or so before it listens again) */
static inline __attribute__((always_inline)) unsigned s3bt_page_subtrain(uint32_t blind_ticks,
                                                                         unsigned half) {
    return ((blind_ticks >> 12) + (half ? 2u : 0u)) & 3u;
}

static const uint16_t s3bt_page_gaps_s[] = {1, 2, 5, 10, 20, 30};
#define S3BT_PAGE_GAPS (sizeof s3bt_page_gaps_s / sizeof s3bt_page_gaps_s[0])

/* A paging session starts (a command, power on, the boot's reconnect). */
static inline void s3bt_page_backoff_begin(s3bt_page_backoff_t *b, int64_t now_us, unsigned train_ms) {
    b->train_start_us = now_us;
    b->rest_until_us = 0;
    b->train_ms = train_ms < S3BT_PAGE_SWEEP_MS ? S3BT_PAGE_SWEEP_MS : train_ms;
    b->step = 0;
    b->half = 0;
    b->resting = b->was_live = b->served = false;
    b->refused = 0;
}

/* A stream runs on the link. */
static inline void s3bt_page_backoff_played(s3bt_page_backoff_t *b) {
    b->served = true, b->refused = 0;
}

/* What to do now: stop the train (S3BT_PAGE_STOP), start one (S3BT_PAGE_START) or nothing. */
static inline int s3bt_page_backoff_step(s3bt_page_backoff_t *b, int64_t now_us, bool live, bool on,
                                         unsigned train_ms, unsigned relink_ms) {
    if (b->resting)
        return now_us >= b->rest_until_us || !on ? S3BT_PAGE_START : S3BT_PAGE_KEEP;
    if (live) {
        b->was_live = true;
        return S3BT_PAGE_KEEP;
    }
    if (b->was_live) {
        const bool served = b->served;
        b->was_live = b->served = false;
        b->train_start_us = now_us;
        b->train_ms = relink_ms;
        b->step = 0;
        if (served || !on)
            return S3BT_PAGE_KEEP;
        if (b->refused < 255)
            b->refused++;
        b->train_ms = 0; /* (a stop the controller refuses is asked again at the next step) */
        return S3BT_PAGE_STOP;
    }
    (void)train_ms;
    if (!on || now_us - b->train_start_us < (int64_t)b->train_ms * 1000)
        return S3BT_PAGE_KEEP;
    if (b->train_ms)
        b->refused = 0; /* (a whole train and no answer: absent, no longer refusing) */
    return S3BT_PAGE_STOP;
}

/* The train stopped (ok) or the controller refused (tried again at the next step). Returns the gap in s. */
static inline unsigned s3bt_page_backoff_stopped(s3bt_page_backoff_t *b, int64_t now_us, bool ok,
                                                 unsigned max_gap_s) {
    if (!ok)
        return 0;
    unsigned gap = s3bt_page_gaps_s[b->step];
    if (max_gap_s && gap > max_gap_s)
        gap = max_gap_s;
    if (b->refused) {
        static const uint16_t again_s[] = {3, 15, 60, 300};
        gap = again_s[b->refused > 4 ? 3 : b->refused - 1];
    }
    b->resting = true;
    b->rest_until_us = now_us + (int64_t)gap * 1000000;
    if (b->step + 1 < S3BT_PAGE_GAPS)
        b->step++;
    return gap;
}

/* The next train started (ok), or the controller refused: again in a second. */
static inline void s3bt_page_backoff_started(s3bt_page_backoff_t *b, int64_t now_us, bool ok,
                                             unsigned train_ms) {
    if (!ok) {
        b->rest_until_us = now_us + 1000000;
        return;
    }
    b->resting = false;
    b->train_start_us = now_us;
    b->train_ms = train_ms;
    b->half = train_ms < S3BT_PAGE_SWEEP_MS ? b->half ^ 1u : 0u;
}
