/* SPDX-License-Identifier: MIT */
/*
 * Encoder starvation: the stream task (the SBC encoder and the PCM source feeding it) not keeping up, from
 * CPU contention. The link can be fine (nothing lost, nothing behind in ACKs) while the sink's buffer drains
 * and the sound crackles, so starvation is a down signal of its own for the rate control (br_rate.h,
 * br_budget.h).
 *
 * Two measures, both zero while the stream is idle or the source is paused:
 *  - overdue empties: media exchanges that found no encoded packet while the encoder was overdue, i.e. a
 * whole packet's PCM time plus BR_STARVE_SLACK_US had passed with nothing queued. The radio polls an empty
 * queue every 15 ms (48 half-slots) and on a healthy link the queue is empty most of the time between
 * packets, so the raw "media-empty" count is ordinary idle; only empties seen by an encoder pass that finds
 * itself overdue count. A paused source does not make the encoder late: it pads silence on time.
 *  - dropouts: the source ran dry (the encoder faded to silence) and came back within BR_STARVE_DROPOUT_MS. A
 * pause is longer; a stream's start or a skip ahead is not a dropout. Counted and reported, never starvation:
 * a dry source (an application loading, not feeding sound) is not the encoder short of CPU, and a lower
 * bitpool does not feed it. A window is starved when it holds BR_STARVE_EMPTY_MIN overdue empties.
 *
 * Plain data and functions: the stream task owns one br_starve_t.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The encoder may wait two 10 ms feeder periods for PCM before padding (radio.c's padding_slack), and a
 * wake-up on a 100 Hz tick can be one more period late: past that, a packet that is not queued is the
 * encoder's fault. */
#define BR_STARVE_SLACK_US 40000
/* Three overdue empties: at 15 ms between empty polls, the encoder stayed overdue for 30 ms or more past its
 * 40 ms slack in the window; one late wake-up yields at most two. */
#define BR_STARVE_EMPTY_MIN 3u
#define BR_STARVE_DROPOUT_MS 300u

typedef struct {
    uint32_t empty_seen;      /* the radio's empty-exchange count at the last encoder pass */
    uint32_t overdue_empties; /* since the last window */
    uint32_t dropouts;        /* since the last window */
    uint32_t starved_windows; /* this stream */
} br_starve_t;

static inline void br_starve_init(br_starve_t *s, uint32_t empty_total) {
    s->empty_seen = empty_total;
    s->overdue_empties = 0u;
    s->dropouts = 0u;
    s->starved_windows = 0u;
}

/* An encoder pass. `empty_total`: the radio's running count of media exchanges with nothing to send;
 * `queue_empty`: nothing encoded waits for the radio; `overdue_us`: how far past the next packet's due time
 * the pass runs (zero or less: on time). The empties since the last pass count when this pass is overdue. */
static inline void br_starve_pass(br_starve_t *s, uint32_t empty_total, bool queue_empty,
                                  int64_t overdue_us) {
    const uint32_t empties = empty_total - s->empty_seen;
    s->empty_seen = empty_total;
    if (queue_empty && overdue_us > BR_STARVE_SLACK_US) {
        s->overdue_empties += empties;
    }
}

/* The source came back after running dry, `padded_frames` of silence at `rate_hz` later: a dropout, or a
 * pause. */
static inline bool br_starve_is_dropout(uint32_t padded_frames, uint32_t rate_hz) {
    return (uint64_t)padded_frames * 1000u < (uint64_t)rate_hz * BR_STARVE_DROPOUT_MS;
}

/* End of a rate window: whether it was starved (`dropouts`: the source's dropouts since the last window, kept
 * for the report only). */
static inline bool br_starve_window(br_starve_t *s, uint32_t dropouts) {
    s->dropouts += dropouts;
    const bool starved = s->overdue_empties >= BR_STARVE_EMPTY_MIN;
    s->overdue_empties = 0u;
    s->dropouts = 0u;
    if (starved && s->starved_windows < 0xFFFFFFFFu) {
        s->starved_windows++;
    }
    return starved;
}

#ifdef __cplusplus
}
#endif
