/* SPDX-License-Identifier: MIT */
/*
 * The CPU budget (s3bt_codec_prefs_t.cpu_budget_permille) on top of the link's rate control (br_rate.h).
 *
 * A soft target: every rate window (about 2 s) gives the library's measured cost in thousandths of a core.
 * The budget acts on
 *  - a sustained overrun: the average of the last BR_BUDGET_AVG_WINDOWS windows above the budget, or
 *  - a burst past burst_pct of the budget in one window (default 150 %: windows up to 1.5x pass).
 * Then the bitpool steps down one load step, but never below the quality floor; the history restarts, so the
 * next budget step needs a new sustained overrun (or another burst), and the remembered link level is
 * forgotten (no quick return past the budget). Within the budget a step up is held while
 * the projected cost exceeds the budget. The minimum PCM/encoder cost in the window history is fixed,
 * with the remaining cost scaled by the packet load. The floor is always available to the link.
 *
 * Only link delivery (PCM behind or lost) and encoder starvation (br_starve.h) step below the floor, down to
 * the negotiated minimum: sound that never crackles comes before the floor. A starved window steps down at
 * once like a loss, holds BR_RATE_HOLD_WINDOWS, and forgets the remembered link level, so the bitpool climbs
 * back the slow way (the encoder's room, not the link's, was what ran out).
 *
 * When the bitpool is already at the floor and the overrun is sustained, the floor itself costs more than the
 * budget: the floor's cost is the average scaled by the floor's packet load against the current one (equal
 * when the bitpool is on the floor's step). That is reported once a stream (br_budget_window_t.floor_over)
 * and the bitpool stays: the caller picks a cheaper codec configuration at the next stream start.
 *
 * Plain data and functions: the stream task owns one br_budget_t beside its br_rate_t.
 */
#pragma once

#include "br_rate.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BR_BUDGET_AVG_WINDOWS 4u /* about 8 s of 2 s windows */
#define BR_BUDGET_BURST_PCT 150u /* the default burst allowance */

/* Channel modes for the automatic floor (the SBC header's values). */
enum { BR_BUDGET_MONO = 0, BR_BUDGET_DUAL = 1, BR_BUDGET_STEREO = 2, BR_BUDGET_JOINT = 3 };

/* The automatic quality floor (quality_floor_bitpool 0): about 85 % of A2DP's "middle quality" bitpools.
 *                  stereo/joint   mono or dual (per channel)
 *   44.1, 48 kHz        30               16
 *   32 kHz              26               14
 *   16 kHz              20               11 */
static inline uint8_t br_budget_auto_floor(uint32_t hz, uint8_t mode) {
    const bool two = mode == BR_BUDGET_STEREO || mode == BR_BUDGET_JOINT;
    if (hz >= 44100u) {
        return two ? 30u : 16u;
    }
    if (hz >= 32000u) {
        return two ? 26u : 14u;
    }
    return two ? 20u : 11u;
}

/* The floor in use: `requested` (0: automatic), within the stream's bitpool range. */
static inline uint8_t br_budget_floor(uint8_t requested, uint32_t hz, uint8_t mode, uint8_t min_bitpool,
                                      uint8_t max_bitpool) {
    uint8_t f = requested ? requested : br_budget_auto_floor(hz, mode);
    if (f < min_bitpool) {
        f = min_bitpool;
    }
    if (f > max_bitpool) {
        f = max_bitpool;
    }
    return f;
}

typedef struct {
    uint16_t budget;    /* thousandths of a core; 0: none */
    uint16_t burst_pct; /* one window may reach this share of the budget */
    uint8_t floor;      /* the bitpool the budget never goes below */
    uint8_t count;      /* windows in the history */
    uint8_t next;
    bool reported; /* floor_over given this stream */
    uint16_t history[BR_BUDGET_AVG_WINDOWS], stream[BR_BUDGET_AVG_WINDOWS];
} br_budget_t;

/* What one window decided. */
typedef struct {
    uint8_t bitpool;
    bool stepped;        /* the budget stepped the bitpool down */
    bool floor_over;     /* the floor costs more than the budget (once a stream) */
    uint16_t avg;        /* the average cost the decision used */
    uint16_t floor_cost; /* with floor_over: the floor's estimated cost */
    bool starved;        /* the window was starved (br_budget_decide_starved) */
} br_budget_window_t;

/* burst_pct 0: BR_BUDGET_BURST_PCT; under 100 counts as 100. */
static inline void br_budget_set(br_budget_t *b, uint16_t budget, uint16_t burst_pct) {
    b->budget = budget;
    b->burst_pct = burst_pct == 0u ? BR_BUDGET_BURST_PCT : burst_pct < 100u ? 100u : burst_pct;
}

/* At stream start. */
static inline void br_budget_init(br_budget_t *b, uint16_t budget, uint16_t burst_pct, uint8_t floor) {
    br_budget_set(b, budget, burst_pct);
    b->floor = floor;
    b->count = 0u;
    b->next = 0u;
    b->reported = false;
}

/* br_rate_end_window with the bitpool not stepped below `floor` (a bitpool already below it stays). */
static inline uint8_t br_budget_rate_window(br_rate_t *r, uint32_t busy, uint32_t lost, uint8_t floor) {
    const uint8_t keep = r->min_bitpool;
    if (floor > r->min_bitpool) {
        r->min_bitpool = floor > r->max_bitpool ? r->max_bitpool : floor;
    }
    const uint8_t bp = br_rate_end_window(r, busy, lost);
    r->min_bitpool = keep;
    return bp;
}

/* Records a window's measured cost (thousandths of a core) and returns the average of the history. */
static inline uint16_t br_budget_note_sections(br_budget_t *b, uint32_t permille, uint16_t stream) {
    b->stream[b->next] = stream < permille ? stream : 0;
    b->history[b->next] = permille > 0xFFFFu ? 0xFFFFu : (uint16_t)permille;
    b->next = (uint8_t)((b->next + 1u) % BR_BUDGET_AVG_WINDOWS);
    if (b->count < BR_BUDGET_AVG_WINDOWS) {
        b->count++;
    }
    uint32_t sum = 0u;
    for (unsigned i = 0u; i < b->count; i++) {
        sum += b->history[i];
    }
    return (uint16_t)(sum / b->count);
}

static inline uint16_t br_budget_note(br_budget_t *b, uint32_t permille) {
    return br_budget_note_sections(b, permille, 0);
}

/* PCM is consumed at the same sample rate even when the radio load goes up.
 * Keep its minimum measured cost fixed. Still scale all ISR and E0 costs
 * and keep the normal overrun and starvation guards. */
static inline uint32_t br_budget_load_limit(const br_budget_t *b, uint16_t avg, uint32_t load) {
    uint16_t fixed = 0;
    for (unsigned i = 0; i < b->count; i++)
        if (!i || b->stream[i] < fixed)
            fixed = b->stream[i];
    if (avg >= b->budget || fixed >= avg)
        return load;
    return (uint32_t)((uint64_t)(b->budget - fixed) * load / (avg - fixed));
}

/* After br_budget_note: whether the budget acts in this window (a sustained overrun or a burst). */
static inline bool br_budget_over(const br_budget_t *b, uint16_t avg, uint32_t permille) {
    return b->budget && ((b->count >= BR_BUDGET_AVG_WINDOWS && avg > b->budget) ||
                         permille * 100u > (uint32_t)b->budget * b->burst_pct);
}

/* End of a window, in place of br_rate_end_window, after br_budget_note gave `avg`. `busy`: the radio's
 * load (br_rate_end_window), at most r->down_pct when the link delivers on time; `link_lost`: PCM behind
 * or lost (link delivery); `permille`: the measured cost in the window. */
static inline br_budget_window_t br_budget_decide_starved(br_budget_t *b, br_rate_t *r, uint32_t busy,
                                                          bool link_lost, bool starved, uint32_t permille,
                                                          uint16_t avg) {
    br_budget_window_t w = {0};
    w.avg = avg;
    if (starved) {
        w.starved = true;
        r->level = 0u; /* no quick return: the encoder, not the link, ran out at that level */
        link_lost = true;
    }
    if (link_lost || !b->budget) {
        w.bitpool = br_rate_end_window(r, busy, link_lost ? 1u : 0u);
        return w;
    }
    const uint8_t floor = b->floor < r->min_bitpool   ? r->min_bitpool
                          : b->floor > r->max_bitpool ? r->max_bitpool
                                                      : b->floor;
    const bool sustained = b->count >= BR_BUDGET_AVG_WINDOWS && w.avg > b->budget;
    if (br_budget_over(b, avg, permille)) {
        const uint8_t from = r->bitpool;
        const uint8_t keep = r->min_bitpool;
        r->min_bitpool = floor;
        const uint8_t down = br_rate_step_down(r, from);
        r->min_bitpool = keep;
        if (down != from) {
            w.bitpool = br_budget_rate_window(r, busy, 1u, floor);
            w.stepped = w.bitpool != from;
            r->level = 0u; /* no quick return to a level the budget left */
            b->count = 0u;
            b->next = 0u;
            return w;
        }
        /* At the floor: hold (no step up, no cut). */
        if (sustained && !b->reported) {
            const uint32_t now_load = br_rate_load(r, from);
            const uint32_t floor_load = br_rate_load(r, floor);
            uint32_t cost = w.avg;
            if (now_load && now_load != 0xFFFFFFFFu && floor_load != 0xFFFFFFFFu && floor_load > now_load) {
                cost = (uint32_t)((uint64_t)w.avg * floor_load / now_load);
            }
            if (cost > b->budget) {
                b->reported = true;
                w.floor_over = true;
                w.floor_cost = cost > 0xFFFFu ? 0xFFFFu : (uint16_t)cost;
            }
        }
        w.bitpool = br_rate_end_window(r, r->down_pct, 0u);
        return w;
    }
    /* Bound every candidate, including a return to a remembered level.
     * Below the floor allow recovery up to the floor at the link's pace. */
    uint32_t now = br_rate_load(r, r->bitpool);
    uint32_t limit = br_budget_load_limit(b, w.avg, now);
    if (r->bitpool < floor && limit < br_rate_load(r, floor))
        limit = br_rate_load(r, floor);
    w.bitpool = br_rate_end_window_bounded(r, busy, 0u, limit);
    return w;
}

static inline br_budget_window_t br_budget_decide(br_budget_t *b, br_rate_t *r, uint32_t busy, bool link_lost,
                                                  uint32_t permille, uint16_t avg) {
    return br_budget_decide_starved(b, r, busy, link_lost, false, permille, avg);
}

/* br_budget_note and br_budget_decide in one. */
static inline br_budget_window_t br_budget_end_window(br_budget_t *b, br_rate_t *r, uint32_t busy,
                                                      bool link_lost, uint32_t permille) {
    return br_budget_decide(b, r, busy, link_lost, permille, br_budget_note(b, permille));
}

#ifdef __cplusplus
}
#endif
