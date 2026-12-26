/* SPDX-License-Identifier: MIT */
/* Select the SBC bitpool and pack whole frames into L2CAP media packets.
 * Use the highest bitpool for a given number of radio exchanges per frame.
 * Increase quality after sustained spare capacity. Reduce it on loss or
 * excessive load, then hold the new setting to avoid rapid changes. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BR_RATE_MEDIA_OVERHEAD 17u /* L2CAP header 4, RTP header 12, SBC payload header 1 */
#define BR_RATE_MAX_DH3 3u         /* 3-slot packets per media packet */
#define BR_RATE_MAX_FRAMES 15u     /* the SBC payload header counts frames in four bits */
#define BR_RATE_UP_PCT 85u         /* Leave airtime for control traffic and retransmissions. */
#define BR_RATE_DOWN_PCT 95u
#define BR_RATE_UP_WINDOWS 3u
#define BR_RATE_HOLD_WINDOWS 10u
/* Return to a proven level: a bitpool held this many clean windows in a row is remembered as the link's
 * level; after a step down, this many clean windows in a row (no loss, load under the step-down level once
 * scaled to the remembered bitpool) go straight back to it instead of one step per BR_RATE_UP_WINDOWS after
 * the hold. A loss within BR_RATE_STABLE_WINDOWS of such a return forgets the level, so a link that really
 * changed steps up the slow way. (2 s windows: one 0.45 s encoder stall took a stream from 35 to 23, and 6
 * minutes back.) */
#define BR_RATE_STABLE_WINDOWS 15u
#define BR_RATE_RECOVER_WINDOWS 3u

/* Leave more turnaround time after long DH3s if doing so costs no
 * extra exchanges. Eight 83-byte frames plus headers fit in 4 x 171.
 * Never change the number of fragments or an outstanding retry. */
static inline unsigned br_media_fragment_bytes(unsigned left, unsigned cap) {
    if (cap == 183u && left > cap && left <= 171u * ((left + 182u) / 183u))
        return 171u;
    return left < cap ? left : cap;
}

/* Frames per media packet for SBC frames of `frame_bytes`, and the 3-slot packets of `dh3_cap` bytes such a
 * media packet takes; the L2CAP payload (RTP header and all) stays within `mtu`. False: not even one frame
 * fits. */
/* prefer_large: a tie (the same frames per 3-slot packet) takes the larger media packet: fewer SDUs a second
 * (fewer per-SDU costs: RTP/L2CAP headers, queue hand-overs, CRC set-up) for the same bytes on air. */
static inline bool br_rate_packing_pref(uint16_t frame_bytes, uint16_t dh3_cap, uint16_t mtu,
                                        uint8_t max_fragments, uint8_t max_frames, bool prefer_large,
                                        uint8_t *frames, uint8_t *dh3) {
    uint8_t best_k = 0u, best_m = 0u;
    for (uint8_t m = 1u; m <= max_fragments; m++) {
        uint32_t room = (uint32_t)m * dh3_cap;
        if (room > (uint32_t)mtu + 4u) {
            room = (uint32_t)mtu + 4u;
        }
        if (frame_bytes == 0u || room < BR_RATE_MEDIA_OVERHEAD + (uint32_t)frame_bytes) {
            continue;
        }
        uint32_t k = (room - BR_RATE_MEDIA_OVERHEAD) / frame_bytes;
        if (k > max_frames) {
            k = max_frames;
        }
        /* More frames per 3-slot packet wins: k / m > best_k / best_m. A tie keeps the smaller packet. */
        if (best_m == 0u || k * best_m > (uint32_t)best_k * m ||
            (prefer_large && k * best_m == (uint32_t)best_k * m)) {
            best_k = (uint8_t)k;
            best_m = m;
        }
    }
    if (best_m == 0u) {
        return false;
    }
    *frames = best_k;
    *dh3 = best_m;
    return true;
}

/* A latency target may break ties, but must never hide a cheaper radio
 * step. Fall back to the smallest optimal SDU if the target cannot fit it. */
static inline bool br_rate_packing_target(uint16_t bytes, uint16_t cap, uint16_t mtu, uint8_t fragments,
                                          uint8_t frames, bool fill, unsigned target, uint8_t *k,
                                          uint8_t *m) {
    if (!target || target >= frames)
        return br_rate_packing_pref(bytes, cap, mtu, fragments, frames, fill, k, m);
    if (!br_rate_packing_pref(bytes, cap, mtu, fragments, frames, false, k, m))
        return false;
    uint8_t limited_k, limited_m;
    if (fill &&
        br_rate_packing_pref(bytes, cap, mtu, fragments, (uint8_t)target, true, &limited_k, &limited_m) &&
        limited_k * *m == *k * limited_m) {
        *k = limited_k;
        *m = limited_m;
    }
    return true;
}

static inline bool br_rate_packing_limited(uint16_t frame_bytes, uint16_t dh3_cap, uint16_t mtu,
                                           uint8_t max_fragments, uint8_t max_frames, uint8_t *frames,
                                           uint8_t *dh3) {
    return br_rate_packing_pref(frame_bytes, dh3_cap, mtu, max_fragments, max_frames, false, frames, dh3);
}

static inline bool br_rate_packing(uint16_t bytes, uint16_t cap, uint16_t mtu, uint8_t *frames,
                                   uint8_t *fragments) {
    return br_rate_packing_limited(bytes, cap, mtu, BR_RATE_MAX_DH3, BR_RATE_MAX_FRAMES, frames, fragments);
}

/* The length of an SBC frame at a bitpool, for the stream's sampling and channel settings (the encoder
 * knows). */
typedef uint16_t (*br_rate_frame_fn)(void *ctx, uint8_t bitpool);

typedef struct {
    uint8_t bitpool; /* in use now */
    uint8_t min_bitpool;
    uint8_t max_bitpool;
    uint8_t max_fragments, max_frames;
    bool prefer_large; /* br_rate_packing_pref: ties take the larger media packet */
    uint16_t dh3_cap;
    uint16_t mtu;
    br_rate_frame_fn frame_bytes;
    void *frame_ctx;
    uint8_t restore_cap, candidate, candidate_windows; /* early congestion recovery */
    bool partial_recovery;                             /* limit the return after a second cut */
    uint8_t recent_busy[5], recent_count;              /* five-window single-step check */
    uint8_t trial_wait;                                /* clean windows still needed after a cut or trial */
    uint8_t up_candidate;                              /* best bitpool supported throughout the run */
    uint8_t up_windows;                                /* windows in a row that allowed a step up */
    uint8_t hold_windows;                              /* windows left in which no step up is taken */
    uint8_t up_pct; /* the loads that move the bitpool (br_rate_set_limits) */
    uint8_t down_pct;
    uint8_t level;        /* the remembered bitpool (0: none) */
    uint8_t clean_run;    /* clean windows in a row at the current bitpool */
    uint8_t since_return; /* windows since a return to `level` (BR_RATE_STABLE_WINDOWS: none recent) */
} br_rate_t;

/* 3-slot packets per 1000 SBC frames at a bitpool: what the link has to carry, up to a constant factor. */
static inline uint32_t br_rate_load(const br_rate_t *r, uint8_t bitpool) {
    uint8_t k = 0u, m = 0u;
    if (!br_rate_packing_pref(r->frame_bytes(r->frame_ctx, bitpool), r->dh3_cap, r->mtu, r->max_fragments,
                              r->max_frames, r->prefer_large, &k, &m)) {
        return 0xFFFFFFFFu;
    }
    return 1000u * m / k;
}

/* The highest bitpool that costs the same as `bitpool`. */
static inline uint8_t br_rate_top_of_step(const br_rate_t *r, uint8_t bitpool) {
    const uint32_t load = br_rate_load(r, bitpool);
    while (bitpool < r->max_bitpool && br_rate_load(r, (uint8_t)(bitpool + 1u)) == load) {
        bitpool++;
    }
    return bitpool;
}

/* The bitpool of the next dearer step; `from` when it is the highest already. */
static inline uint8_t br_rate_step_up(const br_rate_t *r, uint8_t from) {
    const uint8_t top = br_rate_top_of_step(r, from);
    if (top >= r->max_bitpool || br_rate_load(r, (uint8_t)(top + 1u)) == 0xFFFFFFFFu) {
        return top;
    }
    return br_rate_top_of_step(r, (uint8_t)(top + 1u));
}

/* The bitpool of the next cheaper step; `from` when there is none. */
static inline uint8_t br_rate_step_down(const br_rate_t *r, uint8_t from) {
    const uint32_t load = br_rate_load(r, from);
    for (int bp = (int)from - 1; bp >= (int)r->min_bitpool; bp--) {
        if (br_rate_load(r, (uint8_t)bp) < load) {
            return (uint8_t)bp;
        }
    }
    return from;
}

/* A saturated transmitter can throttle its own pull source. Detect a
 * severe deficit before the normal two-second decision. Leave a margin for
 * quantised whole-packet ACKs and short absences. Limit the cut to a third
 * of current load per probe so one transient cannot bottom out quality. */
static inline uint8_t br_rate_backlog(const br_rate_t *r, unsigned busy, uint32_t due, uint32_t delivered,
                                      unsigned packet_samples) {
    if (busy < 94 || !due || delivered >= due || due - delivered <= 2u * packet_samples ||
        (uint64_t)delivered * 100 >= (uint64_t)due * 88)
        return r->bitpool;
    const uint32_t load = br_rate_load(r, r->bitpool);
    uint32_t target = (uint32_t)((uint64_t)load * delivered * 95 / (100ull * due));
    if (target < load * 2 / 3)
        target = load * 2 / 3;
    uint8_t bp = r->bitpool;
    while (br_rate_load(r, bp) > target) {
        uint8_t down = br_rate_step_down(r, bp);
        if (down == bp)
            break;
        bp = down;
    }
    return bp;
}

/* A severe deficit may cut several steps at once. Allow one faster
 * recovery, up to the old bitpool, after three consecutive windows that
 * can carry it with headroom. After a failed return,
 * keep the failed step on cooldown but permit a smaller recovery. This
 * avoids staying at 13 for 20 s if 20 failed and 18 is sustainable. */
static inline void br_rate_cut(br_rate_t *r, uint8_t bp) {
    r->recent_count = 0;
    r->trial_wait = BR_RATE_STABLE_WINDOWS;
    r->partial_recovery = r->since_return < BR_RATE_STABLE_WINDOWS;
    if (r->partial_recovery) {
        uint8_t lower = br_rate_step_down(r, r->bitpool);
        r->restore_cap = lower > bp ? lower : 0;
    } else if (!r->restore_cap)
        r->restore_cap = r->bitpool;
    r->candidate_windows = 0;
    r->bitpool = bp;
    r->hold_windows = BR_RATE_HOLD_WINDOWS;
    r->up_windows = r->clean_run = r->level = 0;
}

static inline bool br_rate_recover(br_rate_t *r, uint32_t busy, uint32_t budget_load) {
    if (!r->restore_cap)
        return false;
    uint8_t fit = r->restore_cap;
    const uint32_t capacity = r->up_pct * br_rate_load(r, r->bitpool);
    while (fit > r->bitpool &&
           (busy * br_rate_load(r, fit) >= capacity || br_rate_load(r, fit) > budget_load)) {
        uint8_t down = br_rate_step_down(r, fit);
        if (down == fit)
            break;
        fit = down;
    }
    if (fit <= r->bitpool || busy * br_rate_load(r, fit) >= capacity || br_rate_load(r, fit) > budget_load) {
        r->candidate_windows = 0;
        return false;
    }
    if (!r->candidate_windows || fit < r->candidate)
        r->candidate = fit;
    if (++r->candidate_windows < BR_RATE_RECOVER_WINDOWS)
        return false;
    r->bitpool = r->candidate;
    r->restore_cap = r->candidate_windows = 0;
    /* A partial recovery must not end the failed step's cooldown. */
    if (!r->partial_recovery)
        r->hold_windows = 0;
    else if (r->hold_windows)
        r->hold_windows--;
    r->up_windows = r->clean_run = r->since_return = 0;
    return true;
}

/* The loads that move the bitpool, in place of BR_RATE_UP_PCT and BR_RATE_DOWN_PCT: lower ones leave the
 * radio time for what shares it. After br_rate_init, which starts with the defaults. */
static inline void br_rate_set_limits(br_rate_t *r, uint8_t up_pct, uint8_t down_pct) {
    r->down_pct = (down_pct < 2u) ? 2u : (down_pct > 100u) ? 100u : down_pct;
    r->recent_count = 0;
    r->up_pct = (up_pct < 1u) ? 1u : (up_pct >= r->down_pct) ? (uint8_t)(r->down_pct - 1u) : up_pct;
}

/* Starts at the top of the step `start_bitpool` is on: the bitpools above it that cost the same are free. */
static inline void br_rate_init_limited(br_rate_t *r, uint8_t start_bitpool, uint8_t min_bitpool,
                                        uint8_t max_bitpool, uint16_t dh3_cap, uint16_t mtu,
                                        uint8_t max_fragments, uint8_t max_frames,
                                        br_rate_frame_fn frame_bytes, void *frame_ctx) {
    r->max_fragments = max_fragments;
    r->max_frames = max_frames;
    r->prefer_large = false;
    r->min_bitpool = min_bitpool;
    r->max_bitpool = (max_bitpool < min_bitpool) ? min_bitpool : max_bitpool;
    r->dh3_cap = dh3_cap;
    r->mtu = mtu;
    r->frame_bytes = frame_bytes;
    r->frame_ctx = frame_ctx;
    r->recent_count = 0;
    r->trial_wait = 0;
    r->partial_recovery = false;
    r->up_candidate = r->restore_cap = r->candidate = r->candidate_windows = 0;
    r->up_windows = 0u;
    r->hold_windows = 0u;
    r->up_pct = BR_RATE_UP_PCT;
    r->down_pct = BR_RATE_DOWN_PCT;
    r->level = 0u;
    r->clean_run = 0u;
    r->since_return = BR_RATE_STABLE_WINDOWS;
    r->bitpool = (start_bitpool < r->min_bitpool)   ? r->min_bitpool
                 : (start_bitpool > r->max_bitpool) ? r->max_bitpool
                                                    : start_bitpool;
    r->bitpool = br_rate_top_of_step(r, r->bitpool);
}

static inline void br_rate_init(br_rate_t *r, uint8_t start, uint8_t minimum, uint8_t maximum, uint16_t cap,
                                uint16_t mtu, br_rate_frame_fn frame_bytes, void *ctx) {
    br_rate_init_limited(r, start, minimum, maximum, cap, mtu, BR_RATE_MAX_DH3, BR_RATE_MAX_FRAMES,
                         frame_bytes, ctx);
}

/* End of a window: decides the bitpool for the next one and returns it. `busy_pct`: share of the window in
 * which data was waiting in the controller; `lost`: media packets given up in it. */
static inline uint8_t br_rate_end_window_bounded(br_rate_t *r, uint32_t busy_pct, uint32_t lost,
                                                 uint32_t budget_load) {
    if (r->since_return < BR_RATE_STABLE_WINDOWS) {
        r->since_return++;
    }
    if (!busy_pct || lost || busy_pct > r->down_pct || r->hold_windows || !r->clean_run)
        r->recent_count = 0;
    if (lost > 0u || busy_pct > r->down_pct) {
        r->trial_wait = BR_RATE_STABLE_WINDOWS;
        r->restore_cap = 0;
        if (r->since_return < BR_RATE_STABLE_WINDOWS) {
            r->level = 0u; /* the level did not hold after a return: the link changed */
        }
        r->bitpool = br_rate_step_down(r, r->bitpool);
        r->up_windows = 0u;
        r->hold_windows = BR_RATE_HOLD_WINDOWS;
        r->clean_run = 0u;
        return r->bitpool;
    }
    if (!busy_pct) {
        r->up_windows = r->candidate_windows = r->clean_run = 0;
        return r->bitpool;
    }
    if (r->trial_wait)
        r->trial_wait--;
    if (br_rate_recover(r, busy_pct, budget_load))
        return r->bitpool;
    if (r->clean_run < 255u) {
        r->clean_run++;
    }
    if (r->clean_run >= BR_RATE_STABLE_WINDOWS && r->bitpool > r->level) {
        r->level = r->bitpool;
    }
    if (r->level > r->bitpool && r->clean_run >= BR_RATE_RECOVER_WINDOWS &&
        br_rate_load(r, r->level) <= budget_load &&
        busy_pct * br_rate_load(r, r->level) < (uint32_t)r->down_pct * br_rate_load(r, r->bitpool)) {
        r->bitpool = r->level;
        r->up_windows = 0u;
        r->hold_windows = 0u;
        r->clean_run = 0u;
        r->since_return = 0u;
        return r->bitpool;
    }
    if (r->hold_windows > 0u) {
        r->hold_windows--;
        return r->bitpool;
    }
    r->restore_cap = 0; /* back to normal control after the hold */
    /* Each window votes for the highest affordable step. Use the lowest
     * vote, so a good final window alone cannot justify a jump. Scanning
     * upward stops on the first unaffordable load (packing is monotone). */
    uint8_t fit = r->bitpool;
    const uint32_t now = br_rate_load(r, fit);
    const uint32_t capacity = r->up_pct * now;
    while (fit < r->max_bitpool) {
        uint32_t load = br_rate_load(r, (uint8_t)(fit + 1u));
        if (load == UINT32_MAX || load > budget_load || busy_pct * load >= capacity)
            break;
        fit++;
    }
    /* A short busy interval can keep breaking the three-vote run even
     * when the next step fits with normal headroom over ten seconds.
     * Allow one step after five CPU approvals. Keep 10% radio headroom
     * on average and stay below the normal down threshold at the peak.
     * Round busy up for this trial because the caller truncates it.
     * After a trial or any cut, require a fresh stretch of clean traffic.
     * Custom radio limits retain the strict per-window policy. */
    if (!r->trial_wait && r->up_pct == BR_RATE_UP_PCT && r->down_pct == BR_RATE_DOWN_PCT &&
        r->bitpool < r->max_bitpool) {
        uint8_t next = br_rate_step_up(r, r->bitpool);
        uint32_t load = br_rate_load(r, next);
        if (next <= r->bitpool || load == UINT32_MAX || load > budget_load ||
            (busy_pct + 1u) * load >= BR_RATE_DOWN_PCT * now) {
            r->recent_count = 0;
        } else {
            if (r->recent_count == 5) {
                for (unsigned i = 1; i < 5; i++)
                    r->recent_busy[i - 1] = r->recent_busy[i];
                r->recent_count--;
            }
            r->recent_busy[r->recent_count++] = (uint8_t)busy_pct;
            if (r->recent_count == 5 && (fit == r->bitpool || r->up_windows < BR_RATE_UP_WINDOWS - 1u)) {
                unsigned sum = 5; /* round all five busy percentages up */
                for (unsigned i = 0; i < 5; i++)
                    sum += r->recent_busy[i];
                if (sum * load < 5u * 90u * now) {
                    r->trial_wait = BR_RATE_STABLE_WINDOWS;
                    r->bitpool = next;
                    r->up_windows = r->clean_run = r->recent_count = 0;
                    return next;
                }
            }
        }
    }
    if (fit == r->bitpool) {
        r->up_windows = 0;
        return r->bitpool;
    }
    if (!r->up_windows || fit < r->up_candidate)
        r->up_candidate = fit;
    if (++r->up_windows >= BR_RATE_UP_WINDOWS) {
        r->bitpool = r->up_candidate;
        r->up_windows = r->clean_run = 0;
    }
    return r->bitpool;
}

static inline uint8_t br_rate_end_window(br_rate_t *r, uint32_t busy_pct, uint32_t lost) {
    return br_rate_end_window_bounded(r, busy_pct, lost, UINT32_MAX);
}

#ifdef __cplusplus
}
#endif
