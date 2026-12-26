/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint16_t attempts, heard;
} channel_sample_t;
enum { afh_early_attempts = 1024, afh_window_attempts = 4096 };
typedef struct {
    channel_sample_t channels[79];
    uint8_t map[10];
    unsigned generation;
} afh_report_t;

/* A single weak bin is noisy in the short window. Require at least two
 * neighbours with measurements and a weak neighbourhood as a whole. */
static inline bool afh_weak_group(const afh_report_t *r, unsigned ch, unsigned hits, unsigned attempts) {
    unsigned n = 0, ack = 0, neighbours = 0;
    for (unsigned j = ch > 2 ? ch - 2 : 0; j < 79 && j <= ch + 2; ++j) {
        channel_sample_t x = r->channels[j];
        if (!(r->map[j / 8] & (1u << (j % 8))))
            continue;
        n += x.attempts;
        ack += x.heard;
        neighbours += j != ch && x.attempts >= 8;
    }
    return neighbours >= 2 && n >= 48 && 5u * ack * attempts < 3u * hits * n;
}

/* In a full window a consistently weak channel can still beat half
 * the band average. Require both a 20% relative deficit and a gap of
 * at least 15 percentage points, with enough observations to judge it.
 * Keep the earlier catastrophic-loss rule for less sampled channels. */
static inline bool afh_weak_channel(channel_sample_t c, unsigned hits, unsigned attempts) {
    unsigned observed = c.heard * attempts, expected = hits * c.attempts;
    if (2u * observed < expected)
        return true;
    return c.attempts >= 80 && 5u * observed < 4u * expected &&
           20u * (expected - observed) >= 3u * attempts * c.attempts;
}

/* At the 20-channel floor, look just outside a productive group. Never
 * re-add a channel removed in this window or promote an untested probe
 * to evidence. The regular full-band probe still explores distant groups. */
static inline unsigned afh_neighbour(const afh_report_t *r, const uint8_t next[10], unsigned hits,
                                     unsigned attempts) {
    for (unsigned distance = 1; distance <= 2; distance++) {
        unsigned best = 79, score = 0;
        for (unsigned ch = 0; ch < 79; ch++) {
            channel_sample_t c = r->channels[ch];
            if (!(next[ch / 8] & (1u << (ch % 8))) || c.attempts < 16 ||
                c.heard * attempts < hits * c.attempts)
                continue;
            unsigned value = (c.heard + 1u) * 1024u / (c.attempts + 2u);
            if (value <= score)
                continue;
            for (unsigned side = 0; side < 2; side++) {
                unsigned k = side ? ch + distance : ch - distance;
                if (k >= 79 || r->channels[k].attempts || ((next[k / 8] | r->map[k / 8]) & (1u << (k % 8))))
                    continue;
                best = k;
                score = value;
                break;
            }
        }
        if (best < 79)
            return best;
    }
    return 79;
}

/* The early pass also recognises an isolated, heavily sampled dead channel.
 * The longer window still detects isolated weak channels and probes one
 * excluded channel. Walk the band with a stride coprime to 79 so probes
 * do not linger in the same interference band. */
static inline bool refine_media_map(afh_report_t *r, unsigned *probe) {
    unsigned attempts = 0, hits = 0, used = 0;
    uint8_t next[10];
    memcpy(next, r->map, sizeof(next));
    for (unsigned ch = 0; ch < 79; ch++) {
        attempts += r->channels[ch].attempts;
        hits += r->channels[ch].heard;
        used += (next[ch / 8] >> (ch % 8)) & 1u;
    }
    if (hits < 50 || attempts < afh_early_attempts || used < 20)
        return false;
    bool early = attempts < afh_window_attempts;
    if (!early) {
        for (unsigned i = 0; i < 79; i++) {
            unsigned ch = *probe;
            *probe = (ch + 37) % 79;
            if (!(next[ch / 8] & (1u << (ch % 8)))) {
                next[ch / 8] |= 1u << (ch % 8);
                used++;
                break;
            }
        }
    }
    unsigned swaps = 0;
    for (unsigned n = 0; n < (early ? 8u : 4u); n++) {
        unsigned worst = 79;
        for (unsigned ch = 0; ch < 79; ch++) {
            channel_sample_t c = r->channels[ch];
            if (!(next[ch / 8] & r->map[ch / 8] & (1u << (ch % 8))) || c.attempts < (early ? 12 : 24) ||
                (early ? (2u * c.heard * attempts >= hits * c.attempts ||
                          (!afh_weak_group(r, ch, hits, attempts) &&
                           (c.attempts < 28 || 3u * c.heard * attempts >= hits * c.attempts)))
                       : !afh_weak_channel(c, hits, attempts)))
                continue;
            if (worst == 79 || c.heard * r->channels[worst].attempts < r->channels[worst].heard * c.attempts)
                worst = ch;
        }
        if (worst == 79)
            break;
        if (used == 20) {
            if (swaps == 3)
                break;
            unsigned add = afh_neighbour(r, next, hits, attempts);
            if (add == 79)
                break;
            next[add / 8] |= 1u << (add % 8);
            used++;
            swaps++;
        }
        next[worst / 8] &= ~(1u << (worst % 8));
        used--;
    }
    if (memcmp(r->map, next, sizeof(next)) == 0)
        return false;
    memcpy(r->map, next, sizeof(next));
    return true;
}

/* Before AFH we cannot tell which of the two hops failed. Average
 * observations over up to five neighbours. With too little evidence,
 * leave the caller's all-channel map in place. */
static inline unsigned afh_rank_setup(const channel_sample_t samples[79], uint8_t map[10],
                                      const uint8_t *previous) {
    unsigned attempts = 0, heard = 0, score[79];
    for (unsigned ch = 0; ch < 79; ch++) {
        attempts += samples[ch].attempts;
        heard += samples[ch].heard;
        unsigned n = 0, hits = 0;
        for (unsigned k = ch > 2 ? ch - 2 : 0; k <= ch + 2 && k < 79; k++) {
            n += samples[k].attempts;
            hits += samples[k].heard;
        }
        score[ch] = n >= 8 ? (hits + 1) * 1024 / (n + 2) : 0;
    }
    if (attempts < 400 || heard < 50)
        return 79;
    uint8_t candidate[10] = {0};
    unsigned kept = 0, cutoff = heard * 1024 / attempts;
    for (unsigned ch = 0; ch < 79; ch++) {
        if (score[ch] > cutoff) {
            candidate[ch / 8] |= 1u << (ch % 8);
            kept++;
        }
    }
    /* Sparse evidence or a nearly uniform spectrum warrants more sampling. */
    unsigned highest = 0, lowest = 1024;
    for (unsigned ch = 0; ch < 79; ch++) {
        if (score[ch] > highest)
            highest = score[ch];
        if (score[ch] < lowest)
            lowest = score[ch];
    }
    if (kept < 20 || kept > 65 || highest - lowest < 150)
        return 79;
    /* Leave four channels above the AFH minimum for the media classifier
     * to prune. Prefer the strongest neighbourhoods when the spectrum is
     * uneven. Preserve ties so channel number does not break them. */
    if (kept > 24) {
        /* A previous full media window is only a tie-breaker among fresh
         * candidates. Never revive a channel that missed today's cutoff. */
        if (previous)
            for (unsigned ch = 0; ch < 79; ch++)
                if (score[ch] > cutoff && (previous[ch / 8] & (1u << (ch % 8))))
                    score[ch] += 48; /* less than five percentage points */
        unsigned limit = cutoff;
        for (;;) {
            unsigned lowest_kept = 1100, tied = 0;
            for (unsigned ch = 0; ch < 79; ch++) {
                if (score[ch] <= limit)
                    continue;
                if (score[ch] < lowest_kept) {
                    lowest_kept = score[ch];
                    tied = 0;
                }
                if (score[ch] == lowest_kept)
                    tied++;
            }
            if (!tied || kept - tied < 24)
                break;
            limit = lowest_kept;
            kept -= tied;
            if (kept == 24)
                break;
        }
        for (unsigned ch = 0; ch < 79; ch++)
            if (score[ch] <= limit)
                candidate[ch / 8] &= ~(1u << (ch % 8));
    }
    memcpy(map, candidate, 10);
    return kept;
}

static inline unsigned afh_setup_channels(const channel_sample_t samples[79], uint8_t map[10]) {
    return afh_rank_setup(samples, map, NULL);
}

/* Replace the prior after a full media window. No address, name or bond
 * data is recorded. A new location with uniformly bad reception clears it. */
static inline bool afh_learn_window(const afh_report_t *r, uint8_t learned[10]) {
    unsigned attempts = 0, hits = 0;
    for (unsigned ch = 0; ch < 79; ch++) {
        attempts += r->channels[ch].attempts;
        hits += r->channels[ch].heard;
    }
    if (attempts < afh_window_attempts)
        return false;
    memset(learned, 0, 10);
    for (unsigned ch = 0; ch < 79; ch++) {
        channel_sample_t c = r->channels[ch];
        if ((r->map[ch / 8] & (1u << (ch % 8))) && c.attempts >= 48 && 5u * c.heard >= 3u * c.attempts &&
            10u * c.heard * attempts >= 9u * hits * c.attempts)
            learned[ch / 8] |= 1u << (ch % 8);
    }
    return true;
}

static inline unsigned afh_changes(const uint8_t a[10], const uint8_t b[10]) {
    unsigned n = 0;
    for (unsigned i = 0; i < 10; i++)
        n += __builtin_popcount(a[i] ^ b[i]);
    return n;
}
