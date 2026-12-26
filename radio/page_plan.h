/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Keep inquiry timing in RAM only. Both clocks count 312.5 us half-slots.
 * A remote FHS tells us CLK27-2. The receive anchor is independent of task
 * latency. X takes bits 16-12, so sub-slot rounding matters only at a boundary. */
typedef struct {
    uint8_t address[6], sr;
    bool valid;
    uint32_t offset;
    int64_t seen_us;
} page_hint_t;
enum { PAGE_HINT_COUNT = 16, PAGE_HINT_TTL_US = 60000000 };
static inline void page_observe(page_hint_t *h, const uint8_t addr[6], uint8_t sr, uint32_t clk27_2,
                                uint32_t anchor, int64_t now) {
    unsigned slot = 0;
    for (unsigned i = 0; i < PAGE_HINT_COUNT; ++i) {
        if (!h[i].valid || !memcmp(h[i].address, addr, 6)) {
            slot = i;
            break;
        }
        if (h[i].seen_us < h[slot].seen_us)
            slot = i;
    }
    h[slot] = (page_hint_t){
        .sr = sr, .valid = true, .seen_us = now, .offset = ((clk27_2 << 2) - anchor) & 0x0fffffffu};
    memcpy(h[slot].address, addr, 6);
}

static inline page_hint_t page_lookup(const page_hint_t *h, const uint8_t addr[6], int64_t now) {
    for (unsigned i = 0; i < PAGE_HINT_COUNT; ++i)
        if (h[i].valid && !memcmp(h[i].address, addr, 6) && now >= h[i].seen_us &&
            now - h[i].seen_us < PAGE_HINT_TTL_US)
            return h[i];
    return (page_hint_t){0};
}

/* Alternate the predicted scan channel and its interlaced partner.
 * Periodically try neighbouring channels for clock-boundary uncertainty.
 * Table entry i maps to X=(i+24)%32. Always fall back to a blind search. */
static inline unsigned page_focus_hs(page_hint_t h) {
    return !h.valid ? 0u : (h.sr <= 1 ? 8192u : 16384u);
}
static inline unsigned page_focus_index(uint32_t clk, uint32_t offset, unsigned step) {
    unsigned x = ((clk + offset) >> 12) & 31u;
    if ((step & 7u) == 6u)
        ++x;
    if ((step & 7u) == 7u)
        --x;
    return (x + 8u + ((step & 1u) << 4)) & 31u;
}

/* Table 8.3 and pagerespTO, Core Vol 2 Part B. The 28-bit ROM time
 * wraps. A fractional TX/RX pair cannot use the predicted hop. */
static inline unsigned page_response_step(uint32_t anchor, uint32_t now) {
    uint32_t delay = (now - anchor) & 0x0fffffffu;
    return delay <= 16 && !(delay & 3u) ? delay >> 2 : 0;
}

/* An ID reply confirms X but leaves its position within the 1.28 s
 * scan period unknown. At a later time the phase is either the floor
 * estimate or its successor. An inquiry clock gives a finer estimate
 * but the scanner may be on the interlaced frequency instead. */
enum { PAGE_FIRST_LIMIT_HS = 8192, PAGE_FIRST_PERIOD_HS = 16 };
typedef struct {
    bool active, from_id;
    uint32_t anchor, phase;
    unsigned attempts;
} page_first_t;

static inline bool page_first_next(page_first_t *plan, uint32_t clk, unsigned *x) {
    if (!plan->active)
        return false;
    unsigned age = (clk - plan->anchor) & 0x0fffffffu;
    if (age >= PAGE_FIRST_LIMIT_HS || plan->attempts >= PAGE_FIRST_LIMIT_HS / (2 * PAGE_FIRST_PERIOD_HS)) {
        plan->active = false;
        return false;
    }
    unsigned alt = plan->attempts++ & 1u;
    *x = (plan->from_id ? plan->phase + (age >> 12) + alt : ((clk + plan->phase) >> 12) + 16 * alt) & 31u;
    return true;
}
