/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include <stdio.h>
#include "page_plan.h"
#include "br_hop.h"

static void check_first_slot(void) {
    const uint32_t anchor = 0x0ffffff0u;
    unsigned phase;
    page_first_t plan = {0};
    assert(!page_first_next(&plan, anchor, &phase));
    for (unsigned x = 0; x < 32; ++x) {
        for (unsigned age = 0; age < PAGE_FIRST_LIMIT_HS; age += 31) {
            uint32_t now = (anchor + age) & 0x0fffffffu;
            plan = (page_first_t){.active = true, .anchor = anchor, .phase = x, .from_id = true};
            unsigned lo, hi;
            assert(page_first_next(&plan, now, &lo));
            assert(page_first_next(&plan, now, &hi));
            assert(lo == ((x + (age >> 12)) & 31u) && hi == ((lo + 1) & 31u));
            for (unsigned rem = 0; rem < 4096; rem += 63) {
                uint32_t remote = (x << 12) + rem;
                unsigned expected = ((remote + age) >> 12) & 31u;
                assert(expected == lo || expected == hi);
                plan = (page_first_t){
                    .active = true, .anchor = anchor, .phase = (remote - anchor) & 0x0fffffffu};
                assert(page_first_next(&plan, now, &phase) && phase == expected);
                assert(page_first_next(&plan, now, &phase) && phase == (expected ^ 16u));
            }
        }
    }
    plan = (page_first_t){.active = true, .anchor = anchor};
    assert(!page_first_next(&plan, (anchor + PAGE_FIRST_LIMIT_HS) & 0x0fffffffu, &phase));
    assert(!plan.active);
    plan = (page_first_t){.active = true, .anchor = anchor};
    for (unsigned i = 0; i < 256; i++)
        assert(page_first_next(&plan, anchor, &phase));
    assert(!page_first_next(&plan, anchor, &phase) && !plan.active);
    puts("First-slot paging passed for inquiry and ID phases, wrap and fallback");
}

int main(void) {
    check_first_slot();
    for (unsigned gap = 0; gap < 32; ++gap) {
        unsigned expected = (gap <= 16 && gap % 4 == 0) ? gap / 4 : 0;
        assert(page_response_step(0x0ffffff8u, (0x0ffffff8u + gap) & 0x0fffffffu) == expected);
    }
    page_hint_t hints[PAGE_HINT_COUNT] = {0};
    uint8_t addr[6] = {1, 2, 3, 4, 5, 6};
    assert(!page_lookup(hints, addr, 1).valid);
    for (unsigned x = 0; x < 32; ++x) {
        const uint32_t anchor = 0x0ffffff0u, remote = (x << 12) + 32;
        page_observe(hints, addr, 1, remote >> 2, anchor, 1);
        page_hint_t h = page_lookup(hints, addr, 2);
        assert(h.valid && page_focus_hs(h) == 8192);
        for (unsigned step = 0; step < 6; ++step) {
            unsigned i = page_focus_index(16, h.offset, step);
            uint32_t expected = remote + 32 + ((step & 1) << 16);
            for (uint32_t u = 0; u < 0x10000000; u += 0x1234567)
                assert(br_hop_train_chan_tx(u, 0, i / 16, i % 16, NULL) == br_hop_page_scan(u, expected));
        }
    }
    assert(!page_lookup(hints, addr, PAGE_HINT_TTL_US + 1).valid);
    for (unsigned i = 1; i <= PAGE_HINT_COUNT + 1; ++i) {
        addr[0] = i;
        page_observe(hints, addr, 2, 0, 0, i);
        assert(page_focus_hs(page_lookup(hints, addr, i)) == 16384);
    }
    addr[0] = 1;
    assert(!page_lookup(hints, addr, 30).valid);
    puts("Page timing: clock wrap, all 32 scan phases, interlacing, expiry and eviction passed");
}
