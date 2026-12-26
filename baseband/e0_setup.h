/* SPDX-License-Identifier: MIT */
/* E0's per-packet setup (Core Spec Vol 2 Part H 4.4): the four registers and
 * the blend at clock 40 from Kc', the master address and the clock. */
#pragma once
#include <stdint.h>

#define E0_MASK1 0x01FFFFFFu
#define E0_MASK2 0x7FFFFFFFu
#define E0_HI3 0x01u /* register 3: position 33 */
#define E0_HI4 0x7Fu /* register 4: positions 33 to 39 */

typedef struct {
    uint32_t r1;
    uint32_t r2;
    uint32_t r3_lo; /* positions 1..32 */
    uint32_t r3_hi; /* position 33 */
    uint32_t r4_lo; /* positions 1..32 */
    uint32_t r4_hi; /* positions 33..39 */
    uint8_t blend;  /* c_t in bits 1..0, c_(t-1) in bits 3..2 */
} e0_state_t;

static inline unsigned e0_next_blend(unsigned blend, unsigned taps) {
    unsigned current = blend & 3u, previous = blend >> 2;
    unsigned t2 = ((previous & 1u) << 1) | (((previous >> 1) ^ previous) & 1u);
    return (current << 2) | ((((taps + current) >> 1) ^ current ^ t2) & 3u);
}

static inline uint32_t e0_rev8(uint32_t x) {
    x = ((x & 0xF0u) >> 4) | ((x & 0x0Fu) << 4);
    x = ((x & 0xCCu) >> 2) | ((x & 0x33u) << 2);
    x = ((x & 0xAAu) >> 1) | ((x & 0x55u) << 1);
    return x;
}

/* The first 40 serial input bits, with the most recent bit at bit zero. */
static inline uint64_t e0_load40(uint32_t lo, uint32_t hi) {
    lo = ((lo & 0x55555555u) << 1) | ((lo >> 1) & 0x55555555u);
    lo = ((lo & 0x33333333u) << 2) | ((lo >> 2) & 0x33333333u);
    lo = ((lo & 0x0f0f0f0fu) << 4) | ((lo >> 4) & 0x0f0f0f0fu);
    return ((uint64_t)__builtin_bswap32(lo) << 8) | e0_rev8(hi & 255u);
}

static inline void e0_setup(const uint8_t kc_prime[16], const uint8_t master_bd_addr[6], uint32_t clk,
                            e0_state_t *state, uint32_t in_hi[4]) {
    const uint32_t cl = (clk >> 1) & 0x03FFFFFFu; /* CL_0 is CLK_1, ..., CL_25 is CLK_26 */

    /* Figure 4.5, each stream in the order its bits enter the register (the figure's rightmost bit first), an
     * octet with its LSB first:
     *   LFSR1: CL_24, K[0], K[4], K[8], K[12], CL[1], ADR[2]                                    49 bits
     *   LFSR2: 1 0 0, low half of CL[0], K[1], K[5], K[9], K[13], ADR[0], ADR[3]                55 bits
     *   LFSR3: CL_25, K[2], K[6], K[10], K[14], CL[2], ADR[4]                                   49 bits
     *   LFSR4: 1 1 1, high half of CL[0], K[3], K[7], K[11], K[15], ADR[1], ADR[5]              55 bits
     * Bit t of in_lo[k] is what enters register k + 1 at tick t, bit t - 32 of in_hi[k] from tick 32 on. */
    const uint8_t lead[4] = {(uint8_t)((cl >> 24) & 1u), (uint8_t)(0x1u | ((cl & 0xFu) << 3)),
                             (uint8_t)((cl >> 25) & 1u), (uint8_t)(0x7u | (((cl >> 4) & 0xFu) << 3))};
    const uint8_t lead_n[4] = {1u, 7u, 1u, 7u};
    const uint8_t tail[4][2] = {{(uint8_t)(cl >> 8), master_bd_addr[2]},
                                {master_bd_addr[0], master_bd_addr[3]},
                                {(uint8_t)(cl >> 16), master_bd_addr[4]},
                                {master_bd_addr[1], master_bd_addr[5]}};
    uint32_t in_lo[4];
    for (uint8_t k = 0; k < 4u; k++) {
        /* 48 bits after the lead: four key octets and two more, as two words that are then moved up by the
         * lead. */
        const uint32_t w0 = (uint32_t)kc_prime[k] | ((uint32_t)kc_prime[4u + k] << 8) |
                            ((uint32_t)kc_prime[8u + k] << 16) | ((uint32_t)kc_prime[12u + k] << 24);
        const uint32_t w1 = (uint32_t)tail[k][0] | ((uint32_t)tail[k][1] << 8);
        const uint8_t n = lead_n[k];
        in_lo[k] = lead[k] | (w0 << n);
        in_hi[k] = (w0 >> (32u - n)) | (w1 << n);
    }

    /* At clock 40 the four registers have accepted feedback for 15, 9,
     * 7 and 1 clocks respectively. In this orientation tap p contributes
     * input >> p. Feed those corrections back once where the earliest
     * correction has already reached a tap (8 and 12 for R1, 4 for R3).
     * No correction can reach a tap a second time before clock 40. */
    uint64_t r1 = e0_load40(in_lo[0], in_hi[0]);
    uint64_t r2 = e0_load40(in_lo[1], in_hi[1]);
    uint64_t r3 = e0_load40(in_lo[2], in_hi[2]);
    uint64_t r4 = e0_load40(in_lo[3], in_hi[3]);
    uint32_t f1 = (uint32_t)((r1 >> 25) ^ (r1 >> 20) ^ (r1 >> 12) ^ (r1 >> 8)) & 0x7fffu;
    uint32_t f3 = (uint32_t)((r3 >> 33) ^ (r3 >> 28) ^ (r3 >> 24) ^ (r3 >> 4)) & 0x7fu;
    r1 ^= f1 ^ (f1 >> 8) ^ (f1 >> 12);
    r2 ^= ((r2 >> 31) ^ (r2 >> 24) ^ (r2 >> 16) ^ (r2 >> 12)) & 0x1ffu;
    r3 ^= f3 ^ (f3 >> 4);
    r4 ^= ((r4 >> 39) ^ (r4 >> 36) ^ (r4 >> 28) ^ (r4 >> 4)) & 1u;
    /* Clock 39 takes the first combiner sample. After one shift its four
     * output taps are at positions 25, 25, 33 and 33. */
    unsigned taps = ((r1 >> 24) & 1u) + ((r2 >> 24) & 1u) + ((r3 >> 32) & 1u) + ((r4 >> 32) & 1u);
    e0_state_t st = {.r1 = (uint32_t)r1 & E0_MASK1,
                     .r2 = (uint32_t)r2 & E0_MASK2,
                     .r3_lo = (uint32_t)r3,
                     .r3_hi = (uint32_t)(r3 >> 32) & E0_HI3,
                     .r4_lo = (uint32_t)r4,
                     .r4_hi = (uint32_t)(r4 >> 32) & E0_HI4,
                     .blend = e0_next_blend(0, taps)};
    *state = st;
}
