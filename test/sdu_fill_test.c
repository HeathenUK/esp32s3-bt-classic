/* SPDX-License-Identifier: MIT */
/* Media SDU fill (br_rate_packing_pref): the filled SDU never exceeds the peer's L2CAP MTU, keeps the same
 * frames per 3-slot packet as the default packing, and fits the SDU capacity. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "br_rate.h"

/* SBC joint stereo, 8 subbands, 16 blocks: 4 + 8 (scale factors) + ceil((8 join bits + 16 * bitpool) / 8). */
static uint16_t joint_bytes(unsigned bp) {
    return (uint16_t)(4u + 8u + (8u + 16u * bp + 7u) / 8u);
}

static uint16_t joint(void *ctx, uint8_t bp) {
    (void)ctx;
    return joint_bytes(bp);
}

int main(void) {
    static const uint16_t mtus[] = {335, 672, 679, 895, 1021};
    static const uint16_t caps[] = {320, 736, 1100};
    const uint16_t dh3 = 183;
    unsigned fails = 0, checks = 0;
    for (unsigned len = 1; len <= 1100; ++len) {
        unsigned count = 0;
        for (unsigned left = len; left;) {
            unsigned frag = br_media_fragment_bytes(left, dh3);
            if (!frag || frag > dh3 || frag > left)
                return 1;
            left -= frag;
            count++;
        }
        if (count != (len + dh3 - 1) / dh3)
            fails++;
        if (br_media_fragment_bytes(len, 27) != (len < 27 ? len : 27))
            fails++;
    }
    if (br_media_fragment_bytes(681, 183) != 171 || br_media_fragment_bytes(183, 183) != 183)
        fails++;
    for (unsigned c = 0; c < sizeof caps / sizeof *caps; c++)
        for (unsigned i = 0; i < sizeof mtus / sizeof *mtus; i++)
            for (unsigned bp = 2; bp <= 53; bp++) {
                uint16_t fb = joint_bytes(bp);
                /* as ready_media: the MTU in use is the smaller of the peer's and the local capacity's */
                uint16_t mtu = mtus[i] < caps[c] - 4u ? mtus[i] : (uint16_t)(caps[c] - 4u);
                uint8_t frag_max = (uint8_t)((caps[c] + dh3 - 1u) / dh3);
                uint8_t k0, m0, k1, m1;
                bool ok0 = br_rate_packing_pref(fb, dh3, mtu, frag_max, 15, false, &k0, &m0);
                bool ok1 = br_rate_packing_pref(fb, dh3, mtu, frag_max, 15, true, &k1, &m1);
                checks++;
                for (unsigned target = 0; target <= 15; target++) {
                    uint8_t actual, fragments;
                    bool fit =
                        br_rate_packing_target(fb, dh3, mtu, frag_max, 15, true, target, &actual, &fragments);
                    if (fit != ok0 || (fit && (actual * m0 != k0 * fragments ||
                                               (target && actual > target && actual != k0))))
                        fails++;
                }
                if (ok0 != ok1) {
                    printf("FAIL cap %u mtu %u bp %u: ok %d/%d\n", caps[c], mtus[i], bp, ok0, ok1);
                    fails++;
                    continue;
                }
                if (!ok1)
                    continue;
                unsigned l2cap_payload = 12u + 1u + (unsigned)k1 * fb; /* RTP + SBC header + frames */
                if (l2cap_payload > mtus[i] || l2cap_payload + 4u > caps[c] ||
                    l2cap_payload + 4u > (unsigned)m1 * dh3 || (unsigned)k1 * m0 != (unsigned)k0 * m1 ||
                    k1 < k0 || k1 > 15) {
                    printf("FAIL cap %u mtu %u bp %u: fill %u frames %u DH3 (%u B) vs %u/%u\n", caps[c],
                           mtus[i], bp, k1, m1, l2cap_payload, k0, m0);
                    fails++;
                }
            }
    br_rate_t r;
    br_rate_init_limited(&r, 35, 2, 35, dh3, 679, 5, 15, joint, NULL);
    if (br_rate_step_down(&r, 35) != 31 || br_rate_step_down(&r, 31) != 28)
        fails++;
    /* The test sequence saturated the two-frame cap at 35. Keep all
     * cheaper steps available even with the shortest batching target. */
    uint8_t frames, frags;
    if (!br_rate_packing_target(joint_bytes(31), dh3, 679, 5, 15, true, 2, &frames, &frags) || frames != 7 ||
        frags != 3)
        fails++;
    if (br_rate_backlog(&r, 100, 22050, 12000, 256) != 23 ||
        br_rate_backlog(&r, 100, 22050, 21800, 256) != 35 ||
        br_rate_backlog(&r, 60, 22050, 9000, 256) != 35 || br_rate_backlog(&r, 99, 22050, 0, 256) != 23)
        fails++;
    br_rate_cut(&r, 23);
    if (br_rate_end_window(&r, 90, 0) != 23 || br_rate_end_window(&r, 44, 0) != 23 ||
        br_rate_end_window(&r, 43, 0) != 23 || br_rate_end_window(&r, 44, 0) != 35)
        fails++;
    br_rate_cut(&r, 23);
    /* A failed return to BP35 blocks 35. A lower step still has to
     * pass three consecutive windows and keep the original cooldown. */
    for (int i = 0; i < 2; i++)
        if (br_rate_end_window(&r, 42, 0) != 23)
            fails++;
    for (unsigned i = 2; i < BR_RATE_HOLD_WINDOWS; i++)
        if (br_rate_end_window(&r, 42, 0) != 31)
            fails++;
    if (r.hold_windows != 0)
        fails++;
    r.mtu = 316;
    if (br_rate_step_down(&r, 35) != 23)
        fails++;
    for (unsigned cap = 1; cap <= 15; cap++) {
        uint8_t k, m;
        if (!br_rate_packing_pref(joint_bytes(35), dh3, 679, 5, cap, true, &k, &m) || k > cap ||
            (cap >= 2 && k != 2 * m) || (cap == 4 && k != 4))
            fails++;
    }
    uint8_t k, m;
    br_rate_packing_pref(joint_bytes(35), dh3, 679, 5, 15, true, &k, &m);
    if (k != 8 || m != 4) {
        printf("FAIL bp35 mtu 679: %u frames %u DH3, expected 8 in 4\n", k, m);
        fails++;
    }
    printf("%s (%u checks; bp35 mtu 679: %u frames, %u B)\n", fails ? "FAILED" : "all passed", checks, k,
           13u + k * joint_bytes(35));
    return fails != 0;
}
