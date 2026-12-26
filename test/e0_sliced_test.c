/* SPDX-License-Identifier: MIT */
/* Run on the S3 before the E0 task starts, or as a portable host test. */
#include "br_crypto.h"
#include <stdio.h>
#include <string.h>

static uint32_t next_word(uint32_t *state) {
    *state = *state * 1664525u + 1013904223u;
    return *state;
}

int test_e0_sliced(void) {
    static uint8_t rows[32 * 196 + 2] __attribute__((aligned(16)));
    uint32_t seed = 12345, clocks[32];
    uint8_t key[16], addr[6], reference[192];
    static const unsigned lengths[] = {0, 1, 2, 3, 4, 7, 8, 9, 31, 64, 175, 187, 188, 191, 192};
    uint32_t mask[80];
    const uint32_t *masks[32];
    for (unsigned i = 0; i < 80; i++)
        mask[i] = i * 2654435761u;
    for (unsigned i = 0; i < 32; i++)
        masks[i] = mask + i;
    unsigned total = 0;
    for (unsigned t = 0; t < 160; ++t) {
        for (unsigned i = 0; i < sizeof key; ++i)
            key[i] = next_word(&seed) >> 24;
        for (unsigned i = 0; i < sizeof addr; ++i)
            addr[i] = next_word(&seed) >> 24;
        unsigned n = (t & 1) ? 32 : 1 + (t / 2) % 32;
        unsigned len = t < 60 ? lengths[t / 4] : next_word(&seed) % 193;
        unsigned stride = (t & 2) ? 193 : 196;
        unsigned offset = (t & 2) ? 1 : 0;
        uint32_t start = (t & 4) ? 0x0fffff80u : next_word(&seed);
        for (unsigned j = 0; j < n; ++j)
            clocks[j] = ((t & 8) ? next_word(&seed) : start + 12u * j) & 0x0fffffffu;
        for (unsigned masked = 0; masked < 3; ++masked) {
            memset(rows, 0xa5, sizeof rows);
            if (masked < 2) {
                br_crypto_e0_keystream_sliced_masked(key, addr, clocks, n, rows + offset, stride, len,
                                                     masked ? masks : NULL);
            } else {
                uint32_t carry[4];
                br_crypto_e0_sliced_begin(key, addr, clocks, n, carry);
                unsigned chunk = 8u << (t % 4u);
                for (unsigned at = 0; at < len; at += chunk) {
                    unsigned end = at + chunk < len ? at + chunk : len;
                    br_crypto_e0_sliced_emit(carry, n, rows + offset, stride, at, end, masks);
                    /* Control traffic can use scalar E0 between these passes. */
                    br_crypto_e0_keystream(key, addr, clocks[0], reference, 31);
                }
            }
            for (unsigned j = 0; j < n; ++j) {
                uint8_t *row = rows + offset + j * stride;
                br_crypto_e0_keystream(key, addr, clocks[j], reference, len);
                if (masked)
                    for (unsigned b = 0; b < len; ++b)
                        reference[b] ^= (uint8_t)(masks[j][b / 4] >> (8 * (b % 4)));
                if (memcmp(row, reference, len)) {
                    printf("E0 mismatch at trial %u lane %u length %u\n", t, j, len);
                    return 1;
                }
                for (unsigned k = len; k < stride; ++k)
                    if (row[k] != 0xa5)
                        return 2;
                ++total;
            }
            if (rows[0] != 0xa5 && offset)
                return 3;
            for (unsigned i = offset + n * stride; i < sizeof rows; ++i)
                if (rows[i] != 0xa5)
                    return 4;
        }
    }
    printf("E0 reference match for %u streams\n", total);
    return 0;
}

#ifndef ESP_PLATFORM
int main(void) {
    return test_e0_sliced();
}
#endif
