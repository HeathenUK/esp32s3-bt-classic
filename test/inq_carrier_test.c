/* SPDX-License-Identifier: MIT */
/* Build advertising packets with an independent CRC reference and check the final 68 bits against the
 * expected inquiry ID. */
#include "br_inq_carrier.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Sync word from a LAP, Core Vol 2 Part B 6.3.3.1, bit 0 sent first. */
static uint64_t sync_word(uint32_t lap) {
    const uint64_t pn = 0x83848D96BBCC54FCull, g = 0x585713DA9ull;
    uint64_t x = (((lap & 0x800000u) ? 0x13ull : 0x2Cull) << 24 | lap) ^ (pn >> 34 & 0x3FFFFFFFull);
    uint64_t r = x << 34;
    for (int bit = 63; bit >= 34; bit--)
        if (r >> bit & 1u)
            r ^= g << (bit - 34);
    return ((x << 34) | (r & 0x3FFFFFFFFull)) ^ pn;
}

/* Air bits of the advertising packet, one per byte. Returns the count. */
static size_t air_bits(const uint8_t addr[6], const uint8_t *data, size_t len, uint8_t *bits) {
    uint8_t pdu[40];
    pdu[0] = 0x42;
    pdu[1] = (uint8_t)(6 + len);
    memcpy(pdu + 2, addr, 6);
    memcpy(pdu + 8, data, len);
    size_t n = 0, pdu_len = 8 + len;
    const uint32_t aa = 0x8e89bed6u;
    for (int i = 0; i < 8; i++)
        bits[n++] = (uint8_t)(((aa & 1u) ? 1 : 0) ^ (i & 1)); /* 0101.. or 1010.. */
    for (int i = 0; i < 32; i++)
        bits[n++] = aa >> i & 1u;
    /* Core Vol 6 Part B 3.1.1: cell k holds preset bit k; the input is data ^ cell 23, fed to cell 0 and
     * XORed into the cells after taps 1, 3, 4, 6, 9, 10. */
    uint8_t cell[24];
    for (int k = 0; k < 24; k++)
        cell[k] = 0x555555u >> k & 1u;
    for (size_t i = 0; i < pdu_len; i++)
        for (int b = 0; b < 8; b++) {
            uint8_t d = pdu[i] >> b & 1u;
            bits[n++] = d;
            uint8_t fb = d ^ cell[23];
            for (int k = 23; k > 0; k--) {
                cell[k] = cell[k - 1];
                if (k == 1 || k == 3 || k == 4 || k == 6 || k == 9 || k == 10)
                    cell[k] ^= fb;
            }
            cell[0] = fb;
        }
    for (int k = 23; k >= 0; k--)
        bits[n++] = cell[k];
    return n;
}

static int failures;

static void check(uint32_t lap, const uint8_t addr[6], const char *name) {
    const uint64_t sw = sync_word(lap);
    uint8_t data[BR_INQ_ADV_DATA_LEN], bits[400];
    size_t len = br_inq_carrier_build(sw, addr, name, data);
    size_t n = air_bits(addr, data, len, bits);
    uint8_t want[72];
    for (int i = 0; i < 8; i++)
        want[i] = (uint8_t)((sw & 1u) ^ (i & 1)); /* 4 extra preamble bits + preamble */
    for (int i = 0; i < 64; i++)
        want[8 + i] = sw >> i & 1u;
    int ok = len == BR_INQ_ADV_DATA_LEN && !memcmp(bits + n - 72, want, 72);
    size_t nl = name ? strlen(name) : 0;
    if (nl > BR_INQ_ADV_DATA_LEN - 13)
        nl = BR_INQ_ADV_DATA_LEN - 13; /* the builder cuts to fit */
    if (nl)
        ok &= data[0] == nl + 1 && data[1] == 9 && !memcmp(data + 2, name, nl);
    else
        ok &= data[0] == BR_INQ_ADV_DATA_LEN - 1 && data[1] == 0xff;
    if (!ok && failures++ < 10)
        printf("FAIL lap %06x name '%s'\n", (unsigned)lap, name ? name : "(null)");
}

int main(void) {
    /* The GIAC sync word as published (first bit sent = most significant of this hex). */
    uint64_t s = sync_word(0x9e8b33), rev = 0;
    for (int i = 0; i < 64; i++)
        rev |= (s >> i & 1u) << (63 - i);
    if (rev != 0x475C58CC73345E72ull) {
        printf("FAIL GIAC sync word\n");
        failures++;
    }

    /* Fixed GIAC carrier with a synthetic local address. Byte zero is the data length. */
    const uint8_t addr[6] = {1, 2, 3, 4, 5, 0xc0};
    const uint8_t expected[] = {26,   0x0d, 0x09, 0x53, 0x33, 0x42, 0x54, 0x2d, 0x52,
                                0x46, 0x2d, 0x47, 0x49, 0x41, 0x43, 0x0b, 0xff, 0xff,
                                0x79, 0x87, 0x9f, 0xaa, 0xe2, 0x3a, 0x1a, 0x33, 0xce};
    uint8_t data[BR_INQ_ADV_DATA_LEN];
    if (br_inq_carrier_build(s, addr, "S3BT-RF-GIAC", data) != expected[0] ||
        memcmp(data, expected + 1, expected[0])) {
        printf("FAIL GIAC carrier not reproduced\n");
        failures++;
    }
    uint8_t bits[400];
    size_t n = air_bits(addr, expected + 1, expected[0], bits);
    for (int i = 0; i < 64; i++)
        if (bits[n - 64 + i] != (s >> i & 1u)) {
            printf("FAIL GIAC carrier not GIAC on air\n");
            failures++;
            break;
        }

    const uint32_t laps[] = {0x9e8b33, 0x9e8b00, 0x9e8b01, 0x9e8b10, 0x9e8b20, 0x9e8b3f};
    const char *names[] = {
        NULL, "", "x", "S3BT-RF-GIAC", "Something-else", "A name far too long to fit whole"};
    uint8_t a[6];
    srand(1);
    unsigned cases = 0;
    for (unsigned l = 0; l < sizeof laps / sizeof laps[0]; l++)
        for (unsigned m = 0; m < sizeof names / sizeof names[0]; m++)
            for (int r = 0; r < 20; r++) {
                for (int i = 0; i < 6; i++)
                    a[i] = r ? (uint8_t)rand() : addr[i];
                check(laps[l], a, names[m]);
                cases++;
            }
    /* Lengths other than the builder's. */
    for (size_t len = BR_INQ_SOLVED_BYTES; len <= 31; len++) {
        uint8_t d[31];
        for (size_t i = 0; i < len; i++)
            d[i] = (uint8_t)rand();
        const uint64_t sw = sync_word(0x9e8b00);
        br_inq_carrier_solve(sw, addr, d, len);
        n = air_bits(addr, d, len, bits);
        for (int i = 0; i < 64; i++)
            if (bits[n - 64 + i] != (sw >> i & 1u)) {
                printf("FAIL length %zu\n", len);
                failures++;
                break;
            }
        cases++;
    }
    printf("%s: %u cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
