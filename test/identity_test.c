/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "br_air.h"
#include "s3bt_identity.h"

static unsigned char seen[1u << 21];

static uint16_t header(uint32_t lap) {
    return (uint16_t)(br_syncword_from_lap(lap) >> 32);
}

// Vary one half of the address at a time. The 24 low ID bits are
// collision-free on each axis (odd multiplication permutes these bits).
static void sweep(uint8_t mac[6], uint8_t part[3]) {
    uint8_t out[6];
    memset(seen, 0, sizeof(seen));
    for (unsigned i = 0; i < (1u << 24); ++i) {
        part[0] = i >> 16;
        part[1] = i >> 8;
        part[2] = i;
        assert(s3bt_identity(mac, out));
        unsigned lap = out[3] << 16 | out[4] << 8 | out[5];
        assert(header(lap) == 0x2500 && (out[0] & 3) == 2);
        assert(lap < 0x9e8b00 || lap > 0x9e8b3f);
        unsigned key = out[1] << 16 | out[2] << 8 | out[3];
        unsigned bit = 1u << (key & 7);
        assert(!(seen[key >> 3] & bit));
        seen[key >> 3] |= bit;
    }
}

int main(void) {
    for (unsigned b = 0; b < 256; ++b) {
        unsigned hits = 0;
        for (unsigned t = 0; t < 4; ++t)
            hits += header(b << 16 | t << 14 | 0x940) == 0x2500;
        assert(hits == 1);
    }
    uint8_t mac[] = {2, 0, 0, 1, 2, 3};
    const uint8_t bonded[] = {0x26, 0xe2, 0xd5, 0x98, 0x09, 0x40};
    uint8_t out[6];
    assert(header(0x3d4941) == 0x2504);
    assert(header(0xae4940) == 0x2500);
    assert(header(0x478940) == 0x2502);
    assert(s3bt_identity(mac, out) && memcmp(out, bonded, 6) == 0);
    sweep(mac, mac + 3);
    const uint8_t fixed_suffix[] = {1, 2, 3};
    memcpy(mac + 3, fixed_suffix, sizeof(fixed_suffix));
    sweep(mac, mac);
    puts("Identity v1: 256 selectors, 2^24 units and 2^24 prefixes tested separately, bond preserved");
}
