/* SPDX-License-Identifier: MIT */
/* Check every whitening seed through the padded maximum DH3 row. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "br_air.h"

int main(void) {
    for (unsigned seed = 0; seed < 128; ++seed) {
        uint8_t ref[188] = {0};
        br_air_payload_whitening(seed, ref, sizeof(ref));
        const uint32_t *mask = br_air_payload_whitening_words(seed);
        for (unsigned i = 0; i < sizeof(ref); ++i) {
            uint8_t byte = mask ? (uint8_t)(mask[i / 4] >> (8 * (i % 4))) : 0;
            if (ref[i] != byte)
                return 1;
        }
    }
    puts("All 128 payload whitening phases passed");
    return 0;
}
