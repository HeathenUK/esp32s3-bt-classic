/* SPDX-License-Identifier: MIT */
/* Run on the S3 before starting the radio, or via test/sbc_host/run.sh.
 * Reference and cached encodes use the same physical filter implementation. */
#include "fixed_sbc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int s3bt_reuse_test(void) {
    enum { N = 384, MAX = 160 };
    uint8_t *ref = malloc(N * MAX);
    if (!ref)
        return -1;
    static int16_t pcm[256] __attribute__((aligned(16)));
    uint8_t out[MAX];
    int errors = 0;
    for (int pass = 0; pass < 2; pass++) {
        sbc_params_t p = {.freq = SBC_FREQ_44100,
                          .blocks = 16,
                          .mode = SBC_MODE_JOINT_STEREO,
                          .alloc = SBC_ALLOC_LOUDNESS,
                          .subbands = 8,
                          .bitpool = 35};
        s3bt_sbc_init(&p);
        for (unsigned f = 0; f < N; f++) {
            unsigned volume = f < 63 || (f >= 223 && f < 289) ? 25 : 100;
            p.bitpool = f >= 81 && f < 120 ? 31 : f >= 265 && f < 278 ? 62 : 35;
            s3bt_sbc_set_bitpool(&p);
            unsigned n = s3bt_sbc_frame_length(&p);
            unsigned phase = f < 128 ? f : f < 310 ? f % 32 : 0;
            uint32_t v = phase + 1;
            for (unsigned j = 0; j < 256; j++) {
                v = v * 1664525u + 1013904223u;
                pcm[j] = (f >= 15 && f < 108) || f >= 345 ? 0 : (int16_t)(v >> 16);
            }
            if (f == 233 || f == 361)
                pcm[255] ^= 128;
            if (pass && s3bt_sbc_encode_media(pcm, volume, out, n - 1))
                errors++;
            size_t got = pass ? s3bt_sbc_encode_media(pcm, volume, out, sizeof out)
                              : s3bt_sbc_encode(pcm, volume, out, sizeof out);
            if (got != n)
                errors++;
            if (pass)
                errors += memcmp(ref + f * MAX, out, n) != 0;
            else
                memcpy(ref + f * MAX, out, n);
        }
    }
    free(ref);
    printf("SBC reuse errors %d in %d frames\n", errors, N);
    return errors;
}
#ifdef REUSE_STANDALONE
int main(void) {
    return s3bt_reuse_test() != 0;
}
#endif
