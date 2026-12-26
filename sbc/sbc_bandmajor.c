/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): a subband-major frame pipeline on PIE following Bluedroid's join and
 * allocation rules. */
/* Subband-major joint-stereo frame: eight subbands, 16 blocks, stereo, beside the Bluedroid-layout
 * path of sbc_joint.c and sbc_pack8.c.
 *
 * The fast analysis writes each subband's 16 blocks as one contiguous row,
 * so every later stage works on whole subbands with PIE:
 *  - the extremes of left, right, mid and side for the scale factors and
 *    the join decision (Bluedroid's rules), and the joined rows;
 *  - quantization: a subband with scale factor s >= 2 normalises to 16 bits
 *    by x >> s (exact up to the bits the 16-bit quantizer drops) and is
 *    quantized eight samples at a time, ((x >> s) + 32768) * levels >> 16,
 *    with EE.VMUL.U16; s < 2 uses the exact scalar quantizer;
 *  - packing: the codes in stream order through the funnel shifter (SSL/SRC)
 *    into a 64-bit window, a word written per 32 bits.
 * Not bit-identical to Bluedroid; test/sbc_host decodes all three encoders
 * and checks this one is at least as close to the input. */
#include "common/bt_target.h"
#include "sbc_encoder.h"
#include "sbc_enc_func_declare.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "s3bt_mem.h"
#else
#define S3BT_BSS_SCRATCH
#endif

void s3bt_sbc_analysis_fast_rows(SBC_ENC_PARAMS *enc, int32_t (*rows)[16]);

/* Diagnostics time the stages (analysis, scale factors and joining, bit
 * allocation, quantization, packing; the header apart). */
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif
#if CONFIG_S3BT_DIAG
#include "esp_cpu.h"
uint32_t s3bt_sbc_stage_ticks[6], s3bt_sbc_stage_frames;
#define STAGE_START(t) uint32_t t = (uint32_t)esp_cpu_get_cycle_count()
#define STAGE(i, t)                                                                                          \
    do {                                                                                                     \
        uint32_t now_ = (uint32_t)esp_cpu_get_cycle_count();                                                 \
        s3bt_sbc_stage_ticks[i] += now_ - t;                                                                 \
        t = now_;                                                                                            \
    } while (0)
#else
#define STAGE_START(t)
#define STAGE(i, t)
#endif
void s3bt_sbc_bit_alloc_ste8(SBC_ENC_PARAMS *enc);
uint8_t *s3bt_sbc_pack_header(SBC_ENC_PARAMS *enc);

/* Subband rows (left 0..7, right 8..15) and the codes of the active ones. */
typedef struct {
    int32_t rows[16][16];
    uint16_t codes[16][16];
#ifdef __XTENSA__
    uint32_t groups[16][16];
#endif
} __attribute__((aligned(16))) bands_t;
static S3BT_BSS_SCRATCH bands_t bands_home;
/* The rows in use: their home, or a block lent by s3bt_sbc_scratch_set. */
static bands_t *bands_at = &bands_home;
#define rows (bands_at->rows)
#define codes (bands_at->codes)
#define groups (bands_at->groups)
unsigned s3bt_sbc_bands_size(void) {
    return sizeof(bands_t);
}
void s3bt_sbc_bands_at(void *p) {
    bands_at = p ? (bands_t *)p : &bands_home;
}

static inline int scale_of(int32_t peak) {
    unsigned x = peak > 1 ? (unsigned)(peak - 1) : 1;
    int bits = 17 - __builtin_clz(x);
    if (bits < 0)
        bits = 0;
    return bits < 15 ? bits : 15;
}

/* The magnitude of INT32_MIN wraps negative and never wins, as in the
 * Bluedroid-layout path. */
static inline int32_t peak_of(int32_t max, int32_t min) {
    int32_t negated = (int32_t)(0u - (uint32_t)min);
    return negated > max ? negated : max;
}

/* Peaks of left, right, mid and side ((l + r) >> 1, (l - r) >> 1) of one
 * subband pair. On PIE each quantity's lanes (four blocks apart) keep
 * max(max, -min); a 4x4 transpose (EE.VUNZIP.32) and three EE.VMAX.S32
 * then give all four peaks in one vector. The negation saturates where the
 * scalar form wraps: different only for INT32_MIN, which 16-bit PCM never
 * produces. */
S3BT_ENC_HOT static void pair_peaks(const int32_t *l, const int32_t *r, int32_t peak[4]) {
#ifdef __XTENSA__
    int32_t saved[2][4] __attribute__((aligned(16)));
    const int32_t *pl = l, *pr = r;
    int32_t *ps = saved[0];
    __asm__ volatile("ee.zero.q q0\n"
                     "ee.zero.q q1\n"
                     "ee.zero.q q2\n"
                     "ee.zero.q q3\n"
                     ".rept 4\n"
                     "ee.vld.128.ip q4, %[l], 16\n"
                     "ee.vld.128.ip q5, %[r], 16\n"
                     "ee.vmax.s32 q0, q0, q4\n"
                     "ee.vmin.s32 q1, q1, q4\n"
                     "ee.vmax.s32 q2, q2, q5\n"
                     "ee.vmin.s32 q3, q3, q5\n"
                     ".endr\n"
                     "ee.zero.q q6\n"
                     "ee.vsubs.s32 q1, q6, q1\n"
                     "ee.vsubs.s32 q3, q6, q3\n"
                     "ee.vmax.s32 q0, q0, q1\n"
                     "ee.vmax.s32 q2, q2, q3\n"
                     "ee.vst.128.ip q0, %[s], 16\n"
                     "ee.vst.128.ip q2, %[s], -16\n"
                     "addi %[l], %[l], -64\n"
                     "addi %[r], %[r], -64\n"
                     "ssai 1\n"
                     "ee.zero.q q0\n"
                     "ee.zero.q q1\n"
                     "ee.zero.q q2\n"
                     "ee.zero.q q3\n"
                     ".rept 4\n"
                     "ee.vld.128.ip q4, %[l], 16\n"
                     "ee.vld.128.ip q5, %[r], 16\n"
                     "ee.vadds.s32 q6, q4, q5\n"
                     "ee.vsubs.s32 q7, q4, q5\n"
                     "ee.vsr.32 q6, q6\n"
                     "ee.vsr.32 q7, q7\n"
                     "ee.vmax.s32 q0, q0, q6\n"
                     "ee.vmin.s32 q1, q1, q6\n"
                     "ee.vmax.s32 q2, q2, q7\n"
                     "ee.vmin.s32 q3, q3, q7\n"
                     ".endr\n"
                     "ee.zero.q q6\n"
                     "ee.vsubs.s32 q1, q6, q1\n"
                     "ee.vsubs.s32 q3, q6, q3\n"
                     "ee.vmax.s32 q0, q0, q1\n"
                     "ee.vmax.s32 q2, q2, q3\n"
                     "ee.vld.128.ip q4, %[s], 16\n"
                     "ee.vld.128.ip q5, %[s], 0\n"
                     "ee.vunzip.32 q4, q5\n"
                     "ee.vunzip.32 q0, q2\n"
                     "ee.vunzip.32 q4, q0\n"
                     "ee.vunzip.32 q5, q2\n"
                     "ee.vmax.s32 q4, q4, q5\n"
                     "ee.vmax.s32 q0, q0, q2\n"
                     "ee.vmax.s32 q4, q4, q0\n"
                     "ee.movi.32.a q4, %[a], 0\n"
                     "ee.movi.32.a q4, %[b], 1\n"
                     "ee.movi.32.a q4, %[c], 2\n"
                     "ee.movi.32.a q4, %[d], 3\n"
                     : [l] "+&r"(pl), [r] "+&r"(pr), [s] "+&r"(ps), [a] "=&r"(peak[0]), [b] "=&r"(peak[1]),
                       [c] "=&r"(peak[2]), [d] "=&r"(peak[3])
                     :
                     : "memory");
#else
    int32_t mx[4] = {0}, mn[4] = {0};
    for (unsigned n = 0; n < 16; n++) {
        int32_t v[4] = {l[n], r[n], (int32_t)((uint32_t)l[n] + r[n]) >> 1,
                        (int32_t)((uint32_t)l[n] - r[n]) >> 1};
        for (unsigned k = 0; k < 4; k++) {
            if (v[k] > mx[k])
                mx[k] = v[k];
            if (v[k] < mn[k])
                mn[k] = v[k];
        }
    }
    for (unsigned k = 0; k < 4; k++)
        peak[k] = peak_of(mx[k], mn[k]);
#endif
}

/* l, r <- (l + r) >> 1, (l - r) >> 1 over the 16 blocks. */
S3BT_ENC_HOT static void join_rows(int32_t *l, int32_t *r) {
#ifdef __XTENSA__
    int32_t *sl = l, *sr = r;
    __asm__ volatile("ssai 1\n"
                     ".rept 4\n"
                     "ee.vld.128.ip q4, %[l], 0\n"
                     "ee.vld.128.ip q5, %[r], 0\n"
                     "ee.vadds.s32 q6, q4, q5\n"
                     "ee.vsubs.s32 q7, q4, q5\n"
                     "ee.vsr.32 q6, q6\n"
                     "ee.vsr.32 q7, q7\n"
                     "ee.vst.128.ip q6, %[l], 16\n"
                     "ee.vst.128.ip q7, %[r], 16\n"
                     ".endr\n"
                     : [l] "+&r"(sl), [r] "+&r"(sr)
                     :
                     : "memory");
#else
    for (unsigned n = 0; n < 16; n++) {
        uint32_t a = (uint32_t)l[n], b = (uint32_t)r[n];
        l[n] = (int32_t)(a + b) >> 1;
        r[n] = (int32_t)(a - b) >> 1;
    }
#endif
}

/* The codes of one subband row: 16-bit quantizer for s >= 2, exact below. */
S3BT_ENC_HOT static void quantize_row(const int32_t *x, unsigned s, unsigned bits, uint16_t *out) {
#ifdef __XTENSA__
    static const uint16_t levels_by_width[17] = {0,   1,    3,    7,    15,   31,    63,    127,  255,
                                                 511, 1023, 2047, 4095, 8191, 16383, 32767, 65535};
    const uint16_t *plv = levels_by_width + bits;
    if (s < 2) {
        /* u = (x >> 2) + 2^(s+13) lies in 0..2^(s+14) (|x| <= 2^(s+15)): it fits
         * 16 bits and u * levels 32, so EE.VMUL.U16 with SAR = 14 + s gives the
         * scalar quantizer's (u * levels) >> (14 + s), which never exceeds
         * levels. */
        const uint32_t offset = 1u << (s + 13), sar = 14 + s;
        const uint32_t *poff = &offset;
        const int32_t *px = x;
        uint16_t *po = out;
        __asm__ volatile("ee.vldbc.32 q6, %[off]\n"
                         "ssai 2\n"
                         "ee.vld.128.ip q0, %[x], 16\n"
                         "ee.vld.128.ip q1, %[x], 16\n"
                         "ee.vld.128.ip q2, %[x], 16\n"
                         "ee.vld.128.ip q3, %[x], 16\n"
                         "ee.vsr.32 q0, q0\n"
                         "ee.vsr.32 q1, q1\n"
                         "ee.vsr.32 q2, q2\n"
                         "ee.vsr.32 q3, q3\n"
                         "ee.vadds.s32 q0, q0, q6\n"
                         "ee.vadds.s32 q1, q1, q6\n"
                         "ee.vadds.s32 q2, q2, q6\n"
                         "ee.vadds.s32 q3, q3, q6\n"
                         "ee.vunzip.16 q0, q1\n"
                         "ee.vunzip.16 q2, q3\n"
                         "ee.vldbc.16 q6, %[lv]\n"
                         "ssr %[sar]\n"
                         "ee.vmul.u16 q0, q0, q6\n"
                         "ee.vmul.u16 q2, q2, q6\n"
                         "ee.vst.128.ip q0, %[o], 16\n"
                         "ee.vst.128.ip q2, %[o], 16\n"
                         : [x] "+&r"(px), [o] "+&r"(po)
                         : [off] "r"(poff), [lv] "r"(plv), [sar] "r"(sar)
                         : "memory");
        return;
    }
    static const int32_t limit[4] __attribute__((aligned(16))) = {32767, 32767, 32767, 32767};
    static const uint16_t flip[8]
        __attribute__((aligned(16))) = {0x8000, 0x8000, 0x8000, 0x8000, 0x8000, 0x8000, 0x8000, 0x8000};
    const int32_t *px = x, *plim = limit;
    const uint16_t *pflip = flip;
    uint16_t *po = out;
    __asm__ volatile("ssr %[s]\n"
                     "ee.vld.128.ip q0, %[x], 16\n"
                     "ee.vld.128.ip q1, %[x], 16\n"
                     "ee.vld.128.ip q2, %[x], 16\n"
                     "ee.vld.128.ip q3, %[x], 16\n"
                     "ee.vsr.32 q0, q0\n"
                     "ee.vsr.32 q1, q1\n"
                     "ee.vsr.32 q2, q2\n"
                     "ee.vsr.32 q3, q3\n"
                     "ee.vld.128.ip q4, %[lim], 0\n"
                     "ee.vmin.s32 q0, q0, q4\n"
                     "ee.vmin.s32 q1, q1, q4\n"
                     "ee.vmin.s32 q2, q2, q4\n"
                     "ee.vmin.s32 q3, q3, q4\n"
                     "ee.vunzip.16 q0, q1\n"
                     "ee.vunzip.16 q2, q3\n"
                     "ee.vld.128.ip q5, %[flip], 0\n"
                     "ee.xorq q0, q0, q5\n"
                     "ee.xorq q2, q2, q5\n"
                     "ssai 16\n"
                     "ee.vldbc.16 q6, %[lv]\n"
                     "ee.vmul.u16 q0, q0, q6\n"
                     "ee.vmul.u16 q2, q2, q6\n"
                     "ee.vst.128.ip q0, %[o], 16\n"
                     "ee.vst.128.ip q2, %[o], 16\n"
                     : [x] "+&r"(px), [o] "+&r"(po)
                     : [s] "r"(s), [lim] "r"(plim), [flip] "r"(pflip), [lv] "r"(plv)
                     : "memory");
#else
    const uint32_t levels = (1u << bits) - 1u;
    if (s < 2) {
        for (unsigned n = 0; n < 16; n++) {
            uint64_t y = (uint64_t)(uint32_t)((x[n] >> 2) + (1 << (s + 13)));
            out[n] = (uint16_t)((uint32_t)((y * levels) >> (14 + s)) & levels);
        }
        return;
    }
    for (unsigned n = 0; n < 16; n++) {
        int32_t v = x[n] >> s;
        if (v > 32767)
            v = 32767;
        uint32_t u = (uint32_t)(v + 32768);
        out[n] = (uint16_t)((u * levels) >> 16);
    }
#endif
}

/* The codes in stream order: block by block, the active subbands' codes
 * (row j of codes, width widths[j]).
 * On the S3 the rows are first merged, for all 16 blocks at once, into
 * groups of consecutive subbands under 32 bits wide (SSL shifts 1..31):
 * each code zero-extended to 32-bit lanes by EE.VZIP.16, the group shifted
 * left by the next width and ORed. A block of a 43-bitpool frame is then
 * two or three insertions into the bit window instead of fourteen. */
#ifdef __XTENSA__
/* groups row <- the k code rows from `row` merged, widths from w. */
S3BT_ENC_HOT static void merge_rows(uint32_t *group, const uint16_t *row, const uint8_t *w, unsigned k) {
    uint32_t width;
    __asm__ volatile("ee.zero.q q0\n"
                     "ee.zero.q q1\n"
                     "ee.zero.q q2\n"
                     "ee.zero.q q3\n"
                     "loop %[k], 1f\n"
                     "l8ui %[width], %[w], 0\n"
                     "addi %[w], %[w], 1\n"
                     "ssr %[width]\n"
                     "ee.vsl.32 q0, q0\n"
                     "ee.vsl.32 q1, q1\n"
                     "ee.vsl.32 q2, q2\n"
                     "ee.vsl.32 q3, q3\n"
                     "ee.vld.128.ip q4, %[row], 16\n"
                     "ee.vld.128.ip q5, %[row], 16\n"
                     "ee.zero.q q6\n"
                     "ee.zero.q q7\n"
                     "ee.vzip.16 q4, q6\n"
                     "ee.vzip.16 q5, q7\n"
                     "ee.orq q0, q0, q4\n"
                     "ee.orq q1, q1, q6\n"
                     "ee.orq q2, q2, q5\n"
                     "ee.orq q3, q3, q7\n"
                     "1:\n"
                     "ee.vst.128.ip q0, %[group], 16\n"
                     "ee.vst.128.ip q1, %[group], 16\n"
                     "ee.vst.128.ip q2, %[group], 16\n"
                     "ee.vst.128.ip q3, %[group], 16\n"
                     : [group] "+&r"(group), [row] "+&r"(row), [w] "+&r"(w), [width] "=&r"(width)
                     : [k] "r"(k)
                     : "memory");
}
#endif

S3BT_ENC_HOT static uint8_t *pack_codes(uint8_t *dst, const uint8_t *widths, unsigned count) {
    uint32_t hi = 0, lo = 0, pending = 0;
#ifdef __XTENSA__
    uint8_t group_widths[16];
    unsigned n_groups = 0;
    for (unsigned j = 0; j < count;) {
        unsigned first = j, width = 0;
        /* At most 31 bits: SSL takes shift amounts 1..31. */
        while (j < count && width + widths[j] <= 31)
            width += widths[j++];
        merge_rows(groups[n_groups], codes[first], widths + first, j - first);
        group_widths[n_groups++] = (uint8_t)width;
    }
    widths = group_widths;
    count = n_groups;
    if (count == 2) {
        /* One pair of groups per block at common bitpools. Hoist both
         * widths and use a single hardware loop over the 16 blocks. */
        const uint32_t *column = groups[0];
        uint32_t a, b, t, word;
#define PUSH_GROUP(group, width)                                                                             \
    "ssl %[" #width "]\n"                                                                                    \
    "add %[pending], %[pending], %[" #width "]\n"                                                            \
    "src %[hi], %[hi], %[lo]\n"                                                                              \
    "sll %[lo], %[lo]\n"                                                                                     \
    "or %[lo], %[lo], %[" #group "]\n"                                                                       \
    "bltui %[pending], 32, 2f\n"                                                                             \
    "addi %[pending], %[pending], -32\n"                                                                     \
    "ssr %[pending]\n"                                                                                       \
    "src %[word], %[hi], %[lo]\n"                                                                            \
    "srli %[t], %[word], 24\n"                                                                               \
    "s8i %[t], %[dst], 0\n"                                                                                  \
    "srli %[t], %[word], 16\n"                                                                               \
    "s8i %[t], %[dst], 1\n"                                                                                  \
    "srli %[t], %[word], 8\n"                                                                                \
    "s8i %[t], %[dst], 2\n"                                                                                  \
    "s8i %[word], %[dst], 3\n"                                                                               \
    "addi %[dst], %[dst], 4\n"                                                                               \
    "2:\n"
        __asm__ volatile(
            "loop %[n], 3f\n"
            "l32i %[a], %[column], 0\n"
            "l32i %[b], %[column], 64\n" PUSH_GROUP(a, wa) PUSH_GROUP(b, wb) "addi %[column], %[column], 4\n"
                                                                             "3:\n"
            : [dst] "+&r"(dst), [column] "+&r"(column), [hi] "+&r"(hi), [lo] "+&r"(lo),
              [pending] "+&r"(pending), [a] "=&r"(a), [b] "=&r"(b), [t] "=&r"(t), [word] "=&r"(word)
            : [n] "r"(16), [wa] "r"((unsigned)widths[0]), [wb] "r"((unsigned)widths[1])
            : "memory");
    } else if (count) {
        const uint32_t *column = groups[0];
        uint32_t v, w, t, word;
        const uint32_t *qp;
        const uint8_t *wp;
        unsigned n = 16;
        __asm__ volatile("1:\n"
                         "mov %[qp], %[column]\n"
                         "mov %[wp], %[widths]\n"
                         "loop %[count], 3f\n"
                         "l32i %[v], %[qp], 0\n"
                         "l8ui %[w], %[wp], 0\n"
                         "addi %[qp], %[qp], 64\n"
                         "addi %[wp], %[wp], 1\n" PUSH_GROUP(v, w)
#undef PUSH_GROUP
                             "nop\n"
                             "3:\n"
                             "addi %[column], %[column], 4\n"
                             "addi %[n], %[n], -1\n"
                             "bnez %[n], 1b\n"
                         : [dst] "+&r"(dst), [column] "+&r"(column), [n] "+&r"(n), [hi] "+&r"(hi),
                           [lo] "+&r"(lo), [pending] "+&r"(pending), [qp] "=&r"(qp), [wp] "=&r"(wp),
                           [v] "=&r"(v), [w] "=&r"(w), [t] "=&r"(t), [word] "=&r"(word)
                         : [widths] "r"(widths), [count] "r"(count)
                         : "memory");
    }
#else
    for (unsigned n = 0; n < 16; n++)
        for (unsigned j = 0; j < count; j++) {
            unsigned w = widths[j];
            hi = (hi << w) | (lo >> (32 - w));
            lo = (lo << w) | codes[j][n];
            pending += w;
            if (pending >= 32) {
                pending -= 32;
                uint32_t word = pending ? (hi << (32 - pending)) | (lo >> pending) : lo;
                dst[0] = (uint8_t)(word >> 24);
                dst[1] = (uint8_t)(word >> 16);
                dst[2] = (uint8_t)(word >> 8);
                dst[3] = (uint8_t)word;
                dst += 4;
            }
        }
#endif
    /* Under 32 bits remain, the last of them in lo. */
    uint64_t rest = ((uint64_t)hi << 32) | lo;
    while (pending >= 8) {
        pending -= 8;
        *dst++ = (uint8_t)(rest >> pending);
    }
    if (pending)
        *dst++ = (uint8_t)(rest << (8 - pending));
    return dst;
}

S3BT_ENC_HOTTEST void s3bt_sbc_joint_frame_rows(SBC_ENC_PARAMS *enc) {
    enc->pu8NextPacket = enc->pu8Packet;
    enc->ps16NextPcmBuffer = enc->ps16PcmBuffer;
    STAGE_START(t);
    s3bt_sbc_analysis_fast_rows(enc, rows);
    STAGE(0, t);
    enc->ps16NextPcmBuffer += 256;
    int max_scale = 0;
    for (int band = 0; band < 8; band++) {
        int32_t peak[4];
        pair_peaks(rows[band], rows[band + 8], peak);
        int ls = scale_of(peak[0]), rs = scale_of(peak[1]);
        if (ls > max_scale)
            max_scale = ls;
        if (rs > max_scale)
            max_scale = rs;
        int join = 0;
        if (band != 7) {
            int ms = scale_of(peak[2]), ss = scale_of(peak[3]);
            join = ms + ss < ls + rs;
            if (join) {
                join_rows(rows[band], rows[band + 8]);
                ls = ms;
                rs = ss;
                if (ls > max_scale)
                    max_scale = ls;
                if (rs > max_scale)
                    max_scale = rs;
            }
        }
        enc->as16Join[band] = join;
        enc->as16ScaleFactor[band] = ls;
        enc->as16ScaleFactor[band + 8] = rs;
    }
    enc->s16MaxBitNeed = max_scale;
    STAGE(1, t);
    s3bt_sbc_bit_alloc_ste8(enc);
    STAGE(2, t);
    uint8_t *start = enc->pu8NextPacket;
    uint8_t *dst = s3bt_sbc_pack_header(enc);
    STAGE(5, t);
    uint8_t widths[16];
    unsigned count = 0;
    for (unsigned i = 0; i < 16; i++) {
        unsigned bits = enc->as16Bits[i];
        if (!bits)
            continue;
        quantize_row(rows[i], enc->as16ScaleFactor[i], bits, codes[count]);
        widths[count++] = (uint8_t)bits;
    }
    STAGE(3, t);
    dst = pack_codes(dst, widths, count);
    STAGE(4, t);
#if CONFIG_S3BT_DIAG
    s3bt_sbc_stage_frames++;
#endif
    enc->u16PacketLength = dst - start;
    enc->pu8NextPacket = dst;
}
