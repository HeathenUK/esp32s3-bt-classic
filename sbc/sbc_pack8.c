/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): the frame packing (EncPacking) rewritten for eight subbands, Bluedroid's
 * own kept as the fallback. */
#include "common/bt_target.h"
#include "sbc_encoder.h"
#include <stdint.h>
#include "s3bt_mem.h"

void s3bt_sbc_vendor_packing(SBC_ENC_PARAMS *encoder);

S3BT_ENC_HOT static uint8_t crc_byte(uint8_t crc, unsigned byte) {
    /* MSB-first CRC-8, polynomial 0x1d. */
    static const uint8_t table[256] = {
        0,   29,  58,  39,  116, 105, 78,  83,  232, 245, 210, 207, 156, 129, 166, 187, 205, 208, 247, 234,
        185, 164, 131, 158, 37,  56,  31,  2,   81,  76,  107, 118, 135, 154, 189, 160, 243, 238, 201, 212,
        111, 114, 85,  72,  27,  6,   33,  60,  74,  87,  112, 109, 62,  35,  4,   25,  162, 191, 152, 133,
        214, 203, 236, 241, 19,  14,  41,  52,  103, 122, 93,  64,  251, 230, 193, 220, 143, 146, 181, 168,
        222, 195, 228, 249, 170, 183, 144, 141, 54,  43,  12,  17,  66,  95,  120, 101, 148, 137, 174, 179,
        224, 253, 218, 199, 124, 97,  70,  91,  8,   21,  50,  47,  89,  68,  99,  126, 45,  48,  23,  10,
        177, 172, 139, 150, 197, 216, 255, 226, 38,  59,  28,  1,   82,  79,  104, 117, 206, 211, 244, 233,
        186, 167, 128, 157, 235, 246, 209, 204, 159, 130, 165, 184, 3,   30,  57,  36,  119, 106, 77,  80,
        161, 188, 155, 134, 213, 200, 239, 242, 73,  84,  115, 110, 61,  32,  7,   26,  108, 113, 86,  75,
        24,  5,   34,  63,  132, 153, 190, 163, 240, 237, 202, 215, 53,  40,  15,  18,  65,  92,  123, 102,
        221, 192, 231, 250, 169, 180, 147, 142, 248, 229, 194, 223, 140, 145, 182, 171, 16,  13,  42,  55,
        100, 121, 94,  67,  178, 175, 136, 149, 198, 219, 252, 225, 90,  71,  96,  125, 46,  51,  20,  9,
        127, 98,  69,  88,  11,  22,  49,  44,  151, 138, 173, 176, 227, 254, 217, 196,
    };
    return table[(uint8_t)(crc ^ byte)];
}

struct band {
    unsigned index, bits, multiplier, bias, levels;
};

static inline __attribute__((always_inline)) uint8_t *pack_samples(uint8_t *dst, const SINT32 *samples,
                                                                   unsigned bands, unsigned blocks,
                                                                   const struct band *active, unsigned count,
                                                                   unsigned product_shift) {
    uint32_t word = 0;
    unsigned pending = 0;
    const SINT32 *block = samples;
    for (unsigned n = 0; n < blocks; n++, block += bands) {
        for (unsigned j = 0; j < count; j++) {
            const struct band *b = &active[j];
            uint32_t biased = (uint32_t)(block[b->index] >> 2) + b->bias;
            uint32_t sample = (uint32_t)(((uint64_t)biased * b->multiplier) >> product_shift);
            word = (word << b->bits) | (sample & b->levels);
            pending += b->bits;
            /* A subband contributes at most 16 bits, leaving at most 31
             * pending. Flush a pair of bytes with one threshold check. */
            if (pending >= 16) {
                pending -= 16;
                unsigned pair = word >> pending;
                *dst++ = (uint8_t)(pair >> 8);
                *dst++ = (uint8_t)pair;
            }
        }
    }
    if (pending >= 8) {
        pending -= 8;
        *dst++ = (uint8_t)(word >> pending);
    }
    if (pending)
        *dst++ = (uint8_t)(word << (8 - pending));
    return dst;
}

/* Sync word, header, bitpool, CRC, join bits and scale factors of an
 * eight-subband frame at encoder->pu8NextPacket; returns where the samples
 * go. Also used by the subband-major path (sbc_bandmajor.c). */
S3BT_ENC_HOT uint8_t *s3bt_sbc_pack_header(SBC_ENC_PARAMS *encoder) {
    uint8_t *start = encoder->pu8NextPacket;
    start[0] = SBC_SYNC_WORD_STD;
    start[1] = (uint8_t)encoder->FrameHeader;
    start[2] = (uint8_t)encoder->s16BitPool;
    uint8_t crc = crc_byte(crc_byte(0x0f, start[1]), start[2]);
    uint8_t *dst = start + 4;
    if (encoder->s16ChannelMode == SBC_JOINT_STEREO) {
        unsigned joint = 0;
        for (unsigned i = 0; i < 8; i++)
            joint = (joint << 1) | encoder->as16Join[i];
        *dst++ = joint;
        crc = crc_byte(crc, joint);
    }
    unsigned bands = 8 * encoder->s16NumOfChannels;
    for (unsigned i = 0; i < bands; i += 2) {
        unsigned scale = encoder->as16ScaleFactor[i] << 4 | encoder->as16ScaleFactor[i + 1];
        *dst++ = scale;
        crc = crc_byte(crc, scale);
    }
    start[3] = crc;
    return dst;
}

S3BT_ENC_HOT void EncPacking(SBC_ENC_PARAMS *encoder) {
    if (encoder->s16NumOfSubBands != 8 || encoder->sbc_mode == SBC_MODE_MSBC) {
        s3bt_sbc_vendor_packing(encoder);
        return;
    }
    uint8_t *start = encoder->pu8NextPacket;
    uint8_t *dst = s3bt_sbc_pack_header(encoder);
    const unsigned bands = 8 * encoder->s16NumOfChannels;

    /* The allocation, scale and quantizer levels stay fixed for every block
     * in this frame. Only visit subbands assigned bits. */
    struct band active[16];
    unsigned wide = 0;
    unsigned count = 0;
    for (unsigned i = 0; i < bands; i++) {
        unsigned bits = encoder->as16Bits[i];
        if (bits) {
            unsigned scale = encoder->as16ScaleFactor[i];
            /* Q32 reduces each quantization to the high word of a multiply.
             * Three rare scale/bit combinations need a wider factor. Use Q30
             * for the whole frame in that case, with no per-sample branch. */
            unsigned levels = (1u << bits) - 1;
            wide |= bits > scale + 14;
            active[count++] = (struct band){i, bits, levels << (18 - scale), 1u << (scale + 13), levels};
        }
    }
    if (wide) {
        for (unsigned j = 0; j < count; j++) {
            struct band *b = &active[j];
            b->multiplier = b->levels << (16 - encoder->as16ScaleFactor[b->index]);
        }
        dst = pack_samples(dst, encoder->s32SbBuffer, bands, encoder->s16NumOfBlocks, active, count, 30);
    } else {
        dst = pack_samples(dst, encoder->s32SbBuffer, bands, encoder->s16NumOfBlocks, active, count, 32);
    }
    encoder->u16PacketLength = dst - start;
    encoder->pu8NextPacket = dst;
}
