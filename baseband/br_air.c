/* SPDX-License-Identifier: MIT */
/* Originally from Ernest Domaradzki's Soft-BR Classic code (esp32-p4-c6-le-audio),
 * MIT License: see host/LICENSE and host/NOTICE. Substantially modified for the
 * ESP32-S3 in s3_bt_classic. */
/*
 * Bluetooth Classic Baseband Air-Framing, FEC, Whitening, HEC, CRC-16, and ESP32-C6 Mode-0 codecs.
 */
#include "br_air.h"
#include <string.h>
#ifdef BR_USE_ROM_CRC16
#include "esp_rom_crc.h"
#endif
/* (For an application's instruction-cache lock) What a streaming exchange runs, when not placed in IRAM: one
 * section, one range (_s3bt_pkt_start/_end) an application may lock in the instruction cache while it
 * streams. */
#if defined(__XTENSA__) || defined(__riscv)
#include "sdkconfig.h"
#endif
#if (defined(__XTENSA__) || defined(__riscv)) && !CONFIG_S3BT_IRAM_PACKET_CODING
#define BR_PKT_HOT __attribute__((section(".s3btpkt.text")))
/* (what every streaming exchange runs, as against retries, signalling and E0: with the radio's hot handlers)
 */
#define BR_XCHG_HOT __attribute__((section(".s3bthot.text")))
#else
#define BR_PKT_HOT
#define BR_XCHG_HOT
#endif

/* Core Spec Vol 2 Part B §6.3.3.1:
 * Generator polynomial g(D) = octal 260534236651 = 0x585713DA9 (degree 34),
 * PN sequence P_0..P_63 (bit 0 = P_0 transmitted first) = 0x83848D96BBCC54FC. */
#define BR_BCH_POLY64 0x0000000585713DA9ULL
#define BR_PN_SEQ64 0x83848D96BBCC54FCULL

uint64_t br_syncword_from_lap(uint32_t lap) {
    lap &= 0x00FFFFFFu;
    uint64_t barker = (lap & 0x00800000u) ? 0x13ULL : 0x2CULL;
    uint64_t a_tilde = (barker << 24) | (uint64_t)lap;
    uint64_t x_tilde = a_tilde ^ ((BR_PN_SEQ64 >> 34) & 0x3FFFFFFFULL);
    uint64_t rem = x_tilde << 34;
    for (int bit = 63; bit >= 34; bit--) {
        if ((rem >> bit) & 1ULL) {
            rem ^= (BR_BCH_POLY64 << (bit - 34));
        }
    }
    uint64_t s_tilde = (x_tilde << 34) | (rem & 0x3FFFFFFFFULL);
    return s_tilde ^ BR_PN_SEQ64;
}

bool br_access_addr_quality_ok(uint32_t aa) {
    if (aa == 0x8E89BED6u || aa == 0x00000000u || aa == 0xFFFFFFFFu) {
        return false;
    }
    uint8_t b0 = (uint8_t)(aa & 0xFFu);
    if (b0 == (uint8_t)((aa >> 8) & 0xFFu) && b0 == (uint8_t)((aa >> 16) & 0xFFu) &&
        b0 == (uint8_t)((aa >> 24) & 0xFFu)) {
        return false;
    }
    uint8_t run_len = 1u;
    uint8_t prev = (uint8_t)(aa & 1u);
    uint8_t transitions = 0u;
    uint8_t ms6_trans = 0u;
    for (uint8_t i = 1u; i < 32u; i++) {
        uint8_t cur = (uint8_t)((aa >> i) & 1u);
        if (cur == prev) {
            run_len++;
            if (run_len > 6u) {
                return false;
            }
        } else {
            run_len = 1u;
            transitions++;
            if (i >= 26u) {
                ms6_trans++;
            }
        }
        prev = cur;
    }
    return transitions >= 10u && transitions <= 22u && ms6_trans >= 2u;
}

uint8_t br_preamble4(uint64_t sw_air) {
    /* Core Spec §6.3.2: if s_0 == 1 -> 1010 (bit0=1 -> 0x5); if s_0 == 0 -> 0101 (bit0=0 -> 0xA). */
    return (sw_air & 1ULL) ? 0x05u : 0x0Au;
}

uint8_t br_trailer4(uint64_t sw_air) {
    /* Core Spec §6.3.4: if s_63 == 1 -> 0101 (bit0=0 -> 0xA); if s_63 == 0 -> 1010 (bit0=1 -> 0x5). */
    return ((sw_air >> 63) & 1ULL) ? 0x0Au : 0x05u;
}

static uint8_t bitrev8(uint8_t v) {
    v = (uint8_t)(((v & 0xF0u) >> 4) | ((v & 0x0Fu) << 4));
    v = (uint8_t)(((v & 0xCCu) >> 2) | ((v & 0x33u) << 2));
    v = (uint8_t)(((v & 0xAAu) >> 1) | ((v & 0x55u) << 1));
    return v;
}

/* Core Spec Vol 2 Part B §7.1.1:
 * g(D) = D^8 + D^7 + D^5 + D^2 + D + 1.
 * Before the 10 header bits are shifted in (LSB first) the register holds the UAP, "the LSB of the UAP goes
 * to the left-most shift register element", which is position 0, and UAP_7 to position 7. Read out from
 * position 7 down. Checked against the sample data of Vol 2 Part G section 4 (test_official_sample_data). */
BR_XCHG_HOT uint8_t br_hec_compute(uint16_t hdr10, uint8_t uap) {
    /* HEC is linear over XOR. Each table is the transmitted HEC of one
     * nonzero nibble with every other input bit zero. The initial UAP is
     * advanced through all ten clocks by the same polynomial. */
    static const uint8_t h0[16] = {0x00, 0x68, 0xd0, 0xb8, 0x6b, 0x03, 0xbb, 0xd3,
                                   0xd6, 0xbe, 0x06, 0x6e, 0xbd, 0xd5, 0x6d, 0x05};
    static const uint8_t h4[16] = {0x00, 0x67, 0xce, 0xa9, 0x57, 0x30, 0x99, 0xfe,
                                   0xae, 0xc9, 0x60, 0x07, 0xf9, 0x9e, 0x37, 0x50};
    static const uint8_t h8[4] = {0x00, 0x97, 0xe5, 0x72};
    static const uint8_t u0[16] = {0x00, 0xae, 0x57, 0xf9, 0xce, 0x60, 0x99, 0x37,
                                   0x67, 0xc9, 0x30, 0x9e, 0xa9, 0x07, 0xfe, 0x50};
    static const uint8_t u4[16] = {0x00, 0xd6, 0x6b, 0xbd, 0xd0, 0x06, 0xbb, 0x6d,
                                   0x68, 0xbe, 0x03, 0xd5, 0xb8, 0x6e, 0xd3, 0x05};
    return h0[hdr10 & 15u] ^ h4[(hdr10 >> 4) & 15u] ^ h8[(hdr10 >> 8) & 3u] ^ u0[uap & 15u] ^ u4[uap >> 4];
}

/* Core Spec Vol 2 Part B §7.2 Figure 7.4:
 * g(D) = D^7 + D^4 + 1.
 * Register [D6..D0] initialized with:
 *   Connection: [D6=1, D5=CLK6, D4=CLK5, D3=CLK4, D2=CLK3, D1=CLK2, D0=CLK1] -> seed = 0x40 | CLK[6:1]
 *   FHS X-mode: [D6=1, D5=1,    D4=X4,   D3=X3,   D2=X2,   D1=X1,   D0=X0]   -> seed = 0x60 | X[4:0]
 * At each bit clock: output whitening bit is D6; feedback D6 inserts into D0 and XORs into D4! */
uint8_t br_whiten_step_bit(uint8_t *lfsr7) {
    uint8_t s = (uint8_t)(*lfsr7 & 0x7Fu);
    uint8_t out = (uint8_t)((s >> 6) & 1u);
    s = (uint8_t)((s << 1) & 0x7Fu);
    if (out) {
        s ^= 0x11u; /* D4 (bit 4) and D0 (bit 0) */
    }
    *lfsr7 = s;
    return out;
}

/* Core Spec Vol 2 Part B §7.1.2:
 * g(D) = D^16 + D^12 + D^5 + 1.
 * "The 8 left-most bits shall be initially loaded with the 8-bit UAP (UAP_0 to the left and UAP_7 to the
 * right)": positions 0..7 hold UAP_0..UAP_7, positions 8..15 are zero. Data shifted in LSB first; the CRC
 * leaves from position 15 down (2 bytes, LSB first on air). Checked against the sample data of Vol 2 Part G
 * section 5. */
#ifndef BR_USE_ROM_CRC16
/* The reflected polynomial processes a byte in its transmission order.
 * Entry i is eight right shifts of i, XORing 0x8408 on each low one. */
static const uint16_t crc16_reflected[256] __attribute__((aligned(64))) = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c,
    0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e, 0x9cc9, 0x8d40,
    0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434,
    0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5, 0x3183, 0x200a, 0x1291, 0x0318,
    0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204,
    0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb, 0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1,
    0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf,
    0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72, 0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
    0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3,
    0x242a, 0x16b1, 0x0738, 0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581,
    0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76,
    0x7cff, 0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
    0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5, 0x2942,
    0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226,
    0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c, 0xc60c, 0xd785, 0xe51e,
    0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
    0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232, 0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1,
    0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf,
    0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9, 0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9,
    0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78,
};

/* Two bytes a step: crc16_reflected is linear over XOR, so after two bytes
 * the CRC is crc16_second[a] ^ crc16_reflected[b], a and b the low and high
 * bytes of (crc ^ the two data bytes); crc16_second[a] =
 * (crc16_reflected[a] >> 8) ^ crc16_reflected[crc16_reflected[a] & 255]. */
static const uint16_t crc16_second[256] __attribute__((aligned(64))) = {
    0x0000, 0x19d8, 0x33b0, 0x2a68, 0x6760, 0x7eb8, 0x54d0, 0x4d08, 0xcec0, 0xd718, 0xfd70, 0xe4a8, 0xa9a0,
    0xb078, 0x9a10, 0x83c8, 0x9591, 0x8c49, 0xa621, 0xbff9, 0xf2f1, 0xeb29, 0xc141, 0xd899, 0x5b51, 0x4289,
    0x68e1, 0x7139, 0x3c31, 0x25e9, 0x0f81, 0x1659, 0x2333, 0x3aeb, 0x1083, 0x095b, 0x4453, 0x5d8b, 0x77e3,
    0x6e3b, 0xedf3, 0xf42b, 0xde43, 0xc79b, 0x8a93, 0x934b, 0xb923, 0xa0fb, 0xb6a2, 0xaf7a, 0x8512, 0x9cca,
    0xd1c2, 0xc81a, 0xe272, 0xfbaa, 0x7862, 0x61ba, 0x4bd2, 0x520a, 0x1f02, 0x06da, 0x2cb2, 0x356a, 0x4666,
    0x5fbe, 0x75d6, 0x6c0e, 0x2106, 0x38de, 0x12b6, 0x0b6e, 0x88a6, 0x917e, 0xbb16, 0xa2ce, 0xefc6, 0xf61e,
    0xdc76, 0xc5ae, 0xd3f7, 0xca2f, 0xe047, 0xf99f, 0xb497, 0xad4f, 0x8727, 0x9eff, 0x1d37, 0x04ef, 0x2e87,
    0x375f, 0x7a57, 0x638f, 0x49e7, 0x503f, 0x6555, 0x7c8d, 0x56e5, 0x4f3d, 0x0235, 0x1bed, 0x3185, 0x285d,
    0xab95, 0xb24d, 0x9825, 0x81fd, 0xccf5, 0xd52d, 0xff45, 0xe69d, 0xf0c4, 0xe91c, 0xc374, 0xdaac, 0x97a4,
    0x8e7c, 0xa414, 0xbdcc, 0x3e04, 0x27dc, 0x0db4, 0x146c, 0x5964, 0x40bc, 0x6ad4, 0x730c, 0x8ccc, 0x9514,
    0xbf7c, 0xa6a4, 0xebac, 0xf274, 0xd81c, 0xc1c4, 0x420c, 0x5bd4, 0x71bc, 0x6864, 0x256c, 0x3cb4, 0x16dc,
    0x0f04, 0x195d, 0x0085, 0x2aed, 0x3335, 0x7e3d, 0x67e5, 0x4d8d, 0x5455, 0xd79d, 0xce45, 0xe42d, 0xfdf5,
    0xb0fd, 0xa925, 0x834d, 0x9a95, 0xafff, 0xb627, 0x9c4f, 0x8597, 0xc89f, 0xd147, 0xfb2f, 0xe2f7, 0x613f,
    0x78e7, 0x528f, 0x4b57, 0x065f, 0x1f87, 0x35ef, 0x2c37, 0x3a6e, 0x23b6, 0x09de, 0x1006, 0x5d0e, 0x44d6,
    0x6ebe, 0x7766, 0xf4ae, 0xed76, 0xc71e, 0xdec6, 0x93ce, 0x8a16, 0xa07e, 0xb9a6, 0xcaaa, 0xd372, 0xf91a,
    0xe0c2, 0xadca, 0xb412, 0x9e7a, 0x87a2, 0x046a, 0x1db2, 0x37da, 0x2e02, 0x630a, 0x7ad2, 0x50ba, 0x4962,
    0x5f3b, 0x46e3, 0x6c8b, 0x7553, 0x385b, 0x2183, 0x0beb, 0x1233, 0x91fb, 0x8823, 0xa24b, 0xbb93, 0xf69b,
    0xef43, 0xc52b, 0xdcf3, 0xe999, 0xf041, 0xda29, 0xc3f1, 0x8ef9, 0x9721, 0xbd49, 0xa491, 0x2759, 0x3e81,
    0x14e9, 0x0d31, 0x4039, 0x59e1, 0x7389, 0x6a51, 0x7c08, 0x65d0, 0x4fb8, 0x5660, 0x1b68, 0x02b0, 0x28d8,
    0x3100, 0xb2c8, 0xab10, 0x8178, 0x98a0, 0xd5a8, 0xcc70, 0xe618, 0xffc0,
};
#endif

/* Eight br_whiten_step_bit calls per entry: the output mask in the low
 * byte and the resulting seven-bit state in the high byte. */
static const uint16_t whitening_step8[128] = {
    0x0000, 0x2240, 0x4420, 0x6660, 0x1990, 0x3bd0, 0x5db0, 0x7ff0, 0x3248, 0x1008, 0x7668, 0x5428, 0x2bd8,
    0x0998, 0x6ff8, 0x4db8, 0x6424, 0x4664, 0x2004, 0x0244, 0x7db4, 0x5ff4, 0x3994, 0x1bd4, 0x566c, 0x742c,
    0x124c, 0x300c, 0x4ffc, 0x6dbc, 0x0bdc, 0x299c, 0x5992, 0x7bd2, 0x1db2, 0x3ff2, 0x4002, 0x6242, 0x0422,
    0x2662, 0x6bda, 0x499a, 0x2ffa, 0x0dba, 0x724a, 0x500a, 0x366a, 0x142a, 0x3db6, 0x1ff6, 0x7996, 0x5bd6,
    0x2426, 0x0666, 0x6006, 0x4246, 0x0ffe, 0x2dbe, 0x4bde, 0x699e, 0x166e, 0x342e, 0x524e, 0x700e, 0x23c9,
    0x0189, 0x67e9, 0x45a9, 0x3a59, 0x1819, 0x7e79, 0x5c39, 0x1181, 0x33c1, 0x55a1, 0x77e1, 0x0811, 0x2a51,
    0x4c31, 0x6e71, 0x47ed, 0x65ad, 0x03cd, 0x218d, 0x5e7d, 0x7c3d, 0x1a5d, 0x381d, 0x75a5, 0x57e5, 0x3185,
    0x13c5, 0x6c35, 0x4e75, 0x2815, 0x0a55, 0x7a5b, 0x581b, 0x3e7b, 0x1c3b, 0x63cb, 0x418b, 0x27eb, 0x05ab,
    0x4813, 0x6a53, 0x0c33, 0x2e73, 0x5183, 0x73c3, 0x15a3, 0x37e3, 0x1e7f, 0x3c3f, 0x5a5f, 0x781f, 0x07ef,
    0x25af, 0x43cf, 0x618f, 0x2c37, 0x0e77, 0x6817, 0x4a57, 0x35a7, 0x17e7, 0x7187, 0x53c7,
};

/* The CRC's two tables (512 bytes each, 64-byte aligned): an application can
 * lock their lines in the data cache while a stream runs; NULL with the ROM's CRC. */
void br_air_crc_tables(const void *tables[2]) {
#ifdef BR_USE_ROM_CRC16
    tables[0] = tables[1] = NULL;
#else
    tables[0] = crc16_reflected;
    tables[1] = crc16_second;
#endif
}

BR_XCHG_HOT uint16_t br_crc16_compute(const uint8_t *data, size_t len_bytes, uint8_t uap) {
    return br_crc16_update((uint16_t)bitrev8(uap) << 8, data, len_bytes);
}

/* The CRC continued over more bytes: br_crc16_update(br_crc16_compute(a, n, uap), b, m) is the CRC of a then
 * b. */
BR_XCHG_HOT uint16_t br_crc16_update(uint16_t seed, const uint8_t *data, size_t len_bytes) {
#ifdef BR_USE_ROM_CRC16
    return (uint16_t)~esp_rom_crc16_le((uint16_t)~seed, data, len_bytes);
#else
    const uint8_t *end = data + (len_bytes & ~(size_t)1u);
    uint32_t crc = seed;
#if defined(__GNUC__) && defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    /* The cached media body is word-aligned. A single load gives two
     * table steps. Byte and halfword tails use the portable path below. */
    if (!((uintptr_t)data & 3u)) {
        for (size_t i = len_bytes / 4; i; --i, data += 4) {
            uint32_t x;
            __builtin_memcpy(&x, __builtin_assume_aligned(data, 4), 4);
            x ^= crc;
            uint32_t y = (x >> 16) ^ crc16_second[x & 255u] ^ crc16_reflected[(x >> 8) & 255u];
            crc = crc16_second[y & 255u] ^ crc16_reflected[y >> 8];
        }
    }
#endif
    for (; data != end; data += 2) {
        uint32_t x = crc ^ data[0] ^ ((uint32_t)data[1] << 8);
        crc = crc16_second[x & 255u] ^ crc16_reflected[x >> 8];
    }
    if (len_bytes & 1u)
        crc = (crc >> 8) ^ crc16_reflected[(crc ^ *data) & 255u];
    return (uint16_t)crc;
#endif
}

void br_whiten_bits(uint8_t *lfsr7, uint8_t *bit_buf_lsb, size_t num_bits) {
    br_whiten_bytes(lfsr7, bit_buf_lsb, num_bits >> 3);
    for (size_t i = num_bits & ~(size_t)7u; i < num_bits; i++) {
        uint8_t w = br_whiten_step_bit(lfsr7);
        if (w) {
            bit_buf_lsb[i >> 3] ^= (uint8_t)(1u << (i & 7u));
        }
    }
}

static const uint8_t whitening_phase[128] = {
    0x00, 0x00, 0x10, 0x1c, 0x20, 0x38, 0x2c, 0x23, 0x30, 0x3f, 0x48, 0x65, 0x3c, 0x3e, 0x33, 0x54,
    0x40, 0x70, 0x4f, 0x0f, 0x58, 0x46, 0x75, 0x5a, 0x4c, 0x21, 0x4e, 0x5b, 0x43, 0x02, 0x64, 0x0a,
    0x50, 0x26, 0x01, 0x61, 0x5f, 0x18, 0x1f, 0x1e, 0x68, 0x0b, 0x56, 0x3d, 0x06, 0x77, 0x6a, 0x57,
    0x5c, 0x09, 0x31, 0x0d, 0x5e, 0x2b, 0x6b, 0x35, 0x53, 0x76, 0x12, 0x39, 0x74, 0x5d, 0x1a, 0x62,
    0x60, 0x7e, 0x36, 0x4a, 0x11, 0x4b, 0x71, 0x79, 0x6f, 0x0c, 0x28, 0x13, 0x2f, 0x55, 0x2e, 0x44,
    0x78, 0x7c, 0x1b, 0x25, 0x66, 0x29, 0x4d, 0x52, 0x16, 0x51, 0x08, 0x0e, 0x7a, 0x2d, 0x67, 0x47,
    0x6c, 0x15, 0x19, 0x42, 0x41, 0x7d, 0x1d, 0x37, 0x6e, 0x3a, 0x3b, 0x69, 0x7b, 0x03, 0x45, 0x34,
    0x63, 0x73, 0x07, 0x04, 0x22, 0x17, 0x49, 0x14, 0x05, 0x32, 0x6d, 0x27, 0x2a, 0x59, 0x72, 0x24,
};
static const uint8_t whitening_masks[127] = {
    0x40, 0xb2, 0xbc, 0xc3, 0x1f, 0x37, 0x4a, 0x5f, 0x85, 0xf6, 0x9c, 0x9a, 0xc1, 0xd6, 0xc5, 0x44,
    0x20, 0x59, 0xde, 0xe1, 0x8f, 0x1b, 0xa5, 0xaf, 0x42, 0x7b, 0x4e, 0xcd, 0x60, 0xeb, 0x62, 0x22,
    0x90, 0x2c, 0xef, 0xf0, 0xc7, 0x8d, 0xd2, 0x57, 0xa1, 0x3d, 0xa7, 0x66, 0xb0, 0x75, 0x31, 0x11,
    0x48, 0x96, 0x77, 0xf8, 0xe3, 0x46, 0xe9, 0xab, 0xd0, 0x9e, 0x53, 0x33, 0xd8, 0xba, 0x98, 0x08,
    0x24, 0xcb, 0x3b, 0xfc, 0x71, 0xa3, 0xf4, 0x55, 0x68, 0xcf, 0xa9, 0x19, 0x6c, 0x5d, 0x4c, 0x04,
    0x92, 0xe5, 0x1d, 0xfe, 0xb8, 0x51, 0xfa, 0x2a, 0xb4, 0xe7, 0xd4, 0x0c, 0xb6, 0x2e, 0x26, 0x02,
    0xc9, 0xf2, 0x0e, 0x7f, 0xdc, 0x28, 0x7d, 0x15, 0xda, 0x73, 0x6a, 0x06, 0x5b, 0x17, 0x13, 0x81,
    0x64, 0x79, 0x87, 0x3f, 0x6e, 0x94, 0xbe, 0x0a, 0xed, 0x39, 0x35, 0x83, 0xad, 0x8b, 0x89,
};
/* Inverse of whitening_phase for the 127 nonzero states. */
static const uint8_t whitening_state[127] = {
    0x01, 0x22, 0x1d, 0x6d, 0x73, 0x78, 0x2c, 0x72, 0x5a, 0x31, 0x1f, 0x29, 0x49, 0x33, 0x5b, 0x13,
    0x02, 0x44, 0x3a, 0x4b, 0x77, 0x61, 0x58, 0x75, 0x25, 0x62, 0x3e, 0x52, 0x03, 0x66, 0x27, 0x26,
    0x04, 0x19, 0x74, 0x07, 0x7f, 0x53, 0x21, 0x7b, 0x4a, 0x55, 0x7c, 0x35, 0x06, 0x5d, 0x4e, 0x4c,
    0x08, 0x32, 0x79, 0x0e, 0x6f, 0x37, 0x42, 0x67, 0x05, 0x3b, 0x69, 0x6a, 0x0c, 0x2b, 0x0d, 0x09,
    0x10, 0x64, 0x63, 0x1c, 0x4f, 0x6e, 0x15, 0x5f, 0x0a, 0x76, 0x43, 0x45, 0x18, 0x56, 0x1a, 0x12,
    0x20, 0x59, 0x57, 0x38, 0x0f, 0x4d, 0x2a, 0x2f, 0x14, 0x7d, 0x17, 0x1b, 0x30, 0x3d, 0x34, 0x24,
    0x40, 0x23, 0x3f, 0x70, 0x1e, 0x0b, 0x54, 0x5e, 0x28, 0x6b, 0x2e, 0x36, 0x60, 0x7a, 0x68, 0x48,
    0x11, 0x46, 0x7e, 0x71, 0x3c, 0x16, 0x39, 0x2d, 0x50, 0x47, 0x5c, 0x6c, 0x51, 0x65, 0x41,
};

BR_PKT_HOT void br_whiten_bytes(uint8_t *lfsr7, uint8_t *bytes, size_t num_bytes) {
    uint8_t s = (uint8_t)(*lfsr7 & 0x7Fu);
    if (num_bytes <= 2) {
        for (size_t i = 0; i < num_bytes; i++) {
            uint16_t step = whitening_step8[s];
            bytes[i] ^= (uint8_t)step;
            s = step >> 8;
        }
        *lfsr7 = s;
        return;
    }
    if (!s) {
        *lfsr7 = 0;
        return;
    }
    size_t phase = whitening_phase[s];
    while (num_bytes) {
        size_t count = sizeof(whitening_masks) - phase;
        if (count > num_bytes)
            count = num_bytes;
        num_bytes -= count;
        const uint8_t *mask = whitening_masks + phase;
        phase += count;
        if (phase == sizeof(whitening_masks))
            phase = 0;
        for (; count >= 4; count -= 4) {
            bytes[0] ^= mask[0];
            bytes[1] ^= mask[1];
            bytes[2] ^= mask[2];
            bytes[3] ^= mask[3];
            bytes += 4;
            mask += 4;
        }
        while (count--)
            *bytes++ ^= *mask++;
    }
    *lfsr7 = whitening_state[phase];
}

void br_fec13_encode18(uint32_t hdr18, uint64_t *out_air54) {
    /* Each six-bit group expands independently to eighteen air bits. */
    static const uint32_t repeat3[64] = {
        0x00000, 0x00007, 0x00038, 0x0003f, 0x001c0, 0x001c7, 0x001f8, 0x001ff, 0x00e00, 0x00e07, 0x00e38,
        0x00e3f, 0x00fc0, 0x00fc7, 0x00ff8, 0x00fff, 0x07000, 0x07007, 0x07038, 0x0703f, 0x071c0, 0x071c7,
        0x071f8, 0x071ff, 0x07e00, 0x07e07, 0x07e38, 0x07e3f, 0x07fc0, 0x07fc7, 0x07ff8, 0x07fff, 0x38000,
        0x38007, 0x38038, 0x3803f, 0x381c0, 0x381c7, 0x381f8, 0x381ff, 0x38e00, 0x38e07, 0x38e38, 0x38e3f,
        0x38fc0, 0x38fc7, 0x38ff8, 0x38fff, 0x3f000, 0x3f007, 0x3f038, 0x3f03f, 0x3f1c0, 0x3f1c7, 0x3f1f8,
        0x3f1ff, 0x3fe00, 0x3fe07, 0x3fe38, 0x3fe3f, 0x3ffc0, 0x3ffc7, 0x3fff8, 0x3ffff,
    };
    *out_air54 = repeat3[hdr18 & 63u] | ((uint64_t)repeat3[(hdr18 >> 6) & 63u] << 18) |
                 ((uint64_t)repeat3[(hdr18 >> 12) & 63u] << 36);
}

BR_XCHG_HOT uint32_t br_fec13_decode54(uint64_t air54, uint8_t *out_bit_flips) {
    /* Each nine-bit index contains three transmitted triples. A lookup
     * supplies their majority bits and counts non-unanimous triples (one
     * correction each). Both halves fit in native 32-bit registers. */
#define TRIPLES(v, bit) v, v + 8, v + 8, v + 8 + bit, v + 8, v + 8 + bit, v + 8 + bit, v + bit
#define TWO_TRIPLES(v)                                                                                       \
    TRIPLES(v, 1), TRIPLES(v + 8, 1), TRIPLES(v + 8, 1), TRIPLES(v + 10, 1), TRIPLES(v + 8, 1),              \
        TRIPLES(v + 10, 1), TRIPLES(v + 10, 1), TRIPLES(v + 2, 1)
    static const uint8_t decoded[512] = {TWO_TRIPLES(0), TWO_TRIPLES(8),  TWO_TRIPLES(8),  TWO_TRIPLES(12),
                                         TWO_TRIPLES(8), TWO_TRIPLES(12), TWO_TRIPLES(12), TWO_TRIPLES(4)};
#undef TWO_TRIPLES
#undef TRIPLES
    uint32_t lo = (uint32_t)air54, hi = (uint32_t)(air54 >> 27);
    unsigned a = decoded[lo & 511], b = decoded[(lo >> 9) & 511], c = decoded[(lo >> 18) & 511];
    unsigned d = decoded[hi & 511], e = decoded[(hi >> 9) & 511], f = decoded[(hi >> 18) & 511];
    if (out_bit_flips)
        *out_bit_flips = ((a & ~7u) + (b & ~7u) + (c & ~7u) + (d & ~7u) + (e & ~7u) + (f & ~7u)) >> 3;
    return (a & 7) | ((b & 7) << 3) | ((c & 7) << 6) | ((d & 7) << 9) | ((e & 7) << 12) | ((f & 7) << 15);
}

/* Core Spec Vol 2 Part B §7.4 (15,10) shortened Hamming FEC:
 * Generator polynomial g(D) = (D + 1)(D^4 + D + 1) = D^5 + D^4 + D^2 + 1 (octal 65).
 * 10 information bits (bit 0 first .. bit 9 last) followed by 5 parity bits (bit 10 .. bit 14). */
/* The (15,10) code is linear. Each group contributes five input
 * bits to parity under the original 0x15 feedback polynomial. */
static const uint8_t fec23_low[32] = {
    0x0,  0xb,  0x16, 0x1d, 0x7,  0xc,  0x11, 0x1a, 0xe,  0x5,  0x18, 0x13, 0x9,  0x2,  0x1f, 0x14,
    0x1c, 0x17, 0xa,  0x1,  0x1b, 0x10, 0xd,  0x6,  0x12, 0x19, 0x4,  0xf,  0x15, 0x1e, 0x3,  0x8,
};
static const uint8_t fec23_high[32] = {
    0x0,  0x13, 0xd,  0x1e, 0x1a, 0x9,  0x17, 0x4,  0x1f, 0xc,  0x12, 0x1,  0x5,  0x16, 0x8,  0x1b,
    0x15, 0x6,  0x18, 0xb,  0xf,  0x1c, 0x2,  0x11, 0xa,  0x19, 0x7,  0x14, 0x10, 0x3,  0x1d, 0xe,
};
static uint8_t fec23_parity5(uint16_t info10) {
    return fec23_low[info10 & 31u] ^ fec23_high[(info10 >> 5) & 31u];
}

uint16_t br_fec23_encode_block10(uint16_t info10) {
    info10 &= 0x03FFu;
    uint8_t p5 = fec23_parity5(info10);
    return (uint16_t)(info10 | ((uint16_t)p5 << 10));
}

uint16_t br_fec23_decode_block15(uint16_t code15, bool *corrected) {
    /* Bit ten marks a corrected parity bit; only the low ten change data. */
    static const uint16_t correction[32] = {
        0x0,   0x400, 0x400, 0x0,  0x400, 0x0,   0x0, 0x4, 0x400, 0x0, 0x0,  0x1, 0x0,  0x40, 0x8, 0x0,
        0x400, 0x0,   0x0,   0x20, 0x0,   0x200, 0x2, 0x0, 0x0,   0x0, 0x80, 0x0, 0x10, 0x0,  0x0, 0x100,
    };
    uint16_t info = code15 & 1023u;
    uint8_t syndrome = fec23_parity5(info) ^ ((code15 >> 10) & 31u);
    uint16_t mask = correction[syndrome];
    if (corrected)
        *corrected = mask != 0;
    return info ^ (mask & 1023u);
}

static inline void bitstream_append_bits(uint8_t *buf, size_t *bit_pos, uint64_t val, uint8_t nbits) {
    size_t pos = *bit_pos;
    *bit_pos += nbits;
    while (nbits) {
        unsigned shift = pos & 7u;
        unsigned take = 8u - shift;
        if (take > nbits)
            take = nbits;
        unsigned mask = (1u << take) - 1u;
        buf[pos >> 3] |= (uint8_t)(((unsigned)val & mask) << shift);
        val >>= take;
        pos += take;
        nbits -= take;
    }
}

/* Whole bytes into a zeroed bit stream at any bit position: each byte lands in at most two bytes of the
 * stream. */
static void bitstream_append_bytes(uint8_t *buf, size_t *bit_pos, const uint8_t *bytes, size_t num_bytes) {
    if (num_bytes == 0u) {
        return; /* an ID packet has nothing after its sync word, and no buffer to copy nothing from */
    }
    size_t p = *bit_pos;
    const uint8_t shift = (uint8_t)(p & 7u);
    uint8_t *out = &buf[p >> 3];
    if (shift == 0u) {
        memcpy(out, bytes, num_bytes);
    } else {
        for (size_t i = 0; i < num_bytes; i++) {
            out[i] = (uint8_t)(out[i] | (uint8_t)(bytes[i] << shift));
            out[i + 1u] = (uint8_t)(bytes[i] >> (8u - shift));
        }
    }
    *bit_pos = p + num_bytes * 8u;
}

/* The first `num_bits` bits of `bits` (bit i of the stream is bit i & 7 of byte i >> 3). */
static void bitstream_append_stream(uint8_t *buf, size_t *bit_pos, const uint8_t *bits, size_t num_bits) {
    bitstream_append_bytes(buf, bit_pos, bits, num_bits >> 3);
    if ((num_bits & 7u) != 0u) {
        const uint8_t last = (uint8_t)(bits[num_bits >> 3] & (uint8_t)((1u << (num_bits & 7u)) - 1u));
        bitstream_append_bits(buf, bit_pos, last, (uint8_t)(num_bits & 7u));
    }
}

static inline uint64_t bitstream_read_bits(const uint8_t *buf, size_t total_bits, int64_t bit_pos,
                                           uint8_t nbits) {
    uint64_t value = 0;
    unsigned written = 0;
    if (bit_pos < 0) {
        if (bit_pos <= -(int64_t)nbits)
            return 0;
        written = (unsigned)-bit_pos;
        bit_pos = 0;
    }
    size_t pos = (size_t)bit_pos;
    while (written < nbits && pos < total_bits) {
        unsigned shift = pos & 7u;
        unsigned take = 8u - shift;
        if (take > nbits - written)
            take = nbits - written;
        if (take > total_bits - pos)
            take = (unsigned)(total_bits - pos);
        unsigned bits = (buf[pos >> 3] >> shift) & ((1u << take) - 1u);
        value |= (uint64_t)bits << written;
        written += take;
        pos += take;
    }
    return value;
}

/* The caller has checked that the whole field is present. Read a second
 * byte only when the requested bits actually cross its boundary. */
static void copy_air_field(uint8_t *dst, const uint8_t *src, size_t pos, size_t count) {
    unsigned shift = pos & 7u;
    src += pos >> 3;
    while (count) {
        unsigned take = count < 8u ? (unsigned)count : 8u;
        unsigned byte = *src++ >> shift;
        if (shift + take > 8u)
            byte |= (unsigned)*src << (8u - shift);
        *dst++ = (uint8_t)(byte & ((1u << take) - 1u));
        count -= take;
    }
}

static void append_fec23_blocks(uint8_t *out_bits_packed, size_t *out_pos, const uint8_t *in_bytes,
                                size_t total_in_bits, size_t nblocks) {
    for (size_t blk = 0; blk < nblocks; blk++) {
        uint16_t info10 = (uint16_t)bitstream_read_bits(in_bytes, total_in_bits, (int64_t)(blk * 10u), 10u);
        uint16_t code15 = br_fec23_encode_block10(info10);
        bitstream_append_bits(out_bits_packed, out_pos, code15, 15u);
    }
}

size_t br_fec23_encode_bytes(const uint8_t *in_bytes, size_t in_len, uint8_t *out_bits_packed,
                             size_t out_cap) {
    size_t total_in_bits = in_len * 8u;
    size_t nblocks = (total_in_bits + 9u) / 10u;
    size_t total_out_bits = nblocks * 15u;
    size_t out_bytes = (total_out_bits + 7u) / 8u;
    if (out_bytes > out_cap) {
        return 0;
    }
    memset(out_bits_packed, 0, out_bytes);
    size_t out_pos = 0;
    append_fec23_blocks(out_bits_packed, &out_pos, in_bytes, total_in_bits, nblocks);
    return total_out_bits;
}

static size_t decode_fec_field(const uint8_t *in_bits_packed, size_t bit_offset, size_t num_blocks15,
                               uint8_t *out_bytes, size_t out_cap, uint16_t *out_corrections) {
    size_t total_info_bits = num_blocks15 * 10u;
    size_t req_bytes = (total_info_bits + 7u) / 8u;
    if (req_bytes > out_cap) {
        return 0;
    }
    unsigned packed = 0, pending = 0;
    uint8_t *dst = out_bytes;
    uint16_t fixes = 0;
    for (size_t blk = 0; blk < num_blocks15; blk++) {
        const uint8_t *src = in_bits_packed + (bit_offset >> 3);
        unsigned shift = bit_offset & 7u;
        unsigned bits = src[0] | (unsigned)src[1] << 8;
        if (shift > 1)
            bits |= (unsigned)src[2] << 16;
        uint16_t code15 = (uint16_t)(bits >> shift);
        bit_offset += 15;
        bool fixed = false;
        uint16_t info10 = br_fec23_decode_block15(code15, &fixed);
        if (fixed) {
            fixes++;
        }
        packed |= (unsigned)info10 << pending;
        *dst++ = (uint8_t)packed;
        packed >>= 8;
        pending += 2;
        if (pending == 8) {
            *dst++ = (uint8_t)packed;
            packed = pending = 0;
        }
    }
    if (pending)
        *dst = (uint8_t)packed;
    if (out_corrections) {
        *out_corrections = fixes;
    }
    return total_info_bits / 8u;
}

size_t br_fec23_decode_bytes(const uint8_t *in_bits_packed, size_t num_blocks15, uint8_t *out_bytes,
                             size_t out_cap, uint16_t *out_corrections) {
    return decode_fec_field(in_bits_packed, 0, num_blocks15, out_bytes, out_cap, out_corrections);
}

/* Pack arbitrary air bitstream (starting immediately after preamble) into C6 Mode-0 TX descriptor. */
static bool pack_c6_tx_request(uint64_t sw_air, const uint8_t *post_sw_bits, size_t post_sw_nbits,
                               uint8_t chan_1mhz, uint32_t anchor_us, br_tx_mode_t mode,
                               br_radio_tx_req_t *out_tx) {
    memset(out_tx, 0, sizeof(*out_tx));
    out_tx->anchor_us = anchor_us;
    out_tx->chan_1mhz = chan_1mhz;

    if (mode == BR_TX_MODE_DIRECT_AA && post_sw_nbits == 0u) {
        /* Note: Direct-AA requires at least 16 bits after Byte 5 (TXD_LEN) because Byte 4 is TXD_HDR
         * and Byte 5 is TXD_LEN! For 68-bit ID packets (only 64b syncword, 0 post_sw_bits), TXD_LEN would
         * equal sw_air[47:40] (e.g. 44 B), transmitting 44 garbage bytes after ID!
         * Therefore 68-bit ID packets ALWAYS use TX_MODE_IN_PAYLOAD, which transmits exact 68-bit ID! */
        mode = BR_TX_MODE_IN_PAYLOAD;
    }

    if (mode == BR_TX_MODE_DIRECT_AA) {
        /* C6 sends: 8b BLE preamble + 32b AA (sw[31:0]) + 8b TXD_HDR (sw[39:32]) + 8b TXD_LEN (MUST match
         * sw[47:40]!). Only usable if post_sw_nbits fits exact sw[47:40], so fall back automatically to
         * IN_PAYLOAD whenever total air length != sw[47:40]. */
        size_t rem_bits = 16u + post_sw_nbits; /* sw[63:48] + post_sw */
        size_t rem_bytes = (rem_bits + 7u) / 8u;
        uint8_t sw_b5 = (uint8_t)((sw_air >> 40) & 0xFFu);
        if (rem_bytes == sw_b5 && rem_bytes <= BR_RAW_BUF_MAX) {
            out_tx->lead_us = 4u; /* 8b BLE preamble vs 4b BR preamble */
            out_tx->access_addr = (uint32_t)(sw_air & 0xFFFFFFFFULL);
            out_tx->tx_hdr = (uint8_t)((sw_air >> 32) & 0xFFu);
            out_tx->tx_len = sw_b5;
            size_t bpos = 0;
            bitstream_append_bits(out_tx->tx_payload, &bpos, sw_air >> 48, 16u);
            bitstream_append_stream(out_tx->tx_payload, &bpos, post_sw_bits, post_sw_nbits);
            out_tx->duration_us = (uint16_t)(8u + 32u + 16u + rem_bytes * 8u + 24u);
            return true;
        }
    }

    /* Universal TX_MODE_IN_PAYLOAD:
     * C6 sends at (anchor_us - 64 us):
     *   8b BLE preamble (0xAA since AA[0]=1)  [8 us]
     *   32b AA = 0x55555555                   [32 us]
     *   8b TXD_HDR = 0x55                     [8 us]
     *   8b TXD_LEN = total_payload_bytes      [8 us]
     *   8b TXD_PAYLOAD[0] = 0x55 (if s0=1) or 0xAA (if s0=0) -> last 4 bits ARE the exact BR 4-bit preamble!
     * [8 us] Total pre-SyncWord carrier warm-up = 8 + 32 + 8 + 8 + 8 = 64 us -> s_0 lands at exact anchor_us
     * + 4 us (matching native BR 4-us preamble + s_0 timing to the microsecond!). */
    size_t total_bits = 8u + 64u + post_sw_nbits;
    size_t total_bytes = (total_bits + 7u) / 8u;
    if (total_bytes > BR_RAW_BUF_MAX) {
        return false;
    }
    out_tx->lead_us = 60u; /* 60 us + 4 us BR preamble = 64 us before s_0! */
    out_tx->access_addr = 0x55555555u;
    out_tx->tx_hdr = 0x55u;
    out_tx->tx_len = (uint8_t)total_bytes;

    size_t bpos = 0;
    uint8_t pre_byte = (sw_air & 1ULL) ? 0x55u : 0xAAu;
    bitstream_append_bits(out_tx->tx_payload, &bpos, pre_byte, 8u);
    bitstream_append_bits(out_tx->tx_payload, &bpos, sw_air, 64u);
    bitstream_append_stream(out_tx->tx_payload, &bpos, post_sw_bits, post_sw_nbits);
    out_tx->duration_us = (uint16_t)(56u + total_bytes * 8u + 24u);
    return true;
}

#define BLE_CRC24_POLY 0x00065Bu /* x^10 + x^9 + x^6 + x^4 + x^3 + x + 1 below x^24 */

uint32_t br_air_ble_crc24(uint32_t preset, const uint8_t *pdu, size_t len) {
    uint32_t reg = preset & 0x00FFFFFFu;
    for (size_t i = 0; i < len; i++) {
        for (uint8_t bit = 0; bit < 8u; bit++) {
            const uint32_t top = (reg >> 23) & 1u;
            reg = (reg << 1) & 0x00FFFFFFu;
            if (top != (((uint32_t)pdu[i] >> bit) & 1u)) {
                reg ^= BLE_CRC24_POLY;
            }
        }
    }
    return reg;
}

uint32_t br_air_ble_crc24_preset(uint32_t wanted, const uint8_t *pdu, size_t len) {
    /* The steps of br_air_ble_crc24 backwards. A step leaves bit 0 set exactly when it applied the polynomial
     * (the shift clears it, the polynomial has it), and it applied it when the bit shifted out differed from
     * the data bit. */
    uint32_t reg = wanted & 0x00FFFFFFu;
    for (size_t i = len; i-- > 0u;) {
        for (uint8_t bit = 8u; bit-- > 0u;) {
            const uint32_t applied = reg & 1u;
            if (applied != 0u) {
                reg ^= BLE_CRC24_POLY;
            }
            const uint32_t top = (((uint32_t)pdu[i] >> bit) & 1u) ^ applied;
            reg = (reg >> 1) | (top << 23);
        }
    }
    return reg;
}

void br_air_build_id_tx(uint64_t sw_air, uint8_t chan_1mhz, uint32_t anchor_us, br_tx_mode_t mode,
                        bool ends_with_sync, br_radio_tx_req_t *out_tx) {
    if (!ends_with_sync) {
        (void)pack_c6_tx_request(sw_air, NULL, 0u, chan_1mhz, anchor_us, mode, out_tx);
        return;
    }
    /* As TX_MODE_IN_PAYLOAD up to sync word bit 39; bits 40..63 leave as the modem's CRC, first sent bit =
     * register bit 23. Nothing follows the sync word. */
    memset(out_tx, 0, sizeof(*out_tx));
    out_tx->anchor_us = anchor_us;
    out_tx->chan_1mhz = chan_1mhz;
    out_tx->lead_us = 60u;
    out_tx->access_addr = 0x55555555u;
    out_tx->tx_hdr = 0x55u;
    out_tx->tx_len = 6u;
    out_tx->tx_payload[0] = (sw_air & 1ULL) ? 0x55u : 0xAAu;
    for (uint8_t i = 0; i < 5u; i++) {
        out_tx->tx_payload[1u + i] = (uint8_t)(sw_air >> (8u * i));
    }
    uint32_t wanted = 0u;
    for (uint8_t i = 0; i < 24u; i++) {
        wanted |= (uint32_t)((sw_air >> (40u + i)) & 1ULL) << (23u - i);
    }
    uint8_t pdu[8];
    pdu[0] = out_tx->tx_hdr;
    pdu[1] = out_tx->tx_len;
    memcpy(&pdu[2], out_tx->tx_payload, 6u);
    out_tx->crc_preset = br_air_ble_crc24_preset(wanted, pdu, sizeof(pdu));
    out_tx->crc_preset_set = true;
    out_tx->duration_us = (uint16_t)(56u + 6u * 8u + 24u);
}

/* Uncoded ACL data starts two bits into the last header byte. Fold
 * whitening and that shift into one pass. Each nonzero LFSR state is
 * one phase of the same 127-byte cycle (eight steps per input byte). */
static void pack_uncoded_payload(uint8_t *dst, const uint8_t *src, size_t len, uint8_t seed) {
    uint32_t carry = *dst;
    size_t pos = whitening_phase[seed];
    while (len) {
        size_t count = sizeof(whitening_masks) - pos;
        if (count > len)
            count = len;
        len -= count;
        const uint8_t *mask = whitening_masks + pos;
        pos = 0;
        if (seed) {
            while (count >= 4) {
                unsigned a = src[0] ^ mask[0];
                unsigned b = src[1] ^ mask[1];
                unsigned c = src[2] ^ mask[2];
                unsigned d = src[3] ^ mask[3];
                dst[0] = (uint8_t)((a << 2) | carry);
                dst[1] = (uint8_t)((b << 2) | (a >> 6));
                dst[2] = (uint8_t)((c << 2) | (b >> 6));
                dst[3] = (uint8_t)((d << 2) | (c >> 6));
                carry = d >> 6;
                src += 4;
                dst += 4;
                mask += 4;
                count -= 4;
            }
        }
        while (count--) {
            unsigned byte = *src++ ^ (seed ? *mask++ : 0);
            *dst++ = (uint8_t)((byte << 2) | carry);
            carry = byte >> 6;
        }
    }
    *dst = (uint8_t)carry;
}

BR_PKT_HOT bool br_air_build_packet_tx(uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7,
                                       const br_pkt_hdr_t *hdr, const uint8_t *body, uint16_t body_len,
                                       br_payload_cipher_fn cipher_fn, void *cipher_ctx, uint8_t chan_1mhz,
                                       uint32_t anchor_us, br_tx_mode_t mode, br_radio_tx_req_t *out_tx) {
    return br_air_build_packet_tx_crc(sw_air, uap, whiten_seed7, hdr, body, body_len, NULL, cipher_fn,
                                      cipher_ctx, chan_1mhz, anchor_us, mode, out_tx);
}

static const uint32_t whitening_header[128];

BR_XCHG_HOT void br_air_payload_whitening(uint8_t whiten_seed7, uint8_t *bytes, size_t len) {
    uint8_t lfsr = (uint8_t)(whitening_header[whiten_seed7 & 127u] >> 24);
    br_whiten_bytes(&lfsr, bytes, len);
}

/* The cycle is 127 bytes long. Advancing 32 words advances one byte
 * modulo 127, so a single table covers every phase. The 59 trailing
 * words let any starting index supply 60 consecutive payload words
 * (240 bytes: a DH5 media payload of BR_RAW_DH5_BYTES with its header,
 * CRC and the key stream's spare bytes). */
enum { WHITEN_WORDS = 127 + 59 };
/* whitening_masks packed four bytes a word, word w = bytes 4w..4w+3 modulo 127, made on the host:
 * a constant table, so no internal RAM (it was 692 B of .bss filled at the first use). */
static const uint32_t whitening_words[WHITEN_WORDS] = {
    0xc3bcb240u, 0x5f4a371fu, 0x9a9cf685u, 0x44c5d6c1u, 0xe1de5920u, 0xafa51b8fu, 0xcd4e7b42u, 0x2262eb60u,
    0xf0ef2c90u, 0x57d28dc7u, 0x66a73da1u, 0x113175b0u, 0xf8779648u, 0xabe946e3u, 0x33539ed0u, 0x0898bad8u,
    0xfc3bcb24u, 0x55f4a371u, 0x19a9cf68u, 0x044c5d6cu, 0xfe1de592u, 0x2afa51b8u, 0x0cd4e7b4u, 0x02262eb6u,
    0x7f0ef2c9u, 0x157d28dcu, 0x066a73dau, 0x8113175bu, 0x3f877964u, 0x0abe946eu, 0x833539edu, 0x40898badu,
    0x1fc3bcb2u, 0x855f4a37u, 0xc19a9cf6u, 0x2044c5d6u, 0x8fe1de59u, 0x42afa51bu, 0x60cd4e7bu, 0x902262ebu,
    0xc7f0ef2cu, 0xa157d28du, 0xb066a73du, 0x48113175u, 0xe3f87796u, 0xd0abe946u, 0xd833539eu, 0x240898bau,
    0x71fc3bcbu, 0x6855f4a3u, 0x6c19a9cfu, 0x92044c5du, 0xb8fe1de5u, 0xb42afa51u, 0xb60cd4e7u, 0xc902262eu,
    0xdc7f0ef2u, 0xda157d28u, 0x5b066a73u, 0x64811317u, 0x6e3f8779u, 0xed0abe94u, 0xad833539u, 0xb240898bu,
    0x371fc3bcu, 0xf6855f4au, 0xd6c19a9cu, 0x592044c5u, 0x1b8fe1deu, 0x7b42afa5u, 0xeb60cd4eu, 0x2c902262u,
    0x8dc7f0efu, 0x3da157d2u, 0x75b066a7u, 0x96481131u, 0x46e3f877u, 0x9ed0abe9u, 0xbad83353u, 0xcb240898u,
    0xa371fc3bu, 0xcf6855f4u, 0x5d6c19a9u, 0xe592044cu, 0x51b8fe1du, 0xe7b42afau, 0x2eb60cd4u, 0xf2c90226u,
    0x28dc7f0eu, 0x73da157du, 0x175b066au, 0x79648113u, 0x946e3f87u, 0x39ed0abeu, 0x8bad8335u, 0xbcb24089u,
    0x4a371fc3u, 0x9cf6855fu, 0xc5d6c19au, 0xde592044u, 0xa51b8fe1u, 0x4e7b42afu, 0x62eb60cdu, 0xef2c9022u,
    0xd28dc7f0u, 0xa73da157u, 0x3175b066u, 0x77964811u, 0xe946e3f8u, 0x539ed0abu, 0x98bad833u, 0x3bcb2408u,
    0xf4a371fcu, 0xa9cf6855u, 0x4c5d6c19u, 0x1de59204u, 0xfa51b8feu, 0xd4e7b42au, 0x262eb60cu, 0x0ef2c902u,
    0x7d28dc7fu, 0x6a73da15u, 0x13175b06u, 0x87796481u, 0xbe946e3fu, 0x3539ed0au, 0x898bad83u, 0xc3bcb240u,
    0x5f4a371fu, 0x9a9cf685u, 0x44c5d6c1u, 0xe1de5920u, 0xafa51b8fu, 0xcd4e7b42u, 0x2262eb60u, 0xf0ef2c90u,
    0x57d28dc7u, 0x66a73da1u, 0x113175b0u, 0xf8779648u, 0xabe946e3u, 0x33539ed0u, 0x0898bad8u, 0xfc3bcb24u,
    0x55f4a371u, 0x19a9cf68u, 0x044c5d6cu, 0xfe1de592u, 0x2afa51b8u, 0x0cd4e7b4u, 0x02262eb6u, 0x7f0ef2c9u,
    0x157d28dcu, 0x066a73dau, 0x8113175bu, 0x3f877964u, 0x0abe946eu, 0x833539edu, 0x40898badu, 0x1fc3bcb2u,
    0x855f4a37u, 0xc19a9cf6u, 0x2044c5d6u, 0x8fe1de59u, 0x42afa51bu, 0x60cd4e7bu, 0x902262ebu, 0xc7f0ef2cu,
    0xa157d28du, 0xb066a73du, 0x48113175u, 0xe3f87796u, 0xd0abe946u, 0xd833539eu, 0x240898bau, 0x71fc3bcbu,
    0x6855f4a3u, 0x6c19a9cfu, 0x92044c5du, 0xb8fe1de5u, 0xb42afa51u, 0xb60cd4e7u, 0xc902262eu, 0xdc7f0ef2u,
    0xda157d28u, 0x5b066a73u,
};
const uint32_t *br_air_payload_whitening_words(uint8_t whiten_seed7) {
    const uint8_t s = (uint8_t)(whitening_header[whiten_seed7 & 127u] >> 24) & 0x7Fu;
    if (!s)
        return NULL;
    return &whitening_words[(32u * whitening_phase[s]) % 127u];
}

/* Only a marker for encode_crc_body; never called on a coded payload. */
void br_cipher_prewhitened(void *keystream, uint8_t *bytes, size_t len) {
    (void)keystream;
    (void)bytes;
    (void)len;
}

/* The payload and CRC XOR a key stream that already carries the whitening, shifted two bits into dst (whose
 * low two bits hold the header's end): a word at a time where body, stream and dst allow. */
static void pack_prewhitened(uint8_t *dst, const uint8_t *body, size_t body_len, uint16_t crc,
                             const uint8_t *ks) {
    uint32_t carry = *dst;
    size_t i = 0;
    if (!(((uintptr_t)body | (uintptr_t)ks) & 3u) && !((uintptr_t)dst & 1u)) {
        for (; i + 4u <= body_len; i += 4u) {
            const uint32_t w = *(const uint32_t *)(body + i) ^ *(const uint32_t *)(ks + i);
            const uint32_t o = (w << 2) | carry;
            carry = w >> 30;
            ((uint16_t *)(dst + i))[0] = (uint16_t)o;
            ((uint16_t *)(dst + i))[1] = (uint16_t)(o >> 16);
        }
    }
    for (; i < body_len + 2u; i++) {
        const unsigned plain = i < body_len ? body[i] : (i == body_len ? (crc & 255u) : (crc >> 8));
        const unsigned byte = plain ^ ks[i];
        dst[i] = (uint8_t)((byte << 2) | carry);
        carry = byte >> 6;
    }
    dst[body_len + 2u] = (uint8_t)carry;
}

static __attribute__((noinline)) size_t encode_crc_body(uint8_t *dst, uint8_t type, uint8_t lfsr, uint8_t uap,
                                                        const uint8_t *body, uint16_t body_len,
                                                        const uint16_t *prepared_crc,
                                                        br_payload_cipher_fn cipher_fn, void *cipher_ctx) {
    if (body_len > 240u || (body_len && !body))
        return 0;
    if (cipher_fn == br_cipher_prewhitened) {
        size_t length = (size_t)body_len + 2u;
        if (!cipher_ctx || br_pkt_uses_fec23(type) || 58u + length * 8u + 72u > BR_RAW_BUF_MAX * 8u)
            return 0;
        uint16_t crc = prepared_crc ? *prepared_crc : br_crc16_compute(body, body_len, uap);
        pack_prewhitened(dst + 7, body, body_len, crc, cipher_ctx);
        return 58u + length * 8u;
    }
    uint8_t payload[244];
    if (body_len)
        memcpy(payload, body, body_len);
    uint16_t crc = prepared_crc ? *prepared_crc : br_crc16_compute(payload, body_len, uap);
    payload[body_len] = (uint8_t)crc;
    payload[body_len + 1u] = (uint8_t)(crc >> 8);
    size_t length = (size_t)body_len + 2u;
    if (cipher_fn)
        cipher_fn(cipher_ctx, payload, length);
    if (br_pkt_uses_fec23(type)) {
        br_whiten_bytes(&lfsr, payload, length);
        size_t blocks = (length * 8u + 9u) / 10u;
        size_t end = 58u + blocks * 15u;
        if (end + 72u > BR_RAW_BUF_MAX * 8u)
            return 0;
        /* The partial byte at bit 58 already holds the header. */
        memset(dst + 8, 0, (end + 7u) / 8u - 8u);
        size_t pos = 58;
        append_fec23_blocks(dst, &pos, payload, length * 8u, blocks);
        return pos;
    }
    if (58u + length * 8u + 72u > BR_RAW_BUF_MAX * 8u)
        return 0;
    pack_uncoded_payload(dst + 7, payload, length, lfsr);
    return 58u + length * 8u;
}

/* Eighteen br_whiten_step_bit steps: header XOR mask in bits 0..17,
 * payload starting state in the high byte. TX and RX use the same XOR. */
static const uint32_t whitening_header[128] = {
    0x00000000u, 0x7400b240u, 0x79025920u, 0x0d02eb60u, 0x63032c90u, 0x17039ed0u, 0x1a0175b0u, 0x6e01c7f0u,
    0x57039648u, 0x23032408u, 0x2e01cf68u, 0x5a017d28u, 0x3400bad8u, 0x40000898u, 0x4d02e3f8u, 0x390251b8u,
    0x3f03cb24u, 0x4b037964u, 0x46019204u, 0x32012044u, 0x5c00e7b4u, 0x280055f4u, 0x2502be94u, 0x51020cd4u,
    0x68005d6cu, 0x1c00ef2cu, 0x1102044cu, 0x6502b60cu, 0x0b0371fcu, 0x7f03c3bcu, 0x720128dcu, 0x06019a9cu,
    0x7e01e592u, 0x0a0157d2u, 0x0703bcb2u, 0x73030ef2u, 0x1d02c902u, 0x69027b42u, 0x64009022u, 0x10002262u,
    0x290273dau, 0x5d02c19au, 0x50002afau, 0x240098bau, 0x4a015f4au, 0x3e01ed0au, 0x3303066au, 0x4703b42au,
    0x41022eb6u, 0x35029cf6u, 0x38007796u, 0x4c00c5d6u, 0x22010226u, 0x5601b066u, 0x5b035b06u, 0x2f03e946u,
    0x1601b8feu, 0x62010abeu, 0x6f03e1deu, 0x1b03539eu, 0x7502946eu, 0x0102262eu, 0x0c00cd4eu, 0x78007f0eu,
    0x6d02f2c9u, 0x19024089u, 0x1400abe9u, 0x600019a9u, 0x0e01de59u, 0x7a016c19u, 0x77038779u, 0x03033539u,
    0x3a016481u, 0x4e01d6c1u, 0x43033da1u, 0x37038fe1u, 0x59024811u, 0x2d02fa51u, 0x20001131u, 0x5400a371u,
    0x520139edu, 0x26018badu, 0x2b0360cdu, 0x5f03d28du, 0x3102157du, 0x4502a73du, 0x48004c5du, 0x3c00fe1du,
    0x0502afa5u, 0x71021de5u, 0x7c00f685u, 0x080044c5u, 0x66018335u, 0x12013175u, 0x1f03da15u, 0x6b036855u,
    0x1303175bu, 0x6703a51bu, 0x6a014e7bu, 0x1e01fc3bu, 0x70003bcbu, 0x0400898bu, 0x090262ebu, 0x7d02d0abu,
    0x44008113u, 0x30003353u, 0x3d02d833u, 0x49026a73u, 0x2703ad83u, 0x53031fc3u, 0x5e01f4a3u, 0x2a0146e3u,
    0x2c00dc7fu, 0x58006e3fu, 0x5502855fu, 0x2102371fu, 0x4f03f0efu, 0x3b0342afu, 0x3601a9cfu, 0x42011b8fu,
    0x7b034a37u, 0x0f03f877u, 0x02011317u, 0x7601a157u, 0x180066a7u, 0x6c00d4e7u, 0x61023f87u, 0x15028dc7u,
};

static size_t packet_bits(uint8_t *post_sw, uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7,
                          const br_pkt_hdr_t *hdr, const uint8_t *body, uint16_t body_len,
                          const uint16_t *prepared_crc, br_payload_cipher_fn cipher_fn, void *cipher_ctx) {
    /* Step 1: 10-bit header + 8-bit HEC */
    uint16_t h10 = br_pkt_hdr_pack10(hdr);
    uint8_t hec8 = br_hec_compute(h10, uap);
    uint32_t hdr18 = (uint32_t)h10 | ((uint32_t)hec8 << 10);

    /* Step 2: Whiten 18-bit header using continuous LFSR */
    uint32_t pattern = whitening_header[whiten_seed7 & 127u];
    uint8_t lfsr = (uint8_t)(pattern >> 24);
    uint32_t wh_hdr18 = hdr18 ^ (pattern & 0x3ffffu);

    /* Step 3: 1/3 FEC encode header -> 54 air bits */
    uint64_t air_hdr54 = 0;
    br_fec13_encode18(wh_hdr18, &air_hdr54);

    /* Trailer and repeated header occupy 58 bits. Payload starts at bit
     * two of the final byte, whose remaining bits are initially zero. */
    uint64_t prefix = (air_hdr54 << 4) | br_trailer4(sw_air);
    for (unsigned i = 0; i < 8; i++)
        post_sw[i] = (uint8_t)(prefix >> (8u * i));

    return br_pkt_has_crc(hdr->type) ? encode_crc_body(post_sw, hdr->type, lfsr, uap, body, body_len,
                                                       prepared_crc, cipher_fn, cipher_ctx)
                                     : 58u;
}

static inline uint64_t tx_prefix_bits(uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7,
                                      const br_pkt_hdr_t *hdr) {
    uint16_t h10 = br_pkt_hdr_pack10(hdr);
    uint32_t hdr18 = (uint32_t)h10 | ((uint32_t)br_hec_compute(h10, uap) << 10);
    uint64_t air_hdr54 = 0;
    br_fec13_encode18(hdr18 ^ (whitening_header[whiten_seed7 & 127u] & 0x3ffffu), &air_hdr54);
    return (air_hdr54 << 4) | br_trailer4(sw_air);
}

BR_XCHG_HOT void br_air_tx_prefix(uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7, const br_pkt_hdr_t *hdr,
                                  uint8_t out[8]) {
    uint64_t prefix = tx_prefix_bits(sw_air, uap, whiten_seed7, hdr);
    for (unsigned i = 0; i < 8; i++)
        out[i] = (uint8_t)(prefix >> (8u * i));
}

/* The controller supplies six bytes from its descriptor. The next three
 * sync bytes plus the 58-bit header leave an 18-bit carry after two words.
 * Feed each aligned plaintext/keystream pair straight into the next word.
 * Keep the tail byte-exact even when the fragment ends on a word boundary. */
BR_XCHG_HOT unsigned br_air_write_media(uint64_t sw, uint8_t uap, uint8_t seed, const br_pkt_hdr_t *hdr,
                                        const uint8_t *body, unsigned len, uint16_t crc,
                                        const uint8_t *stream, uint8_t head[6], volatile uint8_t *dst) {
    if (!((hdr->type == BR_PKT_DH3 && len <= BR_MAX_DH3_BYTES + 2u) ||
          (hdr->type == BR_PKT_DH5 && len <= BR_RAW_DH5_BYTES + 2u)) ||
        len < 2 || (((uintptr_t)dst | (uintptr_t)body | (uintptr_t)stream) & 3u))
        return 0;
    head[0] = (sw & 1u) ? 0x55u : 0xaau;
    for (unsigned i = 0; i < 5; ++i)
        head[i + 1] = (uint8_t)(sw >> (8 * i));
    uint64_t prefix = tx_prefix_bits(sw, uap, seed, hdr);
    volatile uint32_t *words = (volatile uint32_t *)dst;
    *words++ = (uint32_t)(sw >> 40) | ((uint32_t)prefix << 24);
    *words++ = (uint32_t)(prefix >> 8);
    uint32_t carry = (uint32_t)(prefix >> 40);
    unsigned i = 0;
    for (; i + 4 <= len; i += 4) {
        uint32_t data, key;
        __builtin_memcpy(&data, __builtin_assume_aligned(body + i, 4), 4);
        __builtin_memcpy(&key, __builtin_assume_aligned(stream + i, 4), 4);
        uint32_t w = data ^ key;
        *words++ = (w << 18) | carry;
        carry = w >> 14;
    }
    dst = (volatile uint8_t *)words;
    *dst++ = (uint8_t)carry;
    *dst++ = (uint8_t)(carry >> 8);
    carry >>= 16;
    for (; i < len + 2; ++i) {
        uint8_t plain = i < len ? body[i] : (i == len ? (uint8_t)crc : (uint8_t)(crc >> 8));
        unsigned byte = plain ^ stream[i];
        *dst++ = (uint8_t)((byte << 2) | carry);
        carry = byte >> 6;
    }
    *dst = (uint8_t)carry;
    return 19u + len;
}

/* Direct-AA repositions bits around the controller-supplied access address.
 * In-payload requests can encode straight into their final descriptor. */
static __attribute__((noinline)) bool build_direct_aa(uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7,
                                                      const br_pkt_hdr_t *hdr, const uint8_t *body,
                                                      uint16_t body_len, const uint16_t *prepared_crc,
                                                      br_payload_cipher_fn cipher_fn, void *cipher_ctx,
                                                      uint8_t chan_1mhz, uint32_t anchor_us,
                                                      br_tx_mode_t mode, br_radio_tx_req_t *out_tx) {
    uint8_t post_sw[256];
    size_t n = packet_bits(post_sw, sw_air, uap, whiten_seed7, hdr, body, body_len, prepared_crc, cipher_fn,
                           cipher_ctx);
    return n && pack_c6_tx_request(sw_air, post_sw, n, chan_1mhz, anchor_us, mode, out_tx);
}

BR_XCHG_HOT bool br_air_build_packet_tx_crc(uint64_t sw_air, uint8_t uap, uint8_t whiten_seed7,
                                            const br_pkt_hdr_t *hdr, const uint8_t *body, uint16_t body_len,
                                            const uint16_t *prepared_crc, br_payload_cipher_fn cipher_fn,
                                            void *cipher_ctx, uint8_t chan_1mhz, uint32_t anchor_us,
                                            br_tx_mode_t mode, br_radio_tx_req_t *out_tx) {
    if (mode != BR_TX_MODE_IN_PAYLOAD)
        return build_direct_aa(sw_air, uap, whiten_seed7, hdr, body, body_len, prepared_crc, cipher_fn,
                               cipher_ctx, chan_1mhz, anchor_us, mode, out_tx);
    memset(out_tx, 0, sizeof(*out_tx));
    out_tx->tx_payload[0] = (sw_air & 1u) ? 0x55u : 0xaau;
    for (unsigned i = 0; i < 8; i++)
        out_tx->tx_payload[1 + i] = (uint8_t)(sw_air >> (8u * i));
    size_t post_bits = packet_bits(out_tx->tx_payload + 9, sw_air, uap, whiten_seed7, hdr, body, body_len,
                                   prepared_crc, cipher_fn, cipher_ctx);
    if (!post_bits)
        return false;
    out_tx->anchor_us = anchor_us;
    out_tx->chan_1mhz = chan_1mhz;
    out_tx->lead_us = 60;
    out_tx->access_addr = 0x55555555u;
    out_tx->tx_hdr = 0x55;
    out_tx->tx_len = (uint8_t)(9 + (post_bits + 7) / 8);
    out_tx->duration_us = (uint16_t)(80 + out_tx->tx_len * 8);
    return true;
}

BR_XCHG_HOT bool br_air_empty_reply(uint8_t uap, uint8_t seed, const volatile uint16_t words[4],
                                    br_pkt_hdr_t *hdr) {
    /* The common zero-slip case has the same FEC and HEC checks as
     * br_air_decode_capture. Avoid reading the absent payload. */
    uint32_t lo = (uint32_t)words[0] | ((uint32_t)words[1] << 16);
    uint32_t hi = (uint32_t)words[2] | ((uint32_t)words[3] << 16);
    uint64_t air = (((uint64_t)hi << 32 | lo) >> 4) & ((UINT64_C(1) << 54) - 1);
    uint8_t flips;
    uint32_t bits = br_fec13_decode54(air, &flips) ^ whitening_header[seed & 127u];
    uint16_t h10 = bits & 1023u;
    unsigned type = (h10 >> 3) & 15u;
    if (flips > 12u || (type != BR_PKT_NULL && type != BR_PKT_POLL) ||
        br_hec_compute(h10, uap) != (uint8_t)(bits >> 10))
        return false;
    br_pkt_hdr_unpack10(h10, hdr);
    return true;
}

/* All supported slips put the repeated header at bit 33 through 39.
 * The caller has verified that 54 bits remain. At shifts 1 or 2 the
 * last header bit is still in byte 10, including on an 11-byte window. */
static uint64_t captured_header54(const uint8_t *stream, int8_t slip) {
    unsigned shift = 4 + slip;
    uint32_t lo = (uint32_t)stream[4] | (uint32_t)stream[5] << 8 | (uint32_t)stream[6] << 16 |
                  (uint32_t)stream[7] << 24;
    uint32_t hi = (uint32_t)stream[8] | (uint32_t)stream[9] << 8 | (uint32_t)stream[10] << 16;
    if (shift > 2)
        hi |= (uint32_t)stream[11] << 24;
    return (((uint64_t)hi << 32 | lo) >> shift) & ((UINT64_C(1) << 54) - 1);
}

/* Each ACL decoder fills the result buffer directly. Preserve the public
 * result on a bad CRC: the matched header is kept with an empty body.
 * On success discard the two CRC bytes and any final FEC padding. */
static bool finish_acl_body(br_rx_decoded_t *out, size_t total_bytes, size_t written, uint16_t fixes,
                            uint8_t uap, uint8_t lfsr, br_payload_cipher_fn decipher_fn, void *ctx) {
    uint8_t *body = out->body;
    size_t len = total_bytes - 2;
    br_whiten_bytes(&lfsr, body, total_bytes);
    if (decipher_fn)
        decipher_fn(ctx, body, total_bytes);
    uint16_t crc = (uint16_t)(body[len] | ((uint16_t)body[len + 1] << 8));
    if (br_crc16_compute(body, len, uap) == crc) {
        out->crc_ok = true;
        out->body_len = (uint16_t)len;
        out->fec23_fixes = fixes;
    }
    memset(body + out->body_len, 0, written - out->body_len);
    return true;
}

static bool try_decode_seed(uint32_t wh_hdr18, uint8_t flips13, uint8_t expected_uap, uint8_t whiten_seed7,
                            br_payload_cipher_fn decipher_fn, void *cipher_ctx, const uint8_t *stream,
                            size_t stream_bits, int8_t slip, br_rx_decoded_t *out) {
    uint32_t pattern = whitening_header[whiten_seed7 & 127u];
    uint32_t header = wh_hdr18 ^ pattern;
    uint8_t lfsr = (uint8_t)(pattern >> 24);
    uint16_t hdr10 = (uint16_t)(header & 1023u);
    uint8_t rx_hec = (uint8_t)(header >> 10);
    if (br_hec_compute(hdr10, expected_uap) != rx_hec) {
        return false;
    }

    br_pkt_hdr_t hdr;
    br_pkt_hdr_unpack10(hdr10, &hdr);

    memset(out, 0, sizeof(*out));
    out->sync_ok = true;
    out->hec_ok = true;
    out->bit_slip = slip;
    out->fec13_flips = flips13;
    out->whiten_seed_used = whiten_seed7;
    out->hdr = hdr;

    if (!br_pkt_has_crc(hdr.type)) {
        out->crc_ok = true;
        out->body_len = 0;
        return true;
    }

    int64_t pay_off = 90 + slip;
    if (hdr.type == BR_PKT_FHS) {
        /* FHS: 144b payload + 16b CRC = 160b = 16 blocks of 10b -> 240 air bits (30 bytes) */
        if ((int64_t)stream_bits < pay_off + 240) {
            return false;
        }
        uint8_t un_fec[20];
        uint16_t fixes = 0;
        if (decode_fec_field(stream, (size_t)pay_off, 16u, un_fec, sizeof(un_fec), &fixes) != 20u) {
            return false;
        }
        br_whiten_bytes(&lfsr, un_fec, 20u);
        uint16_t rx_crc = (uint16_t)((uint16_t)un_fec[18] | ((uint16_t)un_fec[19] << 8));
        if (br_crc16_compute(un_fec, 18u, expected_uap) != rx_crc) {
            return false;
        }
        out->crc_ok = true;
        out->fec23_fixes = fixes;
        out->body_len = 18u;
        memcpy(out->body, un_fec, 18u);
        return true;
    }

    /* ACL packet (DM1/DH1/DM3/DH3): first decode 1 or 2 header bytes to learn exact payload_len! */
    bool multislot = br_pkt_is_multislot(hdr.type);
    bool use_fec23 = br_pkt_uses_fec23(hdr.type);

    if (use_fec23) {
        /* First 15-bit FEC block gives 10 bits (>= 1B header; for multislot 2 blocks give 20 bits >= 2B
         * header) */
        size_t probe_blks = multislot ? 2u : 1u;
        if ((int64_t)stream_bits < pay_off + (int64_t)(probe_blks * 15u)) {
            return false;
        }
        uint8_t probe_dec[3] = {0};
        decode_fec_field(stream, (size_t)pay_off, probe_blks, probe_dec, sizeof(probe_dec), NULL);
        uint8_t probe_lfsr = lfsr;
        size_t hdr_sz = multislot ? 2u : 1u;
        br_whiten_bytes(&probe_lfsr, probe_dec, hdr_sz);
        if (decipher_fn != NULL) {
            /* Note: E0 is a stream cipher; decrypting prefix bytes produces exact plaintext ACL header! */
            decipher_fn(cipher_ctx, probe_dec, hdr_sz);
        }
        uint8_t llid = 0, flow = 0, hb = 0;
        uint16_t plen = 0;
        /* Validate length ceiling before full decode */
        if (!multislot) {
            plen = (uint16_t)((probe_dec[0] >> 3) & 0x1Fu);
            hb = 1u;
            if (plen > BR_MAX_DM1_BYTES) {
                return false;
            }
        } else {
            uint16_t w = (uint16_t)((uint16_t)probe_dec[0] | ((uint16_t)probe_dec[1] << 8));
            if ((w & 0xF000u) != 0u) {
                return false;
            }
            plen = (uint16_t)((w >> 3) & 0x01FFu);
            hb = 2u;
            if (plen > BR_MAX_DM3_BYTES) {
                return false;
            }
        }
        (void)llid;
        (void)flow;
        size_t total_bytes = (size_t)hb + (size_t)plen + 2u; /* + 2B CRC16 */
        size_t nblocks = (total_bytes * 8u + 9u) / 10u;
        if ((int64_t)stream_bits < pay_off + (int64_t)(nblocks * 15u)) {
            return false;
        }
        uint16_t fixes = 0;
        size_t whole_bytes =
            decode_fec_field(stream, (size_t)pay_off, nblocks, out->body, sizeof out->body, &fixes);
        if (whole_bytes < total_bytes)
            return false;
        /* The FEC API counts complete bytes, but also stores the final partial
         * byte. A damaged codeword can set its otherwise unused padding. */
        size_t written = (nblocks * 10u + 7u) / 8u;
        return finish_acl_body(out, total_bytes, written, fixes, expected_uap, lfsr, decipher_fn, cipher_ctx);
    }

    /* Uncoded DH1 / DH3 / AUX1 */
    size_t hdr_sz = multislot ? 2u : 1u;
    if ((int64_t)stream_bits < pay_off + (int64_t)((hdr_sz + 2u) * 8u)) {
        return false;
    }
    uint8_t probe[2] = {0};
    copy_air_field(probe, stream, (size_t)pay_off, hdr_sz * 8u);
    uint8_t probe_lfsr = lfsr;
    br_whiten_bytes(&probe_lfsr, probe, hdr_sz);
    if (decipher_fn != NULL) {
        decipher_fn(cipher_ctx, probe, hdr_sz);
    }
    uint16_t plen = 0;
    if (!multislot) {
        plen = (uint16_t)((probe[0] >> 3) & 0x1Fu);
        if (plen > BR_MAX_DH1_BYTES) {
            return false;
        }
    } else {
        uint16_t w = (uint16_t)((uint16_t)probe[0] | ((uint16_t)probe[1] << 8));
        if ((w & 0xF000u) != 0u) {
            return false;
        }
        plen = (uint16_t)((w >> 3) & 0x01FFu);
        if (plen > BR_MAX_DH3_BYTES) {
            return false;
        }
    }
    size_t total_bytes = hdr_sz + (size_t)plen + 2u;
    if ((int64_t)stream_bits < pay_off + (int64_t)(total_bytes * 8u)) {
        return false;
    }
    copy_air_field(out->body, stream, (size_t)pay_off, total_bytes * 8u);
    return finish_acl_body(out, total_bytes, total_bytes, 0, expected_uap, lfsr, decipher_fn, cipher_ctx);
}

/* HEC is linear. For a received FHS header, XOR its whitened HEC
 * with the HEC of its whitened data bits. The low five syndrome bits
 * identify a seed pair; the FHS packet type's low bit distinguishes
 * the two. The candidate must still pass the full HEC, type and CRC. */
static const uint8_t fhs_seed_by_syndrome[64] = {
    0x7e, 0x49, 0x7a, 0x4d, 0x59, 0x6e, 0x5d, 0x6a, 0x68, 0x5f, 0x6c, 0x5b, 0x4f, 0x78, 0x4b, 0x7c,
    0x4a, 0x7d, 0x4e, 0x79, 0x6d, 0x5a, 0x69, 0x5e, 0x5c, 0x6b, 0x58, 0x6f, 0x7b, 0x4c, 0x7f, 0x48,
    0x41, 0x76, 0x45, 0x72, 0x66, 0x51, 0x62, 0x55, 0x57, 0x60, 0x53, 0x64, 0x70, 0x47, 0x74, 0x43,
    0x75, 0x42, 0x71, 0x46, 0x52, 0x65, 0x56, 0x61, 0x63, 0x54, 0x67, 0x50, 0x44, 0x73, 0x40, 0x77,
};

/* Keep the speculative decode scratch off the connected-link interrupt stack. */
static __attribute__((noinline)) bool try_fhs_header(uint32_t wh_hdr18, uint8_t flips13, uint8_t expected_uap,
                                                     uint8_t whiten_seed7, const uint8_t *stream,
                                                     size_t stream_bits, int8_t slip, br_rx_decoded_t *out) {
    unsigned syndrome = br_hec_compute(wh_hdr18 & 1023u, expected_uap) ^ (wh_hdr18 >> 10);
    unsigned type_bit = ((wh_hdr18 >> 3) ^ BR_PKT_FHS) & 1u;
    uint8_t cand = fhs_seed_by_syndrome[(syndrome & 31u) | (type_bit << 5)];
    unsigned type = ((wh_hdr18 ^ whitening_header[cand]) >> 3) & 15u;
    br_rx_decoded_t tmp;
    if (cand != whiten_seed7 && type == BR_PKT_FHS &&
        try_decode_seed(wh_hdr18, flips13, expected_uap, cand, NULL, NULL, stream, stream_bits, slip, &tmp) &&
        tmp.crc_ok) {
        *out = tmp;
        return true;
    }
    return false;
}

BR_XCHG_HOT bool br_air_extract_rx(uint64_t expected_sw_air, uint8_t expected_uap, uint8_t whiten_seed7,
                                   bool search_fhs_seeds, br_payload_cipher_fn decipher_fn, void *cipher_ctx,
                                   const br_radio_rx_ind_t *rx_ind, br_rx_decoded_t *out) {
    if (!rx_ind || rx_ind->skipped || !rx_ind->sync_matched) {
        memset(out, 0, sizeof(*out));
        return false;
    }

    /* Reassemble continuous captured bitstream starting at bit 32 of SyncWord:
     * byte 0 = rx_hdr, byte 1 = rx_len, bytes 2..2+raw_len-1 = raw_payload[]. */
    uint8_t stream[258];
    stream[0] = rx_ind->rx_hdr;
    stream[1] = rx_ind->rx_len;
    uint16_t copy_len = rx_ind->raw_len;
    if (copy_len > 256u) {
        copy_len = 256u;
    }
    if (rx_ind->raw_payload != NULL) {
        memcpy(&stream[2], rx_ind->raw_payload, copy_len);
    } else {
        memset(&stream[2], 0, copy_len);
    }
    return br_air_decode_capture(expected_sw_air, expected_uap, whiten_seed7, search_fhs_seeds, decipher_fn,
                                 cipher_ctx, stream, 2u + copy_len, out);
}

BR_PKT_HOT bool br_air_decode_capture(uint64_t expected_sw_air, uint8_t expected_uap, uint8_t whiten_seed7,
                                      bool search_fhs_seeds, br_payload_cipher_fn decipher_fn,
                                      void *cipher_ctx, const uint8_t *stream, size_t bytes,
                                      br_rx_decoded_t *out) {
    /* A valid HEC initializes the full result in try_decode_seed. */
    out->hec_ok = false;
    size_t stream_bits = stream && bytes <= 258u ? bytes * 8u : 0;
    int id_index = -1;

    /* Fast path for 68-bit ID packet (Page Slave Response / FHS ACK):
     * Only 64-bit SyncWord exists on air (32 bits matched in AA + 32 upper bits in stream[0..3]). */
    static const int8_t slips[7] = {0, -1, 1, -2, 2, -3, 3};
    if (stream_bits >= 32u) {
        /* All seven alignments share the same first four bytes. A positive
         * slip can take up to three more bits from the fifth byte. */
        uint32_t sync = (uint32_t)stream[0] | ((uint32_t)stream[1] << 8) | ((uint32_t)stream[2] << 16) |
                        ((uint32_t)stream[3] << 24);
        uint32_t tail = bytes >= 5 ? stream[4] : 0;
        for (unsigned s = 0; s < 7; s++) {
            int8_t slip = slips[s];
            uint32_t aligned = slip > 0 ? (sync >> slip) | (tail << (32 - slip)) : sync << -slip;
            uint32_t diff = aligned ^ (uint32_t)(expected_sw_air >> 32);
            diff &= diff - 1;
            diff &= diff - 1;
            if (!diff && id_index < 0)
                id_index = (int)s;
            /* IDs tolerate two errors, data packets three. */
            if ((diff & (diff - 1)) || stream_bits < (size_t)(90 + slip))
                continue;

            uint64_t air54 = captured_header54(stream, slip);
            uint8_t flips13;
            uint32_t wh_hdr18 = br_fec13_decode54(air54, &flips13);
            if (flips13 > 12u)
                continue;
            if (try_decode_seed(wh_hdr18, flips13, expected_uap, whiten_seed7, decipher_fn, cipher_ctx,
                                stream, stream_bits, slip, out)) {
                if (out->crc_ok) {
                    return true;
                }
            }
            if (search_fhs_seeds && stream_bits >= (size_t)(330 + slip) &&
                try_fhs_header(wh_hdr18, flips13, expected_uap, whiten_seed7, stream, stream_bits, slip, out))
                return true;
        }

        /* If HEC matched with CRC error on slip 0, keep that diagnostic result unless ID packet expected */
        if (out->hec_ok) {
            return true;
        }
    }
    memset(out, 0, sizeof(*out));
    if (id_index >= 0) {
        out->sync_ok = true;
        out->is_id_pkt = true;
        out->bit_slip = slips[id_index];
        return true;
    }
    return false;
}

size_t br_air_tx_to_bitstream(const br_radio_tx_req_t *tx, uint8_t *out_air_bytes, size_t max_bytes,
                              size_t *out_bits) {
    /* Reconstruct exact physical bits emitted by C6 Mode-0 radio:
     * [8b BLE preamble] + [32b access_addr] + [8b tx_hdr] + [8b tx_len] + [tx_len * 8b tx_payload] */
    size_t total_bytes = 7u + (size_t)tx->tx_len;
    if (total_bytes > max_bytes) {
        return 0;
    }
    memset(out_air_bytes, 0, total_bytes);
    out_air_bytes[0] = (tx->access_addr & 1u) ? 0xAAu : 0x55u;
    out_air_bytes[1] = (uint8_t)(tx->access_addr & 0xFFu);
    out_air_bytes[2] = (uint8_t)((tx->access_addr >> 8) & 0xFFu);
    out_air_bytes[3] = (uint8_t)((tx->access_addr >> 16) & 0xFFu);
    out_air_bytes[4] = (uint8_t)((tx->access_addr >> 24) & 0xFFu);
    out_air_bytes[5] = tx->tx_hdr;
    out_air_bytes[6] = tx->tx_len;
    if (tx->tx_len > 0u) {
        memcpy(&out_air_bytes[7], tx->tx_payload, tx->tx_len);
    }
    if (out_bits) {
        *out_bits = total_bytes * 8u;
    }
    return total_bytes;
}

bool br_air_bitstream_to_c6_rx(const uint8_t *air_bytes, size_t air_bits, uint64_t target_sw_air,
                               bool id_only, int8_t inject_bit_slip, uint8_t *rx_hdr_out, uint8_t *rx_len_out,
                               uint8_t *raw_payload_out, uint16_t *raw_len_out) {
    /* Simulate C6 hardware 32-bit Access Address correlator searching for target_sw_air[31:0] */
    uint32_t target_aa = (uint32_t)(target_sw_air & 0xFFFFFFFFULL);
    for (size_t pos = 0; pos + 32u <= air_bits; pos++) {
        uint32_t cand = (uint32_t)bitstream_read_bits(air_bytes, air_bits, (int64_t)pos, 32u);
        uint32_t diff = cand ^ target_aa;
        uint8_t errs = 0;
        for (uint8_t i = 0; i < 32u; i++) {
            errs = (uint8_t)(errs + ((diff >> i) & 1u));
        }
        if (errs == 0u) {
            int64_t after_aa = (int64_t)(pos + 32u) - (int64_t)inject_bit_slip;
            uint8_t rxh = (uint8_t)bitstream_read_bits(air_bytes, air_bits, after_aa, 8u);
            uint8_t rxl = (uint8_t)bitstream_read_bits(air_bytes, air_bits, after_aa + 8, 8u);
            *rx_hdr_out = rxh;
            *rx_len_out = rxl;
            uint16_t cap_len = id_only ? 4u : (uint16_t)rxl;
            if (cap_len > BR_RAW_BUF_MAX) {
                cap_len = BR_RAW_BUF_MAX;
            }
            for (uint16_t b = 0; b < cap_len; b++) {
                raw_payload_out[b] =
                    (uint8_t)bitstream_read_bits(air_bytes, air_bits, after_aa + 16 + (int64_t)b * 8, 8u);
            }
            *raw_len_out = cap_len;
            return true;
        }
    }
    return false;
}
