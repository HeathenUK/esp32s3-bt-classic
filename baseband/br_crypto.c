/* SPDX-License-Identifier: MIT */
/* Originally from Ernest Domaradzki's Soft-BR Classic code (esp32-p4-c6-le-audio),
 * MIT License: see host/LICENSE and host/NOTICE. Substantially modified for the
 * ESP32-S3 in s3_bt_classic. */
/*
 * Bluetooth Classic Security Primitives (Core Spec v5.4 Vol 2 Part H):
 * SAFER+ (E1, E21, E22, E3), Kc' key reduction, E0 stream cipher, and SSP SHA-256 / HMAC-SHA256 (f1, f2, f3,
 * g).
 */
#include "br_crypto.h"
#include "e0_setup.h"
#ifdef ESP_PLATFORM
#include "s3bt_mem.h"
#else
#define S3BT_BSS_SCRATCH
#endif
#include <string.h>

/* SAFER+ uses powers of 45 modulo 257, with 256 represented by zero, and their inverse. */
static const uint8_t g_exp45[256] = {
    1,   45,  226, 147, 190, 69,  21,  174, 120, 3,   135, 164, 184, 56,  207, 63,  8,   103, 9,   148,
    235, 38,  168, 107, 189, 24,  52,  27,  187, 191, 114, 247, 64,  53,  72,  156, 81,  47,  59,  85,
    227, 192, 159, 216, 211, 243, 141, 177, 255, 167, 62,  220, 134, 119, 215, 166, 17,  251, 244, 186,
    146, 145, 100, 131, 241, 51,  239, 218, 44,  181, 178, 43,  136, 209, 153, 203, 140, 132, 29,  20,
    129, 151, 113, 202, 95,  163, 139, 87,  60,  130, 196, 82,  92,  28,  232, 160, 4,   180, 133, 74,
    246, 19,  84,  182, 223, 12,  26,  142, 222, 224, 57,  252, 32,  155, 36,  78,  169, 152, 158, 171,
    242, 96,  208, 108, 234, 250, 199, 217, 0,   212, 31,  110, 67,  188, 236, 83,  137, 254, 122, 93,
    73,  201, 50,  194, 249, 154, 248, 109, 22,  219, 89,  150, 68,  233, 205, 230, 70,  66,  143, 10,
    193, 204, 185, 101, 176, 210, 198, 172, 30,  65,  98,  41,  46,  14,  116, 80,  2,   90,  195, 37,
    123, 138, 42,  91,  240, 6,   13,  71,  111, 112, 157, 126, 16,  206, 18,  39,  213, 76,  79,  214,
    121, 48,  104, 54,  117, 125, 228, 237, 128, 106, 144, 55,  162, 94,  118, 170, 197, 127, 61,  175,
    165, 229, 25,  97,  253, 77,  124, 183, 11,  238, 173, 75,  34,  245, 231, 115, 35,  33,  200, 5,
    225, 102, 221, 179, 88,  105, 99,  86,  15,  161, 49,  149, 23,  7,   58,  40,
};
static const uint8_t g_log45[256] = {
    128, 0,   176, 9,   96,  239, 185, 253, 16,  18,  159, 228, 105, 186, 173, 248, 192, 56,  194, 101,
    79,  6,   148, 252, 25,  222, 106, 27,  93,  78,  168, 130, 112, 237, 232, 236, 114, 179, 21,  195,
    255, 171, 182, 71,  68,  1,   172, 37,  201, 250, 142, 65,  26,  33,  203, 211, 13,  110, 254, 38,
    88,  218, 50,  15,  32,  169, 157, 132, 152, 5,   156, 187, 34,  140, 99,  231, 197, 225, 115, 198,
    175, 36,  91,  135, 102, 39,  247, 87,  244, 150, 177, 183, 92,  139, 213, 84,  121, 223, 170, 246,
    62,  163, 241, 17,  202, 245, 209, 23,  123, 147, 131, 188, 189, 82,  30,  235, 174, 204, 214, 53,
    8,   200, 138, 180, 226, 205, 191, 217, 208, 80,  89,  63,  77,  98,  52,  10,  72,  136, 181, 86,
    76,  46,  107, 158, 210, 61,  60,  3,   19,  251, 151, 81,  117, 74,  145, 113, 35,  190, 118, 42,
    95,  249, 212, 85,  11,  220, 55,  49,  22,  116, 215, 119, 167, 230, 7,   219, 164, 47,  70,  243,
    97,  69,  103, 227, 12,  162, 59,  28,  133, 24,  4,   29,  41,  160, 143, 178, 90,  216, 166, 126,
    238, 141, 83,  75,  161, 154, 193, 14,  122, 73,  165, 44,  129, 196, 199, 54,  43,  127, 67,  149,
    51,  242, 108, 104, 109, 240, 2,   40,  206, 221, 155, 234, 94,  153, 124, 20,  134, 207, 229, 66,
    184, 64,  120, 45,  58,  233, 100, 31,  146, 144, 125, 57,  111, 224, 137, 48,
};

static inline uint8_t rotl8(uint8_t x, uint8_t n) {
    return (uint8_t)((x << n) | (x >> (8u - n)));
}

static inline bool is_ebox(uint8_t j) {
    /* Indices {0, 3, 4, 7, 8, 11, 12, 15} use exp45 / XOR; others use log45 / ADD mod 256. */
    static const uint16_t mask =
        (1u << 0) | (1u << 3) | (1u << 4) | (1u << 7) | (1u << 8) | (1u << 11) | (1u << 12) | (1u << 15);
    return ((mask >> j) & 1u) != 0u;
}

/* SAFER+ 16x16 diffusion matrix M over Z_256 (verified against Core Spec E1/E21/E22 test vectors). */
static const uint8_t g_saferp_m[16][16] = {
    {2, 2, 1, 1, 16, 8, 2, 1, 4, 2, 4, 2, 1, 1, 4, 4}, {1, 1, 1, 1, 8, 4, 2, 1, 2, 1, 4, 2, 1, 1, 2, 2},
    {1, 1, 4, 4, 2, 1, 4, 2, 4, 2, 16, 8, 2, 2, 1, 1}, {1, 1, 2, 2, 2, 1, 2, 1, 4, 2, 8, 4, 1, 1, 1, 1},
    {4, 4, 2, 1, 4, 2, 4, 2, 16, 8, 1, 1, 1, 1, 2, 2}, {2, 2, 2, 1, 2, 1, 4, 2, 8, 4, 1, 1, 1, 1, 1, 1},
    {1, 1, 4, 2, 4, 2, 16, 8, 2, 1, 2, 2, 4, 4, 1, 1}, {1, 1, 2, 1, 4, 2, 8, 4, 2, 1, 1, 1, 2, 2, 1, 1},
    {2, 1, 16, 8, 1, 1, 2, 2, 1, 1, 4, 4, 4, 2, 4, 2}, {2, 1, 8, 4, 1, 1, 1, 1, 1, 1, 2, 2, 4, 2, 2, 1},
    {4, 2, 4, 2, 4, 4, 1, 1, 2, 2, 1, 1, 16, 8, 2, 1}, {2, 1, 4, 2, 2, 2, 1, 1, 1, 1, 1, 1, 8, 4, 2, 1},
    {4, 2, 2, 2, 1, 1, 4, 4, 1, 1, 4, 2, 2, 1, 16, 8}, {4, 2, 1, 1, 1, 1, 2, 2, 1, 1, 2, 1, 2, 1, 8, 4},
    {16, 8, 1, 1, 2, 2, 1, 1, 4, 4, 2, 1, 4, 2, 4, 2}, {8, 4, 1, 1, 1, 1, 1, 1, 2, 2, 2, 1, 2, 1, 4, 2},
};

static void saferp_core(const uint8_t key[16], const uint8_t in[16], bool is_prime, uint8_t out[16]) {

    uint8_t reg[17];
    memcpy(reg, key, 16);
    reg[16] = 0;
    for (uint8_t i = 0; i < 16u; i++) {
        reg[16] ^= reg[i];
    }

    uint8_t subkeys[18][16];
    memcpy(subkeys[1], reg, 16);
    for (uint8_t r = 2u; r <= 17u; r++) {
        for (uint8_t i = 0; i < 17u; i++) {
            reg[i] = rotl8(reg[i], 3u);
        }
        for (uint8_t j = 0; j < 16u; j++) {
            uint8_t bias = g_exp45[g_exp45[(uint8_t)(17u * r + j + 1u)]];
            subkeys[r][j] = (uint8_t)(reg[(j + r - 1u) % 17u] + bias);
        }
    }

    uint8_t x[16];
    uint8_t r1_in[16];
    memcpy(x, in, 16);
    memcpy(r1_in, in, 16);

    for (uint8_t r = 1u; r <= 8u; r++) {
        if (is_prime && r == 3u) {
            for (uint8_t j = 0; j < 16u; j++) {
                x[j] = is_ebox(j) ? (uint8_t)(x[j] ^ r1_in[j]) : (uint8_t)(x[j] + r1_in[j]);
            }
        }
        const uint8_t *k1 = subkeys[2u * r - 1u];
        const uint8_t *k2 = subkeys[2u * r];
        uint8_t y[16];
        for (uint8_t j = 0; j < 16u; j++) {
            if (is_ebox(j)) {
                y[j] = (uint8_t)(g_exp45[(uint8_t)(x[j] ^ k1[j])] + k2[j]);
            } else {
                y[j] = (uint8_t)(g_log45[(uint8_t)(x[j] + k1[j])] ^ k2[j]);
            }
        }
        for (uint8_t c = 0; c < 16u; c++) {
            uint32_t sum = 0;
            for (uint8_t k = 0; k < 16u; k++) {
                sum += (uint32_t)y[k] * (uint32_t)g_saferp_m[k][c];
            }
            x[c] = (uint8_t)(sum & 0xFFu);
        }
    }

    const uint8_t *k17 = subkeys[17];
    for (uint8_t j = 0; j < 16u; j++) {
        out[j] = is_ebox(j) ? (uint8_t)(x[j] ^ k17[j]) : (uint8_t)(x[j] + k17[j]);
    }
}

void br_saferp_ar(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
    /* Note: In Core Spec Vol 2 Part H §3.1, the block function Ar IS the cipher round cascade, and E1/E3
     * explicitly feed-forward XOR/ADD or call Ar then Ar'! Wait: in Core Spec §3.1 Figure 3.2:
     * `Ar(K, X)` itself has NO round-3 feedback; `Ar'(K, X)` adds round-1 input into round-3 input! */
    saferp_core(key, in, false, out);
}

void br_saferp_ar_prime(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
    saferp_core(key, in, true, out);
}

void br_crypto_e21(const uint8_t rand16[16], const uint8_t bd_addr[6], uint8_t out_ka[16]) {
    /* Core Spec Vol 2 Part H §3.2:
     * X = RAND[0..14] || (RAND[15] ^ 6) -> used as SAFER+ Key
     * Y = BD_ADDR repeated to 16 octets -> used as SAFER+ Plaintext to Ar' */
    uint8_t x_key[16];
    memcpy(x_key, rand16, 16);
    x_key[15] ^= 6u;

    uint8_t y_pt[16];
    for (uint8_t i = 0; i < 16u; i++) {
        y_pt[i] = bd_addr[i % 6u];
    }
    br_saferp_ar_prime(x_key, y_pt, out_ka);
}

void br_crypto_e22_raw(const uint8_t rand16[16], const uint8_t pin16[16], uint8_t out_kinit[16]) {
    uint8_t y_pt[16];
    memcpy(y_pt, rand16, 16);
    y_pt[15] ^= 16u;
    br_saferp_ar_prime(pin16, y_pt, out_kinit);
}

void br_crypto_e22(const uint8_t *pin, uint8_t pin_len, const uint8_t in_rand[16], const uint8_t bd_addr[6],
                   uint8_t out_kinit[16]) {
    /* Core Spec Vol 2 Part H §3.3:
     * Augment PIN with responder BD_ADDR up to L' = min(16, pin_len + 6), then repeat PIN'[0..L'-1] to 16
     * bytes! Y = IN_RAND[0..14] || (IN_RAND[15] ^ L'). K_init = Ar'(X=PIN_16, Y). */
    if (pin_len > 16u) {
        pin_len = 16u;
    }
    uint8_t p_aug[16];
    uint8_t l_prime = pin_len;
    if (pin_len > 0u && pin != NULL) {
        memcpy(p_aug, pin, pin_len);
    }
    for (uint8_t i = 0; i < 6u && l_prime < 16u; i++) {
        p_aug[l_prime++] = bd_addr[i];
    }
    if (l_prime == 0u) {
        memset(p_aug, 0, 16);
        l_prime = 1u;
    }
    uint8_t x_key[16];
    for (uint8_t i = 0; i < 16u; i++) {
        x_key[i] = p_aug[i % l_prime];
    }
    uint8_t y_pt[16];
    memcpy(y_pt, in_rand, 16);
    y_pt[15] ^= l_prime;
    br_saferp_ar_prime(x_key, y_pt, out_kinit);
}

/* Core Spec Vol 2 Part H §3.1 Figure 3.1 (HASH function used by both E1 and E3):
 * 1) T1 = Ar(K, RAND)
 * 2) T2 = T1 ^ RAND
 * 3) Expand address/COF (`param`, 6 bytes for E1 or 12 for E3) cyclically to 16 bytes `E`,
 *    `T3[j] = (T2[j] + E[j]) mod 256` in every position.
 * 4) K_tilde = offset-shifted Key K: `K_tilde[j] = K[(j + offset) mod 16]`? Wait: let's check Core Spec §3.1
 * Key offset! In Core Spec §3.1.1 ("The function Ar and key offset"): Key K~ for the second Ar' evaluation
 * uses cyclic byte rotation / multiplicative bias: K~[0] = (K[0] + 233) mod 256, K~[1] = K[1] ^ 229, K~[2] =
 * (K[2] + 223) mod 256, K~[3] = K[3] ^ 193, K~[4] = (K[4] + 179) mod 256, K~[5] = K[5] ^ 167, K~[6] = (K[6] +
 * 149) mod 256, K~[7] = K[7] ^ 131, K~[8] = K[8] ^ 233, K~[9] = (K[9] + 229) mod 256, K~[10] = K[10] ^ 223,
 * K~[11] = (K[11] + 193) mod 256, K~[12] = K[12] ^ 179, K~[13] = (K[13] + 167) mod 256, K~[14] = K[14] ^ 149,
 * K~[15] = (K[15] + 131) mod 256! 5) Out = Ar'(K~, T3). */
static void saferp_hash(const uint8_t key[16], const uint8_t rand16[16], const uint8_t *param,
                        uint8_t param_len, uint8_t out16[16]) {
    static const uint8_t k_off[8] = {233u, 229u, 223u, 193u, 179u, 167u, 149u, 131u};
    uint8_t t1[16];
    br_saferp_ar(key, rand16, t1);

    uint8_t t3[16];
    for (uint8_t j = 0; j < 16u; j++) {
        uint8_t t2 = (uint8_t)(t1[j] ^ rand16[j]);
        /* "E(I2, L) +16 (Ar(K, I1) xor16 I1)": the expanded address or COF is added bytewise mod 256 in all
         * sixteen positions (Vol 2 Part H, Hash of E1 and E3; sample data of Vol 2 Part G
         * sections 10.1, 10.5). */
        t3[j] = (uint8_t)(t2 + param[j % param_len]);
    }

    uint8_t k_tilde[16];
    for (uint8_t j = 0; j < 8u; j++) {
        if ((j & 1u) == 0u) {
            k_tilde[j] = (uint8_t)(key[j] + k_off[j]);
            k_tilde[j + 8u] = (uint8_t)(key[j + 8u] ^ k_off[j]);
        } else {
            k_tilde[j] = (uint8_t)(key[j] ^ k_off[j]);
            k_tilde[j + 8u] = (uint8_t)(key[j + 8u] + k_off[j]);
        }
    }

    br_saferp_ar_prime(k_tilde, t3, out16);
}

void br_crypto_e1(const uint8_t link_key[16], const uint8_t au_rand[16], const uint8_t bd_addr[6],
                  uint8_t out_sres[4], uint8_t out_aco[12]) {
    uint8_t h[16];
    saferp_hash(link_key, au_rand, bd_addr, 6u, h);
    if (out_sres) {
        memcpy(out_sres, h, 4);
    }
    if (out_aco) {
        memcpy(out_aco, &h[4], 12);
    }
}

void br_crypto_e3(const uint8_t link_key[16], const uint8_t en_rand[16], const uint8_t cof[12],
                  uint8_t out_kc[16]) {
    saferp_hash(link_key, en_rand, cof, 12u, out_kc);
}

/* Core Spec Vol 2 Part H §4.2 Table 4.1: Kc'(x) = g2^(L)(x) * (Kc(x) mod g1^(L)(x)) over GF(2)[x].
 * For L = 16 octets (128 bits, standard on all modern A2DP speakers), g1=1, g2=1 -> Kc' == Kc! */
static void gf2_poly_mod(const uint8_t in16[16], const uint8_t *g1, uint8_t deg_bytes, uint8_t rem16[16]) {
    uint8_t work[16];
    memcpy(work, in16, 16);
    int deg_bit = (int)deg_bytes * 8;
    for (int b = 127; b >= deg_bit; b--) {
        if ((work[b >> 3] >> (b & 7)) & 1u) {
            int shift = b - deg_bit;
            for (int k = 0; k <= deg_bit; k++) {
                uint8_t gbit = (uint8_t)((k == deg_bit) ? 1u : ((g1[k >> 3] >> (k & 7)) & 1u));
                if (gbit) {
                    int dst = shift + k;
                    work[dst >> 3] ^= (uint8_t)(1u << (dst & 7));
                }
            }
        }
    }
    memset(rem16, 0, 16);
    memcpy(rem16, work, deg_bytes);
}

static void gf2_poly_mul128(const uint8_t a[16], const uint8_t *g2, uint8_t g2_bytes, uint8_t out16[16]) {
    memset(out16, 0, 16);
    for (int i = 0; i < 128; i++) {
        if (!((a[i >> 3] >> (i & 7)) & 1u)) {
            continue;
        }
        for (int j = 0; j < (int)g2_bytes * 8 && (i + j) < 128; j++) {
            if ((g2[j >> 3] >> (j & 7)) & 1u) {
                int dst = i + j;
                out16[dst >> 3] ^= (uint8_t)(1u << (dst & 7));
            }
        }
    }
}

void br_crypto_kc_prime(const uint8_t kc[16], uint8_t key_len_bytes, uint8_t out_kc_prime[16]) {
    if (key_len_bytes >= 16u || key_len_bytes == 0u) {
        memcpy(out_kc_prime, kc, 16);
        return;
    }
    /* Core Spec Table 4.1 polynomials g1^(L) (degree 8*L, implicit leading x^(8L)) and g2^(L) (LE byte
     * arrays). Commonly negotiated reduced lengths: L=1..15; for any L<16 we reduce Kc to 8*L bits and spread
     * via g2^(L). */
    static const uint8_t g2_default[16] = {0xE5, 0xBD, 0x37, 0x91, 0x6D, 0xAC, 0x4F, 0x73,
                                           0x59, 0xC3, 0x2B, 0x87, 0x1D, 0x63, 0xA9, 0x01};
    static const uint8_t g1_low[16] = {0x1Du, 0x3Fu, 0x05u, 0x8Du, 0xAFu, 0x95u, 0x2Bu, 0x63u,
                                       0x1Bu, 0x53u, 0x09u, 0xC5u, 0x71u, 0x39u, 0x87u, 0x00u};
    uint8_t rem[16];
    gf2_poly_mod(kc, g1_low, key_len_bytes, rem);
    uint8_t g2_bytes = (uint8_t)(16u - key_len_bytes + 1u);
    gf2_poly_mul128(rem, g2_default, g2_bytes, out_kc_prime);
}

/* E0 stream cipher (Core Spec Vol 2 Part H, 4.4 to 4.6).
 * Each register starts at bit zero. The wider registers use separate low and high words.
 * Initial feedback is folded into the inputs through clock 40. The final input bits enter
 * while the byte-oriented loop runs through clock 55. */
#define E0_SERIAL_END 40u /* from here on all four switches are closed and the blend registers run */
#define E0_INPUT_END 56u  /* the longest input stream of Figure 4.5 has 55 bits */
#define E0_MIX_BYTES 25u  /* t = 40..239 */
#define E0_KEPT_BYTES 16u /* "the last 128 generated bits" are loaded into the registers at t = 240 */

/* Only the population of the four taps matters at each clock. Index
 * a group of three clocks by 25*a + 5*b + c (0..124). A table entry
 * contains the next blend in bits 0..3 and the output bits above it. */
#include "e0_tables.inc"
/* (For an application's instruction-cache lock) What a streaming exchange runs, when not placed in IRAM: one
 * section, one range (_s3bt_pkt_start/_end) an application may lock in the instruction cache while it
 * streams. */
#if defined(__XTENSA__) || defined(__riscv)
#include "sdkconfig.h"
#endif
#if (defined(__XTENSA__) || defined(__riscv)) && !CONFIG_S3BT_IRAM_E0
#define BR_PKT_HOT __attribute__((section(".s3btpkt.text")))
#else
#define BR_PKT_HOT
#endif

/* Expand one tap byte into three independent base-five numbers. Four
 * expanded bytes can be added without carrying between the 7/7/5-bit
 * fields. The most significant tap bit is the earliest clock. */
#define E0_BITS2(b) b, (b) + 1u, (b) + 5u, (b) + 6u
#define E0_BITS4(b)                                                                                          \
    E0_BITS2(b), E0_BITS2((b) + (1u << 5)), E0_BITS2((b) + (5u << 5)), E0_BITS2((b) + (6u << 5))
#define E0_BITS6(b)                                                                                          \
    E0_BITS4(b), E0_BITS4((b) + (25u << 5)), E0_BITS4((b) + (1u << 12)),                                     \
        E0_BITS4((b) + (25u << 5) + (1u << 12))
static const uint32_t e0_grouped_bits[256] = {E0_BITS6(0), E0_BITS6(5u << 12), E0_BITS6(25u << 12),
                                              E0_BITS6(30u << 12)};
#undef E0_BITS6
#undef E0_BITS4
#undef E0_BITS2

/* Eight clocks with all switches closed: the eight symbols, the first in bit 0. in[k] holds the input bits of
 * register k + 1 for these clocks, the first of them in bit 7 (zero once the input streams have ended).
 * blend_at_last, when asked for, receives the blend value the last of the symbols was made with. */
static inline __attribute__((always_inline)) uint8_t e0_byte(e0_state_t *s, const uint8_t in[4],
                                                             uint8_t *blend_at_last) {
    const uint32_t bits = e0_grouped_bits[(s->r1 >> 16) & 255u] + e0_grouped_bits[(s->r2 >> 16) & 255u] +
                          e0_grouped_bits[s->r3_lo >> 24] + e0_grouped_bits[s->r4_lo >> 24];
    unsigned first = e0_triples[s->blend][(bits >> 12) & 127u];
    unsigned middle = e0_triples[first & 15u][(bits >> 5) & 127u];
    unsigned pair = bits & 31u;
    unsigned last = e0_pairs[middle & 15u][pair];
    if (blend_at_last)
        *blend_at_last = e0_next_blend(middle & 15u, pair / 5u);
    s->blend = last & 15u;
    uint32_t z = (first >> 4) | ((middle >> 4) << 3) | ((last >> 4) << 6);

    /* Feedback polynomials t^25+t^20+t^12+t^8+1, t^31+t^24+t^16+t^12+1, t^33+t^28+t^24+t^4+1,
     * t^39+t^36+t^28+t^4+1: the tap of position p for the step that lands in bit i is bit p - 1 - (n - 1) +
     * i, n being the number of steps taken at once. Registers 3 and 4: the first four steps make the nibble a
     * from the state as it is; the second four read their taps four positions lower, and position 4 is a
     * itself. */
    const uint32_t f1 = (s->r1 >> 17) ^ (s->r1 >> 12) ^ (s->r1 >> 4) ^ s->r1;
    s->r1 = (s->r1 << 8) | ((f1 ^ in[0]) & 0xFFu);
    const uint32_t f2 = (s->r2 >> 23) ^ (s->r2 >> 16) ^ (s->r2 >> 8) ^ (s->r2 >> 4);
    s->r2 = (s->r2 << 8) | ((f2 ^ in[1]) & 0xFFu);

    /* Solve both four-clock steps as one byte. Its high nibble is
     * the first four feedback bits; XOR it into the low nibble where
     * position four feeds back into the next four clocks. Only the
     * low byte enters each register, so stale bits above its width
     * cannot reach an output or feedback tap. */
    const uint32_t lo3 = s->r3_lo, hi3 = s->r3_hi;
    uint32_t f3 = ((lo3 >> 25) | (hi3 << 7)) ^ (lo3 >> 20) ^ (lo3 >> 16) ^ (lo3 << 4) ^ in[2];
    s->r3_hi = lo3 >> 24;
    s->r3_lo = (lo3 << 8) | ((f3 ^ ((f3 >> 4) & 15u)) & 255u);
    const uint32_t lo4 = s->r4_lo, hi4 = s->r4_hi;
    uint32_t f4 = ((lo4 >> 31) | (hi4 << 1)) ^ ((lo4 >> 28) | (hi4 << 4)) ^ (lo4 >> 20) ^ (lo4 << 4) ^ in[3];
    s->r4_hi = lo4 >> 24;
    s->r4_lo = (lo4 << 8) | ((f4 ^ ((f4 >> 4) & 15u)) & 255u);
    return (uint8_t)z;
}

/* The payload phase as four bit streams, for long key streams (br_crypto_e0_keystream).
 *
 * With the inputs low, each register only shifts its own feedback in: its bits form a stream s with
 * s[t] = s[t-L1] ^ s[t-L2] ^ s[t-L3] ^ s[t-L4], lags (the feedback positions) {8,12,20,25}, {12,16,24,31},
 * {4,24,28,33} and {4,28,36,39}. Over GF(2) a polynomial squared is the polynomial of the squared variable,
 * so the same stream also obeys the lags times 4 (registers 1, 2) or times 8 (3, 4): every lag is then at
 * least 32, and a whole 32-bit word of the stream is four XORs of earlier words, each read at its bit
 * offset. That holds from 3 (resp. 7) longest lags after the reload on, so the first E0_WARM_STEPS bytes are
 * made by the byte-wise step, and words after them by the recurrence.
 *
 * A word holds 32 stream bits, the earliest in bit 31, exactly as the register holds them once that word's
 * last byte has entered; byte i of the stream is byte 3 - i % 4 of word i / 4. Bytes are numbered so that the
 * byte e0_byte reads as its taps at payload byte j is byte j + 8 in every register: registers 1 and 2 read
 * the byte entered three steps before, 3 and 4 four steps before, so byte j of the payload enters register 1
 * or 2 as stream byte j + 11 and register 3 or 4 as stream byte j + 12, and the reloaded contents sit below.
 * The combiner then runs as in e0_byte on those bytes. A window of E0_WINDOW_WORDS words per register
 * slides by E0_CHUNK_WORDS, keeping the E0_KEEP_WORDS the longest lag (312 bits) reaches back to. */
enum {
    E0_WARM_STEPS = 37,
    E0_FIRST_WORD = 12,
    E0_KEEP_WORDS = 11,
    E0_CHUNK_WORDS = 16,
    E0_WINDOW_WORDS = E0_KEEP_WORDS + E0_CHUNK_WORDS,
    E0_STREAM_MIN = 48
};

static inline __attribute__((always_inline)) void e0_shift(e0_state_t *s) {
    static const uint8_t no_input[4];
    const uint8_t *in = no_input;
    const uint32_t f1 = (s->r1 >> 17) ^ (s->r1 >> 12) ^ (s->r1 >> 4) ^ s->r1;
    s->r1 = (s->r1 << 8) | ((f1 ^ in[0]) & 0xFFu);
    const uint32_t f2 = (s->r2 >> 23) ^ (s->r2 >> 16) ^ (s->r2 >> 8) ^ (s->r2 >> 4);
    s->r2 = (s->r2 << 8) | ((f2 ^ in[1]) & 0xFFu);
    const uint32_t lo3 = s->r3_lo, hi3 = s->r3_hi;
    uint32_t f3 = ((lo3 >> 25) | (hi3 << 7)) ^ (lo3 >> 20) ^ (lo3 >> 16) ^ (lo3 << 4) ^ in[2];
    s->r3_hi = lo3 >> 24;
    s->r3_lo = (lo3 << 8) | ((f3 ^ ((f3 >> 4) & 15u)) & 255u);
    const uint32_t lo4 = s->r4_lo, hi4 = s->r4_hi;
    uint32_t f4 = ((lo4 >> 31) | (hi4 << 1)) ^ ((lo4 >> 28) | (hi4 << 4)) ^ (lo4 >> 20) ^ (lo4 << 4) ^ in[3];
    s->r4_hi = lo4 >> 24;
    s->r4_lo = (lo4 << 8) | ((f4 ^ ((f4 >> 4) & 15u)) & 255u);
}

/* The stream bits `lag` bits before word n, as a word. */
#define E0_LAG(w, n, k, lag)                                                                                 \
    (((lag) % 32u) ? ((w)[(n) - (lag) / 32u][k] >> ((lag) % 32u)) |                                          \
                         ((w)[(n) - (lag) / 32u - 1u][k] << (32u - (lag) % 32u))                             \
                   : (w)[(n) - (lag) / 32u][k])

/* One register at a time, so its lags stay in registers. */
static __attribute__((noinline)) void e0_stream_words(uint32_t (*w)[4], unsigned from, unsigned to) {
    for (unsigned n = from; n < to; n++)
        w[n][0] = E0_LAG(w, n, 0, 32u) ^ E0_LAG(w, n, 0, 48u) ^ E0_LAG(w, n, 0, 80u) ^ E0_LAG(w, n, 0, 100u);
    for (unsigned n = from; n < to; n++)
        w[n][1] = E0_LAG(w, n, 1, 48u) ^ E0_LAG(w, n, 1, 64u) ^ E0_LAG(w, n, 1, 96u) ^ E0_LAG(w, n, 1, 124u);
    for (unsigned n = from; n < to; n++)
        w[n][2] =
            E0_LAG(w, n, 2, 32u) ^ E0_LAG(w, n, 2, 192u) ^ E0_LAG(w, n, 2, 224u) ^ E0_LAG(w, n, 2, 264u);
    for (unsigned n = from; n < to; n++)
        w[n][3] =
            E0_LAG(w, n, 3, 32u) ^ E0_LAG(w, n, 3, 224u) ^ E0_LAG(w, n, 3, 288u) ^ E0_LAG(w, n, 3, 312u);
}

/* The combiner of e0_byte on one byte of taps from each register. */
static inline __attribute__((always_inline)) uint8_t e0_combine(unsigned *blend, uint32_t a1, uint32_t a2,
                                                                uint32_t a3, uint32_t a4) {
    const uint32_t bits =
        e0_grouped_bits[a1] + e0_grouped_bits[a2] + e0_grouped_bits[a3] + e0_grouped_bits[a4];
    unsigned first = e0_triples[*blend][(bits >> 12) & 127u];
    unsigned middle = e0_triples[first & 15u][(bits >> 5) & 127u];
    unsigned last = e0_pairs[middle & 15u][bits & 31u];
    *blend = last & 15u;
    return (uint8_t)((first >> 4) | ((middle >> 4) << 3) | ((last >> 4) << 6));
}
#define E0_COMBINE(shift)                                                                                    \
    e0_combine(&blend, (t1 >> (shift)) & 255u, (t2 >> (shift)) & 255u, (t3 >> (shift)) & 255u,               \
               (t4 >> (shift)) & 255u)

static inline __attribute__((always_inline)) void e0_stream_payload(e0_state_t *st, uint8_t *out,
                                                                    size_t len) {
    uint32_t w[E0_WINDOW_WORDS][4];
    memset(w, 0, E0_FIRST_WORD * sizeof(w[0]));
    w[1][0] = st->r1 >> 24;
    w[1][1] = st->r2 >> 24;
    w[2][2] = st->r3_lo;
    w[1][2] = st->r3_hi;
    w[2][3] = st->r4_lo;
    w[1][3] = st->r4_hi;
    /* Step j enters stream byte j + 11 (registers 1, 2) or j + 12 (3, 4): a word is complete after
     * steps 0, 4, ... or 3, 7, ... */
    for (unsigned j = 0; j < E0_WARM_STEPS; j++) {
        e0_shift(st);
        if ((j & 3u) == 0u) {
            w[(j + 11u) / 4u][0] = st->r1;
            w[(j + 11u) / 4u][1] = st->r2;
        } else if ((j & 3u) == 3u) {
            w[(j + 12u) / 4u][2] = st->r3_lo;
            w[(j + 12u) / 4u][3] = st->r4_lo;
        }
    }
    unsigned blend = st->blend;
    unsigned filled = E0_FIRST_WORD; /* words of the window made */
    unsigned word = 2;               /* the word holding payload byte j's taps */
    size_t j = 0;
    while (j < len) {
        if (word == filled) {
            if (filled == E0_WINDOW_WORDS) {
                memmove(w, w[E0_CHUNK_WORDS], E0_KEEP_WORDS * sizeof(w[0]));
                filled = word = E0_KEEP_WORDS;
            }
            unsigned need = word + (unsigned)((len - j + 3u) / 4u);
            unsigned to = need < E0_WINDOW_WORDS ? need : E0_WINDOW_WORDS;
            e0_stream_words(w, filled, to);
            filled = to;
        }
        const uint32_t t1 = w[word][0], t2 = w[word][1], t3 = w[word][2], t4 = w[word][3];
        word++;
        if (len - j >= 4u) {
            out[j] = E0_COMBINE(24u);
            out[j + 1u] = E0_COMBINE(16u);
            out[j + 2u] = E0_COMBINE(8u);
            out[j + 3u] = E0_COMBINE(0u);
            j += 4u;
        } else {
            for (unsigned shift = 24u; j < len; shift -= 8u)
                out[j++] = E0_COMBINE(shift);
        }
    }
}

/* The state at clock 40 (registers, and the blend after clock 39's sample)
 * and the input bits still to enter: bit t - 32 of in_hi[k] at tick t. */

BR_PKT_HOT static void e0_packet(const uint8_t kc_prime[16], const uint8_t master_bd_addr[6], uint32_t clk,
                                 uint8_t *data, size_t len, bool apply_xor) {
    e0_state_t st;
    uint32_t in_hi[4];
    e0_setup(kc_prime, master_bd_addr, clk, &st, in_hi);

    /* Mix up to t = 239, a byte at a time; the last sixteen bytes are Z[0..15]. "It is a parallel load and no
     * update of the blend registers is done": the blend value the last symbol was made with stays. */
    uint8_t z[E0_KEPT_BYTES];
    uint8_t blend_at_last = 0;
    for (uint8_t b = 0; b < E0_MIX_BYTES; b++) {
        const uint8_t t = (uint8_t)(E0_SERIAL_END + 8u * b);
        uint8_t in[4] = {0u, 0u, 0u, 0u};
        if (t < E0_INPUT_END) {
            for (uint8_t k = 0; k < 4u; k++) {
                in[k] = (uint8_t)e0_rev8((in_hi[k] >> (t - 32u)) & 0xFFu);
            }
        }
        const uint8_t symbols = e0_byte(&st, in, (b + 1u == E0_MIX_BYTES) ? &blend_at_last : NULL);
        if (b >= E0_MIX_BYTES - E0_KEPT_BYTES) {
            z[b - (E0_MIX_BYTES - E0_KEPT_BYTES)] = symbols;
        }
    }

    /* Figure 4.6: Z[0..15] into the registers, the LSB of each octet in the lower position. */
    st.blend = blend_at_last;
    st.r1 = (uint32_t)z[0] | ((uint32_t)z[4] << 8) | ((uint32_t)z[8] << 16) | ((uint32_t)(z[12] & 1u) << 24);
    st.r2 = (uint32_t)z[1] | ((uint32_t)z[5] << 8) | ((uint32_t)z[9] << 16) | ((uint32_t)(z[12] >> 1) << 24);
    st.r3_lo = (uint32_t)z[2] | ((uint32_t)z[6] << 8) | ((uint32_t)z[10] << 16) | ((uint32_t)z[13] << 24);
    st.r3_hi = z[15] & 1u;
    st.r4_lo = (uint32_t)z[3] | ((uint32_t)z[7] << 8) | ((uint32_t)z[11] << 16) | ((uint32_t)z[14] << 24);
    st.r4_hi = (uint32_t)z[15] >> 1;

    /* The input pins stay low for the entire payload. Select the destination
     * operation once so neither loop needs another buffer or a mode check. */
    static const uint8_t no_input[4];
    if (!apply_xor && len >= E0_STREAM_MIN) {
        e0_stream_payload(&st, data, len);
    } else if (apply_xor) {
        for (size_t i = 0; i < len; ++i)
            data[i] ^= e0_byte(&st, no_input, NULL);
    } else {
        for (size_t i = 0; i < len; ++i)
            data[i] = e0_byte(&st, no_input, NULL);
    }
}

/* ==== E0 bit-sliced: up to 32 key streams (one session key, different clocks) at once ====
 *
 * Bit i of every word below belongs to instance i. Each register is kept as its bit stream, a word per tick,
 * using chunks of 64 ticks with the preceding feedback history carried forward. A tick reads the four output
 * taps (positions 24, 24, 32, 32), runs the combiner as word logic (the four tap bits summed by half adders,
 * plus the 2-bit carry state c_t, halved; c_t+1 = s ^ c_t ^ T2(c_t-1)), and shifts in the feedback (positions
 * = the feedback lags, plus the input bits until tick 55). The setup to clock 40 runs per instance (e0_setup)
 * and enters by 32x32 bit transposes, as do the outputs. Per output byte and instance this costs a fraction
 * of the byte-wise path; br_crypto_e0_keystream remains the reference it is checked against (test_e0_sliced).
 */
/* 32x32 bit transpose: bit i of a[k] <-> bit k of a[i]. */
#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
/* First exchange halfwords, then bytes. For the three remaining stages
 * zip the words to pair indices differing by 4, 2 and 1 in turn. The
 * third zip restores lane order. All callers use 16-byte aligned rows. */
#define E0_ZIP(x, y, w, v)                                                                                   \
    "ee.vzip." #w " " #x ", " #y "\n"                                                                        \
    "ee.vunzip." #v " " #x ", " #y "\n"
#define E0_NARROW(m, n)                                                                                      \
    "ssr %[" #n "]\n"                                                                                        \
    "ee.vsr.32 q2, q0\n"                                                                                     \
    "ee.xorq q2, q2, q1\n"                                                                                   \
    "ee.andq q2, q2, " #m "\n"                                                                               \
    "ee.vsl.32 q3, q2\n"                                                                                     \
    "ee.xorq q1, q1, q2\n"                                                                                   \
    "ee.xorq q0, q0, q3\n"                                                                                   \
    "ee.vzip.32 q0, q1\n"
static void e0_transpose32(uint32_t a[32]) {
    static const uint32_t masks[] = {0x0f0f0f0fu, 0x33333333u, 0x55555555u};
    uint32_t *src = a, *dst = a;
    __asm__ volatile("ee.vld.128.ip q0, %[s], 16\n"
                     "ee.vld.128.ip q1, %[s], 16\n"
                     "ee.vld.128.ip q2, %[s], 16\n"
                     "ee.vld.128.ip q3, %[s], 16\n"
                     "ee.vld.128.ip q4, %[s], 16\n"
                     "ee.vld.128.ip q5, %[s], 16\n"
                     "ee.vld.128.ip q6, %[s], 16\n"
                     "ee.vld.128.ip q7, %[s], 16\n" E0_ZIP(q0, q4, 16, 32) E0_ZIP(q1, q5, 16, 32)
                         E0_ZIP(q2, q6, 16, 32) E0_ZIP(q3, q7, 16, 32) E0_ZIP(q0, q2, 8, 16)
                             E0_ZIP(q1, q3, 8, 16) E0_ZIP(q4, q6, 8, 16)
                                 E0_ZIP(q5, q7, 8, 16) "ee.vst.128.ip q0, %[d], 16\n"
                                                       "ee.vst.128.ip q1, %[d], 16\n"
                                                       "ee.vst.128.ip q2, %[d], 16\n"
                                                       "ee.vst.128.ip q3, %[d], 16\n"
                                                       "ee.vst.128.ip q4, %[d], 16\n"
                                                       "ee.vst.128.ip q5, %[d], 16\n"
                                                       "ee.vst.128.ip q6, %[d], 16\n"
                                                       "ee.vst.128.ip q7, %[d], 16\n"
                     : [s] "+&r"(src), [d] "+&r"(dst)
                     :
                     : "memory");
    src = dst = a;
    __asm__ volatile("ee.vldbc.32 q4, %[a]\n"
                     "ee.vldbc.32 q5, %[b]\n"
                     "ee.vldbc.32 q6, %[c]\n"
                     "loop %[n], 1f\n"
                     "ee.vld.128.ip q0, %[s], 16\n"
                     "ee.vld.128.ip q1, %[s], 16\n" E0_NARROW(q4, four) E0_NARROW(q5, two)
                         E0_NARROW(q6, one) "ee.vst.128.ip q0, %[d], 16\n"
                                            "ee.vst.128.ip q1, %[d], 16\n"
                                            "1:\n"
                     : [s] "+&r"(src), [d] "+&r"(dst)
                     : [a] "r"(masks), [b] "r"(masks + 1), [c] "r"(masks + 2), [n] "r"(4), [four] "r"(4),
                       [two] "r"(2), [one] "r"(1)
                     : "memory");
}
#undef E0_NARROW
#undef E0_ZIP
#else
#define E0_SWAP(j, m)                                                                                        \
    for (unsigned k = 0; k < 32; k += 2 * (j))                                                               \
        for (unsigned l = k; l < k + (j); l++) {                                                             \
            uint32_t t = ((a[l] >> (j)) ^ a[l + (j)]) & (m);                                                 \
            a[l + (j)] ^= t;                                                                                 \
            a[l] ^= t << (j);                                                                                \
        }
static void e0_transpose32(uint32_t a[32]) {
    E0_SWAP(16, 0x0000FFFFu)
    E0_SWAP(8, 0x00FF00FFu)
    E0_SWAP(4, 0x0F0F0F0Fu)
    E0_SWAP(2, 0x33333333u)
    E0_SWAP(1, 0x55555555u)
}
#undef E0_SWAP
#endif

/* Each register's bit stream, a word per tick: e0_hist[k][j] is the bit register k + 1 took in at tick
 * T - E0_HIST + j, T the first tick of the current chunk; register position p at tick t is the bit taken in
 * at t - p. A chunk first extends each stream by its feedback (one register at a time, so its taps stay in
 * registers), then runs the combiner over the four output taps (positions 24, 24, 32, 32), then keeps the
 * last 39 words plus one for alignment. Static: br_crypto_e0_keystream_sliced is called from one task only
 * (not reentrant). */
enum { E0_HIST = 40, E0_CHUNK = 64 };
static S3BT_BSS_SCRATCH uint32_t e0_hist[4][E0_HIST + E0_CHUNK] __attribute__((aligned(16)));

#define E0_STREAM(k, l1, l2, l3, l4)                                                                         \
    do {                                                                                                     \
        uint32_t *h = &e0_hist[k][E0_HIST];                                                                  \
        for (unsigned i = 0; i < n; i++, h++)                                                                \
            h[0] = h[-(l1)] ^ h[-(l2)] ^ h[-(l3)] ^ h[-(l4)] ^ (in ? in[i][k] : 0u);                         \
    } while (0)

#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
/* Four consecutive ticks are independent (minimum feedback lag four).
 * Three lags are multiples of four. Funnel the two aligned loads for the
 * odd lag into one vector. The 40-word history keeps both loads in range.
 * Used only for a full chunk with no input, in the E0 preparer task. */
static void e0_feedback64(uint32_t *h, unsigned l1, unsigned l2, unsigned l3, unsigned l4) {
    const uint32_t *a = h - l1, *b = h - l2, *c = h - l3, *d = h - l4;
    for (unsigned i = 0; i < E0_CHUNK / 4; i++) {
        __asm__ volatile("ee.ld.128.usar.ip q0, %[d], 16\n"
                         "ee.ld.128.usar.ip q1, %[d], 0\n"
                         "ee.vld.128.ip q2, %[b], 16\n"
                         "ee.vld.128.ip q3, %[c], 16\n"
                         "ee.vld.128.ip q4, %[a], 16\n"
                         "ee.src.q q0, q0, q1\n"
                         "ee.xorq q2, q2, q3\n"
                         "ee.xorq q0, q0, q4\n"
                         "ee.xorq q0, q0, q2\n"
                         "ee.vst.128.ip q0, %[h], 16\n"
                         : [h] "+&r"(h), [a] "+&r"(a), [b] "+&r"(b), [c] "+&r"(c), [d] "+&r"(d)
                         :
                         : "memory");
    }
}

/* Keep c and its predecessor in registers across pairs of ticks. Each
 * tick replaces the predecessor with the new state. The second swaps
 * the roles back. Offsets are byte positions in e0_hist at ticks 0,1. */
_Static_assert(E0_HIST == 40 && E0_CHUNK == 64, "E0 combiner tap offsets");
#define E0_TICK(c1, c0, p1, p0, offset)                                                                      \
    "addmi %[d], %[h], 1280\n"                                                                               \
    "l32i %[a], %[h], 64+" #offset "\n"                                                                      \
    "l32i %[b], %[h], 480+" #offset "\n"                                                                     \
    "l32i %[c], %[h], 864+" #offset "\n"                                                                     \
    "l32i %[d], %[d], " #offset "\n"                                                                         \
    "xor %[e], %[a], %[b]\n"                                                                                 \
    "and %[a], %[a], %[b]\n"                                                                                 \
    "xor %[b], %[c], %[d]\n"                                                                                 \
    "and %[c], %[c], %[d]\n"                                                                                 \
    "and %[d], %[e], %[b]\n"                                                                                 \
    "xor %[e], %[e], %[b]\n" /* y0 */                                                                        \
    "xor %[b], %[a], %[c]\n"                                                                                 \
    "and %[a], %[a], %[c]\n"       /* y2 */                                                                  \
    "xor %[b], %[b], %[d]\n"       /* y1 */                                                                  \
    "and %[d], %[e], %[" #c0 "]\n" /* k0 */                                                                  \
    "xor %[e], %[e], %[" #c0 "]\n"                                                                           \
    "s32i %[e], %[z], " #offset "\n"                                                                         \
    "xor %[e], %[b], %[" #c1 "]\n"                                                                           \
    "and %[b], %[b], %[" #c1 "]\n"                                                                           \
    "or %[a], %[a], %[b]\n"                                                                                  \
    "xor %[c], %[" #p0 "], %[" #c1 "]\n"                                                                     \
    "xor %[" #p0 "], %[" #p0 "], %[" #p1 "]\n"                                                               \
    "xor %[" #p0 "], %[" #p0 "], %[" #c0 "]\n"                                                               \
    "xor %[" #p0 "], %[" #p0 "], %[e]\n"                                                                     \
    "xor %[" #p0 "], %[" #p0 "], %[d]\n" /* n0 */                                                            \
    "and %[d], %[d], %[e]\n"                                                                                 \
    "or %[a], %[a], %[d]\n"        /* s1 */                                                                  \
    "xor %[" #p1 "], %[c], %[a]\n" /* n1 */
#endif

/* `ticks` ticks for all instances; the carry state in c[] (c_t bits 1, 0, then c_t-1 bits 1, 0); input
 * words in[t][4] for the first ticks (NULL: none; at most one chunk); symbol words to z. */
static void e0_sliced_run(uint32_t c[4], const uint32_t (*in)[4], uint32_t *z, unsigned ticks) {
    uint32_t c1 = c[0], c0 = c[1], p1 = c[2], p0 = c[3];
    while (ticks) {
        const unsigned n = ticks < E0_CHUNK ? ticks : E0_CHUNK;
#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
        if (!in && n == E0_CHUNK) {
            e0_feedback64(&e0_hist[0][E0_HIST], 8, 12, 20, 25);
            e0_feedback64(&e0_hist[1][E0_HIST], 12, 16, 24, 31);
            e0_feedback64(&e0_hist[2][E0_HIST], 4, 24, 28, 33);
            e0_feedback64(&e0_hist[3][E0_HIST], 4, 28, 36, 39);
        } else
#endif
        {
            E0_STREAM(0, 8, 12, 20, 25);
            E0_STREAM(1, 12, 16, 24, 31);
            E0_STREAM(2, 4, 24, 28, 33);
            E0_STREAM(3, 4, 28, 36, 39);
        }
        in = NULL;
#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
        if (n == E0_CHUNK) {
            uint32_t a, b, u, d, e, *out = z, *h = e0_hist[0];
            __asm__ volatile(
                "loop %[pairs], 1f\n" E0_TICK(c1, c0, p1, p0, 0)
                    E0_TICK(p1, p0, c1, c0, 4) "addi %[z], %[z], 8\n"
                                               "addi %[h], %[h], 8\n"
                                               "1:\n"
                : [h] "+&r"(h), [z] "+&r"(out), [a] "=&r"(a), [b] "=&r"(b), [c] "=&r"(u), [d] "=&r"(d),
                  [e] "=&r"(e), [c1] "+&r"(c1), [c0] "+&r"(c0), [p1] "+&r"(p1), [p0] "+&r"(p0)
                : [pairs] "r"(E0_CHUNK / 2)
                : "memory");
        } else
#endif
        {
            const uint32_t *h1 = &e0_hist[0][E0_HIST - 24], *h2 = &e0_hist[1][E0_HIST - 24];
            const uint32_t *h3 = &e0_hist[2][E0_HIST - 32], *h4 = &e0_hist[3][E0_HIST - 32];
            for (unsigned i = 0; i < n; i++) {
                const uint32_t x1 = h1[i], x2 = h2[i], x3 = h3[i], x4 = h4[i];
                /* y = x1 + x2 + x3 + x4 in bit planes y0, y1, y2; z = y0 ^ c_t bit 0. */
                const uint32_t a = x1 ^ x2, b = x1 & x2, cc = x3 ^ x4, d = x3 & x4;
                const uint32_t y0 = a ^ cc, e3 = a & cc, y1 = b ^ d ^ e3, y2 = b & d;
                z[i] = y0 ^ c0;
                /* s = (y + c_t) >> 1; c_t+1 = s ^ c_t ^ T2(c_t-1), T2(x1, x0) = (x0, x1 ^ x0). */
                const uint32_t k0 = y0 & c0;
                const uint32_t s0 = y1 ^ c1 ^ k0;
                const uint32_t s1 = y2 | (y1 & c1) | (k0 & (y1 ^ c1));
                const uint32_t n1 = s1 ^ c1 ^ p0, n0 = s0 ^ c0 ^ p1 ^ p0;
                p1 = c1;
                p0 = c0;
                c1 = n1;
                c0 = n0;
            }
        }
        for (unsigned k = 0; k < 4; k++) {
#if defined(__XTENSA__) && defined(CONFIG_IDF_TARGET_ESP32S3)
            /* An entire 64-tick chunk leaves disjoint aligned ranges.
             * Move the ten vectors forward before the next feedback pass. */
            if (n == E0_CHUNK) {
                uint32_t *dst = e0_hist[k], *src = dst + E0_CHUNK;
                __asm__ volatile("loop %[pairs], 1f\n"
                                 "ee.vld.128.ip q0, %[src], 16\n"
                                 "ee.vld.128.ip q1, %[src], 16\n"
                                 "ee.vst.128.ip q0, %[dst], 16\n"
                                 "ee.vst.128.ip q1, %[dst], 16\n"
                                 "1:\n"
                                 : [src] "+&r"(src), [dst] "+&r"(dst)
                                 : [pairs] "r"(E0_HIST / 8)
                                 : "memory");
                continue;
            }
#endif
            for (unsigned j = 0; j < E0_HIST; j++)
                e0_hist[k][j] = e0_hist[k][j + n];
        }
        z += n;
        ticks -= n;
    }
    c[0] = c1;
    c[1] = c0;
    c[2] = p1;
    c[3] = p0;
}

void br_crypto_e0_keystream_sliced(const uint8_t key[16], const uint8_t addr[6], const uint32_t *clk,
                                   unsigned count, uint8_t *out, size_t stride, size_t len) {
    br_crypto_e0_keystream_sliced_masked(key, addr, clk, count, out, stride, len, NULL);
}

void br_crypto_e0_keystream_sliced_masked(const uint8_t key[16], const uint8_t addr[6], const uint32_t *clk,
                                          unsigned count, uint8_t *out, size_t stride, size_t len,
                                          const uint32_t *const *masks) {
    uint32_t carry[4];
    br_crypto_e0_sliced_begin(key, addr, clk, count, carry);
    br_crypto_e0_sliced_emit(carry, count, out, stride, 0, len, masks);
}

void br_crypto_e0_sliced_begin(const uint8_t key[16], const uint8_t addr[6], const uint32_t *clk,
                               unsigned count, uint32_t carry[4]) {
    static const uint8_t lengths[4] = {25u, 31u, 33u, 39u};
    /* Static scratch (single caller), so the E0 task's stack stays small. */
    static S3BT_BSS_SCRATCH uint32_t w[4][2][32] __attribute__((aligned(16))),
        in[4][32] __attribute__((aligned(16))), blend[32] __attribute__((aligned(16))), zmix[200];
    /* At full width every lane consumed by a transpose is overwritten. */
    if (count < 32) {
        memset(w, 0, sizeof(w));
        memset(in, 0, sizeof(in));
        memset(blend, 0, sizeof(blend));
    }
    for (unsigned i = 0; i < count; i++) {
        e0_state_t st;
        uint32_t in_hi[4];
        e0_setup(key, addr, clk[i], &st, in_hi);
        w[0][0][i] = st.r1;
        w[1][0][i] = st.r2;
        w[2][0][i] = st.r3_lo;
        w[2][1][i] = st.r3_hi;
        w[3][0][i] = st.r4_lo;
        w[3][1][i] = st.r4_hi;
        for (unsigned k = 0; k < 4; k++)
            in[k][i] = in_hi[k] >> 8; /* bit t - 40 at tick t */
        blend[i] = st.blend;
    }
    /* Clock 40's registers: position p (bit p - 1) was taken in at tick 40 - p. */
    memset(e0_hist, 0, sizeof(e0_hist));
    for (unsigned k = 0; k < 4; k++)
        for (unsigned half = 0; half < (lengths[k] > 32u ? 2u : 1u); half++) {
            e0_transpose32(w[k][half]);
            unsigned n = lengths[k] - 32u * half;
            if (n > 32u)
                n = 32u;
            for (unsigned q = 0; q < n; q++)
                e0_hist[k][E0_HIST - 1u - (32u * half + q)] = w[k][half][q];
        }
    uint32_t inputs[16][4];
    for (unsigned k = 0; k < 4; k++) {
        e0_transpose32(in[k]);
        for (unsigned t = 0; t < 16; t++)
            inputs[t][k] = in[k][t];
    }
    e0_transpose32(blend);
    uint32_t c[4] = {blend[1], blend[0], blend[3], blend[2]};

    /* Mix t = 40..239: inputs until 55; Z[0..15] are ticks 112..239. The blend the last symbol was made with
     * stays ("no update of the blend registers is done"). */
    e0_sliced_run(c, inputs, zmix, 16);
    e0_sliced_run(c, NULL, zmix + 16, 183);
    uint32_t c_last[4] = {c[0], c[1], c[2], c[3]};
    e0_sliced_run(c, NULL, zmix + 199, 1);
    const uint32_t *zk = zmix + 72; /* tick 112 */
    /* Figure 4.6: Z byte j, bit b (tick 8 j + b) to register positions, as history before tick 240. */
    static const uint8_t bytes_of[4][4] = {{0, 4, 8, 12}, {1, 5, 9, 12}, {2, 6, 10, 13}, {3, 7, 11, 14}};
    for (unsigned k = 0; k < 4; k++)
        for (unsigned q = 0; q < lengths[k]; q++) {
            unsigned byte, bit;
            if (q < 24u) {
                byte = bytes_of[k][q / 8u];
                bit = q % 8u;
            } else if (k < 2u) {
                byte = 12;
                bit = q - 24u + k;
            } else if (q < 32u) {
                byte = bytes_of[k][3];
                bit = q - 24u;
            } else {
                byte = 15;
                bit = q - 32u + (k - 2u);
            }
            e0_hist[k][E0_HIST - 1u - q] = zk[8u * byte + bit];
        }
    memcpy(carry, c_last, sizeof(c_last));
}

void br_crypto_e0_sliced_emit(uint32_t c[4], unsigned count, uint8_t *out, size_t stride, size_t from,
                              size_t len, const uint32_t *const *masks) {
    /* Payload: 64 ticks (eight bytes of every instance) per run, transposed 32 ticks at a time. */
    for (size_t at = from; at < len; at += 8u) {
        uint32_t z[64] __attribute__((aligned(16)));
        const size_t bytes = len - at < 8u ? len - at : 8u;
        /* The final carry state is discarded. Finish the vector chunk,
         * including the otherwise uninitialised tail of the transpose. */
        e0_sliced_run(c, NULL, z, E0_CHUNK);
        /* Fuse both transposes with whitening and write each PSRAM
         * row once per eight bytes. No readback of the batch. */
        if (masks && bytes == 8 && !(((uintptr_t)out | stride) & 3u)) {
            e0_transpose32(z);
            e0_transpose32(z + 32);
            for (unsigned i = 0; i < count; i++) {
                const uint32_t *m = masks[i] + at / 4;
                uint32_t pair[2] = {z[i] ^ m[0], z[i + 32] ^ m[1]};
                __builtin_memcpy(__builtin_assume_aligned(out + i * stride + at, 4), pair, 8);
            }
            continue;
        }
        for (size_t half = 0; half < bytes; half += 4u) {
            uint32_t *zh = z + 8u * half;
            e0_transpose32(zh);
            if (masks)
                for (unsigned i = 0; i < count; i++)
                    zh[i] ^= masks[i][(at + half) / 4];
            const size_t n = bytes - half < 4u ? bytes - half : 4u;
            uint8_t *o = out + at + half;
            if (n == 4u && !(((uintptr_t)o | stride) & 3u)) {
                for (unsigned i = 0; i < count; i++, o += stride)
                    *(uint32_t *)o = zh[i]; /* little-endian */
            } else {
                for (unsigned i = 0; i < count; i++, o += stride)
                    for (size_t b = 0; b < n; b++)
                        o[b] = (uint8_t)(zh[i] >> (8u * b));
            }
        }
    }
}

void br_crypto_e0_keystream(const uint8_t key[16], const uint8_t addr[6], uint32_t clk, uint8_t *out,
                            size_t len) {
    e0_packet(key, addr, clk, out, len, false);
}

BR_PKT_HOT void br_crypto_e0_xor(const uint8_t key[16], const uint8_t addr[6], uint32_t clk, uint8_t *data,
                                 size_t len) {
    if (len)
        e0_packet(key, addr, clk, data, len, true);
}

/* ==== Portable SHA-256 & HMAC-SHA256 for Secure Simple Pairing (SSP) ==== */
static const uint32_t g_sha256_k[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

static inline uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

static void sha256_block(uint32_t h[8], const uint8_t blk[64]) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)blk[i * 4 + 0] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
               ((uint32_t)blk[i * 4 + 2] << 8) | ((uint32_t)blk[i * 4 + 3]);
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = rotr32(w[i - 15], 7u) ^ rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3);
        uint32_t s1 = rotr32(w[i - 2], 17u) ^ rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = hh + S1 + ch + g_sha256_k[i] + w[i];
        uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        hh = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
}

void br_sha256(const uint8_t *data, size_t len, uint8_t out32[32]) {
    uint32_t h[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                     0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    size_t off = 0;
    while (off + 64u <= len) {
        sha256_block(h, &data[off]);
        off += 64u;
    }
    uint8_t tail[128];
    memset(tail, 0, sizeof(tail));
    size_t rem = len - off;
    if (rem > 0u && data != NULL) {
        memcpy(tail, &data[off], rem);
    }
    tail[rem] = 0x80u;
    size_t pad_blocks = (rem >= 56u) ? 2u : 1u;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    size_t len_off = pad_blocks * 64u - 8u;
    for (int i = 0; i < 8; i++) {
        tail[len_off + (size_t)i] = (uint8_t)((bit_len >> (56 - i * 8)) & 0xFFu);
    }
    sha256_block(h, &tail[0]);
    if (pad_blocks == 2u) {
        sha256_block(h, &tail[64]);
    }
    for (int i = 0; i < 8; i++) {
        out32[i * 4 + 0] = (uint8_t)((h[i] >> 24) & 0xFFu);
        out32[i * 4 + 1] = (uint8_t)((h[i] >> 16) & 0xFFu);
        out32[i * 4 + 2] = (uint8_t)((h[i] >> 8) & 0xFFu);
        out32[i * 4 + 3] = (uint8_t)(h[i] & 0xFFu);
    }
}

void br_hmac_sha256(const uint8_t *key, size_t key_len, const uint8_t *msg, size_t msg_len,
                    uint8_t out32[32]) {
    uint8_t k0[64];
    memset(k0, 0, sizeof(k0));
    if (key_len > 64u) {
        uint8_t kh[32];
        br_sha256(key, key_len, kh);
        memcpy(k0, kh, 32);
    } else if (key_len > 0u && key != NULL) {
        memcpy(k0, key, key_len);
    }

    uint8_t inner_buf[64 + 128]; /* SSP messages are <= 80 bytes */
    if (msg_len > 128u) {
        msg_len = 128u;
    }
    for (int i = 0; i < 64; i++) {
        inner_buf[i] = (uint8_t)(k0[i] ^ 0x36u);
    }
    if (msg_len > 0u && msg != NULL) {
        memcpy(&inner_buf[64], msg, msg_len);
    }
    uint8_t inner_hash[32];
    br_sha256(inner_buf, 64u + msg_len, inner_hash);

    uint8_t outer_buf[64 + 32];
    for (int i = 0; i < 64; i++) {
        outer_buf[i] = (uint8_t)(k0[i] ^ 0x5Cu);
    }
    memcpy(&outer_buf[64], inner_hash, 32);
    br_sha256(outer_buf, sizeof(outer_buf), out32);
}

static void rev_copy(uint8_t *dst_be, const uint8_t *src_le, size_t n) {
    for (size_t i = 0; i < n; i++) {
        dst_be[i] = src_le[n - 1u - i];
    }
}

/* Core Spec Vol 2 Part H §7.3 & §7.7 Sample Data:
 * SSP SHA-256 / HMAC-SHA256 inputs are concatenated in MSB-first (big-endian) network order. f1, f2 and f3
 * are "HMAC-SHA-256(...) / 2^128": the most significant 128 bits, bytes [0..15] of the big-endian digest,
 * reversed back to LMP LSO-first order. g is "SHA-256(...) mod 2^32": the least significant 32 bits. Checked
 * against the sample data of Vol 2 Part G section 7.2 (test_official_sample_data). */
void br_ssp_f1(const uint8_t u24_le[24], const uint8_t v24_le[24], const uint8_t x16_le[16], uint8_t z,
               uint8_t out_c16_le[16]) {
    uint8_t key_be[16];
    uint8_t msg_be[49];
    rev_copy(key_be, x16_le, 16u);
    rev_copy(&msg_be[0], u24_le, 24u);
    rev_copy(&msg_be[24], v24_le, 24u);
    msg_be[48] = z;
    uint8_t mac_be[32];
    br_hmac_sha256(key_be, 16u, msg_be, 49u, mac_be);
    rev_copy(out_c16_le, &mac_be[0], 16u);
}

uint32_t br_ssp_g(const uint8_t u24_le[24], const uint8_t v24_le[24], const uint8_t x16_le[16],
                  const uint8_t y16_le[16]) {
    uint8_t msg_be[80];
    rev_copy(&msg_be[0], u24_le, 24u);
    rev_copy(&msg_be[24], v24_le, 24u);
    rev_copy(&msg_be[48], x16_le, 16u);
    rev_copy(&msg_be[64], y16_le, 16u);
    uint8_t digest_be[32];
    br_sha256(msg_be, 80u, digest_be);
    return ((uint32_t)digest_be[28] << 24) | ((uint32_t)digest_be[29] << 16) |
           ((uint32_t)digest_be[30] << 8) | ((uint32_t)digest_be[31]);
}

void br_ssp_f2_btlk(const uint8_t dhkey24_le[24], const uint8_t n1_16_le[16], const uint8_t n2_16_le[16],
                    const uint8_t bdaddr1_le[6], const uint8_t bdaddr2_le[6], uint8_t out_lk16_le[16]) {
    uint8_t key_be[24];
    uint8_t msg_be[48];
    rev_copy(key_be, dhkey24_le, 24u);
    rev_copy(&msg_be[0], n1_16_le, 16u);
    rev_copy(&msg_be[16], n2_16_le, 16u);
    /* KeyID = "btlk" = 0x62 0x74 0x6C 0x6B in MSB-first order */
    msg_be[32] = 0x62u;
    msg_be[33] = 0x74u;
    msg_be[34] = 0x6Cu;
    msg_be[35] = 0x6Bu;
    rev_copy(&msg_be[36], bdaddr1_le, 6u);
    rev_copy(&msg_be[42], bdaddr2_le, 6u);
    uint8_t mac_be[32];
    br_hmac_sha256(key_be, 24u, msg_be, 48u, mac_be);
    rev_copy(out_lk16_le, &mac_be[0], 16u);
}

void br_ssp_f3(const uint8_t dhkey24_le[24], const uint8_t n1_16_le[16], const uint8_t n2_16_le[16],
               const uint8_t r16_le[16], const uint8_t iocap3_le[3], const uint8_t bdaddr1_le[6],
               const uint8_t bdaddr2_le[6], uint8_t out_e16_le[16]) {
    uint8_t key_be[24];
    uint8_t msg_be[63];
    rev_copy(key_be, dhkey24_le, 24u);
    rev_copy(&msg_be[0], n1_16_le, 16u);
    rev_copy(&msg_be[16], n2_16_le, 16u);
    rev_copy(&msg_be[32], r16_le, 16u);
    rev_copy(&msg_be[48], iocap3_le, 3u);
    rev_copy(&msg_be[51], bdaddr1_le, 6u);
    rev_copy(&msg_be[57], bdaddr2_le, 6u);
    uint8_t mac_be[32];
    br_hmac_sha256(key_be, 24u, msg_be, 63u, mac_be);
    rev_copy(out_e16_le, &mac_be[0], 16u);
}
