/* SPDX-License-Identifier: MIT */
/* DH5 media (Kconfig S3BT_MEDIA_DH5), checked on the host:
 *  (a) the DH5 air bits the library builds (br_air_build_packet_tx_crc, in-payload request, and the aligned
 *      br_air_write_media) against a reference encoder written here from the Core Spec (Vol 2 Part B: 6.3
 * access code, 6.4 header, 6.6 payload header, 7.1 HEC and CRC, 7.2 whitening, 7.4 1/3 FEC; bits LSB first),
 * plain and with a key stream, at several clocks and lengths up to the largest the 255-byte raw buffer holds;
 *  (b) the air timing of the longest DH5 against its 5 slots, the TX reservation, and the reply clock and
 * media cadence (radio/media_slots.h, which radio.c uses); (c) the packing: exchanges a second for SBC
 * bitpool 35, 44.1 kHz joint stereo, DH3 against DH5. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "br_air.h"
#include "br_proto.h"
#include "br_rate.h"
#include "media_slots.h"

static int failures;
#define CHECK(c, ...)                                                                                        \
    do {                                                                                                     \
        if (!(c)) {                                                                                          \
            failures++;                                                                                      \
            printf("FAIL line %d: ", __LINE__);                                                              \
            printf(__VA_ARGS__);                                                                             \
            printf("\n");                                                                                    \
        }                                                                                                    \
    } while (0)

/* ---- Reference encoder: one bit at a time, as the spec draws it. ---- */
typedef struct {
    uint8_t b[4096];
    unsigned n;
} bits_t;
static void put(bits_t *s, unsigned bit) {
    s->b[s->n++] = (uint8_t)(bit & 1u);
}
static void put_lsb(bits_t *s, uint64_t v, unsigned n) {
    for (unsigned i = 0; i < n; i++)
        put(s, (unsigned)(v >> i));
}

/* 6.3.3.1: sync word from the LAP. PN p0..p63 = 3F2A33DD69B121C1 (p0 first, the spec's left bit), i.e. bit i
 * of 0x83848D96BBCC54FC; g(D) = octal 260534236651. The 30 information bits are the LAP and the appended
 * Barker bits (a24..a29 = 0,0,1,1,0,1 when a23 is 0, else 1,1,0,0,1,0), XORed with p34..p63; the 34 parity
 * bits are the remainder of x(D) D^34 by g(D); the whole 64 bits are XORed with p0..p63 again. */
static uint64_t ref_sync(uint32_t lap) {
    uint64_t pn = 0;
    static const char *pn_hex = "3F2A33DD69B121C1";
    for (unsigned i = 0; i < 64; i++) {
        unsigned nib = (unsigned)strtoul((char[]){pn_hex[i / 4], 0}, NULL, 16);
        pn |= (uint64_t)((nib >> (3 - i % 4)) & 1u) << i;
    }
    uint64_t g = 0;
    for (const char *o = "260534236651"; *o; o++)
        g = g << 3 | (uint64_t)(*o - '0');
    static const uint8_t barker0[6] = {0, 0, 1, 1, 0, 1}, barker1[6] = {1, 1, 0, 0, 1, 0};
    uint64_t a = lap & 0xffffffu;
    for (unsigned i = 0; i < 6; i++)
        a |= (uint64_t)((lap & 0x800000u) ? barker1[i] : barker0[i]) << (24 + i);
    uint64_t x = a ^ (pn >> 34);
    uint64_t r = x << 34; /* bits 34..63 */
    for (int d = 63; d >= 34; d--)
        if ((r >> d) & 1u)
            r ^= g << (d - 34);
    return ((x << 34) | (r & ((UINT64_C(1) << 34) - 1))) ^ pn;
}

/* 7.1.1: HEC. Eight-stage LFSR, g(D) = D^8 + D^7 + D^5 + D^2 + D + 1, stage k = coefficient of D^k; the UAP
 * is loaded UAP0 into stage 0; each header bit (first transmitted first) XOR stage 7 is fed back into stage 0
 * and the taps; the HEC is then sent from stage 7 down to stage 0. Returned with the first-sent bit in bit 0.
 */
static uint8_t ref_hec(uint16_t hdr10, uint8_t uap) {
    uint8_t r[8];
    for (unsigned k = 0; k < 8; k++)
        r[k] = (uap >> k) & 1u;
    for (unsigned i = 0; i < 10; i++) {
        unsigned fb = ((hdr10 >> i) & 1u) ^ r[7];
        for (unsigned k = 7; k > 0; k--)
            r[k] = r[k - 1];
        r[0] = (uint8_t)fb;
        r[1] ^= fb;
        r[2] ^= fb;
        r[5] ^= fb;
        r[7] ^= fb;
    }
    uint8_t out = 0;
    for (unsigned k = 0; k < 8; k++)
        out |= (uint8_t)(r[7 - k] << k);
    return out;
}

/* 7.1.2: CRC-16, g(D) = D^16 + D^12 + D^5 + 1, the register's stages 0..7 loaded with UAP0..UAP7 and 8..15
 * with zero; payload bits in (first transmitted first); sent from stage 15 down to stage 0. */
static uint16_t ref_crc(const uint8_t *bytes, unsigned n, uint8_t uap) {
    uint8_t r[16] = {0};
    for (unsigned k = 0; k < 8; k++)
        r[k] = (uap >> k) & 1u;
    for (unsigned i = 0; i < n * 8; i++) {
        unsigned fb = ((bytes[i / 8] >> (i % 8)) & 1u) ^ r[15];
        for (unsigned k = 15; k > 0; k--)
            r[k] = r[k - 1];
        r[0] = (uint8_t)fb;
        r[5] ^= fb;
        r[12] ^= fb;
    }
    uint16_t out = 0;
    for (unsigned k = 0; k < 16; k++)
        out |= (uint16_t)(r[15 - k] << k);
    return out;
}

/* 7.2: whitening, g(D) = D^7 + D^4 + 1, stages 0..5 loaded with CLK1..CLK6 and stage 6 with 1. Each step
 * sends stage 6 out, feeds it into stage 0 and XORs it into stage 4. One register runs on from the header
 * into the payload. */
typedef struct {
    uint8_t r[7];
} white_t;
static void white_init(white_t *w, uint32_t clk) {
    for (unsigned k = 0; k < 6; k++)
        w->r[k] = (clk >> (k + 1)) & 1u;
    w->r[6] = 1;
}
static unsigned white_bit(white_t *w) {
    unsigned z = w->r[6];
    for (unsigned k = 6; k > 0; k--)
        w->r[k] = w->r[k - 1];
    w->r[0] = (uint8_t)z;
    w->r[4] ^= z;
    return z;
}

/* A whole DH3/DH5 as the C6/S3 in-payload request carries it: the 8 bits before the sync word whose last four
 * are the preamble (6.3.1: 1010 when s0 is 1, else 0101, in sending order), the sync word, the trailer (1010
 * after s63 = 0, else 0101 ... both alternate from the neighbouring bit), the header (LT_ADDR 3, TYPE 4,
 * FLOW, ARQN, SEQN, HEC 8: whitened, each bit sent three times), then the whitened payload: header (LLID 2,
 * FLOW 1, LENGTH 10, 3 undefined zero bits), body, CRC; with a key stream the payload and CRC are XORed with
 * it before whitening (E0 then whitening, Part B 7 Figure 7.1). Returns the request's bytes in out. */
static unsigned ref_request(uint32_t lap, uint8_t uap, uint32_t clk, uint8_t type, uint8_t seqn, uint8_t arqn,
                            uint8_t llid, const uint8_t *payload, unsigned len, const uint8_t *key,
                            uint8_t *out) {
    bits_t s = {.n = 0};
    uint64_t sw = ref_sync(lap);
    put_lsb(&s, (sw & 1u) ? 0x5 : 0xA, 4); /* BLE side: alternating up to the preamble */
    put_lsb(&s, (sw & 1u) ? 0x5 : 0xA, 4); /* preamble: 1,0,1,0 when s0 = 1 */
    put_lsb(&s, sw, 64);
    put_lsb(&s, (sw >> 63) ? 0xA : 0x5, 4); /* trailer: 0,1,0,1 after s63 = 1 */
    uint16_t h10 = (uint16_t)(1u | (type << 3) | (1u << 7) | ((unsigned)arqn << 8) | ((unsigned)seqn << 9));
    uint32_t h18 = h10 | (uint32_t)ref_hec(h10, uap) << 10;
    white_t w;
    white_init(&w, clk);
    for (unsigned i = 0; i < 18; i++) {
        unsigned b = ((h18 >> i) & 1u) ^ white_bit(&w);
        put(&s, b);
        put(&s, b);
        put(&s, b);
    }
    uint8_t body[400];
    uint16_t ph = (uint16_t)(llid | (1u << 2) | (len << 3));
    body[0] = (uint8_t)ph;
    body[1] = (uint8_t)(ph >> 8);
    memcpy(body + 2, payload, len);
    uint16_t crc = ref_crc(body, len + 2, uap);
    body[len + 2] = (uint8_t)crc;
    body[len + 3] = (uint8_t)(crc >> 8);
    for (unsigned i = 0; i < len + 4; i++) {
        uint8_t byte = body[i] ^ (key ? key[i] : 0);
        for (unsigned k = 0; k < 8; k++)
            put(&s, ((byte >> k) & 1u) ^ white_bit(&w));
    }
    unsigned bytes = (s.n + 7) / 8;
    memset(out, 0, bytes);
    for (unsigned i = 0; i < s.n; i++)
        out[i / 8] |= (uint8_t)(s.b[i] << (i % 8));
    return bytes;
}
/* The whitening of the payload part alone (for a key stream that already carries it). */
static void ref_payload_whitening(uint32_t clk, uint8_t *out, unsigned n) {
    white_t w;
    white_init(&w, clk);
    for (unsigned i = 0; i < 18; i++)
        white_bit(&w);
    for (unsigned i = 0; i < n; i++) {
        out[i] = 0;
        for (unsigned k = 0; k < 8; k++)
            out[i] |= (uint8_t)(white_bit(&w) << k);
    }
}

static uint32_t rng = 12345;
static uint8_t rnd(void) {
    rng = rng * 1103515245u + 12345u;
    return (uint8_t)(rng >> 16);
}

/* (a) */
static void check_bits(void) {
    /* The building blocks first: a disagreement here names the part. */
    for (uint32_t lap = 0; lap < 0x1000000u; lap += 0x10101u)
        CHECK(ref_sync(lap) == br_syncword_from_lap(lap), "sync word lap %06x", (unsigned)lap);
    CHECK(ref_sync(0x9E8B33u) == br_syncword_from_lap(0x9E8B33u), "GIAC sync word");
    for (unsigned uap = 0; uap < 256; uap += 7)
        for (unsigned h = 0; h < 1024; h++)
            if (ref_hec((uint16_t)h, (uint8_t)uap) != br_hec_compute((uint16_t)h, (uint8_t)uap)) {
                CHECK(0, "HEC hdr %03x uap %02x", h, uap);
                uap = 256;
                break;
            }
    for (unsigned t = 0; t < 50; t++) {
        uint8_t buf[240];
        unsigned n = 1 + rnd() % 238;
        for (unsigned i = 0; i < n; i++)
            buf[i] = rnd();
        uint8_t uap = rnd();
        CHECK(ref_crc(buf, n, uap) == br_crc16_compute(buf, n, uap), "CRC n %u", n);
    }

    static const unsigned lengths[] = {1, 17, 27, 100, 171, 183, 184, 200, 233, BR_RAW_DH5_BYTES};
    static const uint32_t laps[] = {0x123456u, 0x9E8B33u, 0xA5F00Fu};
    unsigned checked = 0;
    for (unsigned li = 0; li < sizeof laps / sizeof *laps; li++)
        for (unsigned clki = 0; clki < 6; clki++)
            for (unsigned k = 0; k < sizeof lengths / sizeof *lengths; k++)
                for (unsigned enc = 0; enc < 2; enc++) {
                    const uint32_t lap = laps[li];
                    const uint8_t uap = (uint8_t)(0x5Au + 37u * li);
                    const uint32_t clk =
                        ((0x0123450u + 0x3a74c4u * clki) & 0x0ffffffcu); /* central slots: CLK[1:0] = 0 */
                    const unsigned len = lengths[k];
                    const uint8_t type = len > BR_MAX_DH3_BYTES ? BR_PKT_DH5
                                         : (clki & 1)           ? BR_PKT_DH5
                                                                : BR_PKT_DH3;
                    const uint8_t seqn = clki & 1, arqn = (clki >> 1) & 1, llid = (k & 1) ? 1 : 2;
                    uint8_t payload[BR_RAW_DH5_BYTES], key[BR_RAW_DH5_BYTES + 8];
                    for (unsigned i = 0; i < len; i++)
                        payload[i] = rnd();
                    for (unsigned i = 0; i < sizeof key; i++)
                        key[i] = rnd();
                    uint8_t ref[300];
                    unsigned ref_len = ref_request(lap, uap, clk, type, seqn, arqn, llid, payload, len,
                                                   enc ? key : NULL, ref);

                    /* The library: body = payload header + payload; with a key, the batch form (key stream
                     * with the clock's payload whitening folded in, br_cipher_prewhitened). */
                    const uint64_t sw = br_syncword_from_lap(lap);
                    uint8_t body[2 + BR_RAW_DH5_BYTES] __attribute__((aligned(4)));
                    unsigned hb = br_acl_hdr_pack(true, llid, 1, (uint16_t)len, body);
                    memcpy(body + hb, payload, len);
                    uint8_t stream[BR_RAW_DH5_BYTES + 8] __attribute__((aligned(4)));
                    ref_payload_whitening(clk, stream, len + 4);
                    for (unsigned i = 0; i < len + 4; i++)
                        stream[i] ^= enc ? key[i] : 0;
                    br_pkt_hdr_t h = {.lt_addr = 1, .type = type, .flow = 1, .arqn = arqn, .seqn = seqn};
                    static br_radio_tx_req_t tx;
                    bool ok = br_air_build_packet_tx_crc(sw, uap, br_whiten_seed_clk(clk), &h, body,
                                                         (uint16_t)(len + hb), NULL, br_cipher_prewhitened,
                                                         stream, 7, 0, BR_TX_MODE_IN_PAYLOAD, &tx);
                    CHECK(ok, "build type %u len %u", type, len);
                    if (!ok)
                        continue;
                    CHECK(tx.tx_len == ref_len && tx.tx_len == ms_request_bytes(len),
                          "request bytes %u, reference %u, model %u", tx.tx_len, ref_len,
                          ms_request_bytes(len));
                    CHECK(!memcmp(tx.tx_payload, ref, ref_len),
                          "built bits differ: type %u len %u clk %07x enc %u", type, len, (unsigned)clk, enc);
                    if (!enc) {
                        /* Plain: the whitening-only path (no cipher). */
                        static br_radio_tx_req_t plain;
                        ok = br_air_build_packet_tx_crc(sw, uap, br_whiten_seed_clk(clk), &h, body,
                                                        (uint16_t)(len + hb), NULL, NULL, NULL, 7, 0,
                                                        BR_TX_MODE_IN_PAYLOAD, &plain);
                        CHECK(ok && plain.tx_len == ref_len && !memcmp(plain.tx_payload, ref, ref_len),
                              "plain build len %u", len);
                    }
                    /* The aligned writer prog uses for media: 6 head bytes, the rest to exchange RAM. */
                    uint8_t head[6];
                    uint32_t ram[72];
                    memset(ram, 0xee, sizeof ram);
                    uint16_t crc = br_crc16_compute(body, len + hb, uap);
                    unsigned n = br_air_write_media(sw, uap, br_whiten_seed_clk(clk), &h, body, len + hb, crc,
                                                    stream, head, (volatile uint8_t *)ram);
                    CHECK(n == ref_len, "write_media length %u, reference %u", n, ref_len);
                    CHECK(n && !memcmp(head, ref, 6) && !memcmp(ram, ref + 6, ref_len - 6),
                          "write_media bits type %u len %u", type, len);
                    checked++;
                }
    /* One byte more than the raw buffer holds is refused by both builders. */
    {
        uint8_t body[2 + BR_RAW_DH5_BYTES + 4] __attribute__((aligned(4))) = {0}, head[6];
        uint8_t stream[BR_RAW_DH5_BYTES + 8] __attribute__((aligned(4))) = {0};
        uint32_t ram[72];
        br_pkt_hdr_t h = {.lt_addr = 1, .type = BR_PKT_DH5, .flow = 1};
        static br_radio_tx_req_t tx;
        const unsigned len = BR_RAW_DH5_BYTES + 1;
        unsigned hb = br_acl_hdr_pack(true, 2, 1, (uint16_t)len, body);
        CHECK(!br_air_build_packet_tx_crc(0x1234567890abcdefull, 0x47, 0x55, &h, body, (uint16_t)(len + hb),
                                          NULL, NULL, NULL, 0, 0, BR_TX_MODE_IN_PAYLOAD, &tx),
              "a %u-byte DH5 does not fit", len);
        CHECK(!br_air_write_media(0x1234567890abcdefull, 0x47, 0x55, &h, body, len + hb, 0, stream, head,
                                  (volatile uint8_t *)ram),
              "write_media refuses %u bytes", len);
        CHECK(ms_request_bytes(BR_RAW_DH5_BYTES) == BR_RAW_BUF_MAX &&
                  ms_request_bytes(BR_RAW_DH5_BYTES + 1) > BR_RAW_BUF_MAX,
              "234 is the largest payload in 255 raw bytes");
    }
    printf(
        "(a) %u DH3/DH5 requests bit-exact against the reference (lengths 1..%u, 3 LAPs, 6 clocks, plain and "
        "keyed; both builders)\n",
        checked, BR_RAW_DH5_BYTES);
}

/* (b) */
static void check_timing(void) {
    const unsigned dh5_bytes = ms_request_bytes(BR_RAW_DH5_BYTES);   /* 255 */
    const unsigned dh3_bytes = ms_request_bytes(BR_MAX_DH3_BYTES);   /* 204 */
    const unsigned cap_bytes = ms_request_bytes(BR_DEFAULT_DH3_CAP); /* 189 */
    const unsigned dh5_end = ms_request_end_us(dh5_bytes), dh3_end = ms_request_end_us(dh3_bytes),
                   cap_end = ms_request_end_us(cap_bytes);
    const unsigned slot3 = 3 * BR_SLOT_US, slot5 = 5 * BR_SLOT_US;
    const unsigned margin_cap = slot3 - cap_end, margin3 = slot3 - dh3_end, margin5 = slot5 - dh5_end;
    printf("(b) Classic packet ends: DH5 %u B at %u us (5 slots %u us); DH3 %u B at %u us; DH3 %u B at %u us "
           "(3 slots "
           "%u us)\n",
           BR_RAW_DH5_BYTES, ms_classic_end_us(2, BR_RAW_DH5_BYTES), slot5, BR_MAX_DH3_BYTES,
           ms_classic_end_us(2, BR_MAX_DH3_BYTES), BR_DEFAULT_DH3_CAP,
           ms_classic_end_us(2, BR_DEFAULT_DH3_CAP), slot3);
    printf("    request ends (BLE CRC included) and room to the reply slot: DH5 %u B -> %u us, %u us; DH3 %u "
           "B -> %u us, "
           "%u us (reply fine 120 half-us); DH3 cap %u B -> %u us, %u us\n",
           dh5_bytes, dh5_end, margin5, dh3_bytes, dh3_end, margin3, cap_bytes, cap_end, margin_cap);
    CHECK(dh5_bytes == 255 && dh3_bytes == 204 && cap_bytes == 189, "request sizes %u %u %u", dh5_bytes,
          dh3_bytes, cap_bytes);
    CHECK(ms_classic_end_us(2, BR_RAW_DH5_BYTES) < slot5, "DH5 inside its 5 slots");
    CHECK(margin5 >= margin_cap,
          "DH5 room %u us at least the DH3 cap's %u us (which needed no reply fine offset)", margin5,
          margin_cap);
    /* TX reservation: the request runs from 60 us before the slot to its end; the DH5 keeps the DH3's slack.
     */
    const unsigned span3 = 2 * (dh3_end + 60), span5 = 2 * (dh5_end + 60); /* half-us */
    printf(
        "    TX reservation: DH3 %u half-us for a %u half-us request (slack %u); DH5 %u for %u (slack %u)\n",
        MS_TX_RESERVE_DH3, span3, MS_TX_RESERVE_DH3 - span3, (unsigned)MS_TX_RESERVE_DH5, span5,
        (unsigned)MS_TX_RESERVE_DH5 - span5);
    CHECK(MS_TX_RESERVE_DH5 - span5 == MS_TX_RESERVE_DH3 - span3, "same slack");
    CHECK(MS_TX_RESERVE_DH5 / 2 < slot5, "the TX reservation ends before the reply slot");
    CHECK(ms_tx_reserve(MS_FIVE_SLOTS) == MS_TX_RESERVE_DH5 && ms_tx_reserve(MS_THREE_SLOTS) == 3550 &&
              ms_tx_reserve(MS_ONE_SLOT) == 1000,
          "reservations");
    /* The grant read back in prog. */
    CHECK(ms_grant_width(MS_TX_RESERVE_DH5, true) == MS_FIVE_SLOTS, "DH5 grant");
    CHECK(ms_grant_width(3550, true) == MS_THREE_SLOTS && ms_grant_width(3550, false) == MS_THREE_SLOTS,
          "DH3 grant");
    CHECK(ms_grant_width(1000, true) == MS_ONE_SLOT && ms_grant_width(1000, false) == MS_ONE_SLOT,
          "1-slot grant");
    /* Reply slot: +10 half-slots (central slot + 5) after a DH5, +6 (+3) after a DH3, on a peripheral slot.
     */
    for (uint32_t clk = 0x0ffffff0u; clk != 0x10u; clk = (clk + 4) & 0x0fffffffu) {
        uint32_t r5 = ms_reply_clock(clk, MS_FIVE_SLOTS), r3 = ms_reply_clock(clk, MS_THREE_SLOTS);
        CHECK(((r5 - clk) & 0x0fffffffu) == 10 && (r5 & 3u) == 2, "DH5 reply clock %07x -> %07x",
              (unsigned)clk, (unsigned)r5);
        CHECK(((r3 - clk) & 0x0fffffffu) == 6 && (r3 & 3u) == 2, "DH3 reply clock");
    }
    /* A short packet in a DH5 grant starts on the grant's last central slot (+8), so its reply is at +10 too.
     */
    CHECK(ms_short_shift(MS_FIVE_SLOTS, false) == 8 && ms_short_shift(MS_THREE_SLOTS, false) == 4 &&
              ms_short_shift(MS_FIVE_SLOTS, true) == 0 && ms_short_shift(MS_ONE_SLOT, false) == 0,
          "short shift");
    CHECK((ms_short_shift(MS_FIVE_SLOTS, false) & 3u) == 0 &&
              ms_short_shift(MS_FIVE_SLOTS, false) + MS_ONE_SLOT == MS_FIVE_SLOTS,
          "short packet on a central slot, reply unchanged");
    /* Cadence: the reply window (1700 half-us from the reply slot) must end before the next exchange's
     * request starts (60 us before its slot). */
    const unsigned rx_window_us = 1700 / 2;
    for (unsigned width = MS_THREE_SLOTS; width <= MS_FIVE_SLOTS; width += 4) {
        unsigned iv = ms_media_interval(width, 12);
        unsigned window_end = width * 3125u / 10u + rx_window_us, next = iv * 3125u / 10u - 60u;
        printf("    %s: cadence %u half-slots, reply window ends %u us, next request at %u us\n",
               width == MS_FIVE_SLOTS ? "DH5" : "DH3", iv, window_end, next);
        CHECK(window_end <= next, "window overlaps the next exchange");
        if (width == MS_FIVE_SLOTS)
            CHECK(MS_FIVE_SLOTS * 3125u / 10u + rx_window_us > 12u * 3125u / 10u - 60u,
                  "12 would overlap (why 16)");
    }
    CHECK(ms_media_interval(MS_FIVE_SLOTS, 20) == 20 && ms_media_interval(MS_THREE_SLOTS, 8) == 8,
          "tuned cadence kept");
}

/* (c) */
static void check_packing(void) {
    const unsigned frame = 83, mtu = 679, sdu_capacity = 736, hz = 44100, samples = 128;
    const unsigned max_frames =
        72u * hz / (1000u * samples) > BR_RATE_MAX_FRAMES ? BR_RATE_MAX_FRAMES : 72u * hz / (1000u * samples);
    const unsigned local_mtu = sdu_capacity - 4;
    double per_s[2];
    for (unsigned five = 0; five < 2; five++) {
        const unsigned cap =
            five ? BR_RAW_DH5_BYTES : BR_MAX_DH3_BYTES; /* radio.c: wide_media_payload is 183 */
        const uint8_t max_frag = (uint8_t)((sdu_capacity + cap - 1) / cap);
        uint8_t k = 0, m = 0;
        bool ok = br_rate_packing_pref((uint16_t)frame, (uint16_t)cap,
                                       (uint16_t)(mtu < local_mtu ? mtu : local_mtu), max_frag,
                                       (uint8_t)max_frames, true, &k, &m);
        CHECK(ok, "packing");
        /* The radio's cut of that media packet (L2CAP header + RTP + SBC header + frames). */
        unsigned sdu = 4 + 12 + 1 + k * frame, left = sdu, frags = 0, sizes[8];
        while (left) {
            unsigned f = br_media_fragment_bytes(left, cap);
            sizes[frags++] = f;
            left -= f;
        }
        CHECK(frags == m, "fragments %u vs packing %u", frags, m);
        per_s[five] = (double)hz / samples / k * frags;
        const unsigned iv = ms_media_interval(five ? MS_FIVE_SLOTS : MS_THREE_SLOTS, 12);
        const double capacity = 1e6 / (iv * 312.5);
        printf("(c) %s: %u frames (%u-byte SDU) in %u packets of", five ? "DH5" : "DH3", k, sdu, frags);
        for (unsigned i = 0; i < frags; i++)
            printf(" %u", sizes[i]);
        printf(" B: %.1f exchanges/s; cadence %u half-slots carries %.1f/s: load %.1f %%\n", per_s[five], iv,
               capacity, 100.0 * per_s[five] / capacity);
    }
    printf("    DH5 needs %.1f %% fewer exchanges\n", 100.0 * (1.0 - per_s[1] / per_s[0]));
    CHECK(per_s[1] <= 0.76 * per_s[0], "a quarter fewer exchanges");
}

int main(void) {
    check_bits();
    check_timing();
    check_packing();
    if (failures) {
        printf("dh5_test: %d failures\n", failures);
        return 1;
    }
    puts("dh5_test passed");
    return 0;
}
