/* SPDX-License-Identifier: MIT */
#include "peer_codec.h"
#include <string.h>

uint32_t s3bt_peer_crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xffffffffu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++)
            c = c >> 1 ^ (0xedb88320u & -(c & 1u));
    }
    return ~c;
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}
static uint32_t get32(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static size_t name_len(const char *s) {
    size_t n = 0;
    while (n < PEER_NAME_MAX && s[n])
        n++;
    return n;
}

/* Shared validation; false rejects the whole blob. */
static int clean_rows(peer_row_t *rows, unsigned count) {
    for (unsigned i = 0; i < count; i++) {
        peer_row_t *r = &rows[i];
        static const uint8_t zero[6], ones[6] = {255, 255, 255, 255, 255, 255};
        if (!memcmp(r->address, zero, 6) || !memcmp(r->address, ones, 6))
            return 0;
        for (unsigned j = 0; j < i; j++)
            if (!memcmp(rows[j].address, r->address, 6))
                return 0;
        if (r->device_class & ~(0x00ffffffu | PEER_UNPAIRED))
            return 0;
        static const uint8_t nokey[16];
        if (!(r->device_class & PEER_UNPAIRED) && !memcmp(r->key, nokey, 16))
            r->device_class |= PEER_UNPAIRED;
        if (r->device_class & PEER_UNPAIRED)
            memset(r->key, 0, 16);
        for (size_t k = 0; k < PEER_NAME_MAX && r->name[k]; k++)
            if ((unsigned char)r->name[k] < 0x20 || r->name[k] == 0x7f)
                r->name[k] = '?';
        r->name[PEER_NAME_MAX] = 0;
    }
    return 1;
}

size_t s3bt_peer_encode(const peer_row_t *rows, unsigned count, int preferred, uint8_t *out, size_t cap) {
    if (count > 255 || preferred >= (int)count || preferred < -1)
        return 0;
    size_t need = 8 + 4;
    for (unsigned i = 0; i < count; i++)
        need += 6 + 16 + 4 + 1 + name_len(rows[i].name);
    if (need > cap)
        return 0;
    uint8_t *p = out;
    memcpy(p, "S3PE", 4);
    p[4] = 2;
    p[5] = count;
    p[6] = preferred + 1;
    p[7] = 0;
    p += 8;
    for (unsigned i = 0; i < count; i++) {
        const peer_row_t *r = &rows[i];
        memcpy(p, r->address, 6);
        memcpy(p + 6, r->key, 16);
        put32(p + 22, r->device_class);
        size_t n = name_len(r->name);
        p[26] = n;
        memcpy(p + 27, r->name, n);
        p += 27 + n;
    }
    put32(p, s3bt_peer_crc32(out, p - out));
    return need;
}

static int decode_v2(const uint8_t *in, size_t len, peer_row_t *rows, unsigned max, int *preferred) {
    if (len < 12 || in[4] != 2 || in[7] != 0)
        return -1;
    if (get32(in + len - 4) != s3bt_peer_crc32(in, len - 4))
        return -1;
    unsigned count = in[5];
    if (count > max || in[6] > count)
        return -1;
    const uint8_t *p = in + 8, *end = in + len - 4;
    for (unsigned i = 0; i < count; i++) {
        if (end - p < 27)
            return -1;
        peer_row_t *r = &rows[i];
        memset(r, 0, sizeof *r);
        memcpy(r->address, p, 6);
        memcpy(r->key, p + 6, 16);
        r->device_class = get32(p + 22);
        unsigned n = p[26];
        if (n > PEER_NAME_MAX || (size_t)(end - p) < 27 + n)
            return -1;
        memcpy(r->name, p + 27, n);
        p += 27 + n;
    }
    if (p != end)
        return -1;
    *preferred = (int)in[6] - 1;
    return count;
}

/* Format 1: the ESP32 struct {u8 version, count, preferred_row, reserved;
 * {address[6], key[16], pad[2], u32 class; char name[32]} rows[]}. */
static int decode_v1(const uint8_t *in, size_t len, peer_row_t *rows, unsigned max, int *preferred) {
    enum { row = 60 };
    if (len < 4 || in[0] != 1)
        return -1;
    unsigned count = in[1];
    if (count > max || len != 4 + count * row || in[2] > count)
        return -1;
    for (unsigned i = 0; i < count; i++) {
        const uint8_t *p = in + 4 + i * row;
        peer_row_t *r = &rows[i];
        memset(r, 0, sizeof *r);
        memcpy(r->address, p, 6);
        memcpy(r->key, p + 6, 16);
        r->device_class = get32(p + 24);
        size_t n = 0;
        while (n < 32 && p[28 + n])
            n++;
        if (n == 32)
            return -1; /* the old writer always terminated its names */
        memcpy(r->name, p + 28, n > PEER_NAME_MAX ? PEER_NAME_MAX : n);
    }
    *preferred = (int)in[2] - 1;
    return count;
}

int s3bt_peer_decode(const uint8_t *in, size_t len, peer_row_t *rows, unsigned max, int *preferred,
                     int *format) {
    int count, f;
    if (len >= 4 && !memcmp(in, "S3PE", 4)) {
        count = decode_v2(in, len, rows, max, preferred);
        f = 2;
    } else {
        count = decode_v1(in, len, rows, max, preferred);
        f = 1;
    }
    if (count < 0 || !clean_rows(rows, count))
        return -1;
    if (format)
        *format = f;
    return count;
}
