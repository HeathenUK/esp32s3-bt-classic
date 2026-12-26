/* SPDX-License-Identifier: MIT */
/* Check the saved device format and rejection of invalid records. */
#include "peer_codec.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static peer_row_t row(int i, const char *name, int bonded) {
    peer_row_t r = {0};
    for (int k = 0; k < 6; k++)
        r.address[k] = 0x10 * i + k + 1;
    if (bonded)
        for (int k = 0; k < 16; k++)
            r.key[k] = 0xa0 + k + i;
    r.device_class = 0x240404 | (bonded ? 0 : PEER_UNPAIRED);
    snprintf(r.name, sizeof r.name, "%s", name);
    return r;
}

int main(void) {
    peer_row_t in[3] = {row(1, "Buds", 1), row(2, "Speaker", 1), row(3, "", 0)};
    uint8_t buf[PEER_ENCODED_MAX];
    size_t n = s3bt_peer_encode(in, 3, 1, buf, sizeof buf);
    assert(n);
    peer_row_t out[8];
    int pref, fmt;
    assert(s3bt_peer_decode(buf, n, out, 8, &pref, &fmt) == 3 && pref == 1 && fmt == 2);
    assert(!memcmp(out, in, sizeof in));
    /* every single-byte corruption and every truncation is rejected */
    for (size_t i = 0; i < n; i++) {
        uint8_t c[sizeof buf];
        memcpy(c, buf, n);
        c[i] ^= 0x5a;
        assert(s3bt_peer_decode(c, n, out, 8, &pref, &fmt) < 0);
        assert(s3bt_peer_decode(buf, i, out, 8, &pref, &fmt) < 0);
    }
    /* more rows than the caller holds */
    assert(s3bt_peer_decode(buf, n, out, 2, &pref, &fmt) < 0);
    /* empty list */
    n = s3bt_peer_encode(in, 0, -1, buf, sizeof buf);
    assert(n == 12 && s3bt_peer_decode(buf, n, out, 8, &pref, &fmt) == 0 && pref == -1);
    /* validation: control characters, key-less bond, duplicate and null address */
    peer_row_t odd[2] = {row(1, "a\tb\x7f", 1), row(2, "x", 1)};
    memset(odd[1].key, 0, 16);
    n = s3bt_peer_encode(odd, 2, -1, buf, sizeof buf);
    assert(s3bt_peer_decode(buf, n, out, 8, &pref, &fmt) == 2);
    assert(!strcmp(out[0].name, "a?b?") && (out[1].device_class & PEER_UNPAIRED));
    odd[1] = odd[0];
    n = s3bt_peer_encode(odd, 2, -1, buf, sizeof buf);
    assert(s3bt_peer_decode(buf, n, out, 8, &pref, &fmt) < 0);
    memset(odd[0].address, 0, 6);
    n = s3bt_peer_encode(odd, 1, -1, buf, sizeof buf);
    assert(s3bt_peer_decode(buf, n, out, 8, &pref, &fmt) < 0);
    /* format 1: the ESP32 struct, built by offsets */
    uint8_t v1[4 + 2 * 60] = {1, 2, 2, 0};
    for (int i = 0; i < 2; i++) {
        peer_row_t r = row(i + 1, i ? "Second" : "First", 1);
        uint8_t *p = v1 + 4 + 60 * i;
        memcpy(p, r.address, 6);
        memcpy(p + 6, r.key, 16);
        p[24] = r.device_class;
        p[25] = r.device_class >> 8;
        p[26] = r.device_class >> 16;
        p[27] = r.device_class >> 24;
        strcpy((char *)p + 28, r.name);
    }
    assert(s3bt_peer_decode(v1, sizeof v1, out, 8, &pref, &fmt) == 2 && fmt == 1 && pref == 1);
    assert(!strcmp(out[1].name, "Second") && out[0].key[0] == 0xa1);
    assert(s3bt_peer_decode(v1, sizeof v1 - 1, out, 8, &pref, &fmt) < 0);
    /* random blobs never crash and are (almost always) rejected */
    srand(1);
    unsigned accepted = 0;
    for (int t = 0; t < 200000; t++) {
        uint8_t r[600];
        size_t len = rand() % sizeof r;
        for (size_t i = 0; i < len; i++)
            r[i] = rand();
        if (t & 1 && len >= 4)
            memcpy(r, "S3PE", 4);
        accepted += s3bt_peer_decode(r, len, out, 8, &pref, &fmt) >= 0;
    }
    printf("all passed (random blobs accepted: %u of 200000)\n", accepted);
    return 0;
}
