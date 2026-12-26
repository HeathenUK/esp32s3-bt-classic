/* SPDX-License-Identifier: MIT */
/* Host test of the slot negotiation (host/br_lmp.cpp) for 5-slot media (lmp.tx_slots_max = 5, Kconfig
 * S3BT_MEDIA_DH5) and without it (0, the default): the 5-slot feature bit we announce, the LMP_max_slot_req
 * sent when the setup finishes (5 only when the peer's features have 5-slot packets), what an acceptance
 * grants, the fall back to 3 on a refusal of 5, and a peer's own LMP_max_slot. */
#include "br_lmp.h"
#include <stdio.h>
#include <string.h>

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

enum {
    ACCEPTED = 3,
    NOT_ACCEPTED = 4,
    FEATURES_REQ = 39,
    FEATURES_RES = 40,
    MAX_SLOT = 45,
    MAX_SLOT_REQ = 46,
    HOST_CONNECTION_REQ = 51
};

static uint8_t sent[64][17], sent_len[64];
static unsigned n_sent, grants, granted, grant_why;
static void send_lmp(void *ctx, const uint8_t *pdu, uint8_t len) {
    (void)ctx;
    if (n_sent < 64) {
        memcpy(sent[n_sent], pdu, len < 17 ? len : 17);
        sent_len[n_sent] = len;
    }
    n_sent++;
}
static void random_bytes(void *ctx, uint8_t *out, size_t len) {
    (void)ctx;
    for (size_t i = 0; i < len; ++i)
        out[i] = (uint8_t)(i * 37 + 11);
}
static void on_slots(void *ctx, uint8_t slots, uint8_t why, uint8_t err) {
    (void)ctx;
    (void)err;
    grants++;
    granted = slots;
    grant_why = why;
}

static br_lmp_t lmp;
static void start(uint8_t tx_slots_max) {
    n_sent = grants = granted = 0;
    br_lmp_ops_t ops = {.send_lmp = send_lmp, .random_bytes = random_bytes, .on_peer_max_slots = on_slots};
    static const uint8_t local[6] = {1, 2, 3, 4, 5, 6}, peer[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    br_lmp_init(&lmp, &ops, local, "S3BT", "0000");
    lmp.tx_slots_max = tx_slots_max;
    br_lmp_start(&lmp, peer, BR_LMP_GOAL_CONNECT);
}
static void pdu_in(const uint8_t *pdu, uint8_t len) {
    br_lmp_on_pdu(&lmp, pdu, len);
}
/* Our features as last sent (LMP_features_req or _res): page 0 byte 0. */
static int our_feat0(void) {
    for (unsigned i = n_sent < 64 ? n_sent : 64; i-- > 0;)
        if ((sent[i][0] >> 1) == FEATURES_REQ || (sent[i][0] >> 1) == FEATURES_RES)
            return sent[i][1];
    return -1;
}
/* The slots of the last LMP_max_slot_req we sent, or -1. */
static int last_slot_req(void) {
    for (unsigned i = n_sent < 64 ? n_sent : 64; i-- > 0;)
        if ((sent[i][0] >> 1) == MAX_SLOT_REQ)
            return sent[i][1];
    return -1;
}
static unsigned slot_reqs(void) {
    unsigned n = 0;
    for (unsigned i = 0; i < n_sent && i < 64; i++)
        n += (sent[i][0] >> 1) == MAX_SLOT_REQ;
    return n;
}
/* The peer's features (our transaction, TID 0), then the link set up: host connection accepted, encryption
 * on. */
static void setup(uint8_t peer_feat0) {
    const uint8_t f[9] = {FEATURES_RES << 1, peer_feat0, 0, 0, 0x40, 0x08, 0x18, 0x18, 0x00};
    pdu_in(f, sizeof f);
    const uint8_t acc[2] = {ACCEPTED << 1, HOST_CONNECTION_REQ};
    pdu_in(acc, sizeof acc);
    br_lmp_on_encryption_state(&lmp, 0, true);
}
static void reply_slot_req(bool accept) {
    const uint8_t acc[2] = {ACCEPTED << 1, MAX_SLOT_REQ}, rej[3] = {NOT_ACCEPTED << 1, MAX_SLOT_REQ, 0x1a};
    if (accept)
        pdu_in(acc, sizeof acc);
    else
        pdu_in(rej, sizeof rej);
}

int main(void) {
    /* Without DH5 (tx_slots_max 0): unchanged. 3 asked even of a 5-slot peer; its acceptance grants 3. */
    start(0);
    CHECK(our_feat0() >= 0 && !(our_feat0() & 0x02) && (our_feat0() & 0x01), "no 5-slot bit: %02x",
          our_feat0());
    setup(0x07);
    CHECK(last_slot_req() == 3 && slot_reqs() == 1, "asks 3: %d", last_slot_req());
    reply_slot_req(true);
    CHECK(grants == 1 && granted == 3 && grant_why == 1, "3 granted: %u %u", grants, granted);
    /* ... and a refusal leaves 1, as before. */
    start(0);
    setup(0x07);
    reply_slot_req(false);
    CHECK(slot_reqs() == 1 && grants == 1 && granted == 1 && grant_why == 2, "refused: %u %u", slot_reqs(),
          granted);
    /* A peer's LMP_max_slot 5 is 3 for us. */
    start(0);
    const uint8_t ms5[2] = {MAX_SLOT << 1 | 1, 5};
    pdu_in(ms5, sizeof ms5);
    CHECK(granted == 3, "max_slot 5 without DH5: %u", granted);

    /* DH5: the 5-slot bit, 5 asked of a 5-slot peer, 5 granted. */
    start(5);
    CHECK((our_feat0() & 0x03) == 0x03, "3- and 5-slot bits: %02x", our_feat0());
    setup(0x07);
    CHECK(last_slot_req() == 5, "asks 5: %d", last_slot_req());
    reply_slot_req(true);
    CHECK(grants == 1 && granted == 5, "5 granted: %u", granted);
    /* A peer without 5-slot packets is asked for 3. */
    start(5);
    setup(0x05);
    CHECK(last_slot_req() == 3 && slot_reqs() == 1, "asks 3 of a 3-slot peer: %d", last_slot_req());
    reply_slot_req(true);
    CHECK(granted == 3, "3 granted: %u", granted);
    /* A refusal of 5: 3 asked next, without a grant in between; then 3 granted. */
    start(5);
    setup(0x07);
    reply_slot_req(false);
    CHECK(slot_reqs() == 2 && last_slot_req() == 3 && grants == 0,
          "falls back to 3: %u reqs, last %d, %u grants", slot_reqs(), last_slot_req(), grants);
    reply_slot_req(true);
    CHECK(grants == 1 && granted == 3, "3 granted after the fall back: %u", granted);
    /* ... and a refusal of the 3 too leaves 1. */
    start(5);
    setup(0x07);
    reply_slot_req(false);
    reply_slot_req(false);
    CHECK(slot_reqs() == 2 && grants == 1 && granted == 1, "both refused: %u", granted);
    /* A peer that sent LMP_max_slot 3 is still asked for 5 when it has 5-slot packets. */
    start(5);
    const uint8_t ms3[2] = {MAX_SLOT << 1 | 1, 3};
    pdu_in(ms3, sizeof ms3);
    CHECK(granted == 3, "max_slot 3: %u", granted);
    setup(0x07);
    CHECK(last_slot_req() == 5, "asks 5 after max_slot 3: %d", last_slot_req());
    reply_slot_req(false); /* refused: keeps the 3 it gave */
    CHECK(slot_reqs() == 1 && granted == 3, "refusal keeps 3: %u reqs, %u", slot_reqs(), granted);
    /* A peer's own LMP_max_slot 5. */
    start(5);
    pdu_in(ms5, sizeof ms5);
    CHECK(granted == 5, "max_slot 5: %u", granted);
    setup(0x07);
    CHECK(slot_reqs() == 0, "nothing to ask");

    if (failures) {
        printf("lmp_slots_test: %d failures\n", failures);
        return 1;
    }
    puts("lmp_slots_test passed (DH5 off: as before; on: 5-slot bit, ask 5 of 5-slot peers, fall back to 3)");
    return 0;
}
