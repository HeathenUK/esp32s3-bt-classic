/* SPDX-License-Identifier: MIT */
/* Exercise remote name requests, fragmented replies, retries and unsolicited power-control messages. */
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

static uint8_t sent[32][17], sent_len[32];
static unsigned n_sent, n_names, n_done;
static char got_name[64];
static bool done_ok;
static uint8_t done_reason;

static void send_lmp(void *ctx, const uint8_t *pdu, uint8_t len) {
    (void)ctx;
    if (n_sent < 32) {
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
static void on_name(void *ctx, const char *name) {
    (void)ctx;
    n_names++;
    snprintf(got_name, sizeof got_name, "%s", name);
}
static void on_done(void *ctx, bool ok, uint8_t reason) {
    (void)ctx;
    n_done++;
    done_ok = ok;
    done_reason = reason;
}

static br_lmp_t lmp;
static void start(void) {
    n_sent = n_names = n_done = 0;
    got_name[0] = 0;
    br_lmp_ops_t ops = {.send_lmp = send_lmp,
                        .random_bytes = random_bytes,
                        .on_remote_name = on_name,
                        .on_setup_done = on_done};
    static const uint8_t local[6] = {1, 2, 3, 4, 5, 6}, peer[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    br_lmp_init(&lmp, &ops, local, "S3BT", "0000");
    br_lmp_start(&lmp, peer, BR_LMP_GOAL_NAME_ONLY);
}
static void pdu_in(const uint8_t *pdu, uint8_t len) {
    br_lmp_on_pdu(&lmp, pdu, len);
}
/* LMP_name_res (opcode 2, the central's transaction: TID 0): offset, total length, 14 name bytes. */
static void name_res(const char *name, unsigned offset) {
    uint8_t pdu[17] = {2u << 1, (uint8_t)offset, (uint8_t)strlen(name)};
    size_t n = strlen(name);
    if (offset < n)
        memcpy(pdu + 3, name + offset, n - offset < 14 ? n - offset : 14);
    pdu_in(pdu, sizeof pdu);
}
/* The peer's LMP_features_res (opcode 40, our transaction): page 0, extended features (byte 7 bit 7) or not.
 */
static void features_res(bool ext) {
    uint8_t pdu[9] = {40u << 1, 0xbf, 0xfe, 0x8f, 0xfe, 0xdb, 0xff, 0x5b, (uint8_t)(ext ? 0x87 : 0x07)};
    pdu_in(pdu, sizeof pdu);
}
/* The peer's LMP_features_res_ext (escape 127, extended opcode 4), page 1: SSP host support. */
static void ext_features_res(void) {
    uint8_t pdu[12] = {127u << 1, 4, 1, 2, 0x01};
    pdu_in(pdu, sizeof pdu);
}
/* The peer's own LMP_incr_power_req (opcode 31, its transaction: TID 1), one reserved byte. */
static void incr_power_req(void) {
    uint8_t pdu[2] = {(31u << 1) | 1u, 0};
    pdu_in(pdu, sizeof pdu);
}
static bool is_name_req(unsigned i, unsigned offset) {
    return i < n_sent && sent_len[i] == 2 && sent[i][0] == (1u << 1) && sent[i][1] == offset;
}
static bool is_features_req(unsigned i) {
    return i < n_sent && sent_len[i] == 9 && sent[i][0] == (39u << 1);
}
static bool is_ext_features_req(unsigned i) {
    return i < n_sent && sent_len[i] == 12 && sent[i][0] == (127u << 1) && sent[i][1] == 3 && sent[i][2] == 1;
}
static bool is_max_power(unsigned i) {
    return i < n_sent && sent_len[i] == 1 && sent[i][0] == ((33u << 1) | 1u);
}
/* Nothing of a connection went out: no LMP_host_connection_req (51), LMP_setup_complete (49), LMP_au_rand
 * (11), LMP_in_rand (8), LMP_encryption_mode_req (15), LMP_max_slot_req (46) or LMP_io_capability_req
 * (127/25). */
static bool no_connection_pdus(void) {
    for (unsigned i = 0; i < n_sent && i < 32; ++i) {
        unsigned op = sent[i][0] >> 1;
        if (op == 51 || op == 49 || op == 11 || op == 8 || op == 15 || op == 46 ||
            (op == 127 && sent[i][1] == 25))
            return false;
    }
    return true;
}

int main(void) {
    /* The peer requests power control before replying. The name spans three fragments. */
    const char *name = "Synthetic wireless audio unit ";
    start();
    CHECK(n_sent == 1 && is_features_req(0), "features first (sent %u op %u)", n_sent, sent[0][0] >> 1u);
    incr_power_req();
    CHECK(n_sent == 2 && is_max_power(1), "LMP_max_power in the peer's transaction");
    incr_power_req();
    CHECK(n_sent == 3 && is_max_power(2), "each request answered");
    features_res(true);
    CHECK(n_sent == 4 && is_ext_features_req(3), "features page 1 next");
    ext_features_res();
    CHECK(n_sent == 5 && is_name_req(4, 0), "name from offset 0");
    name_res(name, 0);
    CHECK(n_sent == 6 && is_name_req(5, 14) && !n_names && !n_done, "second request");
    incr_power_req();
    CHECK(n_sent == 7 && is_max_power(6), "power request between fragments");
    name_res(name, 14);
    CHECK(n_sent == 8 && is_name_req(7, 28) && !n_names && !n_done, "third request");
    name_res(name, 28);
    CHECK(n_sent == 8, "nothing more sent (%u)", n_sent);
    CHECK(n_names == 1 && !strcmp(got_name, name), "name '%s'", got_name);
    CHECK(n_done == 1 && done_ok, "setup done ok");
    CHECK(no_connection_pdus(), "no connection PDUs");
    for (int t = 0; t < 8; ++t)
        br_lmp_on_tick(&lmp);
    CHECK(n_sent == 8 && n_done == 1, "silent after the name");

    /* No extended features: the name straight after LMP_features_res. */
    start();
    features_res(false);
    CHECK(n_sent == 2 && is_name_req(1, 0), "name after features");
    name_res("Buds", 0);
    CHECK(n_sent == 2 && n_names == 1 && !strcmp(got_name, "Buds") && n_done == 1 && done_ok, "short name");

    /* Exactly 14 bytes: one fragment, no second request. */
    start();
    features_res(false);
    name_res("Fourteen bytes", 0);
    CHECK(n_sent == 2 && !strcmp(got_name, "Fourteen bytes") && n_done == 1, "14-byte name");

    /* An empty name: done, no name reported. */
    start();
    features_res(false);
    name_res("", 0);
    CHECK(n_sent == 2 && n_names == 0 && n_done == 1 && done_ok, "empty name");

    /* A name fragment that comes before it is asked for is not taken. */
    start();
    name_res("Early", 0);
    CHECK(n_names == 0 && n_done == 0, "unasked name ignored");

    /* The peer refuses: LMP_not_accepted (opcode 4) for LMP_name_req, reason 0x1a. */
    start();
    features_res(false);
    {
        uint8_t refused[3] = {4u << 1, 1, 0x1a};
        pdu_in(refused, sizeof refused);
    }
    CHECK(n_names == 0 && n_done == 1 && !done_ok && done_reason == 0x1a,
          "refused (done %u ok %d reason %02x)", n_done, done_ok, done_reason);

    /* LMP_features_req refused, or page 1 refused: the name all the same. */
    start();
    {
        uint8_t refused[3] = {4u << 1, 39, 0x1a};
        pdu_in(refused, sizeof refused);
    }
    CHECK(n_sent == 2 && is_name_req(1, 0), "name after refused features");
    start();
    features_res(true);
    {
        uint8_t refused[5] = {127u << 1, 2, 127, 3, 0x1a};
        pdu_in(refused, sizeof refused);
    }
    CHECK(n_sent == 3 && is_name_req(2, 0), "name after refused page 1");

    /* Silence: the features request once more after two ticks, the end (LMP response timeout) two later. */
    start();
    br_lmp_on_tick(&lmp);
    CHECK(n_sent == 1 && !n_done, "waiting");
    br_lmp_on_tick(&lmp);
    CHECK(n_sent == 2 && is_features_req(1) && !n_done, "one retry");
    br_lmp_on_tick(&lmp);
    CHECK(!n_done, "still waiting");
    br_lmp_on_tick(&lmp);
    CHECK(n_sent == 2 && n_done == 1 && !done_ok && done_reason == 0x22,
          "timeout (sent %u done %u reason %02x)", n_sent, n_done, done_reason);

    /* Only power requests from the peer (the board's 8 s): still the end within four ticks. */
    start();
    for (int t = 0; t < 4; ++t) {
        incr_power_req();
        incr_power_req();
        br_lmp_on_tick(&lmp);
    }
    CHECK(n_done == 1 && !done_ok && done_reason == 0x22, "power requests only: timeout");

    /* The name request unanswered once: sent again; the late first answer and the second both come, the name
     * taken once and the next fragment asked once. */
    start();
    features_res(false);
    br_lmp_on_tick(&lmp);
    br_lmp_on_tick(&lmp);
    CHECK(n_sent == 3 && is_name_req(2, 0), "name request sent again");
    name_res(name, 0);
    name_res(name, 0);
    CHECK(n_sent == 4 && is_name_req(3, 14), "duplicate answer ignored (sent %u)", n_sent);
    name_res(name, 14);
    name_res(name, 28);
    CHECK(n_names == 1 && !strcmp(got_name, name) && n_done == 1 && done_ok, "name after a retry");

    /* The peer tries to make the link a connection: authentication, pairing, encryption refused (0x24), its
     * LMP_setup_complete left unanswered, its LMP_features_req answered. */
    start();
    {
        uint8_t au_rand[17] = {(11u << 1) | 1u};
        uint8_t in_rand[17] = {(8u << 1) | 1u};
        uint8_t enc[2] = {(15u << 1) | 1u, 1};
        uint8_t iocap[5] = {(127u << 1) | 1u, 25, 3, 0, 4};
        uint8_t setup[1] = {(49u << 1) | 1u};
        uint8_t feat[9] = {(39u << 1) | 1u, 0xbf, 0xfe, 0x8f, 0xfe, 0xdb, 0xff, 0x5b, 0x87};
        pdu_in(au_rand, sizeof au_rand);
        CHECK(n_sent == 2 && sent[1][0] == ((4u << 1) | 1u) && sent[1][1] == 11 && sent[1][2] == 0x24,
              "au_rand refused");
        pdu_in(in_rand, sizeof in_rand);
        CHECK(n_sent == 3 && sent[2][1] == 8 && sent[2][2] == 0x24, "in_rand refused");
        pdu_in(enc, sizeof enc);
        CHECK(n_sent == 4 && sent[3][1] == 15 && sent[3][2] == 0x24, "encryption refused");
        pdu_in(iocap, sizeof iocap);
        CHECK(n_sent == 5 && sent[4][1] == 2 && sent[4][3] == 25 && sent[4][4] == 0x24,
              "io capability refused");
        pdu_in(setup, sizeof setup);
        CHECK(n_sent == 5, "setup_complete unanswered");
        pdu_in(feat, sizeof feat);
        CHECK(n_sent == 6 && sent[5][0] == ((40u << 1) | 1u), "peer's features answered");
    }
    features_res(false);
    name_res("Buds", 0);
    CHECK(n_done == 1 && done_ok && no_connection_pdus(), "name after the peer's attempts");

    printf(failures ? "name_request_test: %d FAILED\n" : "name_request_test: all passed\n", failures);
    return failures != 0;
}
