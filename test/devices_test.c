/* SPDX-License-Identifier: MIT */
/* Exercise the actual scan and saved-list code with a one-command queue. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "devices.h"
#include "events.h"
#include "bt_store.h"
#include "peer_codec.h"

static int named, writes;
static bool persistent, fail;
static int quality;
bool s3bt_set_quality(int value) {
    quality = value;
    return true;
}
int s3bt_quality(void) {
    return quality;
}
void s3bt_emit(const s3bt_event_t *e) {
    if (e->type == S3BT_EVT_FOUND_NAME)
        named++;
}
void s3bt_addr_from_wire(s3bt_addr_t *out, const uint8_t wire[6]) {
    memcpy(out, wire, 6);
}
int s3bt_link_state(void) {
    return 0;
}
bool s3bt_detach_now(void) {
    return true;
}
void s3bt_logf(const char *fmt, ...) {
}
bool s3bt_store_available(void) {
    return persistent;
}
void s3bt_store_init(void) {
}
int s3bt_store_ckv_get(void *ctx, const char *key, uint8_t *buf, size_t cap, size_t *len) {
    assert(persistent);
    return -1;
}
int s3bt_store_ckv_set(void *ctx, const char *key, const uint8_t *buf, size_t len) {
    assert(persistent);
    if (!strcmp(key, "s3peers2"))
        writes++;
    return fail ? -1 : 0;
}

int main(int argc, char **argv) {
    persistent = argc > 1;
    s3bt_devices_init(true);
    assert(!s3bt_power(false) && !s3bt_scan());
    s3bt_devices_power(true);
    s3bt_devices_done(0);
    s3bt_peer_t peers[] = {{{1}, {0}, 0x100}, {{2}, {0}, 0x418}, {{3}, {0}, 1u << 18}, {{4}, {0}, 0x414}};
    assert(s3bt_scan());
    for (unsigned i = 0; i < 4; i++)
        assert(s3bt_devices_found(peers + i) == (i != 0));
    s3bt_devices_done(0);
    assert(s3bt_devices_found_name(peers[1].address, "Bud", false));
    assert(s3bt_devices_found_name(peers[3].address, "Stereo", true));
    unsigned pos = 0;
    s3bt_peer_t p;
    assert(s3bt_devices_unnamed(&pos, &p) && p.address[0] == 2);
    assert(s3bt_devices_found_name(p.address, "Buds", true));
    assert(!s3bt_devices_found_name(p.address, "Bud", false));
    assert(!s3bt_devices_found_name(p.address, "Buds", true));
    assert(s3bt_devices_found_name(p.address, "Buds HD", true) && named == 4);
    assert(s3bt_devices_unnamed(&pos, &p) && p.address[0] == 3);
    assert(s3bt_devices_unnamed(&pos, &p) && p.address[0] == 1);
    assert(!s3bt_devices_unnamed(&pos, &p));
    char name[32];
    assert(s3bt_found(1, name, sizeof name, NULL) == 4 && !strcmp(name, "Buds HD"));
    /* (two of one model: one name, two addresses; nothing past the lists' ends, nothing written then) */
    s3bt_addr_t addr = {{99}};
    assert(!s3bt_found_addr(-1, &addr) && !s3bt_found_addr(4, &addr) && !s3bt_found_addr(1, NULL) &&
           !s3bt_saved_addr(0, &addr) && addr.b[0] == 99);
    assert(s3bt_found_addr(1, &addr) && addr.b[0] == 2);
    assert(!s3bt_connect_found(-1) && !s3bt_connect_found(4));
    assert(s3bt_connect_found(1));
    s3bt_action_t req;
    assert(s3bt_devices_take(&req, 0) && req.op == 'C' && req.peer.address[0] == 2);
    if (persistent) {
        fail = true;
        assert(s3bt_devices_remember(&req.peer) != 0);
        assert(!s3bt_saved(-1, NULL, 0, NULL));
        fail = false;
    }
    assert(!s3bt_devices_remember(&req.peer));
    assert(s3bt_saved(0, name, sizeof name, NULL) == 1 && !strcmp(name, "Buds HD"));
    assert(s3bt_saved_addr(0, &addr) && addr.b[0] == 2 && !s3bt_saved_addr(1, &addr));
    assert(!s3bt_saved_paired(0));
    s3bt_devices_done(0);
    peers[1].key[0] = 42;
    assert(!s3bt_devices_save(peers + 1) && s3bt_saved_paired(0));
    /* Invalid input must never select the first record or change a setting. */
    const char *bad[] = {NULL,
                         "",
                         "forget",
                         "forget nonsense",
                         "forget 0 extra",
                         "forget -1",
                         "forget 0x0",
                         "forget 99999999999999999999999999",
                         "saved",
                         "connect",
                         "saved 0!",
                         "disconnect later",
                         "off 0",
                         "pair 1:2:3:4:5:6",
                         "quality",
                         "quality 3",
                         "quality -3",
                         "quality 0 extra"};
    s3bt_command("quality -2");
    assert(quality == -2);
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        s3bt_command(bad[i]);
        s3bt_op_t op;
        s3bt_state(NULL, 0, &op, NULL);
        assert(op == S3BT_OP_NONE && quality == -2);
    }
    s3bt_command("  forget 0  ");
    assert(s3bt_devices_take(&req, 0) && req.op == S3BT_OP_FORGET && req.peer.address[0] == 2);
    s3bt_devices_done(0);
    s3bt_command("pair 00:00:00:00:00:02");
    assert(s3bt_devices_take(&req, 0) && req.op == S3BT_OP_CONNECT_SAVED && req.peer.key[0] == 42);
    s3bt_devices_done(0);
    for (unsigned i = 5; i < 12; ++i) {
        s3bt_peer_t extra = {{i}, {1}, 0x418};
        assert(!s3bt_devices_save(&extra));
    }
    assert(s3bt_scan());
    assert(s3bt_devices_found(peers + 1) && s3bt_devices_found(peers + 2));
    s3bt_devices_found_name(peers[1].address, "Bud", false);
    s3bt_devices_done(0);
    assert(s3bt_found(0, name, sizeof name, NULL) == 2 && !strcmp(name, "Buds HD"));
    pos = 0;
    assert(s3bt_devices_unnamed(&pos, &p) && p.address[0] == 3);
    assert(!s3bt_devices_unnamed(&pos, &p));
    assert(!s3bt_connect_found(1) && s3bt_connect_found(0));
    assert(s3bt_devices_take(&req, 0) && req.op == 'K' && req.peer.key[0] == 42);
    s3bt_devices_done(0);
    if (persistent) {
        fail = true;
        assert(s3bt_devices_forget(peers + 1) != 0);
        assert(s3bt_saved(-1, NULL, 0, NULL) == 8 && s3bt_saved_paired(7));
        fail = false;
    }
    assert(!s3bt_devices_forget(peers + 1) && s3bt_saved(-1, NULL, 0, NULL) == 7);
    assert(persistent ? writes > 0 : writes == 0);

    assert(s3bt_power(false) && s3bt_devices_take(&req, 0) && req.op == S3BT_OP_POWER_OFF);
    s3bt_devices_stop_failed();
    int err = 0;
    s3bt_op_t op;
    assert(s3bt_state(NULL, 0, &op, &err) != S3BT_STATE_OFF && !op && err);
    assert(!s3bt_scan() && !s3bt_power(true));
    assert(s3bt_power(false) && s3bt_devices_take(&req, 0) && req.op == S3BT_OP_POWER_OFF);
    s3bt_devices_power(false);
    s3bt_devices_done(0);
    assert(s3bt_power(false) && !s3bt_scan());
    assert(s3bt_state(NULL, 0, &op, &err) == S3BT_STATE_OFF && !op && !err);
    assert(s3bt_power(true) && s3bt_devices_take(&req, 0) && req.op == S3BT_OP_POWER_ON);
    s3bt_devices_power(true);
    s3bt_devices_done(0);
    assert(s3bt_scan());
    printf("Discovery and pairing passed with %s storage\n", persistent ? "app" : "RAM");
}
