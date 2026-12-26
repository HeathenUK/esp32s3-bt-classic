/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t address[6]; /* Bluetooth wire order, LAP first */
    uint8_t key[16];
    uint32_t device_class;
} s3bt_peer_t;
typedef struct {
    char op;
    s3bt_peer_t peer;
} s3bt_action_t;
void s3bt_devices_init(bool enabled);
bool s3bt_devices_stable_identity(void);
bool s3bt_devices_take(s3bt_action_t *request, unsigned wait_ms);
void s3bt_devices_done(int err);
void s3bt_devices_prefer_audio(const s3bt_peer_t *peer);
bool s3bt_devices_first(s3bt_peer_t *peer);
bool s3bt_devices_has_key(const s3bt_peer_t *peer);
int s3bt_devices_remember(const s3bt_peer_t *peer);
int s3bt_devices_save(const s3bt_peer_t *peer);
int s3bt_devices_forget(const s3bt_peer_t *peer);
/* True when the peer is new to this scan's list and of an audio class. */
bool s3bt_devices_found(const s3bt_peer_t *peer);
void s3bt_devices_target(const s3bt_peer_t *peer);
void s3bt_devices_power(bool on);
void s3bt_devices_stop_failed(void);
bool s3bt_devices_searched(void);
void s3bt_devices_named(const char *name);
/* A found device's name (from its extended inquiry response or a remote name request): kept, and
 * S3BT_EVT_FOUND_NAME sent, when the visible name changes. */
bool s3bt_devices_found_name(const uint8_t address[6], const char *name, bool complete);
/* Start *cursor at zero. Advances through peers needing a full name, audio first. */
bool s3bt_devices_unnamed(unsigned *cursor, s3bt_peer_t *peer);
int s3bt_link_state(void);
