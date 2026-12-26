/* SPDX-License-Identifier: MIT */
#include <assert.h>
#include "identity_policy.h"

static bool available, readonly;
static uint8_t bytes[4];
static size_t stored;
static unsigned writes;
bool s3bt_store_available(void) {
    return available;
}
int s3bt_store_ckv_get(void *ctx, const char *key, uint8_t *buf, size_t cap, size_t *len) {
    assert(!ctx && !strcmp(key, "s3addr1"));
    if (!available || !stored || cap < stored)
        return -1;
    memcpy(buf, bytes, stored);
    *len = stored;
    return 0;
}
int s3bt_store_ckv_set(void *ctx, const char *key, const uint8_t *buf, size_t len) {
    assert(!ctx && !strcmp(key, "s3addr1") && len <= sizeof bytes);
    if (!available || readonly)
        return -1;
    ++writes;
    if (len)
        memcpy(bytes, buf, len);
    stored = len;
    return 0;
}
int main(void) {
#if CONFIG_S3BT_LEGACY_CLASSIC_ID
    assert(!s3bt_select_identity(false));
    available = true;
    memcpy(bytes, "S3I\1", 4);
    stored = 4;
    assert(!s3bt_select_identity(true) && !stored);
#else
    assert(s3bt_select_identity(false));
    available = true;
#if CONFIG_S3BT_STABLE_CLASSIC_ID
    assert(s3bt_select_identity(true) && writes == 1);
#else
    assert(!s3bt_select_identity(true) && !writes);
    readonly = true;
    assert(!s3bt_select_identity(false));
    readonly = false;
    assert(s3bt_select_identity(false) && writes == 1);
#endif
    assert(s3bt_select_identity(true) && writes == 1);
    assert(s3bt_select_identity(false) && writes == 1);
#endif
}
