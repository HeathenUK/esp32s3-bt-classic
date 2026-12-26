/* SPDX-License-Identifier: MIT */
#pragma once
#include "bt_store.h"
#include <string.h>

static bool s3bt_select_identity(bool bonded) {
    (void)bonded;
    const char key[] = "s3addr1";
    const uint8_t marker[] = {'S', '3', 'I', 1};
    uint8_t buf[sizeof marker];
    size_t len = 0;
    bool persistent = s3bt_store_available();
    bool marked = persistent && !s3bt_store_ckv_get(NULL, key, buf, sizeof buf, &len) &&
                  len == sizeof marker && !memcmp(marker, buf, len);
#if CONFIG_S3BT_LEGACY_CLASSIC_ID
    if (marked)
        s3bt_store_ckv_set(NULL, key, NULL, 0);
    return false;
#else
    if (!persistent || marked)
        return true;
#if !CONFIG_S3BT_STABLE_CLASSIC_ID
    if (bonded)
        return false;
#endif
    if (!s3bt_store_ckv_set(NULL, key, marker, sizeof marker))
        return true;
#if CONFIG_S3BT_STABLE_CLASSIC_ID
    return true; /* pinned by the application even with a read-only store */
#else
    return false; /* an unmarked bond must still work at the next boot */
#endif
#endif
}
