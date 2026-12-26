/* SPDX-License-Identifier: MIT */
/* The demo's storage for the library's remembered devices: one NVS namespace.
 * The library itself never touches NVS; another application can hand it a
 * file on an SD card or its own settings store instead (s3bt_set_store). */
#include "store_nvs.h"
#include "nvs.h"

#define NAMESPACE "s3bt"

static int load(void *ctx, const char *key, void *buf, size_t cap, size_t *len) {
    (void)ctx;
    nvs_handle_t h;
    if (nvs_open(NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return -1;
    size_t n = cap;
    esp_err_t err = nvs_get_blob(h, key, buf, &n);
    nvs_close(h);
    if (err != ESP_OK)
        return -1;
    *len = n;
    return 0;
}

static int save(void *ctx, const char *key, const void *buf, size_t len) {
    (void)ctx;
    nvs_handle_t h;
    esp_err_t err = nvs_open(NAMESPACE, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = len ? nvs_set_blob(h, key, buf, len) : nvs_erase_key(h, key);
        if (err == ESP_ERR_NVS_NOT_FOUND)
            err = ESP_OK;
        if (err == ESP_OK)
            err = nvs_commit(h);
        nvs_close(h);
    }
    return err == ESP_OK ? 0 : -1;
}

const s3bt_store_t store_nvs = {.load = load, .save = save, .internal_stack = true};
