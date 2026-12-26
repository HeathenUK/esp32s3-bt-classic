/* SPDX-License-Identifier: MIT */
/* Persistent key/value storage for remembered devices and link keys, through
 * the application's s3bt_store_t (s3bt.h). Without one, nothing persists. */
#pragma once
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

bool s3bt_store_available(void);
void s3bt_store_init(void);
int s3bt_store_ckv_get(void *ctx, const char *key, uint8_t *buf, size_t cap, size_t *len);
int s3bt_store_ckv_set(void *ctx, const char *key, const uint8_t *buf, size_t len);
