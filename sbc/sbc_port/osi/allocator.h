/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): a minimal stand-in for Bluedroid's osi/allocator.h. */
/* Shim: never used (BT_BLE_DYNAMIC_ENV_MEMORY FALSE) */
#pragma once
#include <stdlib.h>
#define osi_malloc malloc
#define osi_free free
