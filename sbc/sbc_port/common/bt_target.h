/* SPDX-License-Identifier: Apache-2.0 */
/* Derived in part from the Bluedroid SBC encoder (ESP-IDF
 * components/bt/host/bluedroid/external/sbc/encoder; carried in
 * sbc/encoder/): Copyright (C) 1999-2012 Broadcom Corporation, licensed
 * under the Apache License, Version 2.0 (LICENSES/Apache-2.0.txt).
 * Changed for s3_bt_classic (2026): a minimal stand-in for Bluedroid's bt_target.h, so the encoder builds
 * alone. */
/* Shim: the Bluedroid SBC encoder (Apache 2.0, ESP-IDF components/bt/host/bluedroid/external/sbc/encoder)
 * built alone */
#pragma once
#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif
#define SBC_ENC_INCLUDED TRUE
#define BT_BLE_DYNAMIC_ENV_MEMORY FALSE
#define APPL_TRACE_EVENT(...)                                                                                \
    do {                                                                                                     \
    } while (0)

/* The radio manager supplies one writable PCM frame at a time. */
#define SBC_NO_PCM_CPY_OPTION TRUE
