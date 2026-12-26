/* SPDX-License-Identifier: MIT */
/* The sdkconfig settings the library needs, checked when radio.c compiles
 * (the list for integrators is in include/s3bt.h). Each failure names
 * the setting and the line to put in the application's sdkconfig.defaults. */
#pragma once
#include "sdkconfig.h"

#if !CONFIG_IDF_TARGET_ESP32S3
#error "s3_bt_classic: ESP32-S3 only (it drives the S3 ROM BLE controller): set CONFIG_IDF_TARGET=\"esp32s3\""
#endif

#if !CONFIG_BT_ENABLED
#error "s3_bt_classic: Bluetooth must be on: CONFIG_BT_ENABLED=y"
#endif

#if !CONFIG_BT_CONTROLLER_ENABLED
#error "s3_bt_classic: enable the local controller: CONFIG_BT_CONTROLLER_ENABLED=y"
#endif

/* NimBLE and Classic can take turns owning the controller. */
#if !CONFIG_BT_CONTROLLER_ONLY && !CONFIG_BT_NIMBLE_ENABLED
#error "s3_bt_classic: select CONFIG_BT_CONTROLLER_ONLY=y or CONFIG_BT_NIMBLE_ENABLED=y"
#endif

/* The Classic baseband hooks the ROM scheduler, so the controller must run
 * from ROM, not from the flash-only build. */
#if CONFIG_BT_CTRL_RUN_IN_FLASH_ONLY
#error "s3_bt_classic: the controller must run from ROM: CONFIG_BT_CTRL_RUN_IN_FLASH_ONLY=n"
#endif

#if CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE
#error                                                                                                       \
    "s3_bt_classic: PHY calibration data must not be kept in flash: CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE=n"
#endif

/* The raw radio consumes the controller's scan descriptors directly. */
#if CONFIG_BT_CTRL_BLE_ADV_REPORT_FLOW_CTRL_SUPP
#error                                                                                                       \
    "s3_bt_classic: CONFIG_BT_CTRL_BLE_ADV_REPORT_FLOW_CTRL_SUPP=n (the radio reads scan descriptors directly)"
#endif
#if CONFIG_BT_CTRL_BLE_SCAN_DUPL
#error "s3_bt_classic: CONFIG_BT_CTRL_BLE_SCAN_DUPL=n (the radio reads scan descriptors directly)"
#endif

/* The Classic radio's interrupt work peaked at about 1600 bytes of the
 * interrupt stack on its core (streaming and inquiry), on top of whatever
 * else nests there: 2560 leaves some 900 bytes for that. */
#if CONFIG_FREERTOS_ISR_STACKSIZE < 2560 && !CONFIG_S3BT_ISR_OWN_STACK
#error "s3_bt_classic: the interrupt stack must be at least 2560 bytes: CONFIG_FREERTOS_ISR_STACKSIZE=2560"
#endif

/* The radio's waits and link timing use one-tick sleeps (vTaskDelay(1)) and
 * were proven at a 1 ms tick. */
#if CONFIG_FREERTOS_HZ < 1000
#error "s3_bt_classic: a 1 ms FreeRTOS tick is needed: CONFIG_FREERTOS_HZ=1000"
#endif
