/* SPDX-License-Identifier: MIT */
/* With test/sdkconfig.nimble, use "off", "ble", "on" in the demo console.
 * A passive scan exercises the controller and the NimBLE host after Classic. */
#include "esp_bt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "s3bt.h"
#include <stdio.h>

static TaskHandle_t console;
static unsigned reports;

static void synced(void) {
    xTaskNotifyGive(console);
}

static void host_task(void *arg) {
    nimble_port_run();
    xTaskNotifyGive(console);
    nimble_port_freertos_deinit();
}

static int scan_event(struct ble_gap_event *event, void *arg) {
    if (event->type == BLE_GAP_EVENT_DISC)
        reports++;
    if (event->type == BLE_GAP_EVENT_DISC_COMPLETE)
        xTaskNotifyGive(console);
    return 0;
}

static void wait_for_host(void) {
    ESP_ERROR_CHECK(ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000)) ? ESP_OK : ESP_ERR_TIMEOUT);
}

void test_nimble(void) {
    s3bt_op_t op = S3BT_OP_NONE;
    if (s3bt_state(NULL, 0, &op, NULL) != S3BT_STATE_OFF || op ||
        esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) {
        printf("[ble] switch Classic off first\n");
        return;
    }
    console = xTaskGetCurrentTaskHandle();
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = synced;
    nimble_port_freertos_init(host_task);
    wait_for_host();
    reports = 0;
    struct ble_gap_disc_params params = {.passive = 1};
    ESP_ERROR_CHECK(ble_gap_disc(BLE_OWN_ADDR_PUBLIC, 2000, &params, scan_event, NULL));
    /* Starting Classic must fail without disrupting this scan. */
    ESP_ERROR_CHECK(s3bt_power(true) ? ESP_OK : ESP_FAIL);
    wait_for_host();
    int err = 0;
    ESP_ERROR_CHECK(s3bt_state(NULL, 0, &op, &err) == S3BT_STATE_OFF && !op && err &&
                            esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED
                        ? ESP_OK
                        : ESP_FAIL);
    ESP_ERROR_CHECK(nimble_port_stop());
    wait_for_host();
    ESP_ERROR_CHECK(nimble_port_deinit());
    ESP_ERROR_CHECK(esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE ? ESP_OK : ESP_FAIL);
    printf("[ble] %u reports, controller idle\n", reports);
}
