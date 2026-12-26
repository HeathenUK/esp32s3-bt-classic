/* SPDX-License-Identifier: MIT */
#include "events.h"
#include "s3bt_mem.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <string.h>

/* Events are queued by the library's tasks and delivered on one task of
 * their own, so the app's callback never runs inside the radio's timing and
 * may call back into the library (its locks are not held here). */
static QueueHandle_t queue;
static s3bt_event_cb_t callback;
static void *callback_ctx;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned lost;
/* Events sent and not yet through the app's callback. At 0 the task has touched the last of these statics
 * till the next one is sent (its queue it keeps itself): what an app that lends the library's statics while
 * parked must wait for. */
static unsigned pending;
bool s3bt_events_idle(void) {
    return !__atomic_load_n(&pending, __ATOMIC_ACQUIRE);
}

void s3bt_set_event_cb(s3bt_event_cb_t cb, void *ctx) {
    if (cb)
        s3bt_events_start(); /* the task and queue exist only once someone listens */
    portENTER_CRITICAL(&lock);
    callback = cb;
    callback_ctx = ctx;
    portEXIT_CRITICAL(&lock);
}

static void events_task(void *arg) {
    QueueHandle_t const from = (QueueHandle_t)arg;
    for (;;) {
        s3bt_event_t event;
        if (xQueueReceive(from, &event, portMAX_DELAY) != pdTRUE)
            continue;
        portENTER_CRITICAL(&lock);
        s3bt_event_cb_t cb = callback;
        void *ctx = callback_ctx;
        portEXIT_CRITICAL(&lock);
        if (cb)
            cb(&event, ctx);
        __atomic_sub_fetch(&pending, 1, __ATOMIC_RELEASE); /* (the last this pass reads or writes here) */
    }
}

void s3bt_events_start(void) {
    if (queue)
        return;
    queue = xQueueCreateWithCaps(CONFIG_S3BT_EVENT_QUEUE, sizeof(s3bt_event_t), S3BT_CAPS_LINK);
    configASSERT(queue);
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        events_task, "s3bt-events", CONFIG_S3BT_EVENT_STACK, queue, CONFIG_S3BT_EVENT_PRIO, NULL,
        tskNO_AFFINITY,
#if CONFIG_S3BT_EVENT_STACK_PSRAM
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); /* the app's callback never touches flash (Kconfig) */
#else
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); /* internal: the app's callback may touch flash or NVS */
#endif
    configASSERT(ok == pdPASS);
    (void)ok;
}

void s3bt_emit(const s3bt_event_t *event) {
    if (!queue || !callback)
        return;
    s3bt_event_t e = *event;
    portENTER_CRITICAL(&lock);
    e.lost = lost > UINT16_MAX ? UINT16_MAX : (uint16_t)lost;
    portEXIT_CRITICAL(&lock);
    __atomic_add_fetch(&pending, 1, __ATOMIC_ACQ_REL); /* (before it can be taken) */
    bool sent = xQueueSend(queue, &e, 0) == pdTRUE;
    if (!sent)
        __atomic_sub_fetch(&pending, 1, __ATOMIC_RELEASE);
    portENTER_CRITICAL(&lock);
    if (sent)
        lost -= e.lost;
    else
        lost++;
    portEXIT_CRITICAL(&lock);
}

void s3bt_addr_from_wire(s3bt_addr_t *out, const uint8_t wire[6]) {
    for (int i = 0; i < 6; i++)
        out->b[i] = wire[5 - i];
}
