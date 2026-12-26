/* SPDX-License-Identifier: MIT */
/* The event queue follows the link buffers, including on boards without PSRAM. */
#include "events.h"
#include "esp_heap_caps.h"
#include "freertos/queue.h"
#include <stdio.h>

static unsigned calls;

QueueHandle_t xQueueCreateWithCaps(unsigned count, size_t size, unsigned caps) {
    assert(count == CONFIG_S3BT_EVENT_QUEUE && size == sizeof(s3bt_event_t));
#if CONFIG_S3BT_MEM_LINK_PSRAM
    assert(caps == (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#else
    assert(caps == (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#endif
    calls++;
    return &calls;
}

int main(void) {
    s3bt_events_start();
    s3bt_events_start();
    assert(calls == 1);
    puts("Event queue placement passed");
    return 0;
}
