/* SPDX-License-Identifier: MIT */
#pragma once
#include <assert.h>
#include <stddef.h>
#include "freertos/task.h"

typedef void *QueueHandle_t;
typedef int BaseType_t;
#define pdTRUE 1
#define configASSERT assert
QueueHandle_t xQueueCreateWithCaps(unsigned count, size_t size, unsigned caps);
#define xQueueReceive(q, e, t) ((void)(q), (void)(e), 0)
#define xQueueSend(q, e, t) ((void)(q), (void)(e), 1)
#undef xTaskCreatePinnedToCoreWithCaps
#define xTaskCreatePinnedToCoreWithCaps(f, n, s, a, p, h, c, caps) ((void)(f), (void)(a), pdPASS)
