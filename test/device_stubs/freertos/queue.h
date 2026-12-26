/* SPDX-License-Identifier: MIT */
#pragma once
#include <assert.h>
#include "devices.h"
typedef s3bt_action_t StaticQueue_t;
typedef StaticQueue_t *QueueHandle_t;
#define xQueueCreateStatic(count, size, storage, q) ((void)(storage), (q))
#define configASSERT assert
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)
#define xQueueSend(q, r, t) ((*(q) = *(r)), pdTRUE)
#define xQueueReceive(q, r, t) ((void)(t), (*(r) = *(q)), pdTRUE)
