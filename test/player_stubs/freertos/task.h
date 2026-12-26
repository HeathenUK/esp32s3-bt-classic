/* SPDX-License-Identifier: MIT */
#pragma once
#include "FreeRTOS.h"
/* One thread: it is every task, so s3bt_run_internal runs its work inline. */
#define xTaskGetCurrentTaskHandle() ((TaskHandle_t)1)
#define xTaskCreatePinnedToCore(f, n, s, a, p, h, c)                                                         \
    ((void)(f), (void)(s), (void)(a), (void)(p), (void)(c), 0)
#define xTaskCreatePinnedToCoreWithCaps(f, n, s, a, p, h, c, caps)                                           \
    ((void)(f), (void)(s), (void)(a), (void)(p), (void)(c), 0)
#define xTaskNotifyWait(a, b, r, t) ((void)(r), 0)
#define xTaskNotify(t, v, a) ((void)(v), 0)
#define vTaskDelete(t) ((void)(t))
#define xTaskCreateStaticPinnedToCore(f, n, s, a, p, st, tcb, c)                                             \
    ((void)(f), (void)(s), (void)(a), (void)(p), (void)(st), (void)(tcb), (void)(c), (TaskHandle_t)1)
typedef struct {
    int unused;
} StaticTask_t;
typedef uint32_t StackType_t;
#define ulTaskNotifyTake(c, t) (1u)
#define xTaskNotifyGive(t) ((void)(t), 1)
#define vTaskSuspend(t) ((void)(t))
#define xTaskGetCurrentTaskHandleForCore(c) ((void)(c), (TaskHandle_t)0)
#define taskYIELD() ((void)0)
#ifndef portNUM_PROCESSORS
#define portNUM_PROCESSORS 2
#endif
