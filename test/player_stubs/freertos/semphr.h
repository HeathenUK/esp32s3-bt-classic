/* SPDX-License-Identifier: MIT */
#pragma once
#include "FreeRTOS.h"
typedef void *SemaphoreHandle_t;
typedef struct {
    int unused;
} StaticSemaphore_t;
#define xSemaphoreCreateMutexStatic(s) ((SemaphoreHandle_t)(s))
#define xSemaphoreCreateBinaryStatic(s) ((SemaphoreHandle_t)(s))
#define xSemaphoreTake(s, t) ((void)(s), 1)
#define xSemaphoreGive(s) ((void)(s), 1)
