/* SPDX-License-Identifier: MIT */
/* Host stand-ins for player_test.c: one thread, so no locking. */
#pragma once
#include <stdint.h>
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
typedef void *TaskHandle_t;
#define pdPASS 1
#define portMAX_DELAY 0xffffffffu
#define eSetValueWithOverwrite 0
