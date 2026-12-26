/* SPDX-License-Identifier: MIT */
/* Where each class of buffer lives (Kconfig "Memory allocation strategy") and which
 * per-packet code runs from IRAM (Kconfig "Hot path placement").
 *
 * Never in PSRAM, whatever the classes say:
 * - the stack of any task that touches flash (NVS): flash writes and reads
 *   freeze the cache, and IDF asserts on a PSRAM stack. bt_store.c moves its
 *   NVS calls to an internal-stack helper when its caller's stack is in PSRAM.
 * - FreeRTOS control blocks (TCBs, StaticQueue_t) and the spinlocks shared
 *   with the radio interrupt; s3bt_radio_init() checks them.
 * - the controller bootstrap task's stack (s3-classic) and the interrupt
 *   stack.
 * PSRAM is safe in the radio interrupt itself only because that interrupt is
 * never IRAM-only: radio.c's __wrap_esp_intr_alloc clears ESP_INTR_FLAG_IRAM,
 * so IDF masks it while the cache is off. The IRAM options below only save
 * cache misses; they do not make the interrupt cache-safe. */
#pragma once
#include "sdkconfig.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"

#define S3BT_CAPS_PSRAM_ (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define S3BT_CAPS_INTERNAL_ (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)

#if CONFIG_S3BT_MEM_AUDIO_PSRAM
#define S3BT_BSS_AUDIO EXT_RAM_BSS_ATTR
#define S3BT_CAPS_AUDIO S3BT_CAPS_PSRAM_
#else
#define S3BT_BSS_AUDIO
#define S3BT_CAPS_AUDIO S3BT_CAPS_INTERNAL_
#endif

#if CONFIG_S3BT_MEM_PCM_PSRAM
#define S3BT_BSS_PCM EXT_RAM_BSS_ATTR
#define S3BT_CAPS_PCM S3BT_CAPS_PSRAM_
#else
#define S3BT_BSS_PCM
#define S3BT_CAPS_PCM S3BT_CAPS_INTERNAL_
#endif

#if CONFIG_S3BT_MEM_SBC_PSRAM
#define S3BT_BSS_SBC EXT_RAM_BSS_ATTR
#else
#define S3BT_BSS_SBC
#endif

#if CONFIG_S3BT_MEM_LINK_PSRAM
#define S3BT_BSS_LINK EXT_RAM_BSS_ATTR
#define S3BT_CAPS_LINK S3BT_CAPS_PSRAM_
#else
#define S3BT_BSS_LINK
#define S3BT_CAPS_LINK S3BT_CAPS_INTERNAL_
#endif

#if CONFIG_S3BT_MEM_SCRATCH_PSRAM
#define S3BT_BSS_SCRATCH EXT_RAM_BSS_ATTR
#else
#define S3BT_BSS_SCRATCH
#endif
#if CONFIG_S3BT_MEM_TABLES_PSRAM
#define S3BT_BSS_TABLES EXT_RAM_BSS_ATTR
#else
#define S3BT_BSS_TABLES
#endif

#if CONFIG_S3BT_MEM_STACKS_PSRAM
#define S3BT_CAPS_STACK S3BT_CAPS_PSRAM_
#else
#define S3BT_CAPS_STACK S3BT_CAPS_INTERNAL_
#endif

/* The per-frame audio path outside the encoder: the player's frame fetch
 * (source pull, preload), the volume. From flash it missed the instruction
 * cache every frame (the radio's code runs in between). */
#if CONFIG_S3BT_IRAM_AUDIO
#define S3BT_AUDIO_CODE IRAM_ATTR
#elif defined(__XTENSA__) || defined(__riscv)
/* In flash: with the encoder's per-frame functions (S3BT_ENC_HOT) in one
 * input section (.s3btaud.text, linker.lf), one range _s3bt_aud_start/_end an
 * application may lock in the instruction cache or run from RAM while a
 * stream runs. */
#define S3BT_AUDIO_CODE __attribute__((section(".s3btaud.text")))
#else
#define S3BT_AUDIO_CODE
#endif
/* The SBC encoder's per-frame functions (analysis, joint stereo, bit
 * allocation, quantising, packing, the CRC): placed with the audio path. */
#define S3BT_ENC_HOT S3BT_AUDIO_CODE
/* The encoder's two heaviest loops (the analysis and the band-major
 * quantiser, about 70% of its time): with the radio's hot handlers in flash,
 * in their section too, so that one range an application locks while a
 * stream runs holds what every exchange and every frame runs. */
#if !CONFIG_S3BT_IRAM_AUDIO && !CONFIG_S3BT_IRAM_RADIO_ISR && (defined(__XTENSA__) || defined(__riscv))
#define S3BT_ENC_HOTTEST __attribute__((section(".s3bthot.text")))
#else
#define S3BT_ENC_HOTTEST S3BT_ENC_HOT
#endif

/* The radio interrupt's own handlers in radio.c. S3BT_ISR_CODE marks what
 * runs on every streaming exchange; S3BT_ISR_COLD what the same handlers
 * reach only outside steady streaming (paging, inquiry, link setup and
 * loss, LMP traffic, AFH changes, sniff, retries, controller errors). With
 * S3BT_IRAM_ISR_HOT the cold parts are kept out of line and in flash; the
 * radio interrupt is masked while the cache is off (radio.c's
 * __wrap_esp_intr_alloc), so none of them can run without the cache. */
#if CONFIG_S3BT_IRAM_RADIO_ISR
#define S3BT_ISR_CODE IRAM_ATTR
#elif defined(__XTENSA__) || defined(__riscv)
/* In flash: one input section (.s3bthot.text, linker.lf), so the hot
 * handlers lie together between _s3bt_hot_start and _s3bt_hot_end and an
 * application can lock that range in the instruction cache while a stream
 * runs. The cold handlers stay in the ordinary text. */
#define S3BT_ISR_CODE __attribute__((section(".s3bthot.text")))
#define S3BT_ISR_COLD_ __attribute__((noinline))
#else
#define S3BT_ISR_CODE
#endif
#if CONFIG_S3BT_IRAM_ISR_HOT
#define S3BT_ISR_COLD __attribute__((noinline, cold))
#elif defined(S3BT_ISR_COLD_)
#define S3BT_ISR_COLD S3BT_ISR_COLD_
#else
#define S3BT_ISR_COLD S3BT_ISR_CODE __attribute__((noinline))
#endif
