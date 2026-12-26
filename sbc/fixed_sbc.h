/* SPDX-License-Identifier: MIT */
#pragma once
#include "sbc_enc.h"
void s3bt_sbc_set_bitpool(const sbc_params_t *params);
void s3bt_sbc_filter_reset(void);
void s3bt_sbc_init(const sbc_params_t *params);
/* One frame from 128 interleaved stereo frames at full scale (read only,
 * any address; 16-byte aligned saves a load a block), with the volume
 * (0..100 %) folded
 * into the analysis. */
size_t s3bt_sbc_encode(const int16_t *pcm, unsigned volume, uint8_t *out, size_t capacity);
/* The volume alone (sbc_volume.c); s3bt_sbc_encode calls it. */
void s3bt_sbc_set_volume(unsigned percent);
/* Stream path. Use this consistently between initialisations. */
size_t s3bt_sbc_encode_media(const int16_t *pcm, unsigned volume, uint8_t *out, size_t capacity);
void s3bt_sbc_scratch_release(void);
