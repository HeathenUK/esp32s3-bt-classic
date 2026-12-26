/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdbool.h>
#include <stdint.h>
void s3bt_player_sample_rate(unsigned hz);
unsigned s3bt_player_blocks_written(unsigned *overwritten);
unsigned s3bt_player_samples_ready(void);
/* Times the source ran dry mid-stream and came back within 300 ms (br_starve.h). */
unsigned s3bt_player_dropouts(void);
void s3bt_player_discard_backlog(void);
/* The lead in frames at the sink's rate (0 without one): how far ahead of the encoder the source is buffered.
 */
unsigned s3bt_player_lead(void);
/* The PCM source's rate now: the pull source's, or the push format's. */
uint32_t s3bt_player_source_hz(void);
/* One SBC frame's 128 stereo frames at the sink's rate, full scale: either
 * the source's own memory (stereo at the sink's rate, no fade) or
 * `stereo`, filled. Valid until the next call. */
const int16_t *s3bt_player_pcm(int16_t stereo[256]);
void s3bt_player_route(bool on);
void s3bt_radio_pcm_ready(void);
bool s3bt_radio_init(void);
bool s3bt_radio_shutdown(void);
bool s3bt_player_stop_radio(void);
bool s3bt_player_start_radio(void);
void s3bt_device_manager(void *arg);
