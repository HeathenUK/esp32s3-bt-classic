/* SPDX-License-Identifier: MIT */
#include "fixed_sbc.h"
#include "common/bt_target.h"
#include "sbc_encoder.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "s3bt_mem.h"
#include "s3bt_diag.h"
#include "sdkconfig.h"
#else
#define S3BT_BSS_SBC
#define S3BT_AUDIO_CODE
#define S3BT_DIAG_TASK_START(v) ((void)0)
#define S3BT_DIAG_TASK_STOP(i, v) ((void)0)
#endif
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* The radio manager owns one encoder. Keep its subband buffer aligned
 * for the Xtensa vector instructions. */
static S3BT_BSS_SBC struct {
    uint8_t pad[(16 - offsetof(SBC_ENC_PARAMS, s32SbBuffer) % 16) % 16];
    SBC_ENC_PARAMS enc;
} __attribute__((aligned(16))) sbc_state;
#define enc sbc_state.enc
static size_t frame_size;
void s3bt_sbc_joint_frame_rows(SBC_ENC_PARAMS *);

void s3bt_sbc_set_bitpool(const sbc_params_t *p) {
    enc.s16BitPool = p->bitpool;
    frame_size = s3bt_sbc_frame_length(p);
}

#if CONFIG_S3BT_SBC_SILENCE_CACHE
static S3BT_BSS_SBC uint8_t silence[120];
static unsigned silent_size, silent_volume;
static bool previous_zero;
#endif

/* The encoder's per-frame scratch (the filter windows and the subband rows,
 * about 3.8 KB) in internal RAM where CONFIG_S3BT_SBC_SCRATCH_INTERNAL asks
 * for it and the application's memory manager lends it (s3bt_internal_may_take:
 * no fixed floor): in PSRAM they are evicted from the data cache by whatever
 * else runs between frames. */
unsigned s3bt_sbc_windows_size(void), s3bt_sbc_bands_size(void);
void s3bt_sbc_windows_at(void *), s3bt_sbc_bands_at(void *);
#if defined(ESP_PLATFORM) && CONFIG_S3BT_SBC_SCRATCH_INTERNAL
#include "esp_heap_caps.h"
#include "s3bt.h"
static void *scratch_lent;
static void place_scratch(void) {
    if (scratch_lent)
        return;
    unsigned w = (s3bt_sbc_windows_size() + 15u) & ~15u, n = w + s3bt_sbc_bands_size();
    if (!s3bt_internal_may_take(n))
        return;
    scratch_lent = heap_caps_aligned_alloc(16, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!scratch_lent)
        return;
    s3bt_sbc_windows_at(scratch_lent);
    s3bt_sbc_bands_at((uint8_t *)scratch_lent + w);
}
/* Back to PSRAM (the radio off): the internal block freed. */
void s3bt_sbc_scratch_release(void) {
    if (!scratch_lent)
        return;
    s3bt_sbc_windows_at(NULL);
    s3bt_sbc_bands_at(NULL);
    heap_caps_free(scratch_lent);
    scratch_lent = NULL;
}
#else
static void place_scratch(void) {
}
void s3bt_sbc_scratch_release(void) {
}
#endif

void s3bt_sbc_init(const sbc_params_t *p) {
    place_scratch();
#if CONFIG_S3BT_SBC_SILENCE_CACHE
    silent_size = 0;
    previous_zero = false;
#endif
    memset(&enc, 0, sizeof(enc));
    enc.s16SamplingFreq = p->freq;
    enc.s16ChannelMode = p->mode;
    enc.s16NumOfChannels = p->mode == SBC_MODE_MONO ? 1 : 2;
    enc.s16NumOfSubBands = p->subbands;
    enc.s16NumOfBlocks = p->blocks;
    enc.s16AllocationMethod = p->alloc;
    enc.u16BitRate = 229;
    SBC_Encoder_Init(&enc);
    s3bt_sbc_filter_reset();
    s3bt_sbc_set_bitpool(p);
}

S3BT_ENC_HOT size_t s3bt_sbc_encode(const int16_t *pcm, unsigned volume, uint8_t *out, size_t capacity) {
    if (!frame_size || frame_size > capacity)
        return 0;
    s3bt_sbc_set_volume(volume);
    size_t samples = enc.s16NumOfBlocks * enc.s16NumOfSubBands;
    if (enc.s16NumOfChannels == 1) {
        /* The source may be the producer's own memory: mix down to a copy. */
        static S3BT_BSS_SBC int16_t mono[128] __attribute__((aligned(16)));
        for (size_t i = 0; i < samples; i++)
            mono[i] = ((int32_t)pcm[2 * i] + pcm[2 * i + 1]) / 2;
        pcm = mono;
    }
    enc.ps16PcmBuffer = (SINT16 *)pcm;
    enc.pu8Packet = out;
    enc.u8NumPacketToEncode = 1;
    S3BT_DIAG_TASK_START(t0);
    if (enc.s16ChannelMode == SBC_JOINT_STEREO && enc.s16NumOfSubBands == 8 && enc.s16NumOfBlocks == 16)
        s3bt_sbc_joint_frame_rows(&enc);
    else
        SBC_Encoder(&enc);
    S3BT_DIAG_TASK_STOP(S3BT_T_SBC, t0);
    return enc.u16PacketLength;
}

/* Only cache the plain codec output. The radio still owns sequence numbers,
 * timestamps, packet boundaries and encryption. In this fixed configuration
 * the length uniquely identifies the bitpool. A 128-sample frame replaces
 * all 80 samples of analysis history on both channels. */
S3BT_AUDIO_CODE size_t s3bt_sbc_encode_media(const int16_t *pcm, unsigned volume, uint8_t *out,
                                             size_t capacity) {
#if CONFIG_S3BT_SBC_SILENCE_CACHE
    if (!frame_size || frame_size > capacity)
        return 0;
    if (enc.s16ChannelMode != SBC_JOINT_STEREO || enc.s16NumOfSubBands != 8 || enc.s16NumOfBlocks != 16)
        return s3bt_sbc_encode(pcm, volume, out, capacity);
    if (volume > 100)
        volume = 100;
    /* The first silent frame flushes the old signal. Once silent, skipping
     * more zero input leaves exactly the history needed by the next frame. */
    for (unsigned i = 0; i < 256; i++) {
        if (pcm[i]) {
            previous_zero = false;
            return s3bt_sbc_encode(pcm, volume, out, capacity);
        }
    }
    if (previous_zero && silent_size == frame_size && silent_volume == volume) {
        memcpy(out, silence, frame_size);
        return frame_size;
    }
    size_t n = s3bt_sbc_encode(pcm, volume, out, capacity);
    if (previous_zero && n == frame_size && n <= sizeof(silence)) {
        memcpy(silence, out, n);
        silent_volume = volume;
        silent_size = n;
    }
    previous_zero = n == frame_size;
    return n;
#else
    return s3bt_sbc_encode(pcm, volume, out, capacity);
#endif
}
