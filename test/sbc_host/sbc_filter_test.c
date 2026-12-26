/* SPDX-License-Identifier: MIT */
#include "common/bt_target.h"
#include "sbc_encoder.h"
#include "fixed_sbc.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void __real_SbcAnalysisFilter8(SBC_ENC_PARAMS *);
extern void __wrap_SbcAnalysisFilter8(SBC_ENC_PARAMS *);
extern void s3bt_sbc_analysis_exact(SBC_ENC_PARAMS *);
extern void s3bt_sbc_analysis_fast(SBC_ENC_PARAMS *);
#include "sbc_reference.inc"
#include <math.h>

extern void s3bt_sbc_joint_frame(SBC_ENC_PARAMS *);

static bool test_joint_frames(SBC_ENC_PARAMS *enc, int bitpool) {
    uint32_t first_hash = 0;
    for (int fast = 0; fast <= 1; fast++) {
        memset(enc, 0, sizeof(*enc));
        enc->s16ChannelMode = SBC_MODE_JOINT_STEREO;
        enc->s16NumOfChannels = 2;
        enc->s16NumOfSubBands = 8;
        enc->s16NumOfBlocks = 16;
        enc->s16SamplingFreq = SBC_FREQ_44100;
        enc->u16BitRate = 146;
        /* Odd bitpools with SNR allocation, even ones with loudness. */
        enc->s16AllocationMethod = (bitpool & 1) ? SBC_SNR : SBC_LOUDNESS;
        SBC_Encoder_Init(enc);
        s3bt_sbc_filter_reset();
        uint32_t seed = 42, hash = 2166136261u, cycles = 0;
        for (unsigned f = 0; f < 512; f++) {
            int16_t pcm[256];
            uint8_t out[600];
            for (unsigned i = 0; i < 256; i++) {
                seed = 1664525u * seed + 1013904223u;
                /* Levels from full scale down to a few LSBs, so small scale
                 * factors meet many bits (the wide quantizer). */
                pcm[i] = (int16_t)((int32_t)(int16_t)(seed >> 16) >> (f % 14));
                if ((i & 1) && (f & 4))
                    pcm[i] = pcm[i - 1];
            }
            enc->ps16PcmBuffer = pcm;
            enc->pu8Packet = out;
            enc->s16BitPool = bitpool;
            uint32_t start = esp_cpu_get_cycle_count();
            if (fast)
                s3bt_sbc_joint_frame(enc);
            else
                SBC_Encoder(enc);
            cycles += esp_cpu_get_cycle_count() - start;
            for (unsigned i = 0; i < enc->u16PacketLength; i++)
                hash = (hash ^ out[i]) * 16777619u;
        }
        printf("SBC joint encoder %d bitpool %d: %lu cycles/frame, fingerprint %08lx\n", fast, bitpool,
               (unsigned long)(cycles / 512), (unsigned long)hash);
        if (fast && hash != first_hash)
            return false;
        first_hash = hash;
    }
    return true;
}

/* The fast analysis (and the exact one) against the double-precision
 * analysis of the same window (sbc_reference.inc): error energy per subband
 * over music-like and noise inputs, stereo. The fast path must be at least
 * as close as the exact (Bluedroid) one in every subband. */
static bool test_accuracy(void) {
    static SBC_ENC_PARAMS a, b;
    bool ok = true;
    for (unsigned kind = 0; kind < 3; kind++) {
        memset(&a, 0, sizeof(a));
        a.s16NumOfChannels = 2;
        a.s16ChannelMode = SBC_MODE_STEREO;
        a.s16NumOfBlocks = 16;
        a.s16NumOfSubBands = 8;
        a.s16SamplingFreq = SBC_FREQ_44100;
        a.u16BitRate = 229;
        SBC_Encoder_Init(&a);
        b = a;
        s3bt_sbc_filter_reset();
        int16_t ring[2][160] = {{0}};
        unsigned head = 0;
        double err_exact[8] = {0}, err_fast[8] = {0}, energy[8] = {0};
        uint32_t seed = 7 + kind;
        double phase[4] = {0};
        for (unsigned f = 0; f < 400; f++) {
            int16_t pcm[256];
            for (unsigned i = 0; i < 128; i++) {
                for (unsigned c = 0; c < 2; c++) {
                    seed = 1664525u * seed + 1013904223u;
                    double noise = ((int32_t)(seed >> 16) - 32768) / 32768.0, v;
                    if (kind == 0) { /* music-like: tones that sweep, at moderate level, a little noise */
                        phase[c] += 0.013 + 0.0004 * (f % 97) + c * 0.002;
                        phase[c + 2] += 0.31 + 0.001 * (f % 61);
                        v = 9000 * sin(phase[c]) + 4000 * sin(phase[c + 2]) + 300 * noise;
                    } else if (kind == 1) { /* full-scale white noise */
                        v = 32767 * noise;
                    } else { /* quiet: a few hundred LSBs */
                        phase[c] += 0.05 + c * 0.01;
                        v = 200 * sin(phase[c]) + 20 * noise;
                    }
                    pcm[2 * i + c] = (int16_t)lrint(v);
                }
            }
            a.ps16NextPcmBuffer = b.ps16NextPcmBuffer = pcm;
            s3bt_sbc_analysis_exact(&a);
            s3bt_sbc_analysis_fast(&b);
            for (unsigned blk = 0; blk < 16; blk++) {
                head = head ? head - 8 : 72;
                for (unsigned c = 0; c < 2; c++)
                    for (unsigned i = 0; i < 8; i++)
                        ring[c][head + 7 - i] = ring[c][head + 87 - i] = pcm[16 * blk + 2 * i + c];
                if (f < 2)
                    continue;
                for (unsigned c = 0; c < 2; c++)
                    for (unsigned i = 0; i < 8; i++) {
                        double r = 0;
                        for (unsigned n = 0; n < 80; n++)
                            r += reference_matrix[i][n] * ring[c][head + n];
                        double ea = a.s32SbBuffer[16 * blk + 8 * c + i] - r,
                               eb = b.s32SbBuffer[16 * blk + 8 * c + i] - r;
                        err_exact[i] += ea * ea;
                        err_fast[i] += eb * eb;
                        energy[i] += r * r;
                    }
            }
        }
        printf("SBC analysis accuracy, %s input (SNR dB per subband, exact / fast):", kind == 0 ? "music-like"
                                                                                      : kind == 1 ? "noise"
                                                                                                  : "quiet");
        for (unsigned i = 0; i < 8; i++) {
            printf(" %.1f/%.1f", 10 * log10(energy[i] / err_exact[i]), 10 * log10(energy[i] / err_fast[i]));
            if (err_fast[i] > err_exact[i])
                ok = false;
        }
        printf("\n");
    }
    return ok;
}

/* Whole frames: the Bluedroid-layout joint path of this build and the
 * subband-major one, each over a whole stream (they share the filter
 * history), decoded by the reference decoder (host/sbc_enc.c) and compared
 * with the input at the codec delay. The subband-major path must be as
 * close at every signal and bitpool, within 0.01 dB. */
#include "sbc_enc.h"
extern void s3bt_sbc_joint_frame_rows(SBC_ENC_PARAMS *);
enum { STREAM_FRAMES = 300 };
static int16_t stream_in[STREAM_FRAMES * 256], stream_out[STREAM_FRAMES * 256 + 512];
static void make_stream(unsigned kind) {
    uint32_t seed = 11 + kind;
    double phase[4] = {0};
    for (unsigned i = 0; i < STREAM_FRAMES * 128; i++)
        for (unsigned c = 0; c < 2; c++) {
            seed = 1664525u * seed + 1013904223u;
            double noise = ((int32_t)(seed >> 16) - 32768) / 32768.0, v;
            if (kind == 0) {
                phase[c] += 0.013 + 0.0000003 * i + c * 0.002;
                phase[c + 2] += 0.31 + 0.0000001 * i;
                v = 9000 * sin(phase[c]) + 4000 * sin(phase[c + 2]) + 300 * noise;
            } else if (kind == 1) {
                v = 20000 * noise;
            } else {
                phase[c] += 0.05 + c * 0.01;
                v = 200 * sin(phase[c]) + 20 * noise;
            }
            stream_in[2 * i + c] = (int16_t)lrint(v);
        }
}
static struct {
    uint8_t pad[(16 - offsetof(SBC_ENC_PARAMS, s32SbBuffer) % 16) % 16];
    SBC_ENC_PARAMS enc;
} __attribute__((aligned(16))) stream_state;
/* Encodes and decodes the stream; returns the error energy against the
 * input at delay *delay (searched when *delay < 0) and the signal energy. */
static double code_stream(bool rows, int bitpool, int *delay, double *signal) {
    SBC_ENC_PARAMS *enc = &stream_state.enc;
    memset(enc, 0, sizeof(*enc));
    enc->s16ChannelMode = SBC_MODE_JOINT_STEREO;
    enc->s16NumOfChannels = 2;
    enc->s16NumOfSubBands = 8;
    enc->s16NumOfBlocks = 16;
    enc->s16SamplingFreq = SBC_FREQ_44100;
    enc->u16BitRate = 229;
    SBC_Encoder_Init(enc);
    s3bt_sbc_filter_reset();
    static sbc_dec_t dec;
    s3bt_sbc_dec_init(&dec);
    static int16_t pcm[256] __attribute__((aligned(16)));
    static uint8_t frame[600];
    size_t made = 0;
    for (unsigned f = 0; f < STREAM_FRAMES; f++) {
        memcpy(pcm, stream_in + 256 * f, sizeof(pcm));
        enc->ps16PcmBuffer = pcm;
        enc->pu8Packet = frame;
        enc->s16BitPool = bitpool;
        if (rows)
            s3bt_sbc_joint_frame_rows(enc);
        else
            s3bt_sbc_joint_frame(enc);
        /* It returns the frame's length in bytes, 0 when it rejects it. */
        if (s3bt_sbc_decode_frame(&dec, frame, enc->u16PacketLength, stream_out + 2 * made, 128, NULL))
            made += 128;
    }
    double best = -1;
    int from = *delay < 0 ? 0 : *delay, to = *delay < 0 ? 300 : *delay;
    for (int d = from; d <= to; d++) {
        double err = 0, sig = 0;
        for (size_t i = 4096; i + d < made; i++)
            for (unsigned c = 0; c < 2; c++) {
                double x = stream_in[2 * i + c], e = stream_out[2 * (i + d) + c] - x;
                err += e * e;
                sig += x * x;
            }
        if (best < 0 || err < best) {
            best = err;
            *delay = d;
            *signal = sig;
        }
    }
    return best;
}
/* The subband-major encoder over test_joint_frames' stream: its
 * fingerprint, for comparison with the S3 encoder. */
static void rows_fingerprint(int bitpool) {
    SBC_ENC_PARAMS *enc = &stream_state.enc;
    memset(enc, 0, sizeof(*enc));
    enc->s16ChannelMode = SBC_MODE_JOINT_STEREO;
    enc->s16NumOfChannels = 2;
    enc->s16NumOfSubBands = 8;
    enc->s16NumOfBlocks = 16;
    enc->s16SamplingFreq = SBC_FREQ_44100;
    enc->u16BitRate = 146;
    enc->s16AllocationMethod = (bitpool & 1) ? SBC_SNR : SBC_LOUDNESS;
    SBC_Encoder_Init(enc);
    s3bt_sbc_filter_reset();
    uint32_t seed = 42, hash = 2166136261u;
    for (unsigned f = 0; f < 512; f++) {
        static int16_t pcm[256] __attribute__((aligned(16)));
        static uint8_t out[600];
        for (unsigned i = 0; i < 256; i++) {
            seed = 1664525u * seed + 1013904223u;
            pcm[i] = (int16_t)((int32_t)(int16_t)(seed >> 16) >> (f % 14));
            if ((i & 1) && (f & 4))
                pcm[i] = pcm[i - 1];
        }
        enc->ps16PcmBuffer = pcm;
        enc->pu8Packet = out;
        enc->s16BitPool = bitpool;
        s3bt_sbc_joint_frame_rows(enc);
        for (unsigned i = 0; i < enc->u16PacketLength; i++)
            hash = (hash ^ out[i]) * 16777619u;
    }
    printf("SBC subband-major encoder bitpool %d: fingerprint %08lx\n", bitpool, (unsigned long)hash);
}

static bool test_rows_pipeline(void) {
    rows_fingerprint(20);
    rows_fingerprint(53);
    bool ok = true;
    static const int bitpools[] = {20, 35, 53};
    for (unsigned kind = 0; kind < 3; kind++) {
        make_stream(kind);
        printf("SBC frames, %s input (decoded SNR dB, current / subband-major):", kind == 0   ? "music-like"
                                                                                  : kind == 1 ? "noise"
                                                                                              : "quiet");
        for (unsigned i = 0; i < 3; i++) {
            int delay = -1;
            double signal, base = code_stream(false, bitpools[i], &delay, &signal);
            double rows = code_stream(true, bitpools[i], &delay, &signal);
            printf(" bp%d %.4f/%.4f", bitpools[i], 10 * log10(signal / base), 10 * log10(signal / rows));
            /* Its 16-bit quantizer rounds a few samples a frame one code the other
             * way: equal within 0.01 dB (measured within 0.0005 dB, both ways). */
            if (10 * log10(base / rows) < -0.01)
                ok = false;
        }
        printf("\n");
    }
    return ok;
}

/* The volume folded into the analysis (sbc_volume.c) against the PCM
 * scaling it replaces (the player's former Q31 per-sample gain), both
 * measured against the double-precision analysis of the full-scale input
 * times the volume. Folded must be at least as close at every volume, in
 * both analyses; 100 % must stay bit for bit the plain analysis. */
extern uint32_t s3bt_volume_q16(unsigned percent);
static int16_t old_scale(int16_t x, unsigned v) {
    const int64_t p = (int64_t)x * s3bt_volume_q16(v);
    return (int16_t)((p + (p >= 0 ? 32768 : -32768)) / 65536);
}
/* One stream through the analysis: folded (the volume set) or not (the PCM
 * scaled, the volume at 100). Returns the error energy; *energy the
 * reference's; *hash a fingerprint of the subband samples. */
static double volume_stream(bool exact, unsigned v, bool folded, double *energy, uint32_t *hash) {
    static SBC_ENC_PARAMS a;
    memset(&a, 0, sizeof(a));
    a.s16NumOfChannels = 2;
    a.s16ChannelMode = SBC_MODE_STEREO;
    a.s16NumOfBlocks = 16;
    a.s16NumOfSubBands = 8;
    a.s16SamplingFreq = SBC_FREQ_44100;
    a.u16BitRate = 229;
    SBC_Encoder_Init(&a);
    s3bt_sbc_filter_reset();
    s3bt_sbc_set_volume(folded ? v : 100);
    int16_t ring[2][160] = {{0}};
    unsigned head = 0;
    double err = 0;
    *energy = 0;
    *hash = 2166136261u;
    uint32_t seed = 11;
    double phase[4] = {0};
    for (unsigned f = 0; f < 200; f++) {
        static int16_t pcm[256] __attribute__((aligned(16))), in[256] __attribute__((aligned(16)));
        for (unsigned i = 0; i < 128; i++)
            for (unsigned c = 0; c < 2; c++) {
                seed = 1664525u * seed + 1013904223u;
                double noise = ((int32_t)(seed >> 16) - 32768) / 32768.0;
                phase[c] += 0.013 + 0.0004 * (f % 97) + c * 0.002;
                phase[c + 2] += 0.31 + 0.001 * (f % 61);
                pcm[2 * i + c] =
                    (int16_t)lrint(14000 * sin(phase[c]) + 6000 * sin(phase[c + 2]) + 3000 * noise);
                in[2 * i + c] = folded ? pcm[2 * i + c] : old_scale(pcm[2 * i + c], v);
            }
        a.ps16NextPcmBuffer = in;
        if (exact)
            s3bt_sbc_analysis_exact(&a);
        else
            s3bt_sbc_analysis_fast(&a);
        for (unsigned k = 0; k < 256; k++)
            *hash = (*hash ^ (uint32_t)a.s32SbBuffer[k]) * 16777619u;
        for (unsigned blk = 0; blk < 16; blk++) {
            head = head ? head - 8 : 72;
            for (unsigned c = 0; c < 2; c++)
                for (unsigned i = 0; i < 8; i++)
                    ring[c][head + 7 - i] = ring[c][head + 87 - i] = pcm[16 * blk + 2 * i + c];
            if (f < 2)
                continue;
            for (unsigned c = 0; c < 2; c++)
                for (unsigned i = 0; i < 8; i++) {
                    double r = 0;
                    for (unsigned n = 0; n < 80; n++)
                        r += reference_matrix[i][n] * ring[c][head + n];
                    r *= s3bt_volume_q16(v) / 65536.0;
                    double e = a.s32SbBuffer[16 * blk + 8 * c + i] - r;
                    err += e * e;
                    *energy += r * r;
                }
        }
    }
    s3bt_sbc_set_volume(100);
    return err;
}
static bool test_volume(void) {
    static const unsigned volumes[] = {100, 95, 80, 50, 37, 25, 10, 5, 1, 0};
    extern int16_t s3bt_sbc_fast_coeff[2][4][40];
    static int16_t generated[2][4][40];
    memcpy(generated, s3bt_sbc_fast_coeff, sizeof(generated));
    bool ok = true;
    for (unsigned exact = 0; exact < 2; exact++) {
        printf("SBC volume, %s analysis (SNR dB, sample gain / folded):", exact ? "exact" : "fast");
        for (unsigned vi = 0; vi < sizeof(volumes) / sizeof(volumes[0]); vi++) {
            const unsigned v = volumes[vi];
            double energy;
            uint32_t h_old, h_new;
            double err_old = volume_stream(exact, v, false, &energy, &h_old);
            double err_new = volume_stream(exact, v, true, &energy, &h_new);
            if (v)
                printf(" %u%% %.1f/%.1f", v, 10 * log10(energy / err_old), 10 * log10(energy / err_new));
            else
                printf(" 0%% error %.0f/%.0f", err_old, err_new);
            if (err_new > err_old)
                ok = false;
            if (v == 100 && h_old != h_new) {
                printf(" [100%% differs]");
                ok = false;
            }
        }
        printf("\n");
    }
    /* The scale: silence at 0, whole at 100, every step up louder, and as many dB from 5 to 50 as from 50
     * to 95. */
    if (s3bt_volume_q16(0) || s3bt_volume_q16(100) != 65536)
        ok = false;
    for (unsigned v = 1; v <= 100; v++)
        if (s3bt_volume_q16(v) <= s3bt_volume_q16(v - 1))
            ok = false;
    {
        const double lo = 20 * log10((double)s3bt_volume_q16(50) / s3bt_volume_q16(5)),
                     hi = 20 * log10((double)s3bt_volume_q16(95) / s3bt_volume_q16(50));
        printf("SBC volume scale: 5 %% %.1f dB, 10 %% %.1f, 50 %% %.1f; 5 to 50 %.2f dB, 50 to 95 %.2f\n",
               20 * log10(s3bt_volume_q16(5) / 65536.0), 20 * log10(s3bt_volume_q16(10) / 65536.0),
               20 * log10(s3bt_volume_q16(50) / 65536.0), lo, hi);
        if (fabs(lo - hi) > 0.1)
            ok = false;
    }
    { /* the top at 90: 100 is the whole scale's 90, 1 is its 1, every step up louder */
        extern uint32_t s3bt_volume_q16_top(unsigned percent, unsigned top);
        if (s3bt_volume_q16_top(100, 90) != s3bt_volume_q16_top(90, 100) ||
            s3bt_volume_q16_top(1, 90) != s3bt_volume_q16_top(1, 100) || s3bt_volume_q16_top(0, 90))
            ok = false;
        for (unsigned v = 1; v <= 100; v++)
            if (s3bt_volume_q16_top(v, 90) <= s3bt_volume_q16_top(v - 1, 90) ||
                s3bt_volume_q16_top(v, 100) != s3bt_volume_q16(v))
                ok = false;
        printf("SBC volume scale, top 90: 5 %% %.1f dB, 50 %% %.1f, 90 %% %.1f, 100 %% %.1f\n",
               20 * log10(s3bt_volume_q16_top(5, 90) / 65536.0),
               20 * log10(s3bt_volume_q16_top(50, 90) / 65536.0),
               20 * log10(s3bt_volume_q16_top(90, 90) / 65536.0),
               20 * log10(s3bt_volume_q16_top(100, 90) / 65536.0));
    }
    /* Back at 100 % the rows rebuilt from the finer ones are the generated ones. */
    s3bt_sbc_set_volume(50);
    s3bt_sbc_set_volume(100);
    if (memcmp(generated, s3bt_sbc_fast_coeff, sizeof(generated))) {
        puts("SBC rows rebuilt at 100 % differ from the generated ones");
        ok = false;
    }
    s3bt_sbc_filter_reset();
    return ok;
}

bool s3bt_sbc_filter_test(void) {
    if (!test_volume()) {
        puts("SBC volume in the analysis less accurate than scaling the PCM");
        return false;
    }
    if (!test_rows_pipeline()) {
        puts("SBC subband-major frames less accurate than the current path");
        return false;
    }
    if (!test_accuracy()) {
        puts("SBC fast analysis less accurate than the exact one");
        return false;
    }
    SBC_ENC_PARAMS *reference = heap_caps_calloc(2, sizeof(*reference), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!reference)
        return false;
    SBC_ENC_PARAMS *vector = reference + 1;
    int16_t pcm[256];
    uint32_t seed = 42;
    bool match = true;
    for (int channels = 1; match && channels <= 2; channels++) {
        memset(reference, 0, sizeof(*reference));
        reference->s16NumOfChannels = channels;
        reference->s16ChannelMode = channels == 2 ? SBC_MODE_JOINT_STEREO : SBC_MODE_MONO;
        reference->s16NumOfBlocks = 16;
        reference->s16NumOfSubBands = 8;
        reference->s16SamplingFreq = SBC_FREQ_32000;
        reference->u16BitRate = 229;
        SBC_Encoder_Init(reference);
        *vector = *reference;
        s3bt_sbc_filter_reset();
        uint32_t scalar_cycles = 0, vector_cycles = 0;
        for (unsigned pattern = 0; pattern < (channels == 2 ? 3u : 1u); pattern++) {
            scalar_cycles = vector_cycles = 0;
            for (unsigned frame = 0; frame < 512; frame++) {
                for (unsigned j = 0; j < 256; j++) {
                    seed = 1664525u * seed + 1013904223u;
                    pcm[j] = (int16_t)(seed >> 16);
                }
                if (pattern) {
                    for (unsigned i = 0; i < 128; i++)
                        pcm[2 * i + 1] = pcm[2 * i];
                    /* A one-bit stereo cue moves through every sample position. */
                    if (pattern == 2 && !(frame & 1))
                        pcm[(frame % 256) + 1] ^= 1;
                }
                reference->ps16NextPcmBuffer = vector->ps16NextPcmBuffer = pcm;
                uint32_t start = esp_cpu_get_cycle_count();
                __real_SbcAnalysisFilter8(reference);
                uint32_t middle = esp_cpu_get_cycle_count();
                s3bt_sbc_analysis_exact(vector);
                scalar_cycles += middle - start;
                vector_cycles += esp_cpu_get_cycle_count() - middle;
                /* The vendor retains old samples across reinitialization. Fill both histories. */
                if ((pattern || frame >= 2) &&
                    memcmp(reference->s32SbBuffer, vector->s32SbBuffer, 128 * channels * sizeof(SINT32))) {
                    printf("SBC analysis mismatch at frame %u, %d channels\n", frame, channels);
                    match = false;
                    break;
                }
            }
            if (!match)
                break;
            printf("SBC analysis match, %d channels pattern %u: scalar %lu vector %lu cycles/frame\n",
                   channels, pattern, (unsigned long)(scalar_cycles / 512),
                   (unsigned long)(vector_cycles / 512));
        }
    }
    /* Bitpools across the range, the high ones through the wide (Q30) quantizer. */
    static const int bitpools[] = {20, 2, 8, 35, 53, 64, 128, 250};
    for (unsigned i = 0; match && i < sizeof(bitpools) / sizeof(bitpools[0]); i++)
        match = test_joint_frames(reference, bitpools[i]);
    free(reference);
    return match;
}
