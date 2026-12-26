/* SPDX-License-Identifier: MIT */
/*
 * Bluetooth Classic L2CAP + SDP + AVDTP 1.3 Source + AVRCP 1.5 Engine.
 *
 * Host-testable C++17 protocol layer operating over complete L2CAP PDUs on ACL handle 0x0B00.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BR_MEDIA_CMD_NONE = 0,
    BR_MEDIA_CMD_PLAY,
    BR_MEDIA_CMD_PAUSE,
    BR_MEDIA_CMD_STOP,
    BR_MEDIA_CMD_NEXT,
    BR_MEDIA_CMD_PREV,
    BR_MEDIA_CMD_VOL_UP,
    BR_MEDIA_CMD_VOL_DOWN,
} br_media_cmd_t;
#include "sbc_enc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BR_L2CAP_PSM_SDP 0x0001u
#define BR_L2CAP_PSM_AVCTP 0x0017u
#define BR_L2CAP_PSM_AVDTP 0x0019u

#define BR_L2CAP_MAX_CHANS 8u
#define BR_L2CAP_LOCAL_MTU 668u /* Fits inside BR_ACL_SDU_MAX (672 B = 4 B L2CAP hdr + 668 B payload) */

typedef enum {
    BR_CHAN_CLOSED = 0,
    BR_CHAN_WAIT_CONN_RSP,
    BR_CHAN_CONFIG,
    BR_CHAN_OPEN,
    BR_CHAN_WAIT_DISCONN_RSP,
} br_chan_state_t;

typedef enum {
    BR_CHAN_ROLE_NONE = 0,
    BR_CHAN_ROLE_SDP_CLIENT,
    BR_CHAN_ROLE_SDP_SERVER,
    BR_CHAN_ROLE_AVDTP_SIG,
    BR_CHAN_ROLE_AVDTP_MEDIA,
    BR_CHAN_ROLE_AVCTP,
} br_chan_role_t;

typedef struct {
    br_chan_state_t state;
    br_chan_role_t role;
    uint16_t psm;
    uint16_t local_cid;
    uint16_t remote_cid;
    uint16_t remote_mtu;
    bool local_cfg_sent;
    bool local_cfg_acked;
    bool remote_cfg_rcvd;
} br_l2cap_chan_t;

typedef struct {
    void *ctx;
    /* Sends a complete L2CAP SDU (`[len_lo, len_hi, cid_lo, cid_hi, payload...]`) over ACL 0x0B00. */
    bool (*send_l2cap_pdu)(void *ctx, const uint8_t *l2cap_sdu, uint16_t sdu_len);
    void (*on_avdtp_ready)(void *ctx, const sbc_params_t *negotiated_sbc, uint16_t media_mtu);
    void (*on_stream_state)(void *ctx, bool streaming);
    void (*on_avrcp_state)(void *ctx, bool connected);
    void (*on_media_cmd)(void *ctx, br_media_cmd_t cmd);
    void (*on_peer_volume)(void *ctx, uint8_t vol_0_255);
    /* Every AVRCP PASS THROUGH command the peer sends (press and release), after the response went out: the
     * operation id (0x44 PLAY, 0x46 PAUSE, 0x41 VOLUME UP ...) and whether it is the press. Optional. */
    void (*on_passthrough)(void *ctx, uint8_t op_id, bool pressed);
    /* The peer's battery: InformBatteryStatusOfCT (notification false) or an EVENT_BATT_STATUS_CHANGED
     * notification (true); status 0 normal, 1 warning, 2 critical, 3 external power, 4 full. Optional. */
    void (*on_peer_battery)(void *ctx, uint8_t status, bool notification);
} br_upper_ops_t;

/* A sink that answers the request for the audio signalling channel with "no resources" is asked again after
 * BR_UPPER_AUDIO_RETRY_TICKS calls of br_upper_on_tick, at most BR_UPPER_AUDIO_RETRIES times. */
#define BR_UPPER_AUDIO_RETRY_TICKS 2u
#define BR_UPPER_AUDIO_RETRIES 4u

typedef struct br_upper {
    br_upper_ops_t ops;
    uint8_t preferred_bitpool;
    bool prefer_44k1;
    /* Optional SBC codec-IE rate masks for a source with limited PCM rates. */
    uint8_t source_sbc_modes; /* A2DP mode bits; zero permits all. */
    uint8_t source_sbc_rates;
    uint8_t preferred_sbc_rate;
    const uint8_t
        *sbc_profiles; /* Optional zero-terminated rate/mode masks, in preference order. Static lifetime. */

    uint8_t next_sig_id;
    br_l2cap_chan_t chans[BR_L2CAP_MAX_CHANS];

    /* SDP discovery state */
    bool sdp_done;
    uint16_t sdp_tx_id;

    /* AVDTP Source state */
    uint8_t avdtp_tx_label;
    uint8_t sep_list[8];
    uint8_t sep_count;
    uint8_t sep_probe_idx;
    uint8_t chosen_acp_seid;
    bool chosen_has_delay_report;
    sbc_params_t negotiated_sbc;
    /* The bitpools the configuration allows: the stream starts at negotiated_sbc.bitpool and may use any of
     * them (br_rate.h). */
    uint8_t negotiated_bitpool_min;
    uint8_t negotiated_bitpool_max;
    bool avdtp_configured;
    bool avdtp_opened;
    bool avdtp_streaming;
    bool start_requested;
    bool avrcp_opened_once;

    /* RTP state */
    uint16_t rtp_seq;
    uint32_t rtp_timestamp;
    uint32_t rtp_ssrc;

    /* AVRCP state */
    uint8_t avctp_tx_label;
    bool vol_notify_pending;
    uint8_t vol_notify_label;
    uint8_t current_vol_7bit; /* 0x00..0x7F */
    bool peer_abs_volume;     /* the peer accepted SetAbsoluteVolume (br_upper_peer_sets_volume) */

    /* The peer's refusal of the audio signalling channel: its L2CAP result (br_upper_audio_refusal), the
     * ticks until the request goes out again and how many times it has. */
    uint16_t audio_refusal;
    uint8_t audio_retry_in;
    uint8_t audio_retries;

} br_upper_t;

void br_upper_init(br_upper_t *u, const br_upper_ops_t *ops, uint8_t preferred_bitpool, bool prefer_44k1);
void br_upper_reset(br_upper_t *u);

/* The layer's clock, to be called about twice a second while the link is up: it times the request for the
 * audio channel that is sent again. */
void br_upper_on_tick(br_upper_t *u);

/* The L2CAP result with which the peer refused the audio signalling channel (0x0004 "no resources": it is
 * busy, as headphones that play from another device are), or 0 when it has not refused or the channel is open
 * since. */
uint16_t br_upper_audio_refusal(const br_upper_t *u);

/* Begins outgoing SDP -> AVDTP -> AVRCP connection sequence once LMP + E0 encryption finish. */
void br_upper_start_initiator(br_upper_t *u);

/* Feeds a complete reassembled L2CAP PDU (`[len_lo, len_hi, cid_lo, cid_hi, payload...]`). */
void br_upper_on_l2cap_pdu(br_upper_t *u, const uint8_t *sdu, uint16_t sdu_len);

/* AVDTP stream control */
bool br_upper_request_start(br_upper_t *u);
bool br_upper_request_suspend(br_upper_t *u);
bool br_upper_can_send_media(const br_upper_t *u);

/* Packs `num_frames` encoded SBC frames into an RTP + A2DP SBC Media L2CAP SDU and transmits it. False: the
 * packet did not go out (no room below, stream not open) and may be offered again; the sequence number and
 * the timestamp move on only with a packet that went out. */
bool br_upper_send_media_packet(br_upper_t *u, const uint8_t *sbc_frames, uint16_t sbc_bytes,
                                uint8_t num_frames, uint16_t pcm_samples_per_frame);

/* The caller holds header space followed by sbc_bytes of encoded payload.
 * The packet remains available for retry when the transport queue is full. */
enum { BR_SBC_MEDIA_HEADER_BYTES = 17 };
bool br_upper_send_media_inplace(br_upper_t *u, uint8_t *sdu, uint16_t sbc_bytes, uint8_t num_frames,
                                 uint16_t pcm_samples_per_frame);

/* The lowest and highest bitpool the stream may use under the configuration set with the peer. */
void br_upper_bitpool_range(const br_upper_t *u, uint8_t *min_bitpool, uint8_t *max_bitpool);

/* A media packet that was given up without being sent: its sequence number and its samples are counted, so
 * that the receiver sees one packet missing. */
void br_upper_skip_media_packet(br_upper_t *u, uint8_t num_frames, uint16_t pcm_samples_per_frame);

/* Sends AVRCP SetAbsoluteVolume (and/or CHANGED notification response) for volume 0..255. */
void br_upper_set_volume(br_upper_t *u, uint8_t vol_0_255);

/* True once the peer has accepted SetAbsoluteVolume on this connection: it sets the level itself and the
 * samples go out at full scale. False (no AVRCP, no answer yet, command rejected): the source has to scale
 * them. */
bool br_upper_peer_sets_volume(const br_upper_t *u);

#ifdef __cplusplus
}
#endif
