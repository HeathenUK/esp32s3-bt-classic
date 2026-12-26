/* SPDX-License-Identifier: MIT */
/* Originally from Ernest Domaradzki's Soft-BR Classic code (esp32-p4-c6-le-audio),
 * MIT License: see host/LICENSE and host/NOTICE. Substantially modified for the
 * ESP32-S3 in s3_bt_classic. */
/*
 * Soft-BR protocol constants, baseband packet headers and FHS structure.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bluetooth slot timing: 625 us per slot, 312.5 us per CLKN tick. */
#define BR_SLOT_US 625u
#define BR_TWO_SLOTS_US 1250u
#define BR_FOUR_SLOTS_US 2500u

/* Standard Inquiry LAPs (Bluetooth Assigned Numbers). */
#define BR_LAP_GIAC 0x9E8B33u
#define BR_LAP_LIAC 0x9E8B00u

/* Default Check Initialization (DCI) for Inquiry FHS HEC and CRC16. */
#define BR_DCI_UAP 0x00u

/* Baseband packet TYPE codes (4 bits, Core Spec Vol 2 Part B Table 6.2). */
#define BR_PKT_NULL 0x0u
#define BR_PKT_POLL 0x1u
#define BR_PKT_FHS 0x2u
#define BR_PKT_DM1 0x3u
#define BR_PKT_DH1 0x4u
#define BR_PKT_AUX1 0x9u
#define BR_PKT_DM3 0xAu
#define BR_PKT_DH3 0xBu
#define BR_PKT_DM5 0xEu
#define BR_PKT_DH5 0xFu

/* Baseband payload header LLID codes (2 bits). */
#define BR_LLID_L2CAP_CONT 0x1u
#define BR_LLID_L2CAP_START 0x2u
#define BR_LLID_LMP 0x3u

/* Maximum user bytes per baseband packet (excluding payload header & CRC16). */
#define BR_MAX_DM1_BYTES 17u
#define BR_MAX_DH1_BYTES 27u
/* Limit short DH1 packets for receivers that reject a full 27-byte payload. */
#define BR_SHORT_DH1_BYTES 20u
#define BR_MAX_DM3_BYTES 121u
#define BR_MAX_DH3_BYTES 183u
/* Default Soft-BR DH3 cap leaving >180 us PLL turnaround margin before Slave RX slot. */
#define BR_DEFAULT_DH3_CAP 168u
#define BR_MAX_DH5_BYTES 339u
/* The longest DH5 payload the 255-byte raw TX buffer holds: an in-payload request is the preamble byte and
 * the 64-bit sync word (9 bytes), the trailer and coded header (58 bits), then the 2-byte payload header, the
 * payload and the CRC: 72 + 58 + 8 * (2 + 234 + 2) = 2034 bits = 255 bytes (235 would need 256). */
#define BR_RAW_DH5_BYTES 234u

/* Decoded 10-bit Baseband Packet Header. */
typedef struct {
    uint8_t lt_addr; /* 0..7 */
    uint8_t type;    /* BR_PKT_* */
    uint8_t flow;    /* 1 = GO, 0 = STOP */
    uint8_t arqn;    /* 1 = ACK, 0 = NAK */
    uint8_t seqn;    /* 0 or 1 */
} br_pkt_hdr_t;

/* Decoded 144-bit (18-byte) FHS Payload (Core Spec Vol 2 Part B §6.5.1.4). */
typedef struct {
    uint64_t parity34;        /* Low 34 bits of sender's SyncWord (sw_air[33:0]) */
    uint32_t lap;             /* 24-bit Lower Address Part */
    bool eir;                 /* Extended Inquiry Response follows */
    uint8_t sr;               /* 2-bit Scan Repetition mode (R0=0, R1=1, R2=2) */
    uint8_t sp;               /* 2-bit Scan Period (mandatory=2 in modern spec) */
    uint8_t uap;              /* 8-bit Upper Address Part */
    uint16_t nap;             /* 16-bit Non-significant Address Part */
    uint32_t class_of_device; /* 24-bit Class of Device */
    uint8_t lt_addr;          /* 3-bit assigned LT_ADDR (1..7 in Page Master Response, 0 in Inquiry) */
    uint32_t clk27_2;         /* 26 bits: sender's CLK[27:2] */
    uint8_t page_scan_mode;   /* 3-bit Page Scan Mode (0 = mandatory) */
} br_fhs_t;

void br_bdaddr_to_parts(const uint8_t bd_addr[6], uint32_t *lap, uint8_t *uap, uint16_t *nap);
void br_parts_to_bdaddr(uint32_t lap, uint8_t uap, uint16_t nap, uint8_t bd_addr[6]);

uint16_t br_pkt_hdr_pack10(const br_pkt_hdr_t *h);
void br_pkt_hdr_unpack10(uint16_t raw10, br_pkt_hdr_t *out);

void br_fhs_pack(const br_fhs_t *fhs, uint8_t out18[18]);
void br_fhs_unpack(const uint8_t in18[18], br_fhs_t *out);

/* Pack/unpack 1-byte (DM1/DH1) or 2-byte (DM3/DH3/DM5/DH5) ACL baseband payload header. */
bool br_pkt_is_multislot(uint8_t pkt_type);
bool br_pkt_uses_fec23(uint8_t pkt_type);
bool br_pkt_has_crc(uint8_t pkt_type);
uint8_t br_pkt_slot_count(uint8_t pkt_type);
uint16_t br_acl_hdr_pack(bool multislot, uint8_t llid, uint8_t flow, uint16_t payload_len,
                         uint8_t out_hdr[2]);
bool br_acl_hdr_unpack(bool multislot, const uint8_t *buf, uint16_t buf_len, uint8_t *llid, uint8_t *flow,
                       uint16_t *payload_len, uint8_t *hdr_bytes);

#ifdef __cplusplus
}
#endif
