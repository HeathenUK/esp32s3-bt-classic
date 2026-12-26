/* SPDX-License-Identifier: MIT */
/*
 * Classic inquiry ID packets carried inside an LE advertising PDU.
 *
 * The radio sends an ADV_NONCONN_IND with a random advertiser address (PDU header byte 0x42), access address
 * 0x8e89bed6, CRC preset 0x555555 and whitening off. On air, every byte goes least significant bit first:
 * 8-bit LE preamble, access address, header, length, AdvA, AdvData, then the 24 CRC bits, register bit 23
 * first. The last 68 bits on air are the Classic ID packet: its 4-bit preamble and the 64-bit sync word
 * (sync bit 0 first; an ID packet has no trailer). They are the last 44 AdvData bits followed by the CRC.
 *
 * The CRC is linear over GF(2) in the data, so three free AdvData bytes just before the last six make the
 * CRC equal the sync word's bits 40..63 for any preceding bytes.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BR_INQ_ADV_HEADER 0x42u     /* ADV_NONCONN_IND, TxAdd = random */
#define BR_INQ_CRC_PRESET 0x555555u /* advertising channel CRC preset */
#define BR_INQ_SOLVED_BYTES 9u      /* three solved bytes + six ID bytes end the AdvData */
#define BR_INQ_ADV_DATA_LEN 26u     /* AdvData length br_inq_carrier_build makes (the on-air length so far) */

/* Fill data[len-9 .. len-1] so that the PDU (header 0x42, length 6+len, adv_addr, data) with its CRC ends on
 * air in the ID packet of sync word sw_air (br_syncword_from_lap). data[0 .. len-10] are taken as given.
 * len must be at least 9 and at most 31. Returns 0, or -1 for a bad length. */
int br_inq_carrier_solve(uint64_t sw_air, const uint8_t adv_addr[6], uint8_t *data, size_t len);

/* AdvData of BR_INQ_ADV_DATA_LEN bytes: a complete-local-name AD with name (NULL or "" for none; cut to fit),
 * then a manufacturer-specific AD padded with 0xff that ends in the nine solved bytes. Returns the length. */
size_t br_inq_carrier_build(uint64_t sw_air, const uint8_t adv_addr[6], const char *name,
                            uint8_t out[BR_INQ_ADV_DATA_LEN]);

#ifdef __cplusplus
}
#endif
