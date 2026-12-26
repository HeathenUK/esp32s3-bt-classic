/* SPDX-License-Identifier: MIT */
/* The remembered-device list as stored bytes: an explicit, portable format
 * (no C struct layout, little endian, checksummed) and strict validation on
 * read, so a damaged or hostile blob can only be rejected, never misread.
 * Pure C (no ESP-IDF): host-tested by test/peer_codec_test.c. */
#pragma once
#include <stddef.h>
#include <stdint.h>

enum { PEER_NAME_MAX = 31 };
#define PEER_UNPAIRED (1u << 24) /* device_class flag: remembered, not bonded */

typedef struct {
    uint8_t address[6]; /* Bluetooth wire order, LAP first */
    uint8_t key[16];
    uint32_t device_class; /* 24-bit class of device, plus PEER_UNPAIRED */
    char name[PEER_NAME_MAX + 1];
} peer_row_t;

/* Format 2 ("S3PE"):
 *   "S3PE" | version 2 | count | preferred (0 none, else row + 1) | flags 0
 *   count rows: address[6] key[16] class u32 LE  name_len u8  name[name_len]
 *   CRC-32 (IEEE, LE) of everything before it.
 * Returns the bytes written, 0 if `cap` is too small or the input invalid. */
size_t s3bt_peer_encode(const peer_row_t *rows, unsigned count, int preferred, uint8_t *out, size_t cap);
enum { PEER_ENCODED_MAX = 8 + 8 * (6 + 16 + 4 + 1 + PEER_NAME_MAX) + 4 };

/* Decodes format 2, or the old format 1 (the raw ESP32 struct: version 1,
 * count, preferred row, reserved, then 60-byte rows) read by explicit
 * offsets. Returns the row count (0..max) and *preferred (-1 none), or -1
 * when the blob is invalid. Rows are validated: no all-zero or all-ones or
 * repeated address, no stray class bits, names cut at PEER_NAME_MAX with
 * control characters replaced, and a "bonded" row without a key is demoted
 * to unpaired. *format tells which format was read (1 or 2). */
int s3bt_peer_decode(const uint8_t *in, size_t len, peer_row_t *rows, unsigned max, int *preferred,
                     int *format);

uint32_t s3bt_peer_crc32(const uint8_t *p, size_t n);
