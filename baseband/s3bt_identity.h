/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Map an ESP Bluetooth MAC (display order) to a stable, locally administered
// address for the S3 software Classic receiver. Leaves the input untouched.
bool s3bt_identity(const uint8_t mac[6], uint8_t out[6]);
