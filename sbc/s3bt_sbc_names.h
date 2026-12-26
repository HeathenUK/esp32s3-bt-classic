/* SPDX-License-Identifier: MIT */
/* Private names for the SBC encoder core (sbc/encoder/, the Bluedroid SBC
 * encoder from ESP-IDF, Apache 2.0, carried unmodified).
 *
 * Every C and C++ source of this component is compiled with this header
 * forced in first (CMakeLists.txt), so the encoder's global functions and
 * tables get an s3bt_ prefix in the object files. An application that also
 * links ESP-IDF's own Bluedroid encoder (libbt) then sees two separate
 * encoders, never two definitions of one name, and no link-time wrap of a
 * Bluedroid symbol is needed: the S3 analysis filter (sbc_filter.c) simply
 * is s3bt_SbcAnalysisFilter8, and Bluedroid's own is compiled under another
 * name (sbc_analysis.c only; unused, dropped by --gc-sections). Likewise
 * sbc_packing.c's EncPacking is s3bt_sbc_vendor_packing, the fallback behind
 * sbc_pack8.c's EncPacking.
 *
 * Each name is defined only when the build has not already named it, so a
 * per-source -D (CMakeLists.txt) takes precedence. */
#pragma once

#ifndef SBC_Encoder
#define SBC_Encoder s3bt_SBC_Encoder
#endif
#ifndef SBC_Encoder_Init
#define SBC_Encoder_Init s3bt_SBC_Encoder_Init
#endif
#ifndef SbcAnalysisInit
#define SbcAnalysisInit s3bt_SbcAnalysisInit
#endif
#ifndef SbcAnalysisFilter4
#define SbcAnalysisFilter4 s3bt_SbcAnalysisFilter4
#endif
#ifndef SbcAnalysisFilter8
#define SbcAnalysisFilter8 s3bt_SbcAnalysisFilter8
#endif
#ifndef SBC_FastIDCT4
#define SBC_FastIDCT4 s3bt_SBC_FastIDCT4
#endif
#ifndef SBC_FastIDCT8
#define SBC_FastIDCT8 s3bt_SBC_FastIDCT8
#endif
#ifndef EncPacking
#define EncPacking s3bt_EncPacking
#endif
#ifndef EncQuantizer
#define EncQuantizer s3bt_EncQuantizer
#endif
#ifndef SBC_Multiply_32_16_Simplified
#define SBC_Multiply_32_16_Simplified s3bt_SBC_Multiply_32_16_Simplified
#endif
#ifndef sbc_enc_bit_alloc_mono
#define sbc_enc_bit_alloc_mono s3bt_sbc_enc_bit_alloc_mono
#endif
#ifndef sbc_enc_bit_alloc_ste
#define sbc_enc_bit_alloc_ste s3bt_sbc_enc_bit_alloc_ste
#endif
#ifndef sbc_enc_as16Offset4
#define sbc_enc_as16Offset4 s3bt_sbc_enc_as16Offset4
#endif
#ifndef sbc_enc_as16Offset8
#define sbc_enc_as16Offset8 s3bt_sbc_enc_as16Offset8
#endif
#ifndef gas32CoeffFor4SBs
#define gas32CoeffFor4SBs s3bt_gas32CoeffFor4SBs
#endif
#ifndef gas32CoeffFor8SBs
#define gas32CoeffFor8SBs s3bt_gas32CoeffFor8SBs
#endif
#ifndef gas16AnalDCTcoeff4
#define gas16AnalDCTcoeff4 s3bt_gas16AnalDCTcoeff4
#endif
#ifndef gas16AnalDCTcoeff8
#define gas16AnalDCTcoeff8 s3bt_gas16AnalDCTcoeff8
#endif
#ifndef EncMaxShiftCounter
#define EncMaxShiftCounter s3bt_EncMaxShiftCounter
#endif
#ifndef s32LRDiff
#define s32LRDiff s3bt_s32LRDiff
#endif
#ifndef s32LRSum
#define s32LRSum s3bt_s32LRSum
#endif
