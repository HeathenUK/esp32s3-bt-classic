# SPDX-License-Identifier: MIT
# Bluetooth Classic (BR) A2DP source for the ESP32-S3, through the ROM LE
# controller. The SBC encoder core is the Bluedroid one (sbc/encoder/, Apache
# 2.0, carried unmodified from ESP-IDF) with an S3 eight-subband filter,
# joint-stereo and packing path. Required sdkconfig: include/s3bt.h.
# The SBC encoder core is carried in sbc/encoder/ (ESP-IDF's
# components/bt/host/bluedroid/external/sbc/encoder, identical in ESP-IDF
# v6.0.2 and master; Apache 2.0, LICENSES/Apache-2.0.txt) rather than taken
# from $IDF_PATH: the S3 filter, joint-stereo and packing paths and the host
# bit-exactness tests depend on its exact internals (SBC_ENC_PARAMS layout,
# tables), so the code is pinned here and the component builds whatever
# ESP-IDF does with Bluedroid's tree.
# Anywhere but an ESP32-S3 with Bluetooth enabled the component is empty (its
# header only), so a project that builds several targets or boards from one
# tree can carry it in components/ for all of them. (Kconfig values are not
# known while ESP-IDF expands requirements: the requirements below are the
# S3's whatever the settings; the sources follow CONFIG_BT_ENABLED.)
if(NOT IDF_TARGET STREQUAL "esp32s3")
    idf_component_register(INCLUDE_DIRS include)
    return()
endif()
if(DEFINED CONFIG_BT_ENABLED AND NOT CONFIG_BT_ENABLED)
    idf_component_register(INCLUDE_DIRS include PRIV_REQUIRES bt esp_timer heap esp_hw_support)
    return()
endif()
set(sbc "${CMAKE_CURRENT_LIST_DIR}/sbc/encoder")
file(GLOB fixed_sbc "${sbc}/srce/*.c")
idf_component_register(
    SRCS ${fixed_sbc}
        sbc/sbc_pack8.c sbc/sbc_bandmajor.c sbc/sbc_joint.c sbc/sbc_filter.c sbc/fixed_sbc.c sbc/sbc_volume.c
        radio/radio.c radio/player.c radio/devices.c radio/bt_store.c radio/peer_codec.c radio/log.c radio/events.c radio/s3bt_diag.c radio/tasks.c radio/isr_stack.S
        pcm/resample.c
        host/br_lmp.cpp host/sbc_enc.c host/br_l2cap_avdtp.cpp
        baseband/s3bt_identity.c baseband/br_air.c baseband/br_hop.c baseband/br_proto.c baseband/br_crypto.c baseband/br_inq_carrier.c
    INCLUDE_DIRS include
    PRIV_INCLUDE_DIRS radio pcm sbc sbc/sbc_port host baseband "${sbc}/include"
    PRIV_REQUIRES bt esp_timer heap esp_hw_support esp_coex
    LDFRAGMENTS linker.lf)
# linker.lf maps this archive regardless of the checkout directory.
set_target_properties(${COMPONENT_LIB} PROPERTIES OUTPUT_NAME s3_bt_classic)
# The encoder's global names get an s3bt_ prefix (sbc/s3bt_sbc_names.h, forced
# into every source of this component), so an app that also links ESP-IDF's
# Bluedroid encoder has two encoders, not two definitions of one name. The S3
# analysis filter (sbc_filter.c) is then s3bt_SbcAnalysisFilter8 outright;
# Bluedroid's own (sbc_analysis.c) is renamed out of the way and dropped by
# --gc-sections, and its packing is s3bt_sbc_vendor_packing, sbc_pack8.c's fallback.
target_compile_options(${COMPONENT_LIB} PRIVATE
    "-include" "${CMAKE_CURRENT_LIST_DIR}/sbc/s3bt_sbc_names.h")
set_source_files_properties("${sbc}/srce/sbc_analysis.c" PROPERTIES COMPILE_DEFINITIONS
    "SbcAnalysisFilter8=s3bt_bluedroid_SbcAnalysisFilter8")
set_source_files_properties("${sbc}/srce/sbc_dct.c" PROPERTIES COMPILE_OPTIONS
    "-include;${CMAKE_CURRENT_LIST_DIR}/sbc/sbc_cosine.h")
set_source_files_properties("${sbc}/srce/sbc_packing.c" PROPERTIES COMPILE_DEFINITIONS "EncPacking=s3bt_sbc_vendor_packing")
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
# The one link-time wrap: esp_intr_alloc, for the whole app (a wrap cannot be
# scoped to one library). ESP-IDF's controller glue (components/bt/controller/
# esp32c3/bt.c, interrupt_alloc_wrapper, used for the S3) allocates the ROM
# controller's interrupts with ESP_INTR_FLAG_IRAM fixed in a static function
# reached through a static table, so there is no other hook. Our callbacks run
# flash code and touch PSRAM, so radio.c's __wrap_esp_intr_alloc clears
# ESP_INTR_FLAG_IRAM only during Classic startup for the MAC sources (ETS_BT_MAC_INTR_SOURCE
# to ETS_RWBLE_NMI_SOURCE) and passes every call, these included, on to the
# real esp_intr_alloc; all other callers go through untouched.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_intr_alloc")
