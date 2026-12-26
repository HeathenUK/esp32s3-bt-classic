# SPDX-License-Identifier: MIT
get_filename_component(s3bt "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
get_filename_component(s3bt "${s3bt}" NAME)
set(srcs "main.c" "store_nvs.c")
if(CONFIG_BT_NIMBLE_ENABLED)
    list(APPEND srcs "../../../test/nimble.c")
endif()
idf_component_register(SRCS ${srcs} PRIV_REQUIRES bt ${s3bt} nvs_flash esp_timer heap)
