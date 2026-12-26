set(MEGA_CORE_SRCS
    "src/rate_ctrl.c"
    "src/chan_select.c"
    "src/fec_rs2.c"
    "src/mega_vec_c.c"
    "src/vid_pacing.c"
    "src/bench_fec.c"
    "src/hw_debug_stats.c"
    "src/tx_tpc.c"
    "src/link_obs.c"
    "src/rt_cfg.c"
    "src/remote_cfg.c"
    "src/idle_sleep.c"
    "src/ota_proto.c"
    "src/ota_mgr.c"
    "src/ota_service.c"
    "src/espnow_mega_send.c"
    "src/mega_auth.c"
    "src/bcast_beacon.c"
    "src/bcast_adapt.c"
    "src/async_log.c"
    "src/rx_fb_trig.c"
    "src/simd_ab_metrics.c"
    "src/moq_now.c"
)

set(MEGA_VEC_ARCH_DEFS "")
if(CONFIG_ESPNOW_MEGA_SIMD AND NOT CONFIG_ESPNOW_MEGA_SIMD_FORCE_C)
    if(IDF_TARGET STREQUAL "esp32s3" AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/arch/esp32s3/mega_vec_s3.S" AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/arch/esp32s3/mega_vec_s3.c")
        list(APPEND MEGA_CORE_SRCS
            "src/arch/esp32s3/mega_vec_s3.c"
            "src/arch/esp32s3/mega_vec_s3.S"
        )
        list(APPEND MEGA_VEC_ARCH_DEFS "MEGA_VEC_USE_ESP32S3_PIE=1")
    elseif(IDF_TARGET STREQUAL "esp32p4" AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/arch/esp32p4/mega_vec_p4.S" AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/arch/esp32p4/mega_vec_p4.c")
        list(APPEND MEGA_CORE_SRCS
            "src/arch/esp32p4/mega_vec_p4.c"
            "src/arch/esp32p4/mega_vec_p4.S"
        )
        list(APPEND MEGA_VEC_ARCH_DEFS "MEGA_VEC_USE_ESP32P4_PIE=1")
    endif()
endif()

set(MEGA_CORE_PRIV_REQUIRES
    log nvs_flash hal bootloader_support efuse mbedtls esp_timer
    esp_driver_gpio esp_driver_usb_serial_jtag esp_driver_tsens
)
if(IDF_VERSION_MAJOR GREATER_EQUAL 6)
    list(APPEND MEGA_CORE_PRIV_REQUIRES esp_hal_usb)
endif()

idf_component_register(
    SRCS ${MEGA_CORE_SRCS}
    INCLUDE_DIRS "include"
    REQUIRES esp_wifi app_update esp_partition
    PRIV_REQUIRES ${MEGA_CORE_PRIV_REQUIRES}
)

if(MEGA_VEC_ARCH_DEFS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ${MEGA_VEC_ARCH_DEFS})
endif()
