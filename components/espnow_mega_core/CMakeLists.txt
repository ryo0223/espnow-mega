idf_component_register(
    SRCS
        "src/rate_ctrl.c"
        "src/chan_select.c"
        "src/fec_rs2.c"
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
        "src/mega_auth.c"
        "src/bcast_beacon.c"
    "src/bcast_adapt.c"
        "src/async_log.c"
        "src/rx_fb_trig.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_wifi app_update esp_partition
    PRIV_REQUIRES log nvs_flash hal mbedtls esp_timer esp_driver_gpio esp_driver_usb_serial_jtag
)
