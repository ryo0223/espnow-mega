idf_component_register(
    SRCS
        "rate_ctrl.c"
        "chan_select.c"
        "fec_rs2.c"
        "vid_pacing.c"
        "bench_fec.c"
        "hw_debug_stats.c"
        "tx_tpc.c"
        "link_obs.c"
        "rt_cfg.c"
        "remote_cfg.c"
        "idle_sleep.c"
        "ota_proto.c"
        "ota_mgr.c"
        "ota_service.c"
        "mega_auth.c"
        "async_log.c"
        "rx_fb_trig.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi log nvs_flash hal app_update esp_partition mbedtls esp_timer esp_driver_gpio esp_driver_usb_serial_jtag
)
