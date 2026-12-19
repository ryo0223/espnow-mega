idf_component_register(
    SRCS
        "rate_ctrl.c"
        "chan_select.c"
        "fec_rs2.c"
        "vid_pacing.c"
        "bench_fec.c"
        "hw_debug_stats.c"
        "tx_tpc.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi log
)
