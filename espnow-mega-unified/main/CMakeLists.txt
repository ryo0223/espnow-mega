# SPDX-License-Identifier: Apache-2.0
idf_component_register(
    SRCS
        "unified_main.c"
        "mod_bench.c"
        "mod_video.c"
        "mod_still.c"
        "../../esp32-p2p-bench/main/fast_espnow.c"
        "../../esp32-p2p-bench/main/latency_stats.c"
        "../../esp32-p2p-bench/main/tx_probe_acct.c"
        "../../espnow-live-video/main/vid_adapt.c"
        "../../espnow-live-video/main/vid_flash_rec.c"
        "../../examples/still-photo-test/main/still_session.c"
    INCLUDE_DIRS
        "."
        "../../esp32-p2p-bench/main"
        "../../espnow-live-video/main"
        "../../examples/still-photo-test/main"
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ESPNOW_UNIFIED_BUILD=1)
