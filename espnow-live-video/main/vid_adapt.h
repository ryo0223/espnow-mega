// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    VID_TIER_VGA = 0, /* 640x480  FPV low-latency fallback */
    VID_TIER_HD  = 1, /* 1280x720 balanced 5m+ link */
    VID_TIER_FHD = 2, /* 1920x1080 close-range high detail */
} vid_res_tier_t;

typedef struct {
    vid_res_tier_t tier;
    int            jpeg_quality;      /* OV2640/OV3660: lower = better quality (12..28) */
    int            q_min;
    int            q_max;
    int            bad_epochs;
    int            clean_epochs;
} vid_adapt_state_t;

typedef struct {
    bool           changed_tier;
    bool           changed_quality;
    vid_res_tier_t new_tier;
    int            new_quality;
} vid_adapt_action_t;

void vid_adapt_init(vid_adapt_state_t *st, vid_res_tier_t init_tier, int init_quality);

/*
 * Evaluate 500 ms epoch video link metrics and adjust JPEG quality first,
 * then resolution tier with hysteresis.
 * - `per_pct`: TX packet error rate (0..100)
 * - `rx_fps_x10`: receiver FPS * 10
 * - `stale_drops`: number of stale frames aborted/dropped in this epoch
 * - `tx_rung`: current rate ladder index (0..7)
 */
vid_adapt_action_t vid_adapt_update(vid_adapt_state_t *st,
                                    float per_pct,
                                    uint16_t rx_fps_x10,
                                    uint32_t stale_drops,
                                    int tx_rung);

const char *vid_adapt_tier_name(vid_res_tier_t tier);

#ifdef __cplusplus
}
#endif
