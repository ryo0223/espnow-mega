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

/*
 * Transport-budget frame-size targets (derived from ~5.7 Mbps / ~710 KB/s USB-Serial-JTAG
 * CDC ceiling at ~25 FPS = ~28 KB/frame budget, with an 18..28 KB deadband to prevent Q hunting):
 * - Above HI (28 KB avg) or SPIKE (48 KB max): increase Q (more compression) so USB/RX
 *   double-buffer does not stall (>70 ms writes drop incoming frames and collapse FPS).
 * - Below LO (18 KB avg and <36 KB max) on a clean link: decrease Q (better visual quality).
 */
#define VID_ADAPT_TARGET_FRAME_LO_B     18000U
#define VID_ADAPT_TARGET_FRAME_HI_B     28000U
#define VID_ADAPT_SEVERE_FRAME_AVG_B    40000U
#define VID_ADAPT_SPIKE_FRAME_B         48000U
#define VID_ADAPT_SEVERE_SPIKE_FRAME_B  60000U
#define VID_ADAPT_IMPROVE_MAX_FRAME_B   36000U

/* High-budget (flash recording) frame-size targets: lift USB 5.7 Mbps cap while staying safely below 104 KB buffer */
#define VID_ADAPT_REC_FRAME_LO_B        36000U
#define VID_ADAPT_REC_FRAME_HI_B        64000U
#define VID_ADAPT_REC_SEVERE_AVG_B      84000U
#define VID_ADAPT_REC_SPIKE_FRAME_B     88000U
#define VID_ADAPT_REC_SEVERE_SPIKE_B    96000U
#define VID_ADAPT_REC_IMPROVE_MAX_B     72000U

/* High-rate (RX null-sink / no-USB) frame-size targets: raise video payload bitrate while
 * staying safely below the 60 KB ESP32-C6 RX frame cap (RX_MAX_FRAME_BYTES = 61,440 B). */
#define VID_ADAPT_HR_FRAME_LO_B         40000U
#define VID_ADAPT_HR_FRAME_HI_B         56000U
#define VID_ADAPT_HR_SEVERE_AVG_B       58000U
#define VID_ADAPT_HR_SPIKE_FRAME_B      59500U
#define VID_ADAPT_HR_SEVERE_SPIKE_B     60500U
#define VID_ADAPT_HR_IMPROVE_MAX_B      58500U

typedef enum {
    VID_ADAPT_BUDGET_USB = 0,       /* 18..28 KB frame budget (USB-Serial/JTAG ~5.7 Mbps) */
    VID_ADAPT_BUDGET_RECORDING = 1, /* 36..64 KB flash-recording budget (tier locked) */
    VID_ADAPT_BUDGET_HIGH_RATE = 2, /* 36..48 KB null-sink / high-bitrate budget */
} vid_adapt_budget_t;

typedef struct {
    vid_res_tier_t tier;
    int            jpeg_quality;      /* OV3660: OV3660 compression register value (12..60) */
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
/*
 * Frame-size-aware closed-loop video quality & resolution controller.
 * - `avg_frame_bytes`: mean JPEG size in the 500 ms epoch (0 if unavailable/no frames)
 * - `max_frame_bytes`: largest JPEG size in the 500 ms epoch (0 if unavailable)
 */
/*
 * Full frame-size-aware controller with optional high-budget mode (e.g. RX flash recording).
 * When `high_budget` is true, USB 28 KB frame limits are lifted to VID_ADAPT_REC_* and
 * resolution tier downgrade is inhibited (preserving 1080p during recording).
 */
vid_adapt_action_t vid_adapt_update_mode(vid_adapt_state_t *st,
                                         float per_pct,
                                         uint16_t rx_fps_x10,
                                         uint32_t stale_drops,
                                         int tx_rung,
                                         uint32_t avg_frame_bytes,
                                         uint32_t max_frame_bytes,
                                         bool high_budget);

vid_adapt_action_t vid_adapt_update_budget(vid_adapt_state_t *st,
                                           float per_pct,
                                           uint16_t rx_fps_x10,
                                           uint32_t stale_drops,
                                           int tx_rung,
                                           uint32_t avg_frame_bytes,
                                           uint32_t max_frame_bytes,
                                           vid_adapt_budget_t budget);

vid_adapt_action_t vid_adapt_update_ex(vid_adapt_state_t *st,
                                       float per_pct,
                                       uint16_t rx_fps_x10,
                                       uint32_t stale_drops,
                                       int tx_rung,
                                       uint32_t avg_frame_bytes,
                                       uint32_t max_frame_bytes);

/* Backward-compatible wrapper (equivalent to avg_frame_bytes=0, max_frame_bytes=0). */
vid_adapt_action_t vid_adapt_update(vid_adapt_state_t *st,
                                    float per_pct,
                                    uint16_t rx_fps_x10,
                                    uint32_t stale_drops,
                                    int tx_rung);

const char *vid_adapt_tier_name(vid_res_tier_t tier);

/* Convert frames sent in an epoch of duration `dt_sec` to true FPS (handles 500 ms epochs). */
double vid_adapt_compute_tx_fps(uint32_t frames_sent, double dt_sec);

/*
 * Gate goodput fed into `rate_ctrl_step_ex()` for app-limited video streams:
 * return 0.0f when link is unsaturated (stale_drops == 0 && per_pct < 2.0f) so
 * low video bitrates (~5 Mbps) do not trigger false goodput down-probes.
 */
bool vid_adapt_is_link_saturated(float per_pct, uint32_t stale_drops);
float vid_adapt_rate_ctrl_goodput_mbps(double mbps, float per_pct, uint32_t stale_drops);


#ifdef __cplusplus
}
#endif
