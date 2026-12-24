// SPDX-License-Identifier: Apache-2.0
#include "vid_adapt.h"

static void set_tier_bounds(vid_adapt_state_t *st, vid_res_tier_t tier) {
    st->tier = tier;
    switch (tier) {
        case VID_TIER_FHD:
            st->q_min = 16;
            st->q_max = 36;
            break;
        case VID_TIER_HD:
            st->q_min = 14;
            st->q_max = 34;
            break;
        case VID_TIER_VGA:
        default:
            st->q_min = 12;
            st->q_max = 32;
            break;
    }
    if (st->jpeg_quality < st->q_min) st->jpeg_quality = st->q_min;
    if (st->jpeg_quality > st->q_max) st->jpeg_quality = st->q_max;
}

void vid_adapt_init(vid_adapt_state_t *st, vid_res_tier_t init_tier, int init_quality) {
    st->jpeg_quality = init_quality;
    st->bad_epochs = 0;
    st->clean_epochs = 0;
    set_tier_bounds(st, init_tier);
}

vid_adapt_action_t vid_adapt_update_mode(vid_adapt_state_t *st,
                                         float per_pct,
                                         uint16_t rx_fps_x10,
                                         uint32_t stale_drops,
                                         int tx_rung,
                                         uint32_t avg_frame_bytes,
                                         uint32_t max_frame_bytes,
                                         bool high_budget) {
    vid_adapt_action_t act = {
        .changed_tier = false,
        .changed_quality = false,
        .new_tier = st->tier,
        .new_quality = st->jpeg_quality,
    };

    uint32_t target_lo    = high_budget ? VID_ADAPT_REC_FRAME_LO_B     : VID_ADAPT_TARGET_FRAME_LO_B;
    uint32_t target_hi    = high_budget ? VID_ADAPT_REC_FRAME_HI_B     : VID_ADAPT_TARGET_FRAME_HI_B;
    uint32_t severe_avg   = high_budget ? VID_ADAPT_REC_SEVERE_AVG_B   : VID_ADAPT_SEVERE_FRAME_AVG_B;
    uint32_t spike_b      = high_budget ? VID_ADAPT_REC_SPIKE_FRAME_B  : VID_ADAPT_SPIKE_FRAME_B;
    uint32_t severe_spike = high_budget ? VID_ADAPT_REC_SEVERE_SPIKE_B : VID_ADAPT_SEVERE_SPIKE_FRAME_B;
    uint32_t improve_max  = high_budget ? VID_ADAPT_REC_IMPROVE_MAX_B  : VID_ADAPT_IMPROVE_MAX_FRAME_B;

    bool rf_congested = (per_pct >= 8.0f) || (stale_drops >= 2) ||
                        (!high_budget && rx_fps_x10 > 0 && rx_fps_x10 < 100) || (tx_rung <= 3);
    bool frame_oversized = (avg_frame_bytes > target_hi) ||
                           (max_frame_bytes > spike_b);
    bool frame_severe = (avg_frame_bytes > severe_avg) ||
                        (max_frame_bytes > severe_spike);
    bool size_headroom = (avg_frame_bytes == 0U || avg_frame_bytes < target_lo) &&
                         (max_frame_bytes == 0U || max_frame_bytes < improve_max);
    bool clean = (per_pct < 2.5f) && (stale_drops == 0) &&
                 (high_budget || rx_fps_x10 >= 140) && (tx_rung >= 7) && !frame_oversized;

    if (rf_congested || frame_oversized) {
        st->clean_epochs = 0;
        st->bad_epochs++;

        /* Step 1: increase JPEG compression number (smaller frames, zero glitch) */
        if (st->jpeg_quality < st->q_max) {
            int step = (rf_congested || frame_severe) ? 4 : 2;
            int next_q = st->jpeg_quality + step;
            if (next_q > st->q_max) next_q = st->q_max;
            st->jpeg_quality = next_q;
            act.changed_quality = true;
            act.new_quality = st->jpeg_quality;
        } else if (!high_budget && st->bad_epochs >= 3 && st->tier > VID_TIER_VGA) {
            /* Step 2: Q saturated at q_max for 3 epochs -> downgrade resolution tier (inhibited during recording) */
            vid_res_tier_t next_tier = (vid_res_tier_t)((int)st->tier - 1);
            st->jpeg_quality = 20;
            set_tier_bounds(st, next_tier);
            st->bad_epochs = 0;
            act.changed_tier = true;
            act.changed_quality = true;
            act.new_tier = st->tier;
            act.new_quality = st->jpeg_quality;
        }
    } else if (clean && size_headroom) {
        st->bad_epochs = 0;
        st->clean_epochs++;

        if (st->tier == VID_TIER_VGA && tx_rung >= 7 && rx_fps_x10 >= 180) {
            /* Recover from 480p fallback straight to 720p after 6 clean epochs (3s)
             * instead of spending 15s stepping 480p Q32->Q12 (or trapping in deadband). */
            if (st->clean_epochs >= 6) {
                st->jpeg_quality = 24;
                set_tier_bounds(st, VID_TIER_HD);
                st->clean_epochs = 0;
                act.changed_tier = true;
                act.changed_quality = true;
                act.new_tier = st->tier;
                act.new_quality = st->jpeg_quality;
            }
        } else if (st->clean_epochs >= 3 && st->jpeg_quality > st->q_min) {
            int next_q = st->jpeg_quality - 2;
            if (next_q < st->q_min) next_q = st->q_min;
            st->jpeg_quality = next_q;
            st->clean_epochs = 0;
            act.changed_quality = true;
            act.new_quality = st->jpeg_quality;
        } else if (st->clean_epochs >= 6 && st->tier < VID_TIER_FHD &&
                   tx_rung >= 7 && rx_fps_x10 >= 180) {
            /* Sustained clean link with size & FPS headroom -> upgrade resolution tier conservatively */
            vid_res_tier_t next_tier = (vid_res_tier_t)((int)st->tier + 1);
            st->jpeg_quality = 24;
            set_tier_bounds(st, next_tier);
            st->clean_epochs = 0;
            act.changed_tier = true;
            act.changed_quality = true;
            act.new_tier = st->tier;
            act.new_quality = st->jpeg_quality;
        }
    } else {
        /* Neutral / target deadband (18..28 KB avg): hold Q steady without oscillating */
        if (st->bad_epochs > 0) st->bad_epochs--;
        if (st->clean_epochs > 0) st->clean_epochs--;
    }

    return act;
}

vid_adapt_action_t vid_adapt_update_ex(vid_adapt_state_t *st,
                                       float per_pct,
                                       uint16_t rx_fps_x10,
                                       uint32_t stale_drops,
                                       int tx_rung,
                                       uint32_t avg_frame_bytes,
                                       uint32_t max_frame_bytes) {
    return vid_adapt_update_mode(st, per_pct, rx_fps_x10, stale_drops, tx_rung,
                                 avg_frame_bytes, max_frame_bytes, false);
}

vid_adapt_action_t vid_adapt_update(vid_adapt_state_t *st,
                                    float per_pct,
                                    uint16_t rx_fps_x10,
                                    uint32_t stale_drops,
                                    int tx_rung) {
    return vid_adapt_update_mode(st, per_pct, rx_fps_x10, stale_drops, tx_rung, 0U, 0U, false);
}

const char *vid_adapt_tier_name(vid_res_tier_t tier) {
    switch (tier) {
        case VID_TIER_FHD: return "1080p";
        case VID_TIER_HD:  return "720p";
        case VID_TIER_VGA: return "480p";
        default:           return "unknown";
    }
}

double vid_adapt_compute_tx_fps(uint32_t frames_sent, double dt_sec) {
    return (dt_sec > 0.0) ? ((double)frames_sent / dt_sec) : 0.0;
}

bool vid_adapt_is_link_saturated(float per_pct, uint32_t stale_drops) {
    return (stale_drops > 0U || per_pct >= 2.0f);
}

float vid_adapt_rate_ctrl_goodput_mbps(double mbps, float per_pct, uint32_t stale_drops) {
    if (mbps <= 0.0) {
        return 0.0f;
    }
    return vid_adapt_is_link_saturated(per_pct, stale_drops) ? (float)mbps : 0.0f;
}
