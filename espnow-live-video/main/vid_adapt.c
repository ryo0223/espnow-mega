// SPDX-License-Identifier: Apache-2.0
#include "vid_adapt.h"

static void set_tier_bounds(vid_adapt_state_t *st, vid_res_tier_t tier) {
    st->tier = tier;
    switch (tier) {
        case VID_TIER_FHD:
            st->q_min = 16;
            st->q_max = 24;
            break;
        case VID_TIER_HD:
            st->q_min = 14;
            st->q_max = 26;
            break;
        case VID_TIER_VGA:
        default:
            st->q_min = 12;
            st->q_max = 28;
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

vid_adapt_action_t vid_adapt_update(vid_adapt_state_t *st,
                                    float per_pct,
                                    uint16_t rx_fps_x10,
                                    uint32_t stale_drops,
                                    int tx_rung) {
    vid_adapt_action_t act = {
        .changed_tier = false,
        .changed_quality = false,
        .new_tier = st->tier,
        .new_quality = st->jpeg_quality,
    };

    bool congested = (per_pct >= 8.0f) || (stale_drops >= 2) ||
                     (rx_fps_x10 > 0 && rx_fps_x10 < 80) || (tx_rung <= 3);
    bool clean = (per_pct < 2.5f) && (stale_drops == 0) &&
                 (rx_fps_x10 >= 140) && (tx_rung >= 5);

    if (congested) {
        st->clean_epochs = 0;
        st->bad_epochs++;

        /* Step 1: increase JPEG compression number (smaller frames, zero glitch) */
        if (st->jpeg_quality < st->q_max) {
            int next_q = st->jpeg_quality + 3;
            if (next_q > st->q_max) next_q = st->q_max;
            st->jpeg_quality = next_q;
            act.changed_quality = true;
            act.new_quality = st->jpeg_quality;
        } else if (st->bad_epochs >= 3 && st->tier > VID_TIER_VGA) {
            /* Step 2: Q saturated for 3 epochs -> downgrade resolution tier */
            vid_res_tier_t next_tier = (vid_res_tier_t)((int)st->tier - 1);
            st->jpeg_quality = 18;
            set_tier_bounds(st, next_tier);
            st->bad_epochs = 0;
            act.changed_tier = true;
            act.changed_quality = true;
            act.new_tier = st->tier;
            act.new_quality = st->jpeg_quality;
        }
    } else if (clean) {
        st->bad_epochs = 0;
        st->clean_epochs++;

        if (st->clean_epochs >= 3 && st->jpeg_quality > st->q_min) {
            int next_q = st->jpeg_quality - 2;
            if (next_q < st->q_min) next_q = st->q_min;
            st->jpeg_quality = next_q;
            st->clean_epochs = 0;
            act.changed_quality = true;
            act.new_quality = st->jpeg_quality;
        } else if (st->clean_epochs >= 6 && st->tier < VID_TIER_FHD && tx_rung >= 6) {
            /* Sustained clean link at HT40 -> upgrade resolution tier */
            vid_res_tier_t next_tier = (vid_res_tier_t)((int)st->tier + 1);
            st->jpeg_quality = 20;
            set_tier_bounds(st, next_tier);
            st->clean_epochs = 0;
            act.changed_tier = true;
            act.changed_quality = true;
            act.new_tier = st->tier;
            act.new_quality = st->jpeg_quality;
        }
    } else {
        /* Neutral zone: decay counters slowly without oscillating */
        if (st->bad_epochs > 0) st->bad_epochs--;
        if (st->clean_epochs > 0) st->clean_epochs--;
    }

    return act;
}

const char *vid_adapt_tier_name(vid_res_tier_t tier) {
    switch (tier) {
        case VID_TIER_FHD: return "1080p";
        case VID_TIER_HD:  return "720p";
        case VID_TIER_VGA: return "480p";
        default:           return "unknown";
    }
}
