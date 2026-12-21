// SPDX-License-Identifier: Apache-2.0
#include "rx_fb_trig.h"

#include <string.h>

void rx_fb_trig_init(rx_fb_trig_t *st, uint32_t burst_thresh, int64_t now_us) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->last_sent_us = now_us;
    st->burst_thresh = (burst_thresh > 0U) ? burst_thresh : 1U;
}

bool rx_fb_trig_on_loss(rx_fb_trig_t *st, uint32_t new_drops, uint32_t burst_len) {
    if (!st) return false;
    if (new_drops == 0U && burst_len == 0U) {
        return false;
    }
    if (UINT32_MAX - st->pending_drops < new_drops) {
        st->pending_drops = UINT32_MAX;
    } else {
        st->pending_drops += new_drops;
    }
    if (burst_len > st->pending_burst) {
        st->pending_burst = burst_len;
    }
    if (!st->urgent &&
        (st->pending_drops >= st->burst_thresh || st->pending_burst >= st->burst_thresh)) {
        st->urgent = true;
        return true;
    }
    return false;
}

bool rx_fb_trig_should_send(const rx_fb_trig_t *st, int64_t now_us, bool *is_urgent_out) {
    if (!st) return false;
    int64_t elapsed = now_us - st->last_sent_us;
    if (elapsed >= RX_FB_PERIODIC_US) {
        if (is_urgent_out) *is_urgent_out = false;
        return true;
    }
    if (st->urgent && elapsed >= RX_FB_MIN_INTERVAL_US) {
        if (is_urgent_out) *is_urgent_out = true;
        return true;
    }
    return false;
}

void rx_fb_trig_mark_sent(rx_fb_trig_t *st, int64_t now_us) {
    if (!st) return;
    st->last_sent_us = now_us;
    st->pending_drops = 0U;
    st->pending_burst = 0U;
    st->urgent = false;
}
