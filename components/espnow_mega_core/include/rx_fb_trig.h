// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Event-driven RX feedback trigger with periodic baseline and rate limiting.
 *
 * Normally RX sends feedback every 500 ms (2 Hz). When unrecovered burst loss
 * crosses the app-appropriate threshold (e.g., 8 packets for unicast streaming
 * matching fec_rs2's mod_drops, or 1 dropped frame for frame-atomic video),
 * RX emits an immediate feedback packet subject to a 100 ms rate limit
 * (<= 10 Hz, < 0.3% airtime at 6 Mbps) so TX FEC adapts in ~100 ms instead of
 * waiting up to 500 ms.
 */

#define RX_FB_PERIODIC_US     500000LL /* Nominal 500 ms periodic feedback */
#define RX_FB_MIN_INTERVAL_US 100000LL /* 100 ms rate limit for urgent burst feedback */

typedef struct {
    int64_t  last_sent_us;
    uint32_t burst_thresh;  /* Drops or contiguous burst >= thresh triggers urgent feedback */
    uint32_t pending_drops; /* Unreported unrecovered drops since last feedback */
    uint32_t pending_burst; /* Max contiguous drop burst since last feedback */
    bool     urgent;        /* True when an immediate (rate-limited) feedback is pending */
} rx_fb_trig_t;

void rx_fb_trig_init(rx_fb_trig_t *st, uint32_t burst_thresh, int64_t now_us);

/*
 * Record newly observed RX loss (e.g. from esp_now_recv_cb).
 * Returns true on the rising edge when `urgent` transitions false -> true
 * (caller may wake the RX control task immediately).
 */
bool rx_fb_trig_on_loss(rx_fb_trig_t *st, uint32_t new_drops, uint32_t burst_len);

/*
 * Check whether RX should send feedback now (periodic >= 500 ms, or urgent >= 100 ms).
 * Optional `is_urgent_out` is set true when triggered early by burst loss.
 */
bool rx_fb_trig_should_send(const rx_fb_trig_t *st, int64_t now_us, bool *is_urgent_out);

/* Clear pending burst state and advance `last_sent_us` after sending feedback. */
void rx_fb_trig_mark_sent(rx_fb_trig_t *st, int64_t now_us);

#ifdef __cplusplus
}
#endif
