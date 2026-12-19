// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VID_PACING_BCAST_DEFAULT_US       220U
#define VID_PACING_BCAST_DEFAULT_HIGH_WM  4

/*
 * Broadcast-mode RX-effective metrics computed from TX packet count and RX feedback.
 * - unrecov_drop_pct: true unrecovered data drop ratio (0..100%) against TX net data packets
 * - raw_drop_pct:     pre-FEC (raw air + RX queue) data drop ratio (0..100%)
 * - rx_goodput_mbps:  RX-effective net data goodput after subtracting unrecovered drops
 */
typedef struct {
    float  unrecov_drop_pct;
    float  raw_drop_pct;
    double rx_goodput_mbps;
} vid_bcast_metrics_t;

/*
 * Compute TX inter-packet pacing interval (microseconds) for unicast ESP-NOW streaming.
 * - When `adaptive` is true:
 *     PER < 2.0%:
 *       rung >= 4 (HT20 MCS4L..HT40 MCS7S) -> 0 us (watermark-driven full throughput)
 *       rung <= 3 (HT20 MCS0L..MCS3L)      -> base_pkt_us / 2
 *     2.0% <= PER < 8.0%:
 *       rung >= 8 (HT40)                   -> 150 us
 *       rung 4..7 (HT20 mid/high)          -> min(base_pkt_us / 2, 400 us)
 *       rung <= 3 (HT20 low)               -> (base_pkt_us * 3) / 4
 *     PER >= 8.0%:
 *       rung >= 8 (HT40)                   -> 300 us
 *       rung 4..7 (HT20 mid/high)          -> min((base_pkt_us * 3) / 4, 600 us)
 *       rung <= 3 (HT20 low)               -> base_pkt_us
 * - When `adaptive` is false: returns `base_pkt_us`.
 */
uint32_t vid_pacing_compute_us(int rung, float per_pct, bool adaptive, uint32_t base_pkt_us);

/*
 * Compute uniform inter-packet pacing interval (microseconds) for broadcast (no-ACK)
 * ESP-NOW streaming across bench, video, and still-photo apps.
 * - base_pace_us == 0 disables broadcast pacing (returns 0).
 * - Scales smoothly with unrecovered drop rate:
 *     PER < 2.0%:        base_pace_us (default 220 us)
 *     2.0% <= PER < 8%:  base_pace_us * 1.25 (e.g. 275 us)
 *     PER >= 8.0%:       base_pace_us * 1.50 (e.g. 330 us)
 * - On low HT20 rungs (<= 3), never paces faster than unicast adaptive pacing.
 */
uint32_t vid_pacing_compute_bcast_us(int rung, float per_pct, uint32_t base_pace_us, uint32_t base_pkt_us);

/*
 * Compute TX inflight watermarks for broadcast (no-ACK) mode, capping burst depth
 * to `bcast_high_wm` (clamped to >= 2) to prevent RX Wi-Fi buffer / FEC slot overflow.
 */
void vid_pacing_bcast_watermarks(int rung, int bcast_high_wm, int *high_wm, int *low_wm);

/*
 * Compute RX-effective goodput and true drop ratios in broadcast (no-ACK) mode.
 * `tx_total_pkts` is total TX frames sent (data + FEC parity); `rx_unrecov_drops`
 * and `rx_fec_recov` are RX data-packet counts; `tx_net_mbps` is TX net data rate
 * (already excluding FEC parity overhead).
 */
vid_bcast_metrics_t vid_bcast_compute_metrics(uint32_t tx_total_pkts,
                                              uint32_t rx_unrecov_drops,
                                              uint32_t rx_fec_recov,
                                              uint8_t fec_k,
                                              uint8_t fec_m,
                                              double tx_net_mbps);

#ifdef __cplusplus
}
#endif
