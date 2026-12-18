// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Compute TX inter-packet pacing interval (microseconds) for espnow-live-video.
 * - When `adaptive` is true and `rung >= 6` (HT40):
 *     PER < 2.0%  -> 0 us (watermark-driven full throughput, no artificial cap)
 *     PER < 8.0%  -> 200 us (mild loss pacing)
 *     PER >= 8.0% -> 350 us (moderate loss pacing)
 * - Otherwise (adaptive disabled or rung <= 5): returns `base_pkt_us`.
 */
uint32_t vid_pacing_compute_us(int rung, float per_pct, bool adaptive, uint32_t base_pkt_us);

#ifdef __cplusplus
}
#endif
