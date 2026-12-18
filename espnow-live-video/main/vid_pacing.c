// SPDX-License-Identifier: Apache-2.0
#include "vid_pacing.h"

uint32_t vid_pacing_compute_us(int rung, float per_pct, bool adaptive, uint32_t base_pkt_us) {
    if (adaptive && rung >= 6) {
        if (per_pct < 2.0f) {
            return 0;
        }
        if (per_pct < 8.0f) {
            return 200;
        }
        return 350;
    }
    return base_pkt_us;
}
