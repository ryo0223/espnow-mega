// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Wi-Fi HE (SOC_WIFI_HE_SUPPORT) hardware TX/RX debug statistics helper.
 * Compiles to no-op stubs when unsupported or when CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG=n.
 */
void hw_debug_stats_init(void);
void hw_debug_stats_dump(const char *tag, const char *role);

/*
 * Non-destructive epoch-level snapshot of HW TX retry & total completion counters.
 * Returns false (no-op) when unsupported or when CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG=n.
 */
bool hw_debug_stats_peek_tx_retry(uint32_t *out_retry, uint32_t *out_cnt);

#ifdef __cplusplus
}
#endif
