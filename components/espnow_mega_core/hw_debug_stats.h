// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * ESP32-C6 (SOC_WIFI_HE_SUPPORT) hardware Wi-Fi TX/RX debug statistics helper.
 * Compiles to no-op stubs on ESP32-S3 or when Kconfig HW_STATS_DEBUG is disabled.
 */
void hw_debug_stats_init(void);
void hw_debug_stats_dump(const char *tag, const char *role);

/*
 * Non-destructive epoch-level snapshot of C6 HW TX retry & total completion counters.
 * Returns false (no-op) on ESP32-S3 or when Kconfig HW_STATS_DEBUG is disabled (default).
 */
bool hw_debug_stats_peek_tx_retry(uint32_t *out_retry, uint32_t *out_cnt);
