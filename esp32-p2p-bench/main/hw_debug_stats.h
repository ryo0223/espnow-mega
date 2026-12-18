// SPDX-License-Identifier: Apache-2.0
#pragma once

/*
 * ESP32-C6 (SOC_WIFI_HE_SUPPORT) hardware Wi-Fi TX/RX debug statistics helper.
 * Compiles to no-op stubs on ESP32-S3 or when Kconfig HW_STATS_DEBUG is disabled.
 */
void hw_debug_stats_init(void);
void hw_debug_stats_dump(const char *tag, const char *role);
