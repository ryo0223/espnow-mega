// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * SIMD A/B comparison telemetry (PIE vs CONFIG_ESPNOW_MEGA_SIMD_FORCE_C=y).
 *
 * Collects and formats a dedicated non-breaking log line (`SIMD_AB[...]`)
 * containing:
 *   - Active mega_vec backend (`esp32s3_pie` / `c_opt`)
 *   - Throughput (Mbps)
 *   - CPU utilization (window delta from FreeRTOS IDLE task runtime stats;
 *     per-core + average on dual-core S3, single-core on C6)
 *   - Chip temperature (ESP-IDF temperature_sensor, S3 & C6)
 *   - FEC encode/decode call count, cumulative time (us), cumulative avg (us),
 *     and window avg (us) measured via CPU cycle counter.
 *
 * Pure-C math and formatting helpers are always compiled for host unit tests.
 */

typedef struct {
    uint64_t enc_calls;
    uint64_t enc_cycles;
    uint64_t dec_calls;
    uint64_t dec_cycles;
} simd_ab_fec_snap_t;

typedef struct {
    bool    valid;
    uint8_t num_cores;   /* 1 (C6) or 2 (S3) */
    float   total_pct;   /* Average CPU busy % across cores [0..100] */
    float   core_pct[2]; /* Per-core busy % [0..100] */
} simd_ab_cpu_t;

typedef struct {
    bool  valid;
    float celsius;
} simd_ab_temp_t;

/* Pure-C FEC counter API (host-testable; on ESP32 active when CONFIG_ESPNOW_MEGA_AB_METRICS=y). */
void simd_ab_fec_record_encode_cycles(uint32_t cycles);
void simd_ab_fec_record_decode_cycles(uint32_t cycles);
void simd_ab_fec_snapshot(simd_ab_fec_snap_t *out);
void simd_ab_fec_reset(void);

/* Pure-C CPU utilization delta calculation (wrap-safe 32-bit counters). */
bool simd_ab_compute_cpu_delta(uint32_t prev_total,
                               uint32_t cur_total,
                               const uint32_t *prev_idle,
                               const uint32_t *cur_idle,
                               uint8_t num_cores,
                               simd_ab_cpu_t *out);

/* Pure-C line formatter for `SIMD_AB[...]` log lines. Returns chars written (excluding NUL). */
int simd_ab_format_line(char *buf,
                        size_t buf_len,
                        const char *role,
                        const char *backend,
                        double throughput_mbps,
                        const simd_ab_cpu_t *cpu,
                        const simd_ab_temp_t *temp,
                        const simd_ab_fec_snap_t *cum_fec,
                        const simd_ab_fec_snap_t *win_fec,
                        uint32_t cpu_mhz);

#ifdef ESP_PLATFORM
/* Initialize temperature sensor & CPU baseline (idempotent). */
void simd_ab_metrics_init(void);

/* Reset cumulative/window FEC counters and CPU baseline at link/session start. */
void simd_ab_metrics_reset_session(void);

/* Sample CPU/temp/FEC and format `SIMD_AB[...]` line (no trailing newline). Returns <=0 if disabled. */
int simd_ab_metrics_sample_and_format(char *buf,
                                      size_t buf_len,
                                      const char *role,
                                      double throughput_mbps);

/* Emit `SIMD_AB[...]` via async_log_info (non-blocking; bench TX / video TX). */
void simd_ab_metrics_log_async(const char *tag, const char *role, double throughput_mbps);

/* Emit `SIMD_AB[...]` via ESP_LOGI (bench RX). */
void simd_ab_metrics_log_esp(const char *tag, const char *role, double throughput_mbps);

/* Emit `SIMD_AB[...]\n` via usb_serial_jtag_write_bytes (video RX NULL_SINK only). */
void simd_ab_metrics_write_usb(const char *role, double throughput_mbps);
#endif /* ESP_PLATFORM */

#ifdef __cplusplus
}
#endif
