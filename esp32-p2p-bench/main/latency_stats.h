// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LATENCY_STATS_CAP 128

typedef struct {
    uint32_t samples[LATENCY_STATS_CAP];
    int64_t  timestamps_us[LATENCY_STATS_CAP];
    size_t   count;
    size_t   write_idx;
} latency_stats_t;

typedef struct {
    uint32_t count;
    uint32_t p50_us;
    uint32_t p95_us;
    uint32_t p99_us;
    uint32_t avg_us;
} latency_percentiles_t;

void latency_stats_reset(latency_stats_t *st);
void latency_stats_add(latency_stats_t *st, uint32_t sample_us);
void latency_stats_add_ts(latency_stats_t *st, uint32_t sample_us, int64_t now_us);

/*
 * Fast O(n) snapshot + reset meant to be called inside a short critical section.
 */
size_t latency_stats_snapshot_and_reset(latency_stats_t *st, uint32_t *out_samples, size_t max_n);

/*
 * Fast O(n) rolling time-window snapshot (keeps samples with now_us - ts <= window_us
 * without clearing fresh samples across 500 ms epochs). Caller sorts outside lock.
 */
size_t latency_stats_snapshot_window(const latency_stats_t *st,
                                     int64_t now_us,
                                     int64_t window_us,
                                     uint32_t *out_samples,
                                     size_t max_n);

latency_percentiles_t latency_stats_compute_from_array(const uint32_t *samples, size_t n);
latency_percentiles_t latency_stats_compute(const latency_stats_t *st);

#ifdef __cplusplus
}
#endif
