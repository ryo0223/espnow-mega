// SPDX-License-Identifier: Apache-2.0
#include "latency_stats.h"

#include <string.h>

void latency_stats_reset(latency_stats_t *st) {
    st->count = 0;
    st->write_idx = 0;
}

void latency_stats_add_ts(latency_stats_t *st, uint32_t sample_us, int64_t now_us) {
    st->samples[st->write_idx] = sample_us;
    st->timestamps_us[st->write_idx] = now_us;
    st->write_idx = (st->write_idx + 1) % LATENCY_STATS_CAP;
    if (st->count < LATENCY_STATS_CAP) {
        st->count++;
    }
}

void latency_stats_add(latency_stats_t *st, uint32_t sample_us) {
    latency_stats_add_ts(st, sample_us, 0);
}

size_t latency_stats_snapshot_and_reset(latency_stats_t *st, uint32_t *out_samples, size_t max_n) {
    size_t n = st->count;
    if (n > LATENCY_STATS_CAP) {
        n = LATENCY_STATS_CAP;
    }
    if (n > max_n) {
        n = max_n;
    }
    if (n > 0 && out_samples) {
        memcpy(out_samples, st->samples, n * sizeof(uint32_t));
    }
    st->count = 0;
    st->write_idx = 0;
    return n;
}

size_t latency_stats_snapshot_window(const latency_stats_t *st,
                                     int64_t now_us,
                                     int64_t window_us,
                                     uint32_t *out_samples,
                                     size_t max_n) {
    size_t n = st->count;
    if (n > LATENCY_STATS_CAP) {
        n = LATENCY_STATS_CAP;
    }
    size_t out_cnt = 0;
    for (size_t i = 0; i < n && out_cnt < max_n; i++) {
        int64_t age = now_us - st->timestamps_us[i];
        if (age >= 0 && age <= window_us) {
            if (out_samples) {
                out_samples[out_cnt] = st->samples[i];
            }
            out_cnt++;
        }
    }
    return out_cnt;
}

static uint32_t pick_percentile(const uint32_t *sorted, size_t n, unsigned int pct) {
    if (n == 0) return 0;
    size_t idx = ((size_t)pct * (n - 1) + 50) / 100;
    if (idx >= n) idx = n - 1;
    return sorted[idx];
}

latency_percentiles_t latency_stats_compute_from_array(const uint32_t *samples, size_t n) {
    latency_percentiles_t out = {0};
    if (n == 0 || !samples) {
        return out;
    }
    if (n > LATENCY_STATS_CAP) {
        n = LATENCY_STATS_CAP;
    }

    uint32_t tmp[LATENCY_STATS_CAP] = {0};
    uint64_t sum = 0;
    for (size_t i = 0; i < n; i++) {
        uint32_t v = samples[i];
        tmp[i] = v;
        sum += v;
    }

    /* Insertion sort (fast and stack-only for N <= 128) */
    for (size_t i = 1; i < n; i++) {
        uint32_t key = tmp[i];
        size_t j = i;
        while (j > 0 && tmp[j - 1] > key) {
            tmp[j] = tmp[j - 1];
            j--;
        }
        tmp[j] = key;
    }

    out.count  = (uint32_t)n;
    out.avg_us = (uint32_t)(sum / n);
    out.p50_us = pick_percentile(tmp, n, 50);
    out.p95_us = pick_percentile(tmp, n, 95);
    out.p99_us = pick_percentile(tmp, n, 99);
    return out;
}

latency_percentiles_t latency_stats_compute(const latency_stats_t *st) {
    return latency_stats_compute_from_array(st->samples, st->count);
}
