// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Strict separation of out-of-band RTT probe callbacks from data-stream
 * accounting (goodput, PER, OLLA, watchdog).
 *
 * Invariants:
 * 1. A probe packet is only transmitted when data `inflight == 0`, setting
 *    `probe_in_flight = true`.
 * 2. While `probe_in_flight == true` (including after a 50 ms wait timeout),
 *    `tx_probe_acct_can_send_data()` returns false so no data packets are
 *    enqueued until the probe callback arrives (or watchdog triggers a full
 *    re-handshake reset). Thus a delayed probe callback is never misattributed
 *    to data and data `inflight` can never leak.
 */
typedef struct {
    uint32_t data_ok;
    uint32_t data_fail;
    uint32_t probe_ok;
    uint32_t probe_fail;
    uint32_t probe_timeouts;
    int32_t  olla_cdb;
    int      consec_fail_epochs;
    bool     probe_in_flight;
    bool     probe_timed_out;
} tx_probe_acct_t;

typedef struct {
    uint32_t data_ok;
    uint32_t data_fail;
    uint32_t probe_ok;
    uint32_t probe_fail;
    uint32_t probe_timeouts;
    float    per_pct;
    double   goodput_mbps;
    bool     watchdog_triggered;
} tx_epoch_summary_t;

void tx_probe_acct_init(tx_probe_acct_t *st);

/* Returns true only when no probe callback is pending (safe to enqueue data). */
bool tx_probe_acct_can_send_data(const tx_probe_acct_t *st);

/*
 * Mark an in-flight probe as timed out while keeping `probe_in_flight = true`
 * so data TX stays paused until the delayed CB arrives or watchdog resets.
 */
void tx_probe_acct_on_probe_timeout(tx_probe_acct_t *st);

/*
 * Called from tx_send_cb for every ESP-NOW send completion.
 * Returns true if the callback belonged to an isolated probe (caller must NOT
 * decrement data inflight), or false if it belonged to a data packet.
 */
bool tx_probe_acct_on_cb(tx_probe_acct_t *st, bool success);

/*
 * Close a 500 ms epoch using ONLY data_ok / data_fail for goodput/PER/watchdog,
 * while surfacing per-epoch probe_ok / probe_fail / probe_timeouts.
 */
tx_epoch_summary_t tx_probe_acct_finish_epoch(tx_probe_acct_t *st,
                                              size_t data_payload_bytes,
                                              double epoch_sec,
                                              int max_fail_epochs);

#ifdef __cplusplus
}
#endif
