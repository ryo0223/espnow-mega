// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Strict, non-draining separation of out-of-band RTT probe callbacks from
 * unicast data-stream accounting (goodput, PER, OLLA, watchdog).
 *
 * Design:
 * - Data frames are sent unicast to `peer_mac`; RTT probes are sent to the
 *   broadcast peer (`FF:FF:FF:FF:FF:FF`) with a monotonic nonce echoed in
 *   `RTT_PONG`.
 * - `esp_now_send_cb(mac_addr, status)` identifies probe completions directly
 *   via `mac_addr == FF:FF:FF:FF:FF:FF` (`is_probe == true`), so TX never
 *   drains `inflight` to 0 and a delayed or missing probe callback can never
 *   hijack a data callback or leak `inflight`.
 */
typedef struct {
    uint32_t data_ok;
    uint32_t data_fail;
    uint32_t probe_ok;
    uint32_t probe_fail;
    int32_t  olla_cdb;
    int      consec_fail_epochs;
} tx_probe_acct_t;

typedef struct {
    uint32_t data_ok;
    uint32_t data_fail;
    uint32_t probe_ok;
    uint32_t probe_fail;
    float    per_pct;
    double   goodput_mbps;
    bool     watchdog_triggered;
} tx_epoch_summary_t;

void tx_probe_acct_init(tx_probe_acct_t *st);

/*
 * Called from tx_send_cb for every ESP-NOW send completion.
 * - `is_probe`: true when `mac_addr` matches the dedicated probe destination
 *   (`FF:FF:FF:FF:FF:FF`), false for unicast data to `peer_mac`.
 * Returns `is_probe` (true => caller must NOT decrement data `inflight`).
 */
bool tx_probe_acct_on_cb(tx_probe_acct_t *st, bool is_probe, bool success);

/*
 * Close a 500 ms epoch using ONLY data_ok / data_fail for goodput/PER/watchdog,
 * while surfacing per-epoch probe_ok / probe_fail.
 */
tx_epoch_summary_t tx_probe_acct_finish_epoch(tx_probe_acct_t *st,
                                              size_t data_payload_bytes,
                                              double epoch_sec,
                                              int max_fail_epochs);

#ifdef __cplusplus
}
#endif
