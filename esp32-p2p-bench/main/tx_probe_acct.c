// SPDX-License-Identifier: Apache-2.0
#include "tx_probe_acct.h"

#include <stddef.h>
#include <string.h>

void tx_probe_acct_init(tx_probe_acct_t *st) {
    memset(st, 0, sizeof(*st));
}

bool tx_probe_acct_on_cb(tx_probe_acct_t *st, bool is_probe, bool success) {
    if (is_probe) {
        if (success) {
            st->probe_ok++;
        } else {
            st->probe_fail++;
        }
        return true;
    }

    if (success) {
        st->data_ok++;
        if (st->olla_cdb < 400) {
            st->olla_cdb += 1;
        }
    } else {
        st->data_fail++;
        if (st->olla_cdb > -1000) {
            st->olla_cdb -= 99;
            if (st->olla_cdb < -1000) {
                st->olla_cdb = -1000;
            }
        }
    }
    return false;
}

tx_epoch_summary_t tx_probe_acct_finish_epoch(tx_probe_acct_t *st,
                                              size_t data_payload_bytes,
                                              double epoch_sec,
                                              int max_fail_epochs) {
    tx_epoch_summary_t out = {0};
    out.data_ok = st->data_ok;
    out.data_fail = st->data_fail;
    out.probe_ok = st->probe_ok;
    out.probe_fail = st->probe_fail;
    st->data_ok = 0;
    st->data_fail = 0;
    st->probe_ok = 0;
    st->probe_fail = 0;

    uint32_t total = out.data_ok + out.data_fail;
    out.per_pct = (total > 0) ? (100.0f * (float)out.data_fail / (float)total) : 0.0f;
    if (epoch_sec > 0.0) {
        out.goodput_mbps = ((double)out.data_ok * (double)data_payload_bytes * 8.0) / (epoch_sec * 1e6);
    }

    if (out.data_ok == 0) {
        st->consec_fail_epochs++;
    } else {
        st->consec_fail_epochs = 0;
    }
    out.watchdog_triggered = (max_fail_epochs > 0) && (st->consec_fail_epochs >= max_fail_epochs);
    return out;
}
