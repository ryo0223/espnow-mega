// SPDX-License-Identifier: Apache-2.0
#include "bench_fec.h"
#include <string.h>

void bench_fec_tx_init(bench_fec_tx_t *tx, size_t payload_len)
{
    if (!tx) return;
    memset(tx, 0, sizeof(*tx));
    if (payload_len == 0) payload_len = 1;
    if (payload_len > BENCH_FEC_MAX_PAYLOAD) payload_len = BENCH_FEC_MAX_PAYLOAD;
    tx->payload_len = payload_len;

    /* Pre-fill deterministic per-slot benchmark payloads once (avoids 29 KB memset per group) */
    for (uint8_t b = 0; b < BENCH_FEC_MAX_D; b++) {
        for (uint8_t i = 0; i < FEC_RS_MAX_K; i++) {
            uint8_t pat = (uint8_t)(0xA5U ^ (uint8_t)((b << 4) | i));
            memset(tx->data[b][i], pat, tx->payload_len);
        }
    }
}

bool bench_fec_tx_prepare_group(bench_fec_tx_t *tx, uint8_t k, uint8_t m, uint8_t interleave)
{
    if (!tx || k == 0 || k > FEC_RS_MAX_K || m == 0 || m > FEC_RS_MAX_M) {
        return false;
    }
    uint8_t d = (interleave >= 2) ? 2 : 1;
    tx->cur_k = k;
    tx->cur_m = m;
    tx->cur_d = d;
    tx->emit_idx = 0;
    tx->emit_total = (uint16_t)d * (uint16_t)(k + m);

    for (uint8_t b = 0; b < d; b++) {
        tx->grp_block_id[b] = tx->next_block_id++;
        tx->grp_base_seq[b] = tx->next_seq;
        tx->next_seq += k;
        const uint8_t *data_ptrs[FEC_RS_MAX_K];
        uint8_t *parity_ptrs[FEC_RS_MAX_M];
        for (uint8_t i = 0; i < k; i++) {
            data_ptrs[i] = tx->data[b][i];
        }
        for (uint8_t p = 0; p < m; p++) {
            parity_ptrs[p] = tx->parity[b][p];
        }
        fec_rs_encode(data_ptrs, k, m, tx->payload_len, parity_ptrs);
    }
    return true;
}

bool bench_fec_tx_next_pkt(bench_fec_tx_t *tx,
                           uint8_t *out_buf, size_t out_cap,
                           size_t *out_len, bool *out_is_parity)
{
    if (!tx || !out_buf || tx->emit_idx >= tx->emit_total) {
        return false;
    }
    size_t total_len = sizeof(bench_fec_hdr_t) + tx->payload_len;
    if (out_cap < total_len) {
        return false;
    }

    uint16_t idx = tx->emit_idx++;
    uint8_t d = tx->cur_d;
    uint8_t slot_in_block = (uint8_t)(idx / d);
    uint8_t b = (uint8_t)(idx % d);
    bool is_parity = (slot_in_block >= tx->cur_k);

    bench_fec_hdr_t hdr = {
        .magic    = BENCH_FEC_MAGIC,
        .seq      = is_parity ? tx->grp_base_seq[b] : (tx->grp_base_seq[b] + slot_in_block),
        .block_id = tx->grp_block_id[b],
        .k        = tx->cur_k,
        .m        = tx->cur_m,
        .pkt_idx  = slot_in_block,
        .flags    = (d >= 2) ? BENCH_FEC_FLAG_INTERLEAVED : 0U,
    };

    memcpy(out_buf, &hdr, sizeof(hdr));
    if (!is_parity) {
        memcpy(out_buf + sizeof(hdr), tx->data[b][slot_in_block], tx->payload_len);
    } else {
        memcpy(out_buf + sizeof(hdr), tx->parity[b][slot_in_block - tx->cur_k], tx->payload_len);
    }

    if (out_len) *out_len = total_len;
    if (out_is_parity) *out_is_parity = is_parity;
    return true;
}

bool bench_fec_tx_rewind_pkt(bench_fec_tx_t *tx)
{
    if (!tx || tx->emit_idx == 0U) {
        return false;
    }
    tx->emit_idx--;
    return true;
}

static void finalize_rx_slot(bench_fec_rx_slot_t *s, bench_fec_rx_ev_t *ev)
{
    if (!s || !s->active) return;
    if (s->completed) {
        s->active = false;
        return;
    }

    uint8_t missing = (s->k > s->rx_data_cnt) ? (uint8_t)(s->k - s->rx_data_cnt) : 0U;
    if (missing > 0U) {
        if (s->rx_parity_cnt >= missing && s->payload_len > 0U) {
            uint8_t *data_ptrs[FEC_RS_MAX_K];
            const uint8_t *parity_ptrs[FEC_RS_MAX_M];
            for (uint8_t i = 0; i < s->k; i++) {
                data_ptrs[i] = s->data[i];
            }
            for (uint8_t p = 0; p < s->m; p++) {
                parity_ptrs[p] = s->parity_present[p] ? s->parity[p] : NULL;
            }
            int rec = fec_rs_decode(data_ptrs, s->present, s->k, s->m, s->payload_len, parity_ptrs);
            if (rec > 0) {
                ev->fec_recovered += (uint32_t)rec;
                ev->data_pkts_delivered += (uint32_t)rec;
                ev->data_bytes_delivered += (uint64_t)rec * (uint64_t)s->payload_len;
                missing = (missing > (uint8_t)rec) ? (uint8_t)(missing - (uint8_t)rec) : 0U;
            }
        }
        if (missing > 0U) {
            ev->unrecovered_drops += missing;
            /* Measure longest contiguous run of unrecovered missing data packets */
            uint8_t run = 0, max_run = 0;
            for (uint8_t i = 0; i < s->k; i++) {
                if (!s->present[i]) {
                    run++;
                    if (run > max_run) max_run = run;
                } else {
                    run = 0;
                }
            }
            if (max_run > ev->max_burst_drop) {
                ev->max_burst_drop = max_run;
            }
        }
    }

    s->active = false;
}

void bench_fec_rx_reset(bench_fec_rx_t *rx)
{
    if (!rx) return;
    memset(rx, 0, sizeof(*rx));
}

bool bench_fec_rx_on_pkt(bench_fec_rx_t *rx,
                         const uint8_t *pkt, size_t len,
                         bench_fec_rx_ev_t *ev)
{
    if (!rx || !pkt || !ev || len <= sizeof(bench_fec_hdr_t)) {
        return false;
    }
    memset(ev, 0, sizeof(*ev));

    bench_fec_hdr_t hdr;
    memcpy(&hdr, pkt, sizeof(hdr));
    if (hdr.magic != BENCH_FEC_MAGIC ||
        hdr.k == 0 || hdr.k > FEC_RS_MAX_K ||
        hdr.m == 0 || hdr.m > FEC_RS_MAX_M ||
        hdr.pkt_idx >= (uint8_t)(hdr.k + hdr.m)) {
        return false;
    }

    size_t payload_len = len - sizeof(bench_fec_hdr_t);
    if (payload_len == 0 || payload_len > BENCH_FEC_MAX_PAYLOAD) {
        return false;
    }

    /* Handle session restart (block_id jumped backwards by > 16) */
    if (rx->has_started && (hdr.block_id + 16U < rx->highest_block_id)) {
        bench_fec_rx_flush_all(rx, ev);
        rx->has_started = false;
    }

    if (!rx->has_started) {
        rx->has_started = true;
        rx->highest_block_id = hdr.block_id;
        rx->last_k = hdr.k;
    } else if (hdr.block_id > rx->highest_block_id) {
        /* If entire block(s) were skipped beyond the slot window, account for them */
        uint32_t delta = hdr.block_id - rx->highest_block_id;
        if (delta > BENCH_FEC_RX_SLOTS) {
            uint32_t wiped_blocks = delta - BENCH_FEC_RX_SLOTS;
            uint32_t lost_pkts = wiped_blocks * (uint32_t)(rx->last_k ? rx->last_k : hdr.k);
            ev->unrecovered_drops += lost_pkts;
            uint8_t b = (lost_pkts > 255U) ? 255U : (uint8_t)lost_pkts;
            if (b > ev->max_burst_drop) ev->max_burst_drop = b;
        }
        rx->highest_block_id = hdr.block_id;
        rx->last_k = hdr.k;
    } else if (hdr.block_id + BENCH_FEC_RX_SLOTS <= rx->highest_block_id) {
        /* Late packet for an already evicted block: ignore */
        return true;
    }

    /* Find existing slot or allocate one */
    bench_fec_rx_slot_t *slot = NULL;
    bench_fec_rx_slot_t *free_slot = NULL;
    bench_fec_rx_slot_t *oldest_slot = NULL;

    for (size_t i = 0; i < BENCH_FEC_RX_SLOTS; i++) {
        bench_fec_rx_slot_t *s = &rx->slots[i];
        if (s->active) {
            if (s->block_id == hdr.block_id) {
                slot = s;
                break;
            }
            if (!oldest_slot || s->block_id < oldest_slot->block_id) {
                oldest_slot = s;
            }
        } else if (!free_slot) {
            free_slot = s;
        }
    }

    if (!slot) {
        if (free_slot) {
            slot = free_slot;
        } else {
            finalize_rx_slot(oldest_slot, ev);
            slot = oldest_slot;
        }
        /* Clear slot metadata only (~32 B) instead of ~29 KB payload arrays:
         * every present chunk is written via memcpy() and every missing chunk is
         * overwritten/zeroed by fec_rs_decode() before use. */
        slot->active = true;
        slot->completed = false;
        slot->block_id = hdr.block_id;
        slot->k = hdr.k;
        slot->m = hdr.m;
        slot->payload_len = (uint16_t)payload_len;
        slot->rx_data_cnt = 0U;
        slot->rx_parity_cnt = 0U;
        memset(slot->present, 0, sizeof(slot->present));
        memset(slot->parity_present, 0, sizeof(slot->parity_present));
    }

    if (slot->completed) {
        return true;
    }

    const uint8_t *payload = pkt + sizeof(bench_fec_hdr_t);
    if (hdr.pkt_idx < slot->k) {
        if (!slot->present[hdr.pkt_idx]) {
            memcpy(slot->data[hdr.pkt_idx], payload, payload_len);
            if (payload_len < slot->payload_len) {
                memset(slot->data[hdr.pkt_idx] + payload_len, 0, slot->payload_len - payload_len);
            }
            slot->present[hdr.pkt_idx] = true;
            slot->rx_data_cnt++;
            ev->data_pkts_delivered++;
            ev->data_bytes_delivered += payload_len;
        }
    } else {
        uint8_t pidx = (uint8_t)(hdr.pkt_idx - slot->k);
        if (pidx < slot->m && !slot->parity_present[pidx]) {
            memcpy(slot->parity[pidx], payload, payload_len);
            if (payload_len < slot->payload_len) {
                memset(slot->parity[pidx] + payload_len, 0, slot->payload_len - payload_len);
            }
            slot->parity_present[pidx] = true;
            slot->rx_parity_cnt++;
        }
    }

    /* Fast-path: if all K data packets arrived, mark completed so trailing parities are ignored */
    if (slot->rx_data_cnt == slot->k) {
        slot->completed = true;
    }

    /* Also flush any older slot that is >= 2 blocks behind highest_block_id */
    for (size_t i = 0; i < BENCH_FEC_RX_SLOTS; i++) {
        bench_fec_rx_slot_t *s = &rx->slots[i];
        if (s->active && (s->block_id + 2U <= rx->highest_block_id)) {
            finalize_rx_slot(s, ev);
        }
    }

    return true;
}

void bench_fec_rx_flush_all(bench_fec_rx_t *rx, bench_fec_rx_ev_t *ev)
{
    if (!rx || !ev) return;
    for (size_t i = 0; i < BENCH_FEC_RX_SLOTS; i++) {
        if (rx->slots[i].active) {
            finalize_rx_slot(&rx->slots[i], ev);
        }
    }
}
