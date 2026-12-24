// SPDX-License-Identifier: Apache-2.0
#include "pi_rx_core.h"

#include <stddef.h>
#include <string.h>

static const uint8_t k_espnow_oui[3] = { 0x18U, 0xFEU, 0x34U }; /* Espressif OUI */
static const uint8_t k_vendor_action_cat = 0x7FU;
static const uint8_t k_vendor_ie_id      = 0xDDU;
static const uint8_t k_espnow_ie_type    = 0x04U;

static uint32_t s_crc32_tab[256];
static bool     s_crc32_init = false;

static void crc32_init_tab(void) {
    for (uint32_t i = 0U; i < 256U; i++) {
        uint32_t c = i;
        for (int b = 0; b < 8; b++) {
            c = (c & 1U) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
        }
        s_crc32_tab[i] = c;
    }
    s_crc32_init = true;
}

uint32_t pi_rx_crc32(const uint8_t *data, size_t len) {
    if (!data) return 0U;
    if (!s_crc32_init) crc32_init_tab();
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc = s_crc32_tab[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    }
    return ~crc;
}

static bool mac_is_unicast(const uint8_t mac[6]) {
    if (!mac || (mac[0] & 0x01U) != 0U) return false;
    for (int i = 0; i < 6; i++) {
        if (mac[i] != 0U) return true;
    }
    return false;
}

static bool mac_is_blocked(const pi_rx_state_t *st, const uint8_t mac[6]) {
    if (!st || !mac_is_unicast(mac)) return false;
    for (uint8_t i = 0U; i < st->blocked_mac_cnt; i++) {
        if (memcmp(st->blocked_macs[i], mac, 6U) == 0) {
            return true;
        }
    }
    return false;
}

static void mac_block_add(pi_rx_state_t *st, const uint8_t mac[6]) {
    if (!st || !mac_is_unicast(mac) || mac_is_blocked(st, mac)) return;
    if (st->blocked_mac_cnt < PI_RX_BLOCKED_MACS_MAX) {
        memcpy(st->blocked_macs[st->blocked_mac_cnt], mac, 6U);
        st->blocked_mac_cnt++;
    } else {
        memcpy(st->blocked_macs[st->blocked_mac_next], mac, 6U);
        st->blocked_mac_next = (uint8_t)((st->blocked_mac_next + 1U) % PI_RX_BLOCKED_MACS_MAX);
    }
}

static void mac_block_remove(pi_rx_state_t *st, const uint8_t mac[6]) {
    if (!st || !mac_is_unicast(mac)) return;
    for (uint8_t i = 0U; i < st->blocked_mac_cnt; i++) {
        if (memcmp(st->blocked_macs[i], mac, 6U) == 0) {
            if (i + 1U < st->blocked_mac_cnt) {
                memcpy(st->blocked_macs[i], st->blocked_macs[st->blocked_mac_cnt - 1U], 6U);
            }
            st->blocked_mac_cnt--;
            return;
        }
    }
}

static size_t align_up(size_t off, size_t align) {
    return (off + (align - 1U)) & ~(align - 1U);
}

static int8_t extract_radiotap_rssi(const uint8_t *frame, size_t rt_len) {
    if (rt_len < 8U) return 0;
    uint32_t present0 = (uint32_t)frame[4] |
                        ((uint32_t)frame[5] << 8) |
                        ((uint32_t)frame[6] << 16) |
                        ((uint32_t)frame[7] << 24);
    if ((present0 & (1U << 5)) == 0U) {
        return 0; /* DBM_ANTSIGNAL not present */
    }
    /* Skip any extended present bitmask words (bit 31) */
    size_t pos = 8U;
    uint32_t cur = present0;
    while ((cur & 0x80000000U) != 0U) {
        if (pos + 4U > rt_len) return 0;
        cur = (uint32_t)frame[pos] |
              ((uint32_t)frame[pos + 1U] << 8) |
              ((uint32_t)frame[pos + 2U] << 16) |
              ((uint32_t)frame[pos + 3U] << 24);
        pos += 4U;
    }
    /* Walk standard Radiotap bits 0..4 to reach bit 5 (DBM_ANTSIGNAL, int8_t) */
    if (present0 & (1U << 0)) { pos = align_up(pos, 8U); pos += 8U; } /* TSFT */
    if (present0 & (1U << 1)) { pos += 1U; }                          /* FLAGS */
    if (present0 & (1U << 2)) { pos += 1U; }                          /* RATE */
    if (present0 & (1U << 3)) { pos = align_up(pos, 2U); pos += 4U; } /* CHANNEL */
    if (present0 & (1U << 4)) { pos = align_up(pos, 2U); pos += 2U; } /* FHSS */
    if (pos >= rt_len) return 0;
    return (int8_t)frame[pos];
}

bool pi_rx_extract_espnow_payload(const uint8_t *frame, size_t len,
                                  uint8_t src_mac_out[6],
                                  int8_t *rssi_out,
                                  uint8_t *payload_buf, size_t payload_buf_cap,
                                  size_t *payload_len_out) {
    if (!frame || !payload_buf || !payload_len_out || payload_buf_cap == 0U || len < 4U) {
        return false;
    }
    if (rssi_out) *rssi_out = 0;

    size_t off = 0U;
    /* Optional Radiotap header: it_version=0, it_pad=0, it_len (little-endian uint16). */
    if (frame[0] == 0U && frame[1] == 0U) {
        uint16_t rt_len = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8);
        if (rt_len < 8U || (size_t)rt_len >= len) {
            return false;
        }
        if (rssi_out) {
            *rssi_out = extract_radiotap_rssi(frame, (size_t)rt_len);
        }
        off = (size_t)rt_len;
    }

    /* 802.11 Mgmt Action(24B) + Cat(1B) + OUI(3B) + Random(4B) + min 0xDD IE(7B) = 39B */
    if (len - off < 24U + 8U + 7U) {
        return false;
    }
    uint16_t fc = (uint16_t)frame[off] | ((uint16_t)frame[off + 1U] << 8);
    uint8_t ftype = (uint8_t)((fc >> 2) & 0x3U);
    uint8_t subtype = (uint8_t)((fc >> 4) & 0xFU);
    /* Accept both 0xD0 (Action, subtype 13) and 0xE0 (Action No Ack, subtype 14) */
    if (ftype != 0U || (subtype != 13U && subtype != 14U)) {
        return false;
    }
    if (src_mac_out) {
        memcpy(src_mac_out, frame + off + 10U, 6U);
    }

    size_t p = off + 24U;
    if (frame[p] != k_vendor_action_cat) {
        return false;
    }
    p += 1U;
    if (memcmp(frame + p, k_espnow_oui, 3U) != 0) {
        return false;
    }
    p += 3U;
    p += 4U; /* Skip 4-byte ESP-NOW random values */

    /* Reassemble 1..6 chained 0xDD vendor-specific elements (ESP-NOW v1 & v2) */
    size_t out_len = 0U;
    int elem_cnt = 0;
    while (p + 2U <= len && elem_cnt < 8) {
        if (frame[p] != k_vendor_ie_id) {
            break; /* Stop at trailing FCS or non-vendor IE */
        }
        uint8_t elen = frame[p + 1U];
        if (elen < 5U || p + 2U + (size_t)elen > len) {
            return false;
        }
        if (memcmp(frame + p + 2U, k_espnow_oui, 3U) != 0 ||
            frame[p + 5U] != k_espnow_ie_type) {
            break;
        }
        uint8_t ver_byte = frame[p + 6U];
        size_t chunk_len = (size_t)elen - 5U;
        if (out_len + chunk_len > payload_buf_cap ||
            out_len + chunk_len > PI_RX_ESPNOW_MAX_PAYLOAD) {
            return false;
        }
        if (chunk_len > 0U) {
            memcpy(payload_buf + out_len, frame + p + 7U, chunk_len);
            out_len += chunk_len;
        }
        p += 2U + (size_t)elen;
        elem_cnt++;
        /* v2 continuation flag is bit 4 (0x10); stop once final element is consumed */
        if ((ver_byte & 0x10U) == 0U) {
            break;
        }
    }

    if (elem_cnt == 0 || out_len == 0U) {
        return false;
    }
    *payload_len_out = out_len;
    return true;
}

size_t pi_rx_div_encode(uint8_t *out, size_t out_cap,
                        uint8_t rx_node_id, uint8_t channel, int8_t rssi_dbm,
                        const uint8_t src_mac[6], uint32_t rx_ts_ms,
                        const uint8_t *payload, size_t payload_len) {
    if (!out || !payload || payload_len == 0U || payload_len > PI_RX_ESPNOW_MAX_PAYLOAD) {
        return 0U;
    }
    if (rx_node_id >= PI_RX_MAX_NODES) {
        return 0U;
    }
    size_t total = sizeof(pi_rx_div_hdr_t) + payload_len;
    if (total > out_cap) {
        return 0U;
    }
    pi_rx_div_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic       = PI_RX_DIV_MAGIC;
    h.version     = PI_RX_DIV_VERSION;
    h.rx_node_id  = rx_node_id;
    h.channel     = channel;
    h.rssi_dbm    = rssi_dbm;
    if (src_mac) {
        memcpy(h.src_mac, src_mac, 6U);
    }
    h.payload_len = (uint16_t)payload_len;
    h.rx_ts_ms    = rx_ts_ms;
    memcpy(out, &h, sizeof(h));
    memcpy(out + sizeof(h), payload, payload_len);
    return total;
}

bool pi_rx_div_decode(const uint8_t *pkt, size_t pkt_len,
                      pi_rx_div_hdr_t *hdr_out,
                      const uint8_t **payload_out, size_t *payload_len_out) {
    if (!pkt || !hdr_out || !payload_out || !payload_len_out || pkt_len < sizeof(pi_rx_div_hdr_t)) {
        return false;
    }
    pi_rx_div_hdr_t h;
    memcpy(&h, pkt, sizeof(h));
    if (h.magic != PI_RX_DIV_MAGIC ||
        h.version != PI_RX_DIV_VERSION ||
        h.rx_node_id >= PI_RX_MAX_NODES ||
        h.payload_len == 0U ||
        h.payload_len > PI_RX_ESPNOW_MAX_PAYLOAD ||
        sizeof(pi_rx_div_hdr_t) + (size_t)h.payload_len > pkt_len) {
        return false;
    }
    *hdr_out = h;
    *payload_out = pkt + sizeof(pi_rx_div_hdr_t);
    *payload_len_out = (size_t)h.payload_len;
    return true;
}

void pi_rx_init(pi_rx_state_t *st, uint16_t group_id, uint16_t stream_id, bool filter_enabled) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->filter.group_id = group_id;
    st->filter.stream_id = stream_id;
    st->filter.enabled = filter_enabled;
    st->channel = 13U;
    st->bw = PI_RX_BW_HT20;
    st->pace_us = 220U;
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        st->nodes[i].node_id = i;
    }
}

bool pi_rx_parse_beacon(const uint8_t *payload, size_t len, pi_rx_beacon_t *out) {
    if (!payload || !out || len < sizeof(pi_rx_beacon_t)) {
        return false;
    }
    pi_rx_beacon_t b;
    memcpy(&b, payload, sizeof(b));
    if (b.magic != PI_RX_BCAST_BEACON_MAGIC ||
        (b.version != PI_RX_BCAST_BEACON_VER1 && b.version != PI_RX_BCAST_BEACON_VER2)) {
        return false;
    }
    if (b.version == PI_RX_BCAST_BEACON_VER2 &&
        len < sizeof(pi_rx_beacon_t) + PI_RX_BCAST_AUTH_TRAILER) {
        return false; /* Truncated v2 authenticated beacon envelope */
    }
    uint32_t expect_crc = pi_rx_crc32((const uint8_t *)&b, offsetof(pi_rx_beacon_t, crc32));
    if (b.crc32 != expect_crc) {
        return false;
    }
    if (b.channel < 1U || b.channel > 13U ||
        (b.bw != PI_RX_BW_HT20 && b.bw != PI_RX_BW_HT40) ||
        b.fec_k > PI_RX_FEC_MAX_K ||
        (b.fec_k > 0U && b.fec_k < 4U) ||
        b.fec_m > PI_RX_FEC_MAX_M) {
        return false;
    }
    *out = b;
    return true;
}

bool pi_rx_beacon_matches_filter(const pi_rx_state_t *st, const pi_rx_beacon_t *bcn) {
    if (!st || !bcn) return false;
    if (!st->filter.enabled) return true;
    if (st->filter.group_id != 0U && bcn->group_id != st->filter.group_id) {
        return false;
    }
    if (st->filter.stream_id != 0U && bcn->stream_id != st->filter.stream_id) {
        return false;
    }
    return true;
}

bool pi_rx_feed_beacon(pi_rx_state_t *st, const uint8_t src_mac[6],
                       const uint8_t *payload, size_t len,
                       pi_rx_beacon_t *out) {
    if (!st || !payload) return false;
    pi_rx_beacon_t bcn;
    if (!pi_rx_parse_beacon(payload, len, &bcn)) {
        return false;
    }
    if (!pi_rx_beacon_matches_filter(st, &bcn)) {
        st->filtered_out++;
        mac_block_add(st, src_mac);
        return false;
    }
    mac_block_remove(st, src_mac);
    st->beacons_rx++;
    st->channel = bcn.channel;
    st->bw      = bcn.bw;
    st->pace_us = bcn.pace_us;
    if (out) *out = bcn;
    return true;
}

static inline bool bitmap_get(const uint8_t *bm, uint16_t idx) {
    return (bm[idx >> 3] & (uint8_t)(1U << (idx & 7U))) != 0U;
}

static inline void bitmap_set(uint8_t *bm, uint16_t idx) {
    bm[idx >> 3] |= (uint8_t)(1U << (idx & 7U));
}

static uint8_t single_bit_node(uint8_t mask) {
    if (mask == 0U || (mask & (uint8_t)(mask - 1U)) != 0U) {
        return 0xFFU; /* 0 bits or >= 2 bits set */
    }
    uint8_t idx = 0U;
    while ((mask & 1U) == 0U) {
        mask >>= 1;
        idx++;
    }
    return idx;
}

static void record_loss_run(pi_rx_state_t *st, const pi_rx_frame_slot_t *slot) {
    uint8_t cur_run = 0U;
    uint8_t max_run = 0U;
    for (uint16_t i = 0U; i < slot->total_chunks; i++) {
        if (!bitmap_get(slot->raw_bitmap, i)) {
            if (cur_run < 255U) cur_run++;
            if (cur_run > max_run) max_run = cur_run;
        } else {
            cur_run = 0U;
        }
    }
    if (max_run > st->max_loss_run) {
        st->max_loss_run = max_run;
    }
}

static bool node_solo_can_decode_slot(const pi_rx_frame_slot_t *slot, uint8_t node_id) {
    uint8_t bit = (uint8_t)(1U << node_id);
    if (slot->fec_k == 0U || slot->fec_m == 0U) {
        for (uint16_t ci = 0U; ci < slot->total_chunks; ci++) {
            if ((slot->data_seen_mask[ci] & bit) == 0U) {
                return false;
            }
        }
        return true;
    }

    uint16_t blk_start = 0U;
    uint16_t block_id = 0U;
    while (blk_start < slot->total_chunks) {
        uint16_t blk_len = (uint16_t)(slot->total_chunks - blk_start);
        if (blk_len > slot->fec_k) blk_len = slot->fec_k;

        uint16_t miss = 0U;
        for (uint16_t bi = 0U; bi < blk_len; bi++) {
            if ((slot->data_seen_mask[blk_start + bi] & bit) == 0U) {
                miss++;
            }
        }
        if (miss > 0U) {
            uint16_t avail_p = 0U;
            if (block_id < PI_RX_MAX_FEC_BLOCKS) {
                const pi_rx_fec_slot_t *fs = &slot->fec[block_id];
                uint8_t max_m = fs->is_rs4 ? PI_RX_FEC_MAX_M : FEC_RS2_MAX_M;
                for (uint8_t pi = 0U; pi < max_m; pi++) {
                    if ((fs->p_seen_mask[pi] & bit) != 0U) {
                        avail_p++;
                    }
                }
            }
            if (miss > avail_p) {
                return false;
            }
        }
        blk_start = (uint16_t)(blk_start + blk_len);
        block_id++;
    }
    return true;
}

static void finalize_slot_stats(pi_rx_state_t *st, pi_rx_frame_slot_t *slot) {
    if (!slot || !slot->in_use || slot->stats_finalized) {
        return;
    }
    slot->stats_finalized = true;

    /* Account exclusive chunk contributions (data + parity seen by exactly 1 RX node) */
    uint8_t frame_nodes_mask = 0U;
    for (uint16_t ci = 0U; ci < slot->total_chunks; ci++) {
        uint8_t m = slot->data_seen_mask[ci];
        frame_nodes_mask |= m;
        uint8_t sole = single_bit_node(m);
        if (sole < PI_RX_MAX_NODES) {
            st->nodes[sole].exclusive_chunks++;
        }
    }
    if (slot->fec_k > 0U && slot->fec_m > 0U) {
        uint16_t n_blks = (uint16_t)((slot->total_chunks + slot->fec_k - 1U) / slot->fec_k);
        if (n_blks > PI_RX_MAX_FEC_BLOCKS) n_blks = PI_RX_MAX_FEC_BLOCKS;
        for (uint16_t b = 0U; b < n_blks; b++) {
            for (uint8_t pi = 0U; pi < PI_RX_FEC_MAX_M; pi++) {
                uint8_t m = slot->fec[b].p_seen_mask[pi];
                frame_nodes_mask |= m;
                uint8_t sole = single_bit_node(m);
                if (sole < PI_RX_MAX_NODES) {
                    st->nodes[sole].exclusive_chunks++;
                }
            }
        }
    }

    if (slot->complete) {
        bool any_solo = false;
        for (uint8_t nid = 0U; nid < PI_RX_MAX_NODES; nid++) {
            if ((frame_nodes_mask & (uint8_t)(1U << nid)) == 0U) {
                continue;
            }
            if (node_solo_can_decode_slot(slot, nid)) {
                st->nodes[nid].solo_decodable_frames++;
                any_solo = true;
            }
        }
        if (!any_solo && frame_nodes_mask != 0U) {
            st->frames_diversity_saved++;
        }
    } else {
        st->frames_drop++;
        st->chunks_ok += slot->raw_chunks;
        if (slot->total_chunks > slot->raw_chunks) {
            st->chunks_lost += (uint32_t)(slot->total_chunks - slot->raw_chunks);
            record_loss_run(st, slot);
        }
    }
}

static void reset_slot(pi_rx_frame_slot_t *slot, const pi_rx_fvi2_hdr_t *h, const uint8_t src_mac[6]) {
    memset(slot, 0, sizeof(*slot));
    slot->in_use       = true;
    slot->frame_id     = h->frame_id;
    slot->frame_len    = h->frame_len;
    slot->tx_ts_ms     = h->tx_ts_ms;
    slot->total_chunks = h->total_chunks;
    slot->fec_k        = h->fec_k;
    slot->fec_m        = h->fec_m;
    slot->group_tag    = h->reserved;
    if (mac_is_unicast(src_mac)) {
        memcpy(slot->src_mac, src_mac, 6U);
        slot->has_src_mac = true;
    }
}

static bool slot_metadata_matches(const pi_rx_frame_slot_t *slot,
                                  const pi_rx_fvi2_hdr_t *h,
                                  const uint8_t src_mac[6]) {
    if (slot->frame_len != h->frame_len ||
        slot->total_chunks != h->total_chunks ||
        slot->fec_k != h->fec_k ||
        slot->fec_m != h->fec_m ||
        slot->group_tag != h->reserved) {
        return false;
    }
    if (slot->has_src_mac && mac_is_unicast(src_mac) &&
        memcmp(slot->src_mac, src_mac, 6U) != 0) {
        return false;
    }
    return true;
}

static pi_rx_frame_slot_t *find_or_alloc_frame_slot(pi_rx_state_t *st,
                                                    const pi_rx_fvi2_hdr_t *h,
                                                    const uint8_t src_mac[6]) {
    /* 1. Existing slot match (verify metadata consistency to prevent cross-stream corruption) */
    for (uint8_t i = 0U; i < PI_RX_FRAME_SLOTS; i++) {
        if (st->slots[i].in_use && st->slots[i].frame_id == h->frame_id) {
            if (!slot_metadata_matches(&st->slots[i], h, src_mac)) {
                st->malformed_packets++;
                return NULL;
            }
            st->resync_streak = 0U;
            return &st->slots[i];
        }
    }

    /* 2. Reject packets older than the 2-frame sliding window, with TX-reboot auto-resync */
    if (st->has_frame_id) {
        int32_t diff = (int32_t)(h->frame_id - st->newest_frame_id);
        if (diff <= -(int32_t)PI_RX_FRAME_SLOTS) {
            st->late_packets++;
            if (st->resync_streak == 0U ||
                (int32_t)(h->frame_id - st->resync_anchor_id) < 0 ||
                (int32_t)(h->frame_id - st->resync_anchor_id) > 4) {
                st->resync_anchor_id = h->frame_id;
                st->resync_streak = 1U;
            } else {
                st->resync_streak++;
            }
            if (st->resync_streak >= PI_RX_RESYNC_THRESHOLD) {
                /* TX reboot / frame_id reset detected: flush stale window and re-anchor */
                pi_rx_flush(st);
                st->has_frame_id      = true;
                st->newest_frame_id   = h->frame_id;
                st->has_emitted_frame = false;
                st->resync_streak     = 0U;
                st->stream_resyncs++;
                reset_slot(&st->slots[0], h, src_mac);
                return &st->slots[0];
            }
            return NULL;
        }
        st->resync_streak = 0U;
        if (diff > 0) {
            st->newest_frame_id = h->frame_id;
        }
    } else {
        st->has_frame_id    = true;
        st->newest_frame_id = h->frame_id;
        st->resync_streak   = 0U;
    }

    /* 3. Prefer an unused slot */
    for (uint8_t i = 0U; i < PI_RX_FRAME_SLOTS; i++) {
        if (!st->slots[i].in_use) {
            reset_slot(&st->slots[i], h, src_mac);
            return &st->slots[i];
        }
    }

    /* 4. Evict the oldest slot in the window, finalizing its stats first */
    uint8_t oldest = 0U;
    for (uint8_t i = 1U; i < PI_RX_FRAME_SLOTS; i++) {
        if ((int32_t)(st->slots[i].frame_id - st->slots[oldest].frame_id) < 0) {
            oldest = i;
        }
    }
    finalize_slot_stats(st, &st->slots[oldest]);
    reset_slot(&st->slots[oldest], h, src_mac);
    return &st->slots[oldest];
}

static void try_fec_recover_block(pi_rx_state_t *st, pi_rx_frame_slot_t *slot,
                                  uint16_t block_id, uint8_t rx_node_id) {
    if (slot->complete || slot->fec_k == 0U || slot->fec_k > PI_RX_FEC_MAX_K ||
        block_id >= PI_RX_MAX_FEC_BLOCKS) {
        return;
    }
    pi_rx_fec_slot_t *fs = &slot->fec[block_id];
    if (fs->p_mask == 0U) {
        return;
    }

    uint16_t blk_start = (uint16_t)((uint32_t)block_id * slot->fec_k);
    if (blk_start >= slot->total_chunks) {
        return;
    }
    uint16_t blk_len = (uint16_t)(slot->total_chunks - blk_start);
    if (blk_len > slot->fec_k) blk_len = slot->fec_k;

    uint8_t *ptrs[PI_RX_FEC_MAX_K];
    bool present[PI_RX_FEC_MAX_K];
    int missing = 0;
    for (uint16_t bi = 0U; bi < blk_len; bi++) {
        uint16_t ci = (uint16_t)(blk_start + bi);
        ptrs[bi] = slot->buf + ((size_t)ci * PI_RX_CHUNK_PAYLOAD_MAX);
        present[bi] = bitmap_get(slot->bitmap, ci);
        if (!present[bi]) missing++;
    }
    if (missing == 0) {
        return;
    }

    const uint8_t *p_ptrs[PI_RX_FEC_MAX_M] = { NULL, NULL, NULL, NULL };
    uint8_t max_m = fs->is_rs4 ? PI_RX_FEC_MAX_M : FEC_RS2_MAX_M;
    int avail_p = 0;
    for (uint8_t pi = 0U; pi < max_m; pi++) {
        if ((fs->p_mask & (uint8_t)(1U << pi)) != 0U) {
            p_ptrs[pi] = fs->parity[pi];
            avail_p++;
        }
    }
    if (missing > avail_p) {
        return;
    }

    int rec = fs->is_rs4
        ? fec_rs_decode(ptrs, present, blk_len, max_m, PI_RX_CHUNK_PAYLOAD_MAX, p_ptrs)
        : fec_rs2_decode(ptrs, present, blk_len, PI_RX_CHUNK_PAYLOAD_MAX, p_ptrs[0], p_ptrs[1]);
    if (rec > 0) {
        for (uint16_t bi = 0U; bi < blk_len; bi++) {
            uint16_t ci = (uint16_t)(blk_start + bi);
            if (present[bi] && !bitmap_get(slot->bitmap, ci)) {
                bitmap_set(slot->bitmap, ci);
                slot->got_chunks++;
            }
        }
        slot->fec_recovered = (uint16_t)(slot->fec_recovered + (uint16_t)rec);
        st->fec_recovered += (uint32_t)rec;
        st->nodes[rx_node_id].fec_triggered += (uint32_t)rec;
    }
}

static bool fvi2_header_valid(const pi_rx_fvi2_hdr_t *h, size_t clen) {
    if (h->magic != PI_RX_FVI2_MAGIC ||
        h->frame_len == 0U || h->frame_len > PI_RX_MAX_FRAME_BYTES ||
        h->total_chunks == 0U || h->total_chunks > PI_RX_MAX_CHUNKS ||
        h->fec_k > PI_RX_FEC_MAX_K ||
        (h->fec_k > 0U && h->fec_k < 4U) ||
        h->fec_m > PI_RX_FEC_MAX_M ||
        clen > PI_RX_CHUNK_PAYLOAD_MAX) {
        return false;
    }
    uint16_t expect_chunks = (uint16_t)((h->frame_len + PI_RX_CHUNK_PAYLOAD_MAX - 1U) / PI_RX_CHUNK_PAYLOAD_MAX);
    if (h->total_chunks != expect_chunks) {
        return false;
    }
    bool is_parity = (h->flags & PI_RX_VID_FLAG_PARITY) != 0U;
    if (is_parity) {
        if (clen != PI_RX_CHUNK_PAYLOAD_MAX || h->fec_k == 0U || h->fec_m == 0U) {
            return false;
        }
    } else {
        if (h->chunk_idx >= h->total_chunks) {
            return false;
        }
        size_t off = (size_t)h->chunk_idx * PI_RX_CHUNK_PAYLOAD_MAX;
        size_t expect_len = (h->chunk_idx + 1U < h->total_chunks)
            ? PI_RX_CHUNK_PAYLOAD_MAX
            : ((size_t)h->frame_len - off);
        if (clen != expect_len) {
            return false;
        }
    }
    return true;
}

bool pi_rx_feed_fvi2_from_node(pi_rx_state_t *st,
                               uint8_t rx_node_id,
                               int8_t rssi_dbm,
                               const uint8_t src_mac[6],
                               const uint8_t *payload, size_t len,
                               const pi_rx_frame_slot_t **completed_out) {
    if (completed_out) *completed_out = NULL;
    if (!st || !payload || rx_node_id >= PI_RX_MAX_NODES || len < sizeof(pi_rx_fvi2_hdr_t)) {
        return false;
    }

    pi_rx_fvi2_hdr_t h;
    memcpy(&h, payload, sizeof(h));
    size_t clen = len - sizeof(pi_rx_fvi2_hdr_t);
    if (!fvi2_header_valid(&h, clen)) {
        if (h.magic == PI_RX_FVI2_MAGIC) {
            st->malformed_packets++;
        }
        return false;
    }

    /* Group tag check (low 8 bits in FVI2.reserved) + beacon-blocked TX MAC stream filter */
    if (st->filter.enabled) {
        if (st->filter.group_id != 0U) {
            uint8_t expect_tag = (uint8_t)(st->filter.group_id & 0xFFU);
            if (h.reserved != expect_tag) {
                st->filtered_out++;
                return false;
            }
        }
        if (mac_is_blocked(st, src_mac)) {
            st->filtered_out++;
            return false;
        }
    }

    if (mac_is_unicast(src_mac)) {
        memcpy(st->src_mac, src_mac, 6U);
        st->has_peer_mac = true;
    }

    pi_rx_node_stats_t *ns = &st->nodes[rx_node_id];
    ns->active = true;
    if (rssi_dbm != 0) {
        ns->last_rssi_dbm = rssi_dbm;
    }
    ns->pkts_rx++;

    pi_rx_frame_slot_t *slot = find_or_alloc_frame_slot(st, &h, src_mac);
    if (!slot) {
        return false;
    }

    uint8_t node_bit = (uint8_t)(1U << rx_node_id);
    const uint8_t *body = payload + sizeof(pi_rx_fvi2_hdr_t);
    bool is_parity = (h.flags & PI_RX_VID_FLAG_PARITY) != 0U;

    if (is_parity) {
        uint16_t block_id = (uint16_t)(h.chunk_idx >> 2);
        bool is_rs4 = (h.flags & PI_RX_VID_FLAG_RS4) != 0U;
        uint8_t pidx = is_rs4
            ? (uint8_t)(h.chunk_idx & 0x3U)
            : ((h.flags & PI_RX_VID_FLAG_PARITY_P1) ? 1U : 0U);
        uint8_t max_p = is_rs4 ? PI_RX_FEC_MAX_M : FEC_RS2_MAX_M;
        if (block_id >= PI_RX_MAX_FEC_BLOCKS || pidx >= max_p) {
            st->malformed_packets++;
            return false;
        }
        pi_rx_fec_slot_t *fs = &slot->fec[block_id];
        fs->p_seen_mask[pidx] |= node_bit;
        if ((fs->p_mask & (uint8_t)(1U << pidx)) != 0U) {
            ns->parity_dup++;
            st->chunks_dup++;
            return false;
        }
        ns->parity_unique++;
        fs->p_mask |= (uint8_t)(1U << pidx);
        if (is_rs4) fs->is_rs4 = true;
        if (slot->complete) {
            return false;
        }
        memcpy(fs->parity[pidx], body, PI_RX_CHUNK_PAYLOAD_MAX);
        try_fec_recover_block(st, slot, block_id, rx_node_id);
    } else {
        slot->data_seen_mask[h.chunk_idx] |= node_bit;
        if (bitmap_get(slot->raw_bitmap, h.chunk_idx)) {
            ns->data_dup++;
            st->chunks_dup++;
            return false;
        }
        bitmap_set(slot->raw_bitmap, h.chunk_idx);
        slot->raw_chunks++;
        ns->data_unique++;

        if (slot->complete) {
            st->chunks_ok++;
            if (st->chunks_lost > 0U) st->chunks_lost--;
            return false;
        }
        if (!bitmap_get(slot->bitmap, h.chunk_idx)) {
            size_t off = (size_t)h.chunk_idx * PI_RX_CHUNK_PAYLOAD_MAX;
            uint8_t *dst = slot->buf + off;
            memcpy(dst, body, clen);
            if (clen < PI_RX_CHUNK_PAYLOAD_MAX) {
                memset(dst + clen, 0, PI_RX_CHUNK_PAYLOAD_MAX - clen);
            }
            bitmap_set(slot->bitmap, h.chunk_idx);
            slot->got_chunks++;
            if (slot->fec_k > 0U && slot->fec_m > 0U) {
                uint16_t block_id = (uint16_t)(h.chunk_idx / slot->fec_k);
                try_fec_recover_block(st, slot, block_id, rx_node_id);
            }
        }
    }

    if (!slot->complete && slot->got_chunks >= slot->total_chunks) {
        slot->complete = true;
        st->frames_ok++;
        ns->frames_completed++;
        st->chunks_ok += slot->raw_chunks;
        if (slot->total_chunks > slot->raw_chunks) {
            st->chunks_lost += (uint32_t)(slot->total_chunks - slot->raw_chunks);
            record_loss_run(st, slot);
        }
        if (completed_out) {
            *completed_out = slot;
        }
        return true;
    }
    return false;
}

bool pi_rx_feed_fvi2(pi_rx_state_t *st, const uint8_t src_mac[6],
                     const uint8_t *payload, size_t len,
                     const pi_rx_frame_slot_t **completed_out) {
    return pi_rx_feed_fvi2_from_node(st, 0U, 0, src_mac, payload, len, completed_out);
}

bool pi_rx_accept_output_frame(pi_rx_state_t *st, uint32_t frame_id) {
    if (!st) return false;
    if (st->has_emitted_frame &&
        (int32_t)(frame_id - st->last_emitted_frame_id) <= 0) {
        st->frames_stale_dropped++;
        return false;
    }
    st->has_emitted_frame     = true;
    st->last_emitted_frame_id = frame_id;
    return true;
}

void pi_rx_flush(pi_rx_state_t *st) {
    if (!st) return;
    for (uint8_t i = 0U; i < PI_RX_FRAME_SLOTS; i++) {
        if (st->slots[i].in_use) {
            finalize_slot_stats(st, &st->slots[i]);
            st->slots[i].in_use = false;
        }
    }
}

void pi_rx_reset_window_stats(pi_rx_state_t *st) {
    if (!st) return;
    st->chunks_ok = 0U;
    st->chunks_lost = 0U;
    st->chunks_dup = 0U;
    st->fec_recovered = 0U;
    st->filtered_out = 0U;
    st->late_packets = 0U;
    st->max_loss_run = 0U;
}

void pi_rx_rf_loss_init(pi_rx_rf_loss_tracker_t *tr) {
    if (!tr) return;
    memset(tr, 0, sizeof(*tr));
}

static void rf_loss_commit_current(pi_rx_rf_loss_tracker_t *tr) {
    if (!tr->has_frame || tr->cur_total_chunks == 0U) return;
    uint16_t lost = (tr->cur_total_chunks > tr->cur_raw_chunks)
        ? (uint16_t)(tr->cur_total_chunks - tr->cur_raw_chunks) : 0U;
    tr->win_ok   += tr->cur_raw_chunks;
    tr->win_lost += lost;
    uint32_t tot = tr->win_ok + tr->win_lost;
    if (tot > 0U) {
        tr->loss_x10 = (uint16_t)(((uint64_t)tr->win_lost * 1000ULL) / tot);
    }
    /* Keep rolling responsiveness (~30 frames) */
    if (tot >= 512U) {
        tr->win_ok   >>= 1;
        tr->win_lost >>= 1;
    }
}

void pi_rx_rf_loss_observe(pi_rx_rf_loss_tracker_t *tr,
                           const uint8_t *payload, size_t len,
                           uint16_t group_id, bool filter_enabled) {
    if (!tr || !payload || len < sizeof(pi_rx_fvi2_hdr_t)) return;
    pi_rx_fvi2_hdr_t h;
    memcpy(&h, payload, sizeof(h));
    size_t clen = len - sizeof(pi_rx_fvi2_hdr_t);
    if (!fvi2_header_valid(&h, clen)) return;
    if ((h.flags & PI_RX_VID_FLAG_PARITY) != 0U) return;
    if (filter_enabled && group_id != 0U && h.reserved != (uint8_t)(group_id & 0xFFU)) {
        return;
    }

    if (!tr->has_frame || h.frame_id != tr->cur_frame_id) {
        if (tr->has_frame) {
            rf_loss_commit_current(tr);
        }
        tr->has_frame        = true;
        tr->cur_frame_id     = h.frame_id;
        tr->cur_total_chunks = h.total_chunks;
        tr->cur_raw_chunks   = 0U;
        memset(tr->cur_bitmap, 0, sizeof(tr->cur_bitmap));
    }
    if (h.chunk_idx < tr->cur_total_chunks && !bitmap_get(tr->cur_bitmap, h.chunk_idx)) {
        bitmap_set(tr->cur_bitmap, h.chunk_idx);
        tr->cur_raw_chunks++;
    }
}

uint16_t pi_rx_rf_loss_get_x10(const pi_rx_rf_loss_tracker_t *tr) {
    if (!tr) return 0U;
    return tr->loss_x10;
}
