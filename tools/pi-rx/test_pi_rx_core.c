// SPDX-License-Identifier: Apache-2.0
#include "pi_rx_core.h"

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static pi_rx_state_t g_st;

/* Helper: wrap an arbitrary ESP-NOW v1/v2 payload into Radiotap + 802.11 Action + chained 0xDD IEs */
static size_t build_monitor_espnow_frame(uint8_t *out, size_t cap,
                                         uint8_t subtype_byte,
                                         int8_t rssi_dbm,
                                         const uint8_t src_mac[6],
                                         const uint8_t *payload, size_t plen,
                                         bool append_fcs) {
    /* Radiotap: 8B header (present = bit 5 DBM_ANTSIGNAL) + 1B RSSI = 9B */
    size_t rt_len = 9U;
    assert(cap >= rt_len + 24U + 8U + plen + 64U);
    memset(out, 0, rt_len + 24U);
    out[0] = 0U;
    out[1] = 0U;
    out[2] = (uint8_t)(rt_len & 0xFFU);
    out[3] = (uint8_t)((rt_len >> 8) & 0xFFU);
    out[4] = (uint8_t)(1U << 5); /* DBM_ANTSIGNAL */
    out[8] = (uint8_t)rssi_dbm;

    size_t off = rt_len;
    out[off] = subtype_byte; /* 0xD0 Action or 0xE0 Action No Ack */
    out[off + 1U] = 0x00U;
    memcpy(out + off + 10U, src_mac, 6U);

    size_t p = off + 24U;
    out[p++] = 0x7FU; /* Vendor Specific Category */
    out[p++] = 0x18U; out[p++] = 0xFEU; out[p++] = 0x34U;
    out[p++] = 0x11U; out[p++] = 0x22U; out[p++] = 0x33U; out[p++] = 0x44U; /* Random 4B */

    size_t sent = 0U;
    bool is_v2 = (plen > 250U);
    while (sent < plen) {
        size_t chunk = plen - sent;
        if (chunk > 250U) chunk = 250U;
        bool more = (sent + chunk) < plen;
        out[p++] = 0xDDU;
        out[p++] = (uint8_t)(5U + chunk);
        out[p++] = 0x18U; out[p++] = 0xFEU; out[p++] = 0x34U;
        out[p++] = 0x04U; /* ESP-NOW type */
        out[p++] = is_v2 ? (uint8_t)(0x02U | (more ? 0x10U : 0x00U)) : 0x01U;
        memcpy(out + p, payload + sent, chunk);
        p += chunk;
        sent += chunk;
    }
    if (append_fcs) {
        out[p++] = 0xDEU; out[p++] = 0xADU; out[p++] = 0xBEU; out[p++] = 0xEFU;
    }
    return p;
}

static size_t make_fvi2_data_pkt(uint8_t *out, uint32_t frame_id,
                                 const uint8_t *frame_buf, uint32_t frame_len,
                                 uint16_t chunk_idx, uint16_t total_chunks,
                                 uint8_t fec_k, uint8_t fec_m, uint8_t group_tag) {
    pi_rx_fvi2_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic        = PI_RX_FVI2_MAGIC;
    h.frame_id     = frame_id;
    h.frame_len    = frame_len;
    h.tx_ts_ms     = 1000U + frame_id * 33U;
    h.chunk_idx    = chunk_idx;
    h.total_chunks = total_chunks;
    h.fec_k        = fec_k;
    h.fec_m        = fec_m;
    h.flags        = 0U;
    h.reserved     = group_tag;

    size_t off = (size_t)chunk_idx * PI_RX_CHUNK_PAYLOAD_MAX;
    size_t clen = (size_t)frame_len - off;
    if (clen > PI_RX_CHUNK_PAYLOAD_MAX) clen = PI_RX_CHUNK_PAYLOAD_MAX;
    memcpy(out, &h, sizeof(h));
    memcpy(out + sizeof(h), frame_buf + off, clen);
    return sizeof(h) + clen;
}

static size_t make_fvi2_parity_pkt(uint8_t *out, uint32_t frame_id,
                                   uint32_t frame_len, uint16_t total_chunks,
                                   uint16_t block_id, uint8_t pidx,
                                   uint8_t fec_k, uint8_t fec_m,
                                   bool is_rs4, uint8_t group_tag,
                                   const uint8_t parity_body[PI_RX_CHUNK_PAYLOAD_MAX]) {
    pi_rx_fvi2_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic        = PI_RX_FVI2_MAGIC;
    h.frame_id     = frame_id;
    h.frame_len    = frame_len;
    h.tx_ts_ms     = 1000U + frame_id * 33U;
    h.chunk_idx    = (uint16_t)((block_id << 2) | (pidx & 0x3U));
    h.total_chunks = total_chunks;
    h.fec_k        = fec_k;
    h.fec_m        = fec_m;
    h.flags        = (uint8_t)(PI_RX_VID_FLAG_PARITY |
                               (is_rs4 ? PI_RX_VID_FLAG_RS4 : 0U) |
                               (pidx == 1U ? PI_RX_VID_FLAG_PARITY_P1 : 0U));
    h.reserved     = group_tag;

    memcpy(out, &h, sizeof(h));
    memcpy(out + sizeof(h), parity_body, PI_RX_CHUNK_PAYLOAD_MAX);
    return sizeof(h) + PI_RX_CHUNK_PAYLOAD_MAX;
}

static void make_beacon(pi_rx_beacon_t *bcn, uint8_t version,
                        uint16_t group_id, uint16_t stream_id, uint32_t seq) {
    memset(bcn, 0, sizeof(*bcn));
    bcn->magic     = PI_RX_BCAST_BEACON_MAGIC;
    bcn->version   = version;
    bcn->group_id  = group_id;
    bcn->stream_id = stream_id;
    bcn->channel   = 13U;
    bcn->bw        = PI_RX_BW_HT20;
    bcn->rung      = 7U;
    bcn->fec_k     = 8U;
    bcn->fec_m     = 2U;
    bcn->fec_d     = 2U;
    bcn->pace_us   = 220U;
    bcn->seq       = seq;
    bcn->crc32     = pi_rx_crc32((const uint8_t *)bcn, offsetof(pi_rx_beacon_t, crc32));
}

static void encode_block_rs(const uint8_t *frame_buf, uint32_t frame_len,
                            uint16_t blk_start, uint16_t blk_len,
                            uint8_t fec_m, bool is_rs4,
                            uint8_t parity_out[PI_RX_FEC_MAX_M][PI_RX_CHUNK_PAYLOAD_MAX]) {
    static uint8_t pad_tail[PI_RX_CHUNK_PAYLOAD_MAX];
    const uint8_t *ptrs[PI_RX_FEC_MAX_K];
    for (uint16_t bi = 0U; bi < blk_len; bi++) {
        size_t off = (size_t)(blk_start + bi) * PI_RX_CHUNK_PAYLOAD_MAX;
        size_t clen = (size_t)frame_len - off;
        if (clen >= PI_RX_CHUNK_PAYLOAD_MAX) {
            ptrs[bi] = frame_buf + off;
        } else {
            memcpy(pad_tail, frame_buf + off, clen);
            memset(pad_tail + clen, 0, PI_RX_CHUNK_PAYLOAD_MAX - clen);
            ptrs[bi] = pad_tail;
        }
    }
    if (is_rs4) {
        uint8_t *p_ptrs[PI_RX_FEC_MAX_M] = { parity_out[0], parity_out[1], parity_out[2], parity_out[3] };
        fec_rs_encode(ptrs, blk_len, fec_m, PI_RX_CHUNK_PAYLOAD_MAX, p_ptrs);
    } else {
        fec_rs2_encode(ptrs, blk_len, PI_RX_CHUNK_PAYLOAD_MAX, parity_out[0], parity_out[1]);
    }
}

static void test_radiotap_and_espnow_v1_v2_extract(void) {
    uint8_t src[6] = { 0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC };
    uint8_t frame[2048];
    uint8_t extracted[PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t got_mac[6];
    int8_t got_rssi = 0;
    size_t got_len = 0U;

    /* 1. ESP-NOW v1 (28B payload + trailing 4B FCS ignored) */
    uint8_t v1_pl[28];
    for (size_t i = 0; i < sizeof(v1_pl); i++) v1_pl[i] = (uint8_t)(0xA0U + i);
    size_t flen = build_monitor_espnow_frame(frame, sizeof(frame), 0xD0U, -48, src, v1_pl, sizeof(v1_pl), true);
    assert(pi_rx_extract_espnow_payload(frame, flen, got_mac, &got_rssi, extracted, sizeof(extracted), &got_len));
    assert(got_len == sizeof(v1_pl));
    assert(got_rssi == -48);
    assert(memcmp(got_mac, src, 6U) == 0);
    assert(memcmp(extracted, v1_pl, sizeof(v1_pl)) == 0);

    /* 2. ESP-NOW v2 full 1470B payload across 6 chained 0xDD elements (0xD0 + 0xE0) */
    uint8_t v2_pl[PI_RX_ESPNOW_MAX_PAYLOAD];
    for (size_t i = 0; i < sizeof(v2_pl); i++) v2_pl[i] = (uint8_t)((i * 37U + 13U) & 0xFFU);
    flen = build_monitor_espnow_frame(frame, sizeof(frame), 0xD0U, -63, src, v2_pl, sizeof(v2_pl), true);
    assert(pi_rx_extract_espnow_payload(frame, flen, got_mac, &got_rssi, extracted, sizeof(extracted), &got_len));
    assert(got_len == sizeof(v2_pl) && got_rssi == -63);
    assert(memcmp(extracted, v2_pl, sizeof(v2_pl)) == 0);

    flen = build_monitor_espnow_frame(frame, sizeof(frame), 0xE0U, -71, src, v2_pl, 512U, false);
    assert(pi_rx_extract_espnow_payload(frame, flen, got_mac, &got_rssi, extracted, sizeof(extracted), &got_len));
    assert(got_len == 512U && got_rssi == -71);
    assert(memcmp(extracted, v2_pl, 512U) == 0);
}

static void test_beacon_and_group_stream_filter(void) {
    pi_rx_beacon_t bcn;
    make_beacon(&bcn, PI_RX_BCAST_BEACON_VER1, 1U, 1U, 42U);

    pi_rx_beacon_t parsed;
    assert(pi_rx_parse_beacon((const uint8_t *)&bcn, sizeof(bcn), &parsed));
    assert(parsed.channel == 13U && parsed.bw == PI_RX_BW_HT20 && parsed.seq == 42U);

    /* v2 authenticated beacon requires full 52B envelope (28B + 24B auth trailer) */
    pi_rx_beacon_t bcn_v2;
    make_beacon(&bcn_v2, PI_RX_BCAST_BEACON_VER2, 1U, 1U, 43U);
    assert(!pi_rx_parse_beacon((const uint8_t *)&bcn_v2, sizeof(bcn_v2), &parsed));
    uint8_t bcn_v2_full[sizeof(pi_rx_beacon_t) + PI_RX_BCAST_AUTH_TRAILER];
    memset(bcn_v2_full, 0xAB, sizeof(bcn_v2_full));
    memcpy(bcn_v2_full, &bcn_v2, sizeof(bcn_v2));
    assert(pi_rx_parse_beacon(bcn_v2_full, sizeof(bcn_v2_full), &parsed));
    assert(parsed.version == PI_RX_BCAST_BEACON_VER2 && parsed.seq == 43U);

    /* Corrupt CRC must fail */
    bcn.crc32 ^= 1U;
    assert(!pi_rx_parse_beacon((const uint8_t *)&bcn, sizeof(bcn), &parsed));

    /* Group tag + stream_id MAC blocking filter via pi_rx_feed_beacon() */
    pi_rx_init(&g_st, 1U, 1U, true);
    uint8_t frame[3000];
    memset(frame, 0x5A, sizeof(frame));
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t good_mac[6]  = { 0x24, 0x6F, 0x28, 0x11, 0x22, 0x33 };
    uint8_t other_mac[6] = { 0x24, 0x6F, 0x28, 0x99, 0x88, 0x77 };
    const pi_rx_frame_slot_t *done = NULL;

    /* Wrong group tag in FVI2.reserved */
    size_t n = make_fvi2_data_pkt(pkt, 1U, frame, sizeof(frame), 0U, 3U, 8U, 2U, 2U);
    assert(!pi_rx_feed_fvi2(&g_st, good_mac, pkt, n, &done));
    assert(g_st.filtered_out == 1U);

    /* Beacon from other_mac with matching group=1 but wrong stream_id=2 blocks other_mac */
    pi_rx_beacon_t wrong_stream;
    make_beacon(&wrong_stream, PI_RX_BCAST_BEACON_VER1, 1U, 2U, 1U);
    assert(!pi_rx_feed_beacon(&g_st, other_mac, (const uint8_t *)&wrong_stream, sizeof(wrong_stream), &parsed));
    assert(g_st.filtered_out == 2U && g_st.beacons_rx == 0U);

    /* Subsequent FVI2 chunks from other_mac (even with group tag 1) are blocked */
    n = make_fvi2_data_pkt(pkt, 1U, frame, sizeof(frame), 0U, 3U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, other_mac, pkt, n, &done));
    assert(g_st.filtered_out == 3U);

    /* Matching beacon from good_mac passes and updates state */
    pi_rx_beacon_t good_bcn;
    make_beacon(&good_bcn, PI_RX_BCAST_BEACON_VER1, 1U, 1U, 5U);
    assert(pi_rx_feed_beacon(&g_st, good_mac, (const uint8_t *)&good_bcn, sizeof(good_bcn), &parsed));
    assert(g_st.beacons_rx == 1U);
}

static void test_div1_udp_wire_roundtrip(void) {
    uint8_t src[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    uint8_t payload[64];
    for (size_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)i;

    uint8_t wire[sizeof(pi_rx_div_hdr_t) + sizeof(payload)];
    size_t wlen = pi_rx_div_encode(wire, sizeof(wire), 3U, 13U, -57, src, 98765U, payload, sizeof(payload));
    assert(wlen == sizeof(wire));

    pi_rx_div_hdr_t dh;
    const uint8_t *pl = NULL;
    size_t plen = 0U;
    assert(pi_rx_div_decode(wire, wlen, &dh, &pl, &plen));
    assert(dh.rx_node_id == 3U && dh.channel == 13U && dh.rssi_dbm == -57);
    assert(dh.rx_ts_ms == 98765U && plen == sizeof(payload));
    assert(memcmp(dh.src_mac, src, 6U) == 0 && memcmp(pl, payload, plen) == 0);

    /* Reject truncated & bad node_id */
    assert(!pi_rx_div_decode(wire, wlen - 1U, &dh, &pl, &plen));
    assert(pi_rx_div_encode(wire, sizeof(wire), PI_RX_MAX_NODES, 13U, -50, src, 0U, payload, sizeof(payload)) == 0U);
}

static void test_single_rx_cauchy_rs4_and_legacy_rs2(void) {
    /* 10-chunk frame with short tail chunk: Block 0 = 8 chunks, Block 1 = 2 chunks */
    const uint32_t frame_len = 9U * PI_RX_CHUNK_PAYLOAD_MAX + 517U;
    static uint8_t orig[10U * PI_RX_CHUNK_PAYLOAD_MAX];
    for (uint32_t i = 0U; i < frame_len; i++) orig[i] = (uint8_t)((i * 29U + 7U) & 0xFFU);

    uint8_t parity0[PI_RX_FEC_MAX_M][PI_RX_CHUNK_PAYLOAD_MAX];
    uint8_t parity1[PI_RX_FEC_MAX_M][PI_RX_CHUNK_PAYLOAD_MAX];
    encode_block_rs(orig, frame_len, 0U, 8U, 4U, true, parity0);
    encode_block_rs(orig, frame_len, 8U, 2U, 4U, true, parity1);

    pi_rx_init(&g_st, 1U, 1U, true);
    uint8_t src[6] = { 0x24, 0x6F, 0x28, 0x01, 0x02, 0x03 };
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    const pi_rx_frame_slot_t *done = NULL;

    /* Drop 4 data chunks in Block 0 ({1,3,5,7}) and 1 tail chunk in Block 1 ({9}) */
    const uint16_t send_data[] = { 0U, 2U, 4U, 6U, 8U };
    for (size_t i = 0; i < sizeof(send_data) / sizeof(send_data[0]); i++) {
        size_t n = make_fvi2_data_pkt(pkt, 50U, orig, frame_len, send_data[i], 10U, 8U, 4U, 1U);
        assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    }
    /* Send all 4 Cauchy parities for Block 0 and p2 for Block 1 */
    for (uint8_t pi = 0U; pi < 4U; pi++) {
        size_t n = make_fvi2_parity_pkt(pkt, 50U, frame_len, 10U, 0U, pi, 8U, 4U, true, 1U, parity0[pi]);
        assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    }
    size_t n = make_fvi2_parity_pkt(pkt, 50U, frame_len, 10U, 1U, 2U, 8U, 4U, true, 1U, parity1[2]);
    assert(pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    assert(done != NULL && done->complete && done->fec_recovered == 5U);
    assert(memcmp(done->buf, orig, frame_len) == 0);
    pi_rx_flush(&g_st);
    assert(g_st.nodes[0].solo_decodable_frames == 1U && g_st.frames_diversity_saved == 0U);

    /* Legacy RS(8,2) recovery (2 erasures) */
    encode_block_rs(orig, 8U * PI_RX_CHUNK_PAYLOAD_MAX, 0U, 8U, 2U, false, parity0);
    pi_rx_init(&g_st, 1U, 1U, true);
    for (uint16_t ci = 0U; ci < 8U; ci++) {
        if (ci == 2U || ci == 6U) continue;
        n = make_fvi2_data_pkt(pkt, 51U, orig, 8U * PI_RX_CHUNK_PAYLOAD_MAX, ci, 8U, 8U, 2U, 1U);
        assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    }
    n = make_fvi2_parity_pkt(pkt, 51U, 8U * PI_RX_CHUNK_PAYLOAD_MAX, 8U, 0U, 0U, 8U, 2U, false, 1U, parity0[0]);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    n = make_fvi2_parity_pkt(pkt, 51U, 8U * PI_RX_CHUNK_PAYLOAD_MAX, 8U, 0U, 1U, 8U, 2U, false, 1U, parity0[1]);
    assert(pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    assert(done != NULL && done->fec_recovered == 2U);
    assert(memcmp(done->buf, orig, 8U * PI_RX_CHUNK_PAYLOAD_MAX) == 0);
}

static void test_macro_diversity_union_merged_rs_and_skew(void) {
    const uint32_t frame_len = 8U * PI_RX_CHUNK_PAYLOAD_MAX;
    static uint8_t orig[8U * PI_RX_CHUNK_PAYLOAD_MAX];
    for (uint32_t i = 0U; i < frame_len; i++) orig[i] = (uint8_t)((i * 19U + 3U) & 0xFFU);

    uint8_t parity[PI_RX_FEC_MAX_M][PI_RX_CHUNK_PAYLOAD_MAX];
    encode_block_rs(orig, frame_len, 0U, 8U, 2U, true, parity);

    pi_rx_init(&g_st, 1U, 1U, true);
    uint8_t src[6] = { 0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC };
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    const pi_rx_frame_slot_t *done = NULL;

    /* Scenario A (Frame 100): Pure fragment union across RX0 & RX1 (neither can decode alone) */
    for (uint16_t ci = 0U; ci < 4U; ci++) {
        size_t n = make_fvi2_data_pkt(pkt, 100U, orig, frame_len, ci, 8U, 8U, 2U, 1U);
        assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -55, src, pkt, n, &done));
    }
    for (uint16_t ci = 4U; ci < 8U; ci++) {
        size_t n = make_fvi2_data_pkt(pkt, 100U, orig, frame_len, ci, 8U, 8U, 2U, 1U);
        bool fin = pi_rx_feed_fvi2_from_node(&g_st, 1U, -62, src, pkt, n, &done);
        assert(fin == (ci == 7U));
    }
    assert(done != NULL && done->frame_id == 100U && done->fec_recovered == 0U);
    assert(memcmp(done->buf, orig, frame_len) == 0);

    /* Scenario B (Frame 101): Merged RS decode across RX0 + RX1 */
    for (uint16_t ci = 0U; ci < 5U; ci++) {
        size_t n = make_fvi2_data_pkt(pkt, 101U, orig, frame_len, ci, 8U, 8U, 2U, 1U);
        assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -56, src, pkt, n, &done));
    }
    size_t n = make_fvi2_parity_pkt(pkt, 101U, frame_len, 8U, 0U, 0U, 8U, 2U, true, 1U, parity[0]);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -56, src, pkt, n, &done));

    /* Inter-RX skew: RX0 starts Frame 102 before RX1 finishes Frame 101 */
    n = make_fvi2_data_pkt(pkt, 102U, orig, frame_len, 0U, 8U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -54, src, pkt, n, &done));
    assert(g_st.frames_diversity_saved == 1U);
    assert(g_st.nodes[0].exclusive_chunks == 4U && g_st.nodes[1].exclusive_chunks == 4U);

    n = make_fvi2_data_pkt(pkt, 101U, orig, frame_len, 5U, 8U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 1U, -61, src, pkt, n, &done));
    n = make_fvi2_parity_pkt(pkt, 101U, frame_len, 8U, 0U, 1U, 8U, 2U, true, 1U, parity[1]);
    assert(pi_rx_feed_fvi2_from_node(&g_st, 1U, -61, src, pkt, n, &done));
    assert(done != NULL && done->frame_id == 101U && done->fec_recovered == 2U);
    assert(memcmp(done->buf, orig, frame_len) == 0);
    assert(g_st.nodes[1].fec_triggered == 2U);

    /* Scenario C (Frame 102): Both RX0 and RX1 receive ALL chunks */
    for (uint16_t ci = 1U; ci < 8U; ci++) {
        n = make_fvi2_data_pkt(pkt, 102U, orig, frame_len, ci, 8U, 8U, 2U, 1U);
        bool fin = pi_rx_feed_fvi2_from_node(&g_st, 0U, -54, src, pkt, n, &done);
        assert(fin == (ci == 7U));
    }
    for (uint16_t ci = 0U; ci < 8U; ci++) {
        n = make_fvi2_data_pkt(pkt, 102U, orig, frame_len, ci, 8U, 8U, 2U, 1U);
        assert(!pi_rx_feed_fvi2_from_node(&g_st, 1U, -60, src, pkt, n, &done));
    }

    /* Scenario D: Single isolated late packet older than 2-frame window is rejected */
    n = make_fvi2_data_pkt(pkt, 99U, orig, frame_len, 0U, 8U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 2U, -70, src, pkt, n, &done));
    assert(g_st.late_packets == 1U && g_st.stream_resyncs == 0U);

    /* Scenario E: Frame 103 missing chunks 1..3 (loss_run=3), flushed incomplete */
    n = make_fvi2_data_pkt(pkt, 103U, orig, frame_len, 0U, 8U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -55, src, pkt, n, &done));
    n = make_fvi2_data_pkt(pkt, 103U, orig, frame_len, 4U, 8U, 8U, 2U, 1U);
    assert(!pi_rx_feed_fvi2_from_node(&g_st, 0U, -55, src, pkt, n, &done));

    pi_rx_flush(&g_st);

    assert(g_st.frames_ok == 3U);
    assert(g_st.frames_drop == 1U);
    assert(g_st.frames_diversity_saved == 2U);
    assert(g_st.nodes[0].solo_decodable_frames == 1U);
    assert(g_st.nodes[1].solo_decodable_frames == 1U);
    assert(g_st.nodes[1].data_dup == 8U && g_st.chunks_dup == 8U);
    assert(g_st.fec_recovered == 2U);
    assert(g_st.max_loss_run >= 3U);
}

static void test_ooo_completion_monotonic_gate_and_tx_reboot_resync(void) {
    const uint32_t frame_len = 2U * PI_RX_CHUNK_PAYLOAD_MAX;
    static uint8_t orig[2U * PI_RX_CHUNK_PAYLOAD_MAX];
    for (uint32_t i = 0U; i < frame_len; i++) orig[i] = (uint8_t)((i * 13U + 5U) & 0xFFU);

    pi_rx_init(&g_st, 1U, 1U, true);
    uint8_t src[6] = { 0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC };
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    const pi_rx_frame_slot_t *done = NULL;

    /* 1. Frame 1000 starts (chunk 0), then Frame 1001 completes FIRST */
    size_t n = make_fvi2_data_pkt(pkt, 1000U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));

    n = make_fvi2_data_pkt(pkt, 1001U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    n = make_fvi2_data_pkt(pkt, 1001U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(pi_rx_feed_fvi2(&g_st, src, pkt, n, &done) && done->frame_id == 1001U);
    assert(pi_rx_accept_output_frame(&g_st, done->frame_id));
    assert(g_st.frames_stale_dropped == 0U);

    /* Now late chunk 1 of Frame 1000 completes Frame 1000 out-of-order -> MUST be dropped by gate */
    n = make_fvi2_data_pkt(pkt, 1000U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(pi_rx_feed_fvi2(&g_st, src, pkt, n, &done) && done->frame_id == 1000U);
    assert(!pi_rx_accept_output_frame(&g_st, done->frame_id));
    assert(g_st.frames_stale_dropped == 1U);

    /* 2. TX reboot resets frame_id from 1001 back to 1: clustered packets trigger auto-resync */
    /* First 3 packets (frames 1..2) are counted late while streak builds; 4th triggers resync */
    n = make_fvi2_data_pkt(pkt, 1U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    n = make_fvi2_data_pkt(pkt, 1U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    n = make_fvi2_data_pkt(pkt, 2U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    assert(g_st.stream_resyncs == 0U);

    n = make_fvi2_data_pkt(pkt, 2U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    assert(g_st.stream_resyncs == 1U && g_st.newest_frame_id == 2U);

    /* Frame 3 now completes normally and passes monotonic output gate! */
    n = make_fvi2_data_pkt(pkt, 3U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, src, pkt, n, &done));
    n = make_fvi2_data_pkt(pkt, 3U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(pi_rx_feed_fvi2(&g_st, src, pkt, n, &done) && done->frame_id == 3U);
    assert(pi_rx_accept_output_frame(&g_st, done->frame_id));
}

static void test_malformed_fvi2_and_slot_metadata_consistency(void) {
    const uint32_t frame_len = 2U * PI_RX_CHUNK_PAYLOAD_MAX;
    static uint8_t orig[2U * PI_RX_CHUNK_PAYLOAD_MAX];
    memset(orig, 0x33, sizeof(orig));

    pi_rx_init(&g_st, 0U, 0U, false);
    uint8_t mac_a[6] = { 0x24, 0x6F, 0x28, 0x01, 0x01, 0x01 };
    uint8_t mac_b[6] = { 0x24, 0x6F, 0x28, 0x02, 0x02, 0x02 };
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    const pi_rx_frame_slot_t *done = NULL;

    /* 1. Inconsistent total_chunks vs frame_len rejected */
    size_t n = make_fvi2_data_pkt(pkt, 10U, orig, frame_len, 0U, 5U /* wrong */, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, mac_a, pkt, n, &done));
    assert(g_st.malformed_packets == 1U);

    /* 2. Truncated non-final chunk rejected */
    n = make_fvi2_data_pkt(pkt, 10U, orig, frame_len, 0U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, mac_a, pkt, n - 10U, &done));
    assert(g_st.malformed_packets == 2U);

    /* 3. Valid chunk 0 opens slot 10 for mac_a, frame_len=2892, group_tag=1 */
    assert(!pi_rx_feed_fvi2(&g_st, mac_a, pkt, n, &done));

    /* 4. Conflicting chunk 1 from different TX MAC (mac_b) MUST NOT merge into slot 10 */
    size_t n1 = make_fvi2_data_pkt(pkt, 10U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(!pi_rx_feed_fvi2(&g_st, mac_b, pkt, n1, &done));
    assert(g_st.malformed_packets == 3U);

    /* 5. Conflicting group_tag or frame_len on same frame_id rejected */
    size_t n_bad_grp = make_fvi2_data_pkt(pkt, 10U, orig, frame_len, 1U, 2U, 0U, 0U, 2U);
    assert(!pi_rx_feed_fvi2(&g_st, mac_a, pkt, n_bad_grp, &done));
    assert(g_st.malformed_packets == 4U);

    /* 6. Genuine matching chunk 1 from mac_a completes Frame 10 cleanly */
    n1 = make_fvi2_data_pkt(pkt, 10U, orig, frame_len, 1U, 2U, 0U, 0U, 1U);
    assert(pi_rx_feed_fvi2(&g_st, mac_a, pkt, n1, &done) && done->frame_id == 10U);
}

static void test_rf_loss_tracker_for_forward_only_nodes(void) {
    const uint32_t frame_len = 4U * PI_RX_CHUNK_PAYLOAD_MAX;
    static uint8_t orig[4U * PI_RX_CHUNK_PAYLOAD_MAX];
    memset(orig, 0x77, sizeof(orig));
    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];

    pi_rx_rf_loss_tracker_t tr;
    pi_rx_rf_loss_init(&tr);
    assert(pi_rx_rf_loss_get_x10(&tr) == 0U);

    /* Frame 1: receive 3 of 4 chunks (25% loss), plus duplicate chunk 0 ignored */
    for (uint16_t ci = 0U; ci < 3U; ci++) {
        size_t n = make_fvi2_data_pkt(pkt, 1U, orig, frame_len, ci, 4U, 0U, 0U, 1U);
        pi_rx_rf_loss_observe(&tr, pkt, n, 1U, true);
    }
    size_t ndup = make_fvi2_data_pkt(pkt, 1U, orig, frame_len, 0U, 4U, 0U, 0U, 1U);
    pi_rx_rf_loss_observe(&tr, pkt, ndup, 1U, true);

    /* Frame 2 starts -> commits Frame 1 (1/4 = 25.0% -> 250 x10) */
    size_t n2 = make_fvi2_data_pkt(pkt, 2U, orig, frame_len, 0U, 4U, 0U, 0U, 1U);
    pi_rx_rf_loss_observe(&tr, pkt, n2, 1U, true);
    assert(pi_rx_rf_loss_get_x10(&tr) == 250U);

    /* Frame 2 gets all 4 chunks, Frame 3 commits Frame 2 -> 1/8 = 12.5% -> 125 x10 */
    for (uint16_t ci = 1U; ci < 4U; ci++) {
        size_t n = make_fvi2_data_pkt(pkt, 2U, orig, frame_len, ci, 4U, 0U, 0U, 1U);
        pi_rx_rf_loss_observe(&tr, pkt, n, 1U, true);
    }
    size_t n3 = make_fvi2_data_pkt(pkt, 3U, orig, frame_len, 0U, 4U, 0U, 0U, 1U);
    pi_rx_rf_loss_observe(&tr, pkt, n3, 1U, true);
    assert(pi_rx_rf_loss_get_x10(&tr) == 125U);
}

int main(void) {
    test_radiotap_and_espnow_v1_v2_extract();
    test_beacon_and_group_stream_filter();
    test_div1_udp_wire_roundtrip();
    test_single_rx_cauchy_rs4_and_legacy_rs2();
    test_macro_diversity_union_merged_rs_and_skew();
    test_ooo_completion_monotonic_gate_and_tx_reboot_resync();
    test_malformed_fvi2_and_slot_metadata_consistency();
    test_rf_loss_tracker_for_forward_only_nodes();
    printf("ALL PI_RX CORE & MACRO-DIVERSITY TESTS PASSED\n");
    return 0;
}
