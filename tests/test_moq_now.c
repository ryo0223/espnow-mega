// SPDX-License-Identifier: Apache-2.0
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "moq_now.h"

typedef struct {
    uint32_t count;
    uint8_t  last_track;
    uint32_t last_group;
    uint16_t last_obj;
    size_t   last_len;
    uint16_t last_fec_recov;
    uint8_t  last_copy[32768];
} test_rx_rec_t;

static void on_rx_obj(void *ctx, const moq_now_rx_obj_t *obj) {
    test_rx_rec_t *r = (test_rx_rec_t *)ctx;
    r->count++;
    r->last_track     = obj->track_id;
    r->last_group     = obj->group_id;
    r->last_obj       = obj->object_id;
    r->last_len       = obj->len;
    r->last_fec_recov = obj->fec_recovered;
    if (obj->len <= sizeof(r->last_copy) && obj->data) {
        memcpy(r->last_copy, obj->data, obj->len);
    }
}

typedef struct {
    uint32_t completed_cnt;
    uint32_t dropped_cnt;
    uint8_t  last_track;
    uint32_t last_group;
} test_tx_rel_t;

static void on_tx_release(void *ctx, uint8_t track_id, uint32_t group_id,
                          uint16_t object_id, bool completed) {
    (void)object_id;
    test_tx_rel_t *r = (test_tx_rel_t *)ctx;
    if (completed) r->completed_cnt++;
    else           r->dropped_cnt++;
    r->last_track = track_id;
    r->last_group = group_id;
}

static void fill_pattern(uint8_t *buf, size_t len, uint8_t seed) {
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)((i * 37U + seed * 13U) ^ (i >> 3));
    }
}

static void test_moq_now_header_and_catalog(void) {
    assert(sizeof(moq_now_hdr_t) == 28U);
    assert(MOQ_NOW_HDR_LEN + MOQ_NOW_MAX_PAYLOAD == MOQ_NOW_MAX_PKT_LEN);
    assert(MOQ_NOW_MAX_PKT_LEN == 1470U);

    moq_now_catalog_t cat;
    memset(&cat, 0, sizeof(cat));
    cat.catalog_ver = 3;
    cat.primary_ch  = 13;
    cat.second_ch   = 2; /* BELOW */
    cat.bw_ht40     = 1;
    cat.rung        = 11;
    cat.num_tracks  = 3;

    cat.tracks[0].track_id         = MOQ_TRACK_TELEMETRY;
    cat.tracks[0].codec_type       = MOQ_CODEC_TELEMETRY;
    cat.tracks[0].default_priority = MOQ_PRIO_TELEMETRY;
    cat.tracks[0].default_fec_k    = 1;
    cat.tracks[0].default_fec_m    = 1;
    cat.tracks[0].default_fec_d    = 1;
    cat.tracks[0].latest_group_id  = 42;

    cat.tracks[1].track_id         = MOQ_TRACK_VIDEO;
    cat.tracks[1].codec_type       = MOQ_CODEC_MJPEG;
    cat.tracks[1].default_priority = MOQ_PRIO_VIDEO_KEY;
    cat.tracks[1].default_fec_k    = 8;
    cat.tracks[1].default_fec_m    = 2;
    cat.tracks[1].default_fec_d    = 2;
    cat.tracks[1].width            = 1280;
    cat.tracks[1].height           = 720;
    cat.tracks[1].fps_x10          = 300;
    cat.tracks[1].latest_group_id  = 1000;

    cat.tracks[2].track_id         = MOQ_TRACK_STILL;
    cat.tracks[2].codec_type       = MOQ_CODEC_STILL_JPG;
    cat.tracks[2].default_priority = MOQ_PRIO_STILL;

    uint8_t wire[256];
    size_t wlen = moq_now_catalog_encode(&cat, wire, sizeof(wire));
    assert(wlen > 0U && wlen <= MOQ_NOW_MAX_PAYLOAD);

    moq_now_catalog_t dec;
    assert(moq_now_catalog_decode(wire, wlen, &dec));
    assert(dec.catalog_ver == 3);
    assert(dec.primary_ch == 13);
    assert(dec.bw_ht40 == 1);
    assert(dec.num_tracks == 3);
    assert(dec.tracks[1].width == 1280 && dec.tracks[1].height == 720);
    assert(dec.tracks[1].latest_group_id == 1000);

    /* Corrupt magic must fail decode */
    wire[0] ^= 0xFF;
    assert(!moq_now_catalog_decode(wire, wlen, &dec));

    /* Test Track 0 Catalog carousel with 1-packet loss (RS(1,1)) */
    moq_now_tx_t *tx = calloc(1, sizeof(*tx));
    moq_now_rx_t *rx = calloc(1, sizeof(*rx));
    test_rx_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    moq_now_tx_init(tx, NULL, NULL);
    moq_now_rx_init(rx, on_rx_obj, &rec);

    assert(moq_now_tx_maybe_enqueue_catalog(tx, &cat, 1000U, 250U, 1U));
    /* Within interval: must not re-enqueue */
    assert(!moq_now_tx_maybe_enqueue_catalog(tx, &cat, 1100U, 250U, 1U));
    assert(tx->stats.catalog_sent == 1U);

    uint8_t pkt[MOQ_NOW_MAX_PKT_LEN];
    uint8_t prio = 255;
    size_t p0 = moq_now_tx_next_pkt(tx, 1000U, pkt, sizeof(pkt), &prio);
    assert(p0 > MOQ_NOW_HDR_LEN && prio == MOQ_PRIO_CATALOG);
    /* Drop p0 (data), deliver only p1 (RS(1,1) parity) -> must recover Catalog! */
    size_t p1 = moq_now_tx_next_pkt(tx, 1000U, pkt, sizeof(pkt), &prio);
    assert(p1 > MOQ_NOW_HDR_LEN);
    assert(moq_now_rx_on_pkt(rx, pkt, p1));
    assert(rx->has_catalog);
    assert(rx->catalog.catalog_ver == 3);
    assert(rx->catalog.primary_ch == 13);
    assert(rx->stats.catalog_updates == 1U);
    assert(rx->stats.fec_recovered == 1U);

    free(tx);
    free(rx);
}

static void test_moq_now_priority_preemption_and_ttl(void) {
    moq_now_tx_t *tx = calloc(1, sizeof(*tx));
    moq_now_rx_t *rx = calloc(1, sizeof(*rx));
    test_tx_rel_t trel;
    test_rx_rec_t rrec;
    memset(&trel, 0, sizeof(trel));
    memset(&rrec, 0, sizeof(rrec));
    moq_now_tx_init(tx, on_tx_release, &trel);
    moq_now_rx_init(rx, on_rx_obj, &rrec);

    static uint8_t vid_tx[21400];
    static uint8_t vid_rx[32768];
    static uint8_t vid_par[8 * 4 * MOQ_NOW_MAX_PAYLOAD];
    static uint8_t tlm_tx[64];
    static uint8_t tlm_rx[256];
    fill_pattern(vid_tx, sizeof(vid_tx), 1);
    fill_pattern(tlm_tx, sizeof(tlm_tx), 7);

    assert(moq_now_rx_bind_track(rx, MOQ_TRACK_VIDEO, vid_rx, sizeof(vid_rx),
                                 vid_par, sizeof(vid_par), false));
    assert(moq_now_rx_bind_track(rx, MOQ_TRACK_TELEMETRY, tlm_rx, sizeof(tlm_rx),
                                 NULL, 0, false));

    moq_now_obj_desc_t vdesc = {
        .track_id = MOQ_TRACK_VIDEO,
        .group_id = 10,
        .object_id = 0,
        .priority = MOQ_PRIO_VIDEO_DELTA,
        .ttl_10ms = 10, /* 100 ms */
        .flags = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP,
        .fec_k = 8,
        .fec_m = 2,
        .fec_d = 2,
        .data = vid_tx,
        .len = sizeof(vid_tx),
        .replace_older_on_track = true,
    };
    assert(moq_now_tx_enqueue(tx, &vdesc, 5000U));

    /* Emit 3 video packets */
    uint8_t pkt[MOQ_NOW_MAX_PKT_LEN];
    uint8_t prio = 255;
    for (int i = 0; i < 3; i++) {
        size_t plen = moq_now_tx_next_pkt(tx, 5005U, pkt, sizeof(pkt), &prio);
        assert(plen > MOQ_NOW_HDR_LEN && prio == MOQ_PRIO_VIDEO_DELTA);
        assert(moq_now_rx_on_pkt(rx, pkt, plen));
    }

    /* Mid-frame, enqueue high-priority Telemetry -> must preempt Video immediately! */
    moq_now_obj_desc_t tdesc = {
        .track_id = MOQ_TRACK_TELEMETRY,
        .group_id = 1,
        .object_id = 0,
        .priority = MOQ_PRIO_TELEMETRY,
        .ttl_10ms = 5,
        .flags = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP,
        .fec_k = 0,
        .fec_m = 0,
        .fec_d = 1,
        .data = tlm_tx,
        .len = sizeof(tlm_tx),
        .replace_older_on_track = true,
    };
    assert(moq_now_tx_enqueue(tx, &tdesc, 5006U));

    size_t plen = moq_now_tx_next_pkt(tx, 5006U, pkt, sizeof(pkt), &prio);
    assert(plen == MOQ_NOW_HDR_LEN + sizeof(tlm_tx));
    assert(prio == MOQ_PRIO_TELEMETRY);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    assert(rrec.count == 1U && rrec.last_track == MOQ_TRACK_TELEMETRY);
    assert(rrec.last_len == sizeof(tlm_tx) && memcmp(rrec.last_copy, tlm_tx, sizeof(tlm_tx)) == 0);

    /* Resume Video to completion */
    while ((plen = moq_now_tx_next_pkt(tx, 5010U, pkt, sizeof(pkt), &prio)) > 0U) {
        assert(prio == MOQ_PRIO_VIDEO_DELTA);
        assert(moq_now_rx_on_pkt(rx, pkt, plen));
    }
    assert(rrec.count == 2U && rrec.last_track == MOQ_TRACK_VIDEO);
    assert(rrec.last_len == sizeof(vid_tx));
    assert(memcmp(rrec.last_copy, vid_tx, sizeof(vid_tx)) == 0);
    assert(trel.completed_cnt == 2U && trel.dropped_cnt == 0U);

    /* TTL expiry test: enqueue with ttl=50ms, advance 60ms -> must expire without sending */
    vdesc.group_id = 11;
    vdesc.ttl_10ms = 5;
    assert(moq_now_tx_enqueue(tx, &vdesc, 6000U));
    assert(moq_now_tx_next_pkt(tx, 6060U, pkt, sizeof(pkt), &prio) == 0U);
    assert(tx->stats.objs_expired == 1U);
    assert(trel.dropped_cnt == 1U);

    /* Replace-older-on-track test */
    vdesc.group_id = 12;
    assert(moq_now_tx_enqueue(tx, &vdesc, 7000U));
    vdesc.group_id = 13;
    assert(moq_now_tx_enqueue(tx, &vdesc, 7010U));
    assert(tx->stats.objs_dropped_replaced == 1U);
    assert(moq_now_tx_pending_count(tx) == 1U);

    free(tx);
    free(rx);
}

static void test_moq_now_rs4_interleave_burst_and_tail(void) {
    moq_now_tx_t *tx = calloc(1, sizeof(*tx));
    moq_now_rx_t *rx = calloc(1, sizeof(*rx));
    test_rx_rec_t rrec;
    memset(&rrec, 0, sizeof(rrec));
    moq_now_tx_init(tx, NULL, NULL);
    moq_now_rx_init(rx, on_rx_obj, &rrec);

    /* 22,000B = 16 fragments (2 full blocks of K=8), M=4, D=2 -> survives 8-pkt burst! */
    static uint8_t frame_tx[22000];
    static uint8_t frame_rx[32768];
    static uint8_t frame_par[4 * 4 * MOQ_NOW_MAX_PAYLOAD];
    fill_pattern(frame_tx, sizeof(frame_tx), 99);

    assert(moq_now_rx_bind_track(rx, MOQ_TRACK_VIDEO, frame_rx, sizeof(frame_rx),
                                 frame_par, sizeof(frame_par), false));

    moq_now_obj_desc_t desc = {
        .track_id = MOQ_TRACK_VIDEO,
        .group_id = 500,
        .object_id = 0,
        .priority = MOQ_PRIO_VIDEO_KEY,
        .ttl_10ms = 20,
        .flags = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP,
        .fec_k = 8,
        .fec_m = 4,
        .fec_d = 2,
        .data = frame_tx,
        .len = sizeof(frame_tx),
    };
    assert(moq_now_tx_enqueue(tx, &desc, 1000U));

    uint8_t pkt[MOQ_NOW_MAX_PKT_LEN];
    size_t plen;
    int idx = 0;
    while ((plen = moq_now_tx_next_pkt(tx, 1000U, pkt, sizeof(pkt), NULL)) > 0U) {
        /* Drop 8 consecutive packets [4..11] (4 from block 0 + 4 from block 1) */
        if (idx >= 4 && idx < 12) {
            idx++;
            continue;
        }
        assert(moq_now_rx_on_pkt(rx, pkt, plen));
        idx++;
    }
    assert(idx == 24); /* 16 data + 8 parity */
    assert(rrec.count == 1U);
    assert(rrec.last_len == sizeof(frame_tx));
    assert(rrec.last_fec_recov == 8U);
    assert(memcmp(rrec.last_copy, frame_tx, sizeof(frame_tx)) == 0);

    /* Short tail fragment recovery test: 2000B = frag0(1442B) + frag1(558B), RS(2,1) */
    static uint8_t tail_tx[2000];
    fill_pattern(tail_tx, sizeof(tail_tx), 55);
    desc.group_id = 501;
    desc.fec_k    = 2;
    desc.fec_m    = 1;
    desc.fec_d    = 1;
    desc.data     = tail_tx;
    desc.len      = sizeof(tail_tx);
    assert(moq_now_tx_enqueue(tx, &desc, 2000U));

    idx = 0;
    while ((plen = moq_now_tx_next_pkt(tx, 2000U, pkt, sizeof(pkt), NULL)) > 0U) {
        if (idx == 1) { /* Drop short tail fragment */
            idx++;
            continue;
        }
        assert(moq_now_rx_on_pkt(rx, pkt, plen));
        idx++;
    }
    assert(rrec.count == 2U);
    assert(rrec.last_len == sizeof(tail_tx));
    assert(rrec.last_fec_recov == 1U);
    assert(memcmp(rrec.last_copy, tail_tx, sizeof(tail_tx)) == 0);

    free(tx);
    free(rx);
}

static void test_moq_now_late_join_key_sync_and_pacing(void) {
    moq_now_tx_t *tx = calloc(1, sizeof(*tx));
    moq_now_rx_t *rx = calloc(1, sizeof(*rx));
    test_rx_rec_t rrec;
    memset(&rrec, 0, sizeof(rrec));
    moq_now_tx_init(tx, NULL, NULL);
    moq_now_rx_init(rx, on_rx_obj, &rrec);

    static uint8_t p_frame[500];
    static uint8_t i_frame[800];
    static uint8_t rx_buf[2048];
    fill_pattern(p_frame, sizeof(p_frame), 11);
    fill_pattern(i_frame, sizeof(i_frame), 22);

    /* Bind H.264-style track with require_key_sync=true */
    assert(moq_now_rx_bind_track(rx, MOQ_TRACK_VIDEO, rx_buf, sizeof(rx_buf),
                                 NULL, 0, true));

    /* Late-joining RX receives P-frame first (no KEY_OBJ) -> must ignore */
    moq_now_obj_desc_t pdesc = {
        .track_id = MOQ_TRACK_VIDEO,
        .group_id = 10,
        .object_id = 1,
        .priority = MOQ_PRIO_VIDEO_DELTA,
        .flags = 0,
        .data = p_frame,
        .len = sizeof(p_frame),
    };
    assert(moq_now_tx_enqueue(tx, &pdesc, 100U));
    uint8_t pkt[MOQ_NOW_MAX_PKT_LEN];
    size_t plen = moq_now_tx_next_pkt(tx, 100U, pkt, sizeof(pkt), NULL);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    assert(rrec.count == 0U && rx->stats.pkts_stale == 1U);

    /* Next GOP I-frame arrives (MOQ_FLAG_KEY_OBJ) -> syncs and delivers */
    moq_now_obj_desc_t idesc = {
        .track_id = MOQ_TRACK_VIDEO,
        .group_id = 11,
        .object_id = 0,
        .priority = MOQ_PRIO_VIDEO_KEY,
        .flags = MOQ_FLAG_KEY_OBJ,
        .data = i_frame,
        .len = sizeof(i_frame),
    };
    assert(moq_now_tx_enqueue(tx, &idesc, 133U));
    plen = moq_now_tx_next_pkt(tx, 133U, pkt, sizeof(pkt), NULL);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    assert(rrec.count == 1U && rrec.last_group == 11U && rrec.last_obj == 0U);

    /* Subsequent P-frame in GOP 11 now delivers cleanly */
    pdesc.group_id  = 11;
    pdesc.object_id = 1;
    assert(moq_now_tx_enqueue(tx, &pdesc, 166U));
    plen = moq_now_tx_next_pkt(tx, 166U, pkt, sizeof(pkt), NULL);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    assert(rrec.count == 2U && rrec.last_group == 11U && rrec.last_obj == 1U);

    /* Pacing check: Telemetry/Catalog gets halved broadcast pacing delay */
    uint32_t vid_us = moq_now_tx_pacing_us(MOQ_PRIO_VIDEO_DELTA, 10, 0.5f, 220U, 200U);
    uint32_t tlm_us = moq_now_tx_pacing_us(MOQ_PRIO_TELEMETRY,   10, 0.5f, 220U, 200U);
    assert(vid_us == 220U);
    assert(tlm_us == 110U);
    uint32_t high_per_us = moq_now_tx_pacing_us(MOQ_PRIO_VIDEO_DELTA, 10, 10.0f, 220U, 200U);
    assert(high_per_us == 330U);

    free(tx);
    free(rx);
}

static void test_moq_now_cancel_and_frag_stats(void) {
    moq_now_tx_t *tx = calloc(1, sizeof(*tx));
    moq_now_rx_t *rx = calloc(1, sizeof(*rx));
    test_tx_rel_t trel;
    test_rx_rec_t rrec;
    memset(&trel, 0, sizeof(trel));
    memset(&rrec, 0, sizeof(rrec));
    moq_now_tx_init(tx, on_tx_release, &trel);
    moq_now_rx_init(rx, on_rx_obj, &rrec);

    static uint8_t tx_buf[3000];
    static uint8_t rx_buf[4096];
    static uint8_t par_buf[2 * 2 * MOQ_NOW_MAX_PAYLOAD];
    fill_pattern(tx_buf, sizeof(tx_buf), 5);
    assert(moq_now_rx_bind_track(rx, MOQ_TRACK_VIDEO, rx_buf, sizeof(rx_buf),
                                 par_buf, sizeof(par_buf), false));

    moq_now_obj_desc_t desc = {
        .track_id = MOQ_TRACK_VIDEO,
        .group_id = 1,
        .object_id = 0,
        .priority = MOQ_PRIO_VIDEO_KEY,
        .ttl_10ms = 20,
        .flags = MOQ_FLAG_KEY_OBJ | MOQ_FLAG_END_OF_GROUP,
        .fec_k = 8,
        .fec_m = 2,
        .fec_d = 1,
        .data = tx_buf,
        .len = sizeof(tx_buf),
    };
    assert(moq_now_tx_enqueue(tx, &desc, 1000U));
    uint8_t pkt[MOQ_NOW_MAX_PKT_LEN];
    uint8_t prio = 255;
    size_t plen = moq_now_tx_next_pkt(tx, 1000U, pkt, sizeof(pkt), &prio);
    assert(plen > MOQ_NOW_HDR_LEN && prio == MOQ_PRIO_VIDEO_KEY);
    assert(moq_now_tx_pending_count(tx) == 1U);
    moq_now_tx_cancel(tx);
    assert(moq_now_tx_pending_count(tx) == 0U);
    assert(trel.dropped_cnt == 1U && trel.completed_cnt == 0U);

    /* Complete object with 1 lost data fragment recovered by FEC: 3 data + 2 parity packets */
    desc.group_id = 2;
    desc.fec_k = 2;
    desc.fec_m = 1;
    assert(moq_now_tx_enqueue(tx, &desc, 2000U));
    uint8_t pkts[8][MOQ_NOW_MAX_PKT_LEN];
    size_t lens[8];
    int n = 0;
    while (n < 8) {
        size_t l = moq_now_tx_next_pkt(tx, 2000U, pkts[n], MOQ_NOW_MAX_PKT_LEN, &prio);
        if (l == 0U) break;
        lens[n++] = l;
    }
    assert(n == 5);
    for (int i = 0; i < n; i++) {
        moq_now_hdr_t h;
        memcpy(&h, pkts[i], sizeof(h));
        bool parity = (h.ver_flags & MOQ_FLAG_PARITY) != 0U;
        if (!parity && h.frag_idx == 1U) continue;
        assert(moq_now_rx_on_pkt(rx, pkts[i], lens[i]));
    }
    assert(rrec.count == 1U && rrec.last_len == sizeof(tx_buf));
    assert(memcmp(rrec.last_copy, tx_buf, sizeof(tx_buf)) == 0);
    assert(rx->stats.data_frags_ok == 2U);
    assert(rx->stats.data_frags_lost == 1U);
    assert(rx->stats.fec_recovered == 1U);

    /* Incomplete object superseded by next object accounts missing frags */
    desc.group_id = 3;
    desc.fec_k = 0;
    desc.fec_m = 0;
    assert(moq_now_tx_enqueue(tx, &desc, 3000U));
    plen = moq_now_tx_next_pkt(tx, 3000U, pkt, sizeof(pkt), &prio);
    assert(plen > MOQ_NOW_HDR_LEN);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    desc.group_id = 4;
    desc.len = 100;
    assert(moq_now_tx_enqueue(tx, &desc, 3100U));
    plen = moq_now_tx_next_pkt(tx, 3100U, pkt, sizeof(pkt), &prio);
    assert(plen > MOQ_NOW_HDR_LEN);
    assert(moq_now_rx_on_pkt(rx, pkt, plen));
    assert(rrec.count == 2U);
    assert(rx->stats.objs_incomplete == 1U);
    assert(rx->stats.data_frags_ok == 4U);
    assert(rx->stats.data_frags_lost == 3U);

    free(tx);
    free(rx);
}

void test_moq_now_all(void) {
    test_moq_now_header_and_catalog();
    test_moq_now_priority_preemption_and_ttl();
    test_moq_now_rs4_interleave_burst_and_tail();
    test_moq_now_late_join_key_sync_and_pacing();
    test_moq_now_cancel_and_frag_stats();
}
