// SPDX-License-Identifier: Apache-2.0
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "fec_rs2.h"
#include "latency_stats.h"
#include "rate_ctrl.h"
#include "tx_probe_acct.h"
#include "vid_adapt.h"
#include "vid_pacing.h"

static void test_fec_rs2_block(size_t k, size_t len) {
    uint8_t orig[FEC_RS2_MAX_K][256];
    uint8_t work[FEC_RS2_MAX_K][256];
    const uint8_t *enc_ptrs[FEC_RS2_MAX_K];
    uint8_t *dec_ptrs[FEC_RS2_MAX_K];
    bool present[FEC_RS2_MAX_K];
    uint8_t p0[256];
    uint8_t p1[256];

    assert(k >= 1 && k <= FEC_RS2_MAX_K);
    assert(len > 0 && len <= sizeof(orig[0]));

    for (size_t i = 0; i < k; i++) {
        for (size_t j = 0; j < len; j++) {
            orig[i][j] = (uint8_t)((i * 37U + j * 13U + 0x5AU) & 0xFFU);
        }
        enc_ptrs[i] = orig[i];
        dec_ptrs[i] = work[i];
    }

    fec_rs2_encode(enc_ptrs, k, len, p0, p1);

    /* Case 1: no losses */
    memcpy(work, orig, sizeof(work));
    for (size_t i = 0; i < k; i++) present[i] = true;
    assert(fec_rs2_decode(dec_ptrs, present, k, len, p0, p1) == 0);

    /* Case 2: any 1 missing with P0 only (P1 == NULL) */
    for (size_t a = 0; a < k; a++) {
        memcpy(work, orig, sizeof(work));
        for (size_t i = 0; i < k; i++) present[i] = true;
        memset(work[a], 0x00, len);
        present[a] = false;
        assert(fec_rs2_decode(dec_ptrs, present, k, len, p0, NULL) == 1);
        assert(present[a]);
        assert(memcmp(work[a], orig[a], len) == 0);
    }

    /* Case 3: any 1 missing with P1 only (P0 == NULL) */
    for (size_t a = 0; a < k; a++) {
        memcpy(work, orig, sizeof(work));
        for (size_t i = 0; i < k; i++) present[i] = true;
        memset(work[a], 0xFF, len);
        present[a] = false;
        assert(fec_rs2_decode(dec_ptrs, present, k, len, NULL, p1) == 1);
        assert(present[a]);
        assert(memcmp(work[a], orig[a], len) == 0);
    }

    /* Case 4: any 2 missing with P0 + P1 */
    for (size_t a = 0; a < k; a++) {
        for (size_t b = a + 1; b < k; b++) {
            memcpy(work, orig, sizeof(work));
            for (size_t i = 0; i < k; i++) present[i] = true;
            memset(work[a], 0x00, len);
            memset(work[b], 0xAA, len);
            present[a] = false;
            present[b] = false;
            assert(fec_rs2_decode(dec_ptrs, present, k, len, p0, p1) == 2);
            assert(present[a] && present[b]);
            assert(memcmp(work[a], orig[a], len) == 0);
            assert(memcmp(work[b], orig[b], len) == 0);
        }
    }

    /* Case 5: missing parity (NULL) cannot recover 1 loss with both NULL, or 2 losses with 1 parity */
    memcpy(work, orig, sizeof(work));
    for (size_t i = 0; i < k; i++) present[i] = true;
    present[0] = false;
    assert(fec_rs2_decode(dec_ptrs, present, k, len, NULL, NULL) == -1);
    if (k >= 2) {
        present[1] = false;
        assert(fec_rs2_decode(dec_ptrs, present, k, len, p0, NULL) == -1);
        assert(fec_rs2_decode(dec_ptrs, present, k, len, NULL, p1) == -1);
    }

    /* Case 6: 3 missing is unrecoverable */
    if (k >= 3) {
        memcpy(work, orig, sizeof(work));
        for (size_t i = 0; i < k; i++) present[i] = true;
        present[0] = present[1] = present[2] = false;
        assert(fec_rs2_decode(dec_ptrs, present, k, len, p0, p1) == -1);
    }
}

static void test_fec_rs2_boundaries(void) {
    uint8_t dummy[FEC_RS2_MAX_K][32];
    const uint8_t *enc_ptrs[FEC_RS2_MAX_K];
    uint8_t *dec_ptrs[FEC_RS2_MAX_K];
    bool present[FEC_RS2_MAX_K];
    uint8_t p0[32], p1[32], snap_p0[32], snap_p1[32];

    for (size_t i = 0; i < FEC_RS2_MAX_K; i++) {
        memset(dummy[i], (int)(0x10 + i), sizeof(dummy[i]));
        enc_ptrs[i] = dummy[i];
        dec_ptrs[i] = dummy[i];
        present[i] = true;
    }

    /* Snapshot sentinel parity buffers: invalid encode calls must leave them untouched */
    memset(p0, 0x5A, sizeof(p0));
    memset(p1, 0xA5, sizeof(p1));
    memcpy(snap_p0, p0, sizeof(p0));
    memcpy(snap_p1, p1, sizeof(p1));

    fec_rs2_encode(enc_ptrs, 0, sizeof(p0), p0, p1);
    assert(memcmp(p0, snap_p0, sizeof(p0)) == 0);
    assert(memcmp(p1, snap_p1, sizeof(p1)) == 0);

    fec_rs2_encode(enc_ptrs, FEC_RS2_MAX_K + 1, sizeof(p0), p0, p1);
    assert(memcmp(p0, snap_p0, sizeof(p0)) == 0);
    assert(memcmp(p1, snap_p1, sizeof(p1)) == 0);

    fec_rs2_encode(enc_ptrs, 255, sizeof(p0), p0, p1);
    assert(memcmp(p0, snap_p0, sizeof(p0)) == 0);
    assert(memcmp(p1, snap_p1, sizeof(p1)) == 0);

    fec_rs2_encode(enc_ptrs, 8, 0, p0, p1);
    assert(memcmp(p0, snap_p0, sizeof(p0)) == 0);
    assert(memcmp(p1, snap_p1, sizeof(p1)) == 0);

    /* Invalid decode calls must return -1 without touching buffers */
    assert(fec_rs2_decode(dec_ptrs, present, 0, sizeof(p0), p0, p1) == -1);
    assert(fec_rs2_decode(dec_ptrs, present, FEC_RS2_MAX_K + 1, sizeof(p0), p0, p1) == -1);
    assert(fec_rs2_decode(dec_ptrs, present, 255, sizeof(p0), p0, p1) == -1);
    assert(fec_rs2_decode(dec_ptrs, present, 8, 0, p0, p1) == -1);

    /* Valid boundary sizes: K=1 and K=FEC_RS2_MAX_K (16) */
    test_fec_rs2_block(1, 64);
    test_fec_rs2_block(FEC_RS2_MAX_K, 128);
}

static void test_vid_pacing_table(void) {
    static const uint32_t ladder_pkt_us[8] = {
        2300, 1350, 850, 750, 650, 550, 480, 420
    };
    struct {
        int      rung;
        float    per_pct;
        bool     adaptive;
        uint32_t expected_us;
    } cases[] = {
        /* Lower rungs 0..5 always use ladder pkt_us regardless of PER / adaptive */
        { 0,  0.0f, true,  2300 },
        { 1,  0.0f, true,  1350 },
        { 2,  5.0f, true,   850 },
        { 3, 12.0f, true,   750 },
        { 4,  0.0f, true,   650 },
        { 5,  0.0f, true,   550 },
        { 5, 20.0f, false,  550 },
        /* Rung 6 (HT40 MCS5) adaptive PER boundaries */
        { 6,  0.0f, true,     0 },
        { 6, 1.99f, true,     0 },
        { 6,  2.0f, true,   200 },
        { 6, 7.99f, true,   200 },
        { 6,  8.0f, true,   350 },
        { 6, 30.0f, true,   350 },
        /* Rung 7 (HT40 MCS7S) adaptive PER boundaries */
        { 7,  0.0f, true,     0 },
        { 7, 1.99f, true,     0 },
        { 7,  2.0f, true,   200 },
        { 7, 7.99f, true,   200 },
        { 7,  8.0f, true,   350 },
        /* Adaptive disabled falls back to ladder pkt_us even on rung 6..7 */
        { 6,  0.0f, false,  480 },
        { 7,  0.0f, false,  420 },
        { 7, 10.0f, false,  420 },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint32_t got = vid_pacing_compute_us(
            cases[i].rung, cases[i].per_pct, cases[i].adaptive,
            ladder_pkt_us[cases[i].rung]);
        assert(got == cases[i].expected_us);
    }
}

static void test_rate_ctrl(void) {
    assert(rate_ctrl_choose_initial_rung(32, true) == 7);
    assert(rate_ctrl_choose_initial_rung(32, false) == 5);
    assert(rate_ctrl_choose_initial_rung(15, true) == 2);

    /* P3-1: agreed_bw <-> agreed_rung HT40 invariant across SNR -10..80 */
    for (int snr = -10; snr <= 80; snr++) {
        int r_ht40 = rate_ctrl_choose_initial_rung(snr, true);
        int r_ht20 = rate_ctrl_choose_initial_rung(snr, false);
        assert(!rate_ctrl_rung_is_ht40(r_ht20));
        if (snr < 27) {
            assert(!rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 <= 5);
        } else {
            assert(rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 >= 6);
        }
    }

    /* P3-1a: Initial HT20 session (e.g. SNR 25-26 -> rung 5, allow_ht40=false) caps max_rung=5;
     * BW_UP is intentionally unreachable without re-handshake (RX remains on 20 MHz). */
    {
        int init_r = rate_ctrl_choose_initial_rung(26, true);
        assert(init_r == 5 && !rate_ctrl_rung_is_ht40(init_r));
        rate_ctrl_state_t ht20_st;
        rate_ctrl_init(&ht20_st, init_r, rate_ctrl_rung_is_ht40(init_r));
        assert(ht20_st.max_rung == 5);
        uint32_t ref5 = rate_ctrl_ctrl_rtt_ref_us(5);
        for (int i = 0; i < 10; i++) {
            rate_ctrl_action_t act = rate_ctrl_step(&ht20_st, 45, 0.0f, 2000, 30, ref5);
            assert(act == RATE_ACT_HOLD);
            assert(ht20_st.rung == 5);
        }
    }

    /* P2-B: Legacy RX path (ctrl_rtt_ref_us == 0, samples == 0) must still slow-up on PER/SNR */
    {
        rate_ctrl_state_t leg;
        rate_ctrl_init(&leg, 5, false);
        assert(rate_ctrl_step(&leg, 35, 20.0f, 0, 0, 0) == RATE_ACT_FAST_DOWN);
        assert(leg.rung == 4);
        /* 2 holdoff epochs */
        assert(rate_ctrl_step(&leg, 35, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&leg, 35, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        /* 4 clean PER/SNR epochs recover back to rung 5 with 0 RTT samples */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&leg, 35, 0.5f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&leg, 35, 0.5f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(leg.rung == 5);
    }

    rate_ctrl_state_t st;
    rate_ctrl_init(&st, 7, true);
    uint32_t ref7 = rate_ctrl_ctrl_rtt_ref_us(7); /* 2*420 + 2000 = 2840 */
    assert(ref7 == 2840);

    /* Fast-down on high PER from HT40 rung 7 -> rung 6 */
    rate_ctrl_action_t a = rate_ctrl_step(&st, 35, 18.0f, 3000, 30, ref7);
    assert(a == RATE_ACT_FAST_DOWN);
    assert(st.rung == 6);

    /* Severe PER (>= 35%) drops 2 rungs across HT40 -> HT20 boundary (6 -> 4) */
    uint32_t ref6 = rate_ctrl_ctrl_rtt_ref_us(6);
    a = rate_ctrl_step(&st, 35, 40.0f, 3000, 30, ref6);
    assert(a == RATE_ACT_BW_DOWN);
    assert(st.rung == 4);

    /* Holdoff suppresses immediate step-up even on clean epochs */
    uint32_t ref4 = rate_ctrl_ctrl_rtt_ref_us(4);
    a = rate_ctrl_step(&st, 40, 0.0f, 2000, 30, ref4);
    assert(a == RATE_ACT_HOLD && st.rung == 4);
    a = rate_ctrl_step(&st, 40, 0.0f, 2000, 30, ref4);
    assert(a == RATE_ACT_HOLD && st.rung == 4);

    /* P2-1: n < RATE_CTRL_MIN_RTT_SAMPLES (19) holds slow-up even on clean epochs */
    for (int i = 0; i < 6; i++) {
        assert(rate_ctrl_step(&st, 40, 0.0f, 2000, RATE_CTRL_MIN_RTT_SAMPLES - 1, ref4) == RATE_ACT_HOLD);
    }
    assert(st.rung == 4);

    /* P2-1: p95 == 2*ref4 + 1 blocks slow-up, while p95 == 2*ref4 permits slow-up */
    for (int i = 0; i < 5; i++) {
        assert(rate_ctrl_step(&st, 40, 0.5f, ref4 * 2U + 1U, 25, ref4) == RATE_ACT_HOLD);
    }
    assert(st.rung == 4);
    for (int i = 0; i < 3; i++) {
        assert(rate_ctrl_step(&st, 40, 0.5f, ref4 * 2U, 25, ref4) == RATE_ACT_HOLD);
    }
    a = rate_ctrl_step(&st, 40, 0.5f, ref4 * 2U, 25, ref4);
    assert(a == RATE_ACT_SLOW_UP && st.rung == 5);

    /* 4 more clean epochs step up across HT20 -> HT40 boundary (5 -> 6) */
    uint32_t ref5 = rate_ctrl_ctrl_rtt_ref_us(5);
    for (int i = 0; i < 3; i++) {
        assert(rate_ctrl_step(&st, 40, 0.2f, 2000, 25, ref5) == RATE_ACT_HOLD);
    }
    a = rate_ctrl_step(&st, 40, 0.2f, 2000, 25, ref5);
    assert(a == RATE_ACT_BW_UP && st.rung == 6);

    /* P2-1: n < 20 suppresses RTT bloat fast-down even when p95 > 3*ref */
    assert(rate_ctrl_step(&st, 40, 0.0f, ref6 * 4U, RATE_CTRL_MIN_RTT_SAMPLES - 1, ref6) == RATE_ACT_HOLD);
    assert(st.rung == 6);

    /* P2-1: p95 == 3*ref6 does NOT fast-down, while p95 == 3*ref6 + 1 DOES fast-down (6 -> 5 BW_DOWN) */
    assert(rate_ctrl_step(&st, 40, 0.0f, ref6 * 3U, RATE_CTRL_MIN_RTT_SAMPLES, ref6) == RATE_ACT_HOLD);
    assert(st.rung == 6);
    a = rate_ctrl_step(&st, 40, 0.0f, ref6 * 3U + 1U, RATE_CTRL_MIN_RTT_SAMPLES, ref6);
    assert(a == RATE_ACT_BW_DOWN && st.rung == 5);
}

static void test_tx_probe_acct(void) {
    /* P2-2: Probe-only success + all-data-fail must report 0 goodput and fire watchdog */
    tx_probe_acct_t st;
    tx_probe_acct_init(&st);

    for (int epoch = 1; epoch <= 4; epoch++) {
        for (int p = 0; p < 10; p++) {
            assert(tx_probe_acct_can_send_data(&st));
            st.probe_in_flight = true;
            assert(!tx_probe_acct_can_send_data(&st));
            assert(tx_probe_acct_on_cb(&st, true) == true);
            assert(tx_probe_acct_can_send_data(&st));
        }
        for (int d = 0; d < 50; d++) {
            assert(tx_probe_acct_on_cb(&st, false) == false);
        }
        tx_epoch_summary_t s = tx_probe_acct_finish_epoch(&st, 1458, 0.5, 4);
        assert(s.data_ok == 0);
        assert(s.data_fail == 50);
        assert(s.probe_ok == 10 && s.probe_fail == 0 && s.probe_timeouts == 0);
        assert(fabs(s.goodput_mbps) < 1e-9);
        assert(fabsf(s.per_pct - 100.0f) < 1e-4f);
        assert(s.watchdog_triggered == (epoch == 4));
    }
    assert(st.olla_cdb < 0); /* Probe successes did not inflate OLLA */

    /* P2-A regression: probe CB timeout holds data TX until delayed CB arrives, then next data CB is clean */
    tx_probe_acct_init(&st);
    st.probe_in_flight = true;
    tx_probe_acct_on_probe_timeout(&st);
    assert(!tx_probe_acct_can_send_data(&st)); /* Data TX blocked so next CB cannot be a data CB */
    assert(st.probe_fail == 1 && st.probe_timeouts == 1);
    /* Delayed probe CB arrives: consumed as probe without double-counting or touching data/OLLA */
    assert(tx_probe_acct_on_cb(&st, true) == true);
    assert(tx_probe_acct_can_send_data(&st));
    assert(st.data_ok == 0 && st.data_fail == 0 && st.olla_cdb == 0);
    assert(st.probe_ok == 0 && st.probe_fail == 1 && st.probe_timeouts == 1);
    /* Subsequent data CB is attributed cleanly to data */
    assert(tx_probe_acct_on_cb(&st, true) == false);
    tx_epoch_summary_t s = tx_probe_acct_finish_epoch(&st, 1458, 0.5, 4);
    assert(s.data_ok == 1 && s.data_fail == 0 && s.probe_fail == 1 && s.probe_timeouts == 1);

    /* P2-A permanent CB loss: data TX stays paused -> watchdog fires after 4 epochs for clean reset */
    tx_probe_acct_init(&st);
    st.probe_in_flight = true;
    tx_probe_acct_on_probe_timeout(&st);
    assert(!tx_probe_acct_can_send_data(&st));
    for (int ep = 1; ep <= 4; ep++) {
        tx_epoch_summary_t ws = tx_probe_acct_finish_epoch(&st, 1458, 0.5, 4);
        assert(ws.data_ok == 0);
        assert(ws.watchdog_triggered == (ep == 4));
    }
}

static void test_vid_adapt(void) {
    vid_adapt_state_t st;
    vid_adapt_init(&st, VID_TIER_FHD, 16);

    /* Congestion raises Q first without dropping resolution immediately */
    vid_adapt_action_t a = vid_adapt_update(&st, 15.0f, 40, 2, 4);
    assert(a.changed_quality && !a.changed_tier && a.new_quality == 19);

    /* Saturate Q and trigger 3 bad epochs -> downgrade 1080p -> 720p */
    for (int i = 0; i < 5 && st.tier == VID_TIER_FHD; i++) {
        a = vid_adapt_update(&st, 18.0f, 35, 3, 3);
    }
    assert(st.tier == VID_TIER_HD);

    /* Clean high-rung epochs improve Q first, then upgrade back to 1080p */
    for (int i = 0; i < 20 && st.tier == VID_TIER_HD; i++) {
        vid_adapt_update(&st, 0.5f, 200, 0, 7);
    }
    assert(st.tier == VID_TIER_FHD);
}

static void test_latency_stats(void) {
    latency_stats_t st;
    latency_stats_reset(&st);
    for (uint32_t i = 1; i <= 100; i++) {
        latency_stats_add(&st, i * 100U);
    }
    uint32_t snap[LATENCY_STATS_CAP];
    size_t n = latency_stats_snapshot_and_reset(&st, snap, LATENCY_STATS_CAP);
    assert(n == 100);
    assert(st.count == 0 && st.write_idx == 0);

    latency_percentiles_t p = latency_stats_compute_from_array(snap, n);
    assert(p.count == 100);
    assert(p.p50_us >= 5000 && p.p50_us <= 5100);
    assert(p.p95_us >= 9500 && p.p95_us <= 9600);
    assert(p.p99_us >= 9900 && p.p99_us <= 10000);
    assert(p.avg_us == 5050);

    /* P2-1: Rolling 2.0 s time window expiration (non-destructive snapshot) */
    latency_stats_reset(&st);
    for (int i = 0; i < 10; i++) {
        latency_stats_add_ts(&st, 9000U, (int64_t)i * 50000LL);
    }
    for (int i = 0; i < 25; i++) {
        latency_stats_add_ts(&st, 2000U, 1000000LL + (int64_t)i * 50000LL);
    }
    n = latency_stats_snapshot_window(&st, 2500000LL, 2000000LL, snap, LATENCY_STATS_CAP);
    assert(n == 25);
    p = latency_stats_compute_from_array(snap, n);
    assert(p.count == 25 && p.p95_us == 2000U);

    n = latency_stats_snapshot_window(&st, 2550000LL, 2000000LL, snap, LATENCY_STATS_CAP);
    assert(n == 25);

    n = latency_stats_snapshot_window(&st, 5000000LL, 2000000LL, snap, LATENCY_STATS_CAP);
    assert(n == 0);
}

int main(void) {
    test_fec_rs2_block(8, 256);
    test_fec_rs2_block(10, 197);
    test_fec_rs2_block(4, 33);
    test_fec_rs2_boundaries();
    test_vid_pacing_table();
    test_rate_ctrl();
    test_tx_probe_acct();
    test_vid_adapt();
    test_latency_stats();
    printf("ALL CORE UNIT TESTS PASSED (FEC, pacing, adaptive MCS/BW, legacy RX, probe timeout recovery, Control RTT window)\n");
    return 0;
}
