// SPDX-License-Identifier: Apache-2.0
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chan_select.h"
#include "bench_fec.h"
#include "still_session.h"
#include "fec_rs2.h"
#include "mega_vec.h"
#include "simd_ab_metrics.h"
#include "latency_stats.h"
#include "rate_ctrl.h"
#include "tx_tpc.h"
#include "link_obs.h"
#include "rt_cfg.h"
#include "remote_cfg.h"
#include "idle_sleep.h"
#include "ota_proto.h"
#include "ota_service.h"
#include "mega_auth.h"
#include "bcast_beacon.h"
#include "bcast_adapt.h"
#include "rx_fb_trig.h"
#include "async_log.h"
#include "tx_probe_acct.h"
#include "vid_adapt.h"
#include "vid_flash_rec.h"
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
    struct {
        int      rung;
        float    per_pct;
        bool     adaptive;
        uint32_t expected_us;
    } cases[] = {
        /* Low HT20 rungs 0..3: 50% / 75% / 100% of base_pkt_us */
        {  0,  0.0f, true,  1150 },
        {  1,  0.0f, true,   675 },
        {  2,  5.0f, true,   787 },
        {  3, 12.0f, true,   850 },
        /* Mid/High HT20 rungs 4..7: 0 us when clean (<2%), capped light/moderate pacing under loss */
        {  4,  0.0f, true,     0 },
        {  4,  5.0f, true,   350 },
        {  4, 12.0f, true,   525 },
        {  5,  0.0f, true,     0 },
        {  6,  0.0f, true,     0 },
        {  7,  0.0f, true,     0 },
        {  7,  5.0f, true,   255 },
        {  7, 12.0f, true,   382 },
        {  7, 20.0f, false,  510 },
        /* HT40 rungs 8..12: 0 us clean, 150 us moderate, 300 us high loss */
        {  8,  0.0f, true,     0 },
        {  8, 1.99f, true,     0 },
        {  8,  2.0f, true,   150 },
        {  8, 7.99f, true,   150 },
        {  8,  8.0f, true,   300 },
        { 12,  0.0f, true,     0 },
        { 12,  5.0f, true,   150 },
        { 12, 30.0f, true,   300 },
        /* Adaptive disabled falls back to ladder pkt_us on all rungs */
        {  8,  0.0f, false,  460 },
        { 12,  0.0f, false,  320 },
        { 12, 10.0f, false,  320 },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint32_t got = vid_pacing_compute_us(
            cases[i].rung, cases[i].per_pct, cases[i].adaptive,
            g_rate_ladder_meta[cases[i].rung].pkt_us);
        assert(got == cases[i].expected_us);
    }

    /* Shared broadcast (no-ACK) pacing: smooths bursts without capping low-loss HT40 */
    assert(vid_pacing_compute_bcast_us(10, 0.0f, 0U, 380U) == 0U);
    assert(vid_pacing_compute_bcast_us(10, 0.0f, 220U, 380U) == 220U);
    assert(vid_pacing_compute_bcast_us(10, 1.9f, 220U, 380U) == 220U);
    assert(vid_pacing_compute_bcast_us(10, 2.0f, 220U, 380U) == 275U);
    assert(vid_pacing_compute_bcast_us(10, 7.9f, 220U, 380U) == 275U);
    assert(vid_pacing_compute_bcast_us(10, 8.0f, 220U, 380U) == 330U);
    /* Low HT20 rung respects slower air-time floor */
    assert(vid_pacing_compute_bcast_us(0, 0.0f, 220U, 2300U) == 1150U);

    /* Shared broadcast watermarks: cap burst depth to 4..6 */
    {
        int hi = 0, lo = 0;
        vid_pacing_bcast_watermarks(10, 4, &hi, &lo); assert(hi == 4 && lo == 2);
        vid_pacing_bcast_watermarks(10, 6, &hi, &lo); assert(hi == 6 && lo == 3);
        vid_pacing_bcast_watermarks( 0, 6, &hi, &lo); assert(hi == 4 && lo == 2);
        vid_pacing_bcast_watermarks(10, 1, &hi, &lo); assert(hi == 2 && lo == 1);
    }

    /* Shared broadcast RX-effective metrics: true unrecovered/raw drop % and RX goodput */
    {
        /* Clean link: 0 drops, 20 FEC-recovered out of 1000 net data pkts (1200 total at RS(10,2)) */
        vid_bcast_metrics_t m0 = vid_bcast_compute_metrics(1200U, 0U, 20U, 10U, 2U, 20.0);
        assert(fabsf(m0.unrecov_drop_pct - 0.0f) < 1e-3f);
        assert(fabsf(m0.raw_drop_pct - 2.0f) < 1e-3f);
        assert(fabs(m0.rx_goodput_mbps - 20.0) < 1e-6);

        /* Partial unrecovered loss: 1200 total RS(10,2) -> 1000 net data, 250 unrecov + 50 recov */
        vid_bcast_metrics_t m1 = vid_bcast_compute_metrics(1200U, 250U, 50U, 10U, 2U, 16.0);
        assert(fabsf(m1.unrecov_drop_pct - 25.0f) < 1e-3f);
        assert(fabsf(m1.raw_drop_pct - 30.0f) < 1e-3f);
        assert(fabs(m1.rx_goodput_mbps - 12.0) < 1e-6);

        /* Over-count clamping (e.g. burst flush skew across epoch boundary) clamps cleanly at 100% / 0 Mbps */
        vid_bcast_metrics_t m2 = vid_bcast_compute_metrics(100U, 500U, 50U, 10U, 2U, 15.0);
        assert(fabsf(m2.unrecov_drop_pct - 100.0f) < 1e-3f);
        assert(fabsf(m2.raw_drop_pct - 100.0f) < 1e-3f);
        assert(fabs(m2.rx_goodput_mbps - 0.0) < 1e-9);
    }

    /* Interval-matched broadcast RX metrics (immune to TX/RX timer phase beat & urgent 100ms FB bursts) */
    {
        /* 0-packet degenerate case */
        vid_bcast_metrics_t r0 = vid_bcast_compute_rx_metrics(0U, 0U, 0U, 0.0);
        assert(fabsf(r0.unrecov_drop_pct - 0.0f) < 1e-3f);
        assert(fabsf(r0.raw_drop_pct - 0.0f) < 1e-3f);
        assert(fabs(r0.rx_goodput_mbps - 0.0) < 1e-9);

        /* 1 normal 500ms FB: 1500 delivered, 50 unrecov, 50 recov -> 50/1550 = 3.226% unrecov, 100/1550 = 6.452% raw */
        vid_bcast_metrics_t r1 = vid_bcast_compute_rx_metrics(1500U, 50U, 50U, 34.5);
        assert(fabsf(r1.unrecov_drop_pct - (100.0f * 50.0f / 1550.0f)) < 1e-3f);
        assert(fabsf(r1.raw_drop_pct - (100.0f * 100.0f / 1550.0f)) < 1e-3f);
        assert(fabs(r1.rx_goodput_mbps - 34.5) < 1e-6);

        /* 2 FB packets summed in one TX epoch (phase beat / urgent 100ms FB): EXACT same % instead of 2x spike! */
        vid_bcast_metrics_t r2 = vid_bcast_compute_rx_metrics(3000U, 100U, 100U, 34.5);
        assert(fabsf(r2.unrecov_drop_pct - r1.unrecov_drop_pct) < 1e-3f);
        assert(fabsf(r2.raw_drop_pct - r1.raw_drop_pct) < 1e-3f);

        /* Clamping raw_lost to total */
        vid_bcast_metrics_t r3 = vid_bcast_compute_rx_metrics(50U, 50U, 200U, 10.0);
        assert(fabsf(r3.unrecov_drop_pct - 50.0f) < 1e-3f);
        assert(fabsf(r3.raw_drop_pct - 100.0f) < 1e-3f);
    }

    /* Broadcast AIMD pacing controller */
    {
        vid_bcast_pace_ctrl_t pc;
        /* Disabled when base_pace_us == 0 */
        vid_bcast_pace_init(&pc, 0U, 360U);
        assert(vid_bcast_pace_update(&pc, 10, 12.0f, 10U, 380U) == 0U);

        /* Clean floor at 160 us (HT40 MCS6L) */
        vid_bcast_pace_init(&pc, 160U, 320U);
        assert(vid_bcast_pace_update(&pc, 10, 0.0f, 0U, 380U) == 160U);

        /* Isolated burst drop with low unrecovered PER (< 2%) must NOT ratchet pace up */
        assert(vid_bcast_pace_update(&pc, 10, 0.5f, 8U, 380U) == 160U);

        /* Moderate sustained loss (2..5%): +10 us step */
        assert(vid_bcast_pace_update(&pc, 10, 3.0f, 2U, 380U) == 170U);

        /* Severe sustained loss (>=5%) or large burst (>=10): +20% multiplicative backoff */
        assert(vid_bcast_pace_update(&pc, 10, 6.0f, 0U, 380U) == 204U);
        assert(vid_bcast_pace_update(&pc, 10, 0.5f, 10U, 380U) == 244U);

        /* Clamped to max_pace_us */
        for (int i = 0; i < 10; i++) {
            (void)vid_bcast_pace_update(&pc, 10, 10.0f, 12U, 380U);
        }
        assert(pc.pace_us == 320U);

        /* Symmetric additive recovery (-20 us per clean epoch, starting on 1st clean epoch) */
        assert(vid_bcast_pace_update(&pc, 10, 0.2f, 0U, 380U) == 300U);
        assert(vid_bcast_pace_update(&pc, 10, 0.2f, 0U, 380U) == 280U);

        /* Reset on rate/BW change immediately restores min_pace_us floor */
        vid_bcast_pace_reset(&pc);
        assert(pc.pace_us == 160U && pc.clean_epochs == 0U);

        /* Low HT20 rung (rung 0) respects airtime floor */
        vid_bcast_pace_init(&pc, 160U, 320U);
        assert(vid_bcast_pace_update(&pc, 0, 0.0f, 0U, 2300U) == 1150U);
    }
}

static void test_rate_ctrl(void) {
    /* 13-rung LGI-first ladder metadata invariants */
    assert(RATE_CTRL_LADDER_LEN == 13);
    assert(RATE_CTRL_MAX_HT20_RUNG == 7);
    assert(RATE_CTRL_FIRST_HT40_RUNG == 8);
    for (int r = 0; r <= RATE_CTRL_MAX_HT20_RUNG; r++) {
        assert(!g_rate_ladder_meta[r].is_ht40);
    }
    for (int r = RATE_CTRL_FIRST_HT40_RUNG; r < RATE_CTRL_LADDER_LEN; r++) {
        assert(g_rate_ladder_meta[r].is_ht40);
    }

    /* Priority 2: SNR-proportional initial rung (robust 16-QAM 5m HT40 start, fast-ramp probes higher) */
    assert(rate_ctrl_choose_initial_rung(55, true)  == 10); /* HT40 MCS6L */
    assert(rate_ctrl_choose_initial_rung(52, true)  == 10); /* HT40 MCS6L */
    assert(rate_ctrl_choose_initial_rung(46, true)  ==  9); /* HT40 MCS5L */
    assert(rate_ctrl_choose_initial_rung(45, true)  ==  8); /* HT40 MCS4L (robust 5m start) */
    assert(rate_ctrl_choose_initial_rung(37, true)  ==  8); /* HT40 MCS4L */
    assert(rate_ctrl_choose_initial_rung(32, true)  ==  8); /* HT40 MCS4L */
    assert(rate_ctrl_choose_initial_rung(45, false) ==  7); /* HT20 MCS7L (HT40 disallowed) */
    assert(rate_ctrl_choose_initial_rung(30, true)  ==  5); /* HT20 MCS5L */
    assert(rate_ctrl_choose_initial_rung(26, true)  ==  4); /* HT20 MCS4L */
    assert(rate_ctrl_choose_initial_rung(21, true)  ==  3); /* HT20 MCS3L */
    assert(rate_ctrl_choose_initial_rung(15, true)  ==  2); /* HT20 MCS2L */
    assert(rate_ctrl_choose_initial_rung(11, true)  ==  1); /* HT20 MCS1L */
    assert(rate_ctrl_choose_initial_rung( 8, true)  ==  0); /* HT20 MCS0L */

    /* agreed_bw <-> agreed_rung HT40 invariant across SNR -10..80 (HT40 starts at 32 dB) */
    for (int snr = -10; snr <= 80; snr++) {
        int r_ht40 = rate_ctrl_choose_initial_rung(snr, true);
        int r_ht20 = rate_ctrl_choose_initial_rung(snr, false);
        assert(!rate_ctrl_rung_is_ht40(r_ht20));
        if (snr < 32) {
            assert(!rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 <= RATE_CTRL_MAX_HT20_RUNG);
        } else {
            assert(rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 >= RATE_CTRL_FIRST_HT40_RUNG);
        }
    }

    /* Priority 2: Fast startup ramp (+2 jump within same BW when PER < 1%, exact pre_probe_rung revert) */
    {
        rate_ctrl_state_t fr;
        rate_ctrl_init(&fr, 3, false); /* HT20 MCS3L, fast_ramp_epochs=6 */
        assert(fr.fast_ramp_epochs == RATE_CTRL_FAST_RAMP_EPOCHS);
        /* 1 clean epoch (PER=0%, SNR=35) -> jumps +2 from MCS3L(3) to MCS5L(5) */
        assert(rate_ctrl_step(&fr, 35, 0.0f, 12.0f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(fr.rung == 5 && fr.pre_probe_rung == 3 && fr.just_stepped_up);
        /* If that +2 probe collapses -> reverts directly to pre_probe_rung=3 and exits fast ramp */
        assert(rate_ctrl_step(&fr, 35, 40.0f, 2.0f, 0, 0, 0) == RATE_ACT_FAST_DOWN);
        assert(fr.rung == 3 && fr.last_was_probe_revert && fr.fast_ramp_epochs == 0);
        assert(fr.probe_cooldown[5] == 8);

        /* Re-arming fast ramp after channel retreat clears cooldowns and allows fast step-up again */
        rate_ctrl_trigger_fast_ramp(&fr);
        assert(fr.fast_ramp_epochs == RATE_CTRL_FAST_RAMP_EPOCHS);
        assert(fr.probe_cooldown[5] == 0 && fr.probe_fail_cnt[5] == 0);
        assert(rate_ctrl_step(&fr, 35, 0.0f, 12.0f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(fr.rung == 5);
        /* Probe succeeds -> next clean epoch jumps +2 to MCS7L(7) */
        assert(rate_ctrl_step(&fr, 35, 0.0f, 18.0f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(fr.rung == 7);

        /* Under heavy CCA starvation (<50% of nominal ceiling, e.g. cap-b6-5m L2: 10.77M on HT40 MCS4L),
         * fast ramp steps +1 to MCS5L (9) instead of jumping +2 into MCS6L (10). */
        rate_ctrl_state_t fr_cca;
        rate_ctrl_init(&fr_cca, 8, true);
        assert(rate_ctrl_step(&fr_cca, 47, 0.4f, 10.77f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(fr_cca.rung == 9);
    }

    /* Field regression: near-range PER 0%, SNR 80 dB, ctrl_rtt p95 = 10.7 ms (or even 25 ms)
     * must NEVER trigger FAST_DOWN when PER < 5% */
    {
        rate_ctrl_state_t near_st;
        rate_ctrl_init(&near_st, 12, true);
        uint32_t ref12 = rate_ctrl_ctrl_rtt_ref_us(12);
        for (int i = 0; i < 20; i++) {
            assert(rate_ctrl_step(&near_st, 80, 0.0f, 0.0f, 10700, 35, ref12) == RATE_ACT_HOLD);
            assert(near_st.rung == 12);
        }
        assert(rate_ctrl_step(&near_st, 80, 4.9f, 0.0f, 25000, 35, ref12) == RATE_ACT_HOLD);
        assert(near_st.rung == 12);
    }

    /* Initial HT20 session (SNR 30 dB -> rung 5, allow_ht40=false) caps max_rung=7 (HT20 MCS7L) */
    {
        int init_r = rate_ctrl_choose_initial_rung(30, true);
        assert(init_r == 5 && !rate_ctrl_rung_is_ht40(init_r));
        rate_ctrl_state_t ht20_st;
        rate_ctrl_init(&ht20_st, init_r, rate_ctrl_rung_is_ht40(init_r));
        ht20_st.fast_ramp_epochs = 0; /* test steady-state 4-epoch slow-up */
        assert(ht20_st.max_rung == RATE_CTRL_MAX_HT20_RUNG);
        for (int target = 6; target <= 7; target++) {
            uint32_t ref = rate_ctrl_ctrl_rtt_ref_us(ht20_st.rung);
            for (int i = 0; i < 3; i++) {
                assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref) == RATE_ACT_SLOW_UP);
            assert(ht20_st.rung == target);
        }
        uint32_t ref7 = rate_ctrl_ctrl_rtt_ref_us(7);
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref7) == RATE_ACT_HOLD);
            assert(ht20_st.rung == 7);
        }
    }

    /* Legacy RX path (ctrl_rtt_ref_us == 0, samples == 0) must still slow-up on PER/SNR */
    {
        rate_ctrl_state_t leg;
        rate_ctrl_init(&leg, 7, false);
        assert(rate_ctrl_step(&leg, 40, 20.0f, 0.0f, 0, 0, 0) == RATE_ACT_FAST_DOWN);
        assert(leg.rung == 6 && leg.fast_ramp_epochs == 0);
        assert(rate_ctrl_step(&leg, 40, 0.0f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&leg, 40, 0.0f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&leg, 40, 0.5f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&leg, 40, 0.5f, 0.0f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(leg.rung == 7);
    }

    /* Rung-scaled watermarks: 20/12 (HT40 8..12), 16/8 (HT20 3..7), 8/4 (1..2), 4/2 (0) */
    {
        int hi = 0, lo = 0;
        rate_ctrl_watermarks(12, &hi, &lo); assert(hi == 20 && lo == 12);
        rate_ctrl_watermarks( 8, &hi, &lo); assert(hi == 20 && lo == 12);
        rate_ctrl_watermarks( 7, &hi, &lo); assert(hi == 16 && lo ==  8);
        rate_ctrl_watermarks( 3, &hi, &lo); assert(hi == 16 && lo ==  8);
        rate_ctrl_watermarks( 2, &hi, &lo); assert(hi ==  8 && lo ==  4);
        rate_ctrl_watermarks( 1, &hi, &lo); assert(hi ==  8 && lo ==  4);
        rate_ctrl_watermarks( 0, &hi, &lo); assert(hi ==  4 && lo ==  2);
    }

    /* 5m field regression (MCS2 startup collapse must NEVER skip MCS1 to MCS0) */
    {
        rate_ctrl_state_t m2;
        rate_ctrl_init(&m2, 2, false);
        uint32_t ref2 = rate_ctrl_ctrl_rtt_ref_us(2);
        uint32_t ref1 = rate_ctrl_ctrl_rtt_ref_us(1);
        assert(rate_ctrl_step(&m2, 30, 100.0f, 0.0f, 5000, 30, ref2) == RATE_ACT_FAST_DOWN);
        assert(m2.rung == 1 && m2.fast_ramp_epochs == 0);
        for (int i = 0; i < 5; i++) {
            assert(rate_ctrl_step(&m2, 30, 0.0f, 6.5f, 3000, 30, ref1) == RATE_ACT_HOLD);
            assert(m2.rung == 1);
        }
        assert(rate_ctrl_step(&m2, 30, 0.0f, 6.5f, 3000, 30, ref1) == RATE_ACT_SLOW_UP);
        assert(m2.rung == 2);
        assert(rate_ctrl_step(&m2, 30, 100.0f, 0.0f, 5000, 30, ref2) == RATE_ACT_FAST_DOWN);
        assert(m2.rung == 1 && m2.last_was_probe_revert && m2.probe_cooldown[2] == 8);
    }

    /* 5m field regression (hidden MAC HW retries at PER 0%): goodput guard reverts immediately */
    {
        rate_ctrl_state_t gp;
        rate_ctrl_init(&gp, 2, false);
        gp.fast_ramp_epochs = 0;
        uint32_t ref2 = rate_ctrl_ctrl_rtt_ref_us(2);
        uint32_t ref3 = rate_ctrl_ctrl_rtt_ref_us(3);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(gp.rung == 3);
        assert(rate_ctrl_step(&gp, 42, 0.0f, 5.5f, 4000, 30, ref3) == RATE_ACT_FAST_DOWN);
        assert(gp.rung == 2 && gp.last_was_probe_revert && gp.probe_cooldown[3] == 8);
        for (int i = 0; i < 8; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
            assert(gp.rung == 2);
        }
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(gp.rung == 3);
        assert(rate_ctrl_step(&gp, 42, 0.0f, 13.8f, 3000, 30, ref3) == RATE_ACT_HOLD);
        assert(gp.rung == 3 && !gp.last_was_probe_revert && gp.probe_fail_cnt[3] == 0 && gp.probe_cooldown[3] == 0);
    }

    /* 5m field regression (MCS0 deadlock): stuck at HT20 MCS0L with high RTT must recover to MCS7L */
    {
        rate_ctrl_state_t rec;
        rate_ctrl_init(&rec, 0, false);
        rec.fast_ramp_epochs = 0;
        for (int target = 1; target <= RATE_CTRL_MAX_HT20_RUNG; target++) {
            uint32_t ref = rate_ctrl_ctrl_rtt_ref_us(rec.rung);
            for (int e = 0; e < 3; e++) {
                assert(rate_ctrl_step(&rec, 35, 0.0f, 0.0f, 40180, 38, ref) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&rec, 35, 0.0f, 0.0f, 69380, 38, ref) == RATE_ACT_SLOW_UP);
            assert(rec.rung == target);
        }
    }

    /* HT40 <-> HT20 transitions on 13-rung ladder (HT20 MCS7L = 7, HT40 MCS4L = 8, HT40 MCS7S = 12) */
    rate_ctrl_state_t st;
    rate_ctrl_init(&st, 10, true); /* HT40 MCS6L */
    st.fast_ramp_epochs = 0;
    uint32_t ref10 = rate_ctrl_ctrl_rtt_ref_us(10); /* 20*380 + 2000 = 9600 */
    assert(ref10 == 9600);

    /* Fast-down on high PER (>= 15%) from HT40 MCS6L(10) -> HT40 MCS5L(9) */
    rate_ctrl_action_t a = rate_ctrl_step(&st, 45, 18.0f, 0.0f, 3000, 30, ref10);
    assert(a == RATE_ACT_FAST_DOWN && st.rung == 9);

    /* Severe PER (>= 35%) from HT40 MCS5L(9) drops to HT20 MCS4L(4, 16-QAM), never fragile 64-QAM MCS7L(7) */
    uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
    a = rate_ctrl_step(&st, 45, 40.0f, 0.0f, 3000, 30, ref9);
    assert(a == RATE_ACT_BW_DOWN && st.rung == 4);

    /* Holdoff suppresses immediate step-up */
    uint32_t ref4 = rate_ctrl_ctrl_rtt_ref_us(4);
    assert(rate_ctrl_step(&st, 45, 0.0f, 0.0f, 2000, 30, ref4) == RATE_ACT_HOLD && st.rung == 4);
    assert(rate_ctrl_step(&st, 45, 0.0f, 0.0f, 2000, 30, ref4) == RATE_ACT_HOLD && st.rung == 4);

    /* 4 clean epochs at HT20 MCS4L(4) shortcut directly back to HT40 MCS4L(8) when SNR allows */
    for (int i = 0; i < 3; i++) {
        assert(rate_ctrl_step(&st, 45, 0.2f, 0.0f, 2000, 25, ref4) == RATE_ACT_HOLD);
    }
    a = rate_ctrl_step(&st, 45, 0.2f, 0.0f, 2000, 25, ref4);
    assert(a == RATE_ACT_BW_UP && st.rung == 8);

    /* RTT bloat fast-down requires PER >= 6% AND p95 > 5*ref AND n >= 20 (below 10% PER fast-down) */
    uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8);
    assert(rate_ctrl_step(&st, 45, 5.9f, 0.0f, ref8 * 6U, RATE_CTRL_MIN_RTT_SAMPLES, ref8) == RATE_ACT_HOLD);
    assert(st.rung == 8);
    assert(rate_ctrl_step(&st, 45, 7.5f, 0.0f, ref8 * 6U, RATE_CTRL_MIN_RTT_SAMPLES - 1, ref8) == RATE_ACT_HOLD);
    assert(st.rung == 8);
    assert(rate_ctrl_step(&st, 45, 7.5f, 0.0f, ref8 * 5U, RATE_CTRL_MIN_RTT_SAMPLES, ref8) == RATE_ACT_HOLD);
    assert(st.rung == 8);
    /* Crossing HT40 MCS4L(8) -> HT20 lands on HT20 MCS4L(4), preserving 16-QAM 3/4 (+3 dB BW gain) */
    a = rate_ctrl_step(&st, 45, 7.5f, 0.0f, ref8 * 5U + 1U, RATE_CTRL_MIN_RTT_SAMPLES, ref8);
    assert(a == RATE_ACT_BW_DOWN && st.rung == 4);

    /* 5m field regression: Ch13 HT40 MCS4L burst interference must NOT land on fragile 64-QAM MCS7L(7),
     * must recover directly 4 -> 8 (HT40 MCS4L) after 2 holdoff + 4 clean epochs, and fall back to
     * 4 -> 5 (HT20 MCS5L) if rung 8 is on probe cooldown */
    {
        int r0 = rate_ctrl_choose_initial_rung(45, true);
        assert(r0 == 8); /* Starts safely at HT40 MCS4L instead of collapsing at MCS6L */
        rate_ctrl_state_t f5;
        rate_ctrl_init(&f5, r0, true);
        f5.fast_ramp_epochs = 0;
        /* Burst interference (27.6% PER) triggers BW_HT20_DOWN -> HT20 MCS4L (rung 4), never MCS7L (7) */
        assert(rate_ctrl_step(&f5, 43, 27.6f, 0.40f, 0, 0, 0) == RATE_ACT_BW_DOWN);
        assert(f5.rung == 4);
        /* 2 holdoff + 4 clean epochs -> direct BW_HT40_UP 4 -> 8 */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&f5, 43, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&f5, 43, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&f5, 43, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_BW_UP);
        assert(f5.rung == 8);
        /* If that HT40 probe fails -> reverts to 4 and puts rung 8 on cooldown;
         * the HT20 MCS4L..7L -> HT40 MCS4L shortcut bypasses cooldown when SNR >= 32 dB
         * (min_snr_db[8] + RATE_HYST_SNR_MARGIN_DB), but does NOT bypass SNR below 32 dB. */
        assert(rate_ctrl_step(&f5, 43, 25.0f, 2.0f, 0, 0, 0) == RATE_ACT_BW_DOWN);
        assert(f5.rung == 4 && f5.last_was_probe_revert && f5.probe_cooldown[8] == 8);
        assert(rate_ctrl_step(&f5, 32, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_HOLD); /* 1 probe-revert holdoff */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&f5, 32, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&f5, 32, 0.0f, 10.5f, 0, 0, 0) == RATE_ACT_BW_UP);
        assert(f5.rung == 8);
    }

    /* HT20 MCS4L..MCS7L (rungs 4..7) -> HT40 MCS4L (rung 8) shortcut:
     * - At SNR >= 32 dB (min_snr_db[8]+3): bypasses probe_cooldown[8] (steady-state and fast-ramp).
     * - At low SNR (23..31 dB): must NOT jump to HT40 MCS4L (stays within HT20). */
    for (int start_r = 4; start_r <= 7; start_r++) {
        rate_ctrl_state_t sc;
        rate_ctrl_init(&sc, start_r, true);
        sc.fast_ramp_epochs = 0;
        sc.probe_cooldown[8] = 20;
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&sc, 32, 0.1f, 15.0f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&sc, 32, 0.1f, 15.0f, 0, 0, 0) == RATE_ACT_BW_UP);
        assert(sc.rung == 8);

        /* Also verify fast-ramp does not override shortcut with +2 same-BW jump when SNR >= 32 dB */
        rate_ctrl_init(&sc, start_r, true);
        sc.probe_cooldown[8] = 16;
        assert(rate_ctrl_step(&sc, 32, 0.0f, 15.0f, 0, 0, 0) == RATE_ACT_BW_UP);
        assert(sc.rung == 8);

        /* Low-SNR guard (H1): SNR 28 dB (< 32 dB) must never jump to HT40 MCS4L (rung 8) */
        rate_ctrl_init(&sc, start_r, true);
        for (int i = 0; i < 10; i++) {
            rate_ctrl_action_t la = rate_ctrl_step(&sc, 28, 0.0f, 15.0f, 0, 0, 0);
            assert(la != RATE_ACT_BW_UP);
            assert(sc.rung <= RATE_CTRL_MAX_HT20_RUNG);
        }
    }

    /* Adaptive cap (1): MCS7L HW-retry stall (5 Mbps, PER 3%, high SNR) steps down within 2 epochs */
    {
        rate_ctrl_state_t st7;
        rate_ctrl_init(&st7, 9, true); /* HT40 MCS5L */
        st7.fast_ramp_epochs = 0;
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
        uint32_t ref11 = rate_ctrl_ctrl_rtt_ref_us(11);
        /* Establish MCS5L EWMA ~30 Mbps */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&st7, 58, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(st7.rung_ewma_mbps[9] > 29.5f);
        /* Simulate already operating at MCS7L (rung 11) */
        st7.rung = 11;
        st7.clean_epochs = 0;
        st7.just_stepped_up = false;
        /* Non-saturated epoch (goodput_mbps == 0.0f) must NOT trigger goodput-reversal down-step */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&st7, 58, 3.0f, 0.0f, 4000, 30, ref11) == RATE_ACT_HOLD);
            assert(st7.rung == 11);
        }
        /* Saturated MCS7L stall: 5 Mbps, PER 3%, SNR 58 dB -> 2 epochs to FAST_DOWN */
        assert(rate_ctrl_step(&st7, 58, 3.0f, 5.0f, 35000, 30, ref11) == RATE_ACT_HOLD);
        assert(st7.rung == 11 && st7.gp_rev_epochs == 1);
        assert(rate_ctrl_step(&st7, 58, 3.0f, 5.0f, 35000, 30, ref11) == RATE_ACT_FAST_DOWN);
        assert(st7.rung == 10 && st7.cap_fail_cnt[11] == 1);
    }

    /* Adaptive cap (2): 2 consecutive failures lower soft_cap_rung and back off 30 -> 60 -> 120 epochs */
    {
        rate_ctrl_state_t cap;
        rate_ctrl_init(&cap, 9, true); /* HT40 MCS5L */
        cap.fast_ramp_epochs = 0;
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
        uint32_t ref10 = rate_ctrl_ctrl_rtt_ref_us(10);
        /* Failure 1 of rung 10 */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(cap.rung == 10);
        assert(rate_ctrl_step(&cap, 56, 2.0f, 12.0f, 12000, 30, ref10) == RATE_ACT_FAST_DOWN);
        assert(cap.rung == 9 && cap.cap_fail_cnt[10] == 1 && cap.soft_cap_rung == 12);

        /* Wait out probe_cooldown[10]=8 (10% tax payoff 18M / 3M = 6 ep finishes within cooldown) -> Failure 2 */
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(cap.rung == 10);
        assert(rate_ctrl_step(&cap, 56, 2.0f, 12.0f, 12000, 30, ref10) == RATE_ACT_FAST_DOWN);
        assert(cap.rung == 9 && cap.soft_cap_rung == 9 && cap.cap_backoff_stage == 0 && cap.cap_probe_timer == 30);

        /* Must stay capped at rung 9 for 29 epochs while cap_probe_timer > 0 */
        for (int i = 0; i < 29; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
            assert(cap.rung == 9);
        }
        assert(cap.cap_probe_timer == 1);
        /* Epoch 30 expires timer (clean_epochs becomes 1), then 3 more clean epochs re-probe rung 10 */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(cap.rung == 10 && cap.cap_probe_active);
        /* Re-probe fails -> backoff doubles to 60 epochs */
        assert(rate_ctrl_step(&cap, 56, 2.0f, 12.0f, 12000, 30, ref10) == RATE_ACT_FAST_DOWN);
        assert(cap.rung == 9 && cap.soft_cap_rung == 9 && cap.cap_backoff_stage == 1 && cap.cap_probe_timer == 60);

        /* Stay capped for 59 epochs, then re-probe fails -> backoff doubles to 120 epochs */
        for (int i = 0; i < 59; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
            assert(cap.rung == 9);
        }
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&cap, 56, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(cap.rung == 10 && cap.cap_probe_active);
        assert(rate_ctrl_step(&cap, 56, 2.0f, 12.0f, 12000, 30, ref10) == RATE_ACT_FAST_DOWN);
        assert(cap.rung == 9 && cap.cap_backoff_stage == 2 && cap.cap_probe_timer == 120);

        /* Channel retreat resets adaptive cap state cleanly */
        rate_ctrl_trigger_fast_ramp(&cap);
        assert(cap.soft_cap_rung == 12 && cap.cap_probe_timer == 0 && cap.cap_backoff_stage == 0);
        assert(cap.rung_ewma_mbps[9] == 0.0f && cap.cap_fail_cnt[10] == 0);
    }

    /* Adaptive cap (2b): TX-power-compensated max-power-equivalent SNR prevents false unlock on TPC restore */
    {
        assert(rate_ctrl_equiv_max_pwr_snr(60, 78, 78) == 60); /* 19.5 dBm -> 0 dB offset */
        assert(rate_ctrl_equiv_max_pwr_snr(60, 62, 78) == 64); /* 15.5 dBm -> +4.0 dB offset */
        assert(rate_ctrl_equiv_max_pwr_snr(59, 52, 78) == 66); /* 13.0 dBm -> +6.5 dB -> +7 dB rounded */
        assert(rate_ctrl_equiv_max_pwr_snr(59, 0, 78) == 59);  /* invalid/zero -> unchanged */

        rate_ctrl_state_t pcap;
        rate_ctrl_init(&pcap, 11, true); /* HT40 MCS7L */
        pcap.fast_ramp_epochs = 0;
        uint32_t ref11 = rate_ctrl_ctrl_rtt_ref_us(11);
        uint32_t ref12 = rate_ctrl_ctrl_rtt_ref_us(12);
        int eq_max = rate_ctrl_equiv_max_pwr_snr(66, 78, 78); /* 66 dB at 19.5 dBm */
        int eq_s2  = rate_ctrl_equiv_max_pwr_snr(59, 52, 78); /* 59 + 7 = 66 dB at 13.0 dBm */

        /* 2 failures on MCS7S (rung 12) while at 13.0 dBm (eff_snr=59, equiv=66) lower soft_cap to 11 */
        for (int f = 0; f < 2; f++) {
            int wait_ep = (f == 0) ? 3 : 10;
            for (int i = 0; i < wait_ep; i++) {
                assert(rate_ctrl_step_ex(&pcap, 66, 0.0f, 38.0f, 3500, 30, ref11, eq_max) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step_ex(&pcap, 66, 0.0f, 38.0f, 3500, 30, ref11, eq_max) == RATE_ACT_SLOW_UP);
            assert(pcap.rung == 12);
            assert(rate_ctrl_step_ex(&pcap, 59, 4.0f, 12.0f, 4000, 30, ref12, eq_s2) == RATE_ACT_FAST_DOWN);
        }
        assert(pcap.rung == 11 && pcap.soft_cap_rung == 11 && pcap.cap_probe_timer == 30 && pcap.cap_snr_db == 66);

        /* Returning to 19.5 dBm (eff_snr=66, +7 dB raw jump over 59, but equiv=66 == cap_snr_db)
         * MUST NOT trigger false SNR early-unlock! */
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step_ex(&pcap, 66, 0.0f, 38.0f, 3500, 30, ref11, eq_max) == RATE_ACT_HOLD);
            assert(pcap.rung == 11 && pcap.cap_snr_improve_epochs == 0);
        }
        assert(pcap.cap_probe_timer == 20);

        /* True +6 dB propagation improvement (equiv = 72 >= 66 + 6) for 4 clean epochs DOES unlock early */
        int eq_better = rate_ctrl_equiv_max_pwr_snr(72, 78, 78);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step_ex(&pcap, 72, 0.0f, 38.0f, 3500, 30, ref11, eq_better) == RATE_ACT_HOLD);
            assert(pcap.cap_probe_timer > 0);
        }
        assert(rate_ctrl_step_ex(&pcap, 72, 0.0f, 38.0f, 3500, 30, ref11, eq_better) == RATE_ACT_HOLD);
        assert(pcap.cap_probe_timer == 0);
    }

    /* Adaptive cap (3): near-range upper rungs maintaining goodput must NOT lower soft_cap_rung */
    {
        rate_ctrl_state_t nr;
        rate_ctrl_init(&nr, 9, true);
        nr.fast_ramp_epochs = 0;
        const float gp_by_rung[4] = { 30.0f, 34.0f, 38.0f, 41.0f };
        for (int r = 9; r < 12; r++) {
            uint32_t ref = rate_ctrl_ctrl_rtt_ref_us(r);
            for (int i = 0; i < 3; i++) {
                assert(rate_ctrl_step(&nr, 62, 0.1f, gp_by_rung[r - 9], 3500, 30, ref) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&nr, 62, 0.1f, gp_by_rung[r - 9], 3500, 30, ref) == RATE_ACT_SLOW_UP);
            assert(nr.rung == r + 1);
        }
        uint32_t ref12 = rate_ctrl_ctrl_rtt_ref_us(12);
        for (int i = 0; i < 20; i++) {
            assert(rate_ctrl_step(&nr, 62, 0.2f, 41.0f, 3500, 30, ref12) == RATE_ACT_HOLD);
        }
        assert(nr.rung == 12 && nr.soft_cap_rung == 12 && nr.cap_probe_timer == 0);
    }

    /* Adaptive cap (4): SNR +6 dB improvement unlocks re-probe immediately and promotes on 3x >= 1.02x */
    {
        rate_ctrl_state_t snr;
        rate_ctrl_init(&snr, 9, true);
        snr.fast_ramp_epochs = 0;
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
        uint32_t ref10 = rate_ctrl_ctrl_rtt_ref_us(10);
        /* Trigger soft cap at rung 9 with SNR=52 dB */
        for (int attempt = 0; attempt < 2; attempt++) {
            int hold = (attempt == 0) ? 3 : 10;
            for (int i = 0; i < hold; i++) {
                assert(rate_ctrl_step(&snr, 52, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&snr, 52, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
            assert(rate_ctrl_step(&snr, 52, 2.0f, 12.0f, 12000, 30, ref10) == RATE_ACT_FAST_DOWN);
        }
        assert(snr.soft_cap_rung == 9 && snr.cap_probe_timer == 30 && snr.cap_snr_db == 52);
        /* 1 holdoff epoch at SNR 52 */
        assert(rate_ctrl_step(&snr, 52, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        /* 4 clean epochs at SNR 58 (+6 dB) -> unlocks cap_probe_timer immediately */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&snr, 58, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
            assert(snr.cap_probe_timer > 0);
        }
        assert(rate_ctrl_step(&snr, 58, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        assert(snr.cap_probe_timer == 0 && snr.probe_cooldown[10] == 0);
        /* 3 more clean epochs -> re-probe rung 10 */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&snr, 58, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&snr, 58, 0.2f, 30.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(snr.rung == 10 && snr.cap_probe_active);
        /* 3 clean epochs (PER < 1%) at 34 Mbps (>= 30 * 1.02) promote soft_cap_rung -> 10 */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&snr, 58, 0.2f, 34.0f, 3800, 30, ref10) == RATE_ACT_HOLD);
            assert(snr.cap_probe_active && snr.soft_cap_rung == 9);
        }
        assert(rate_ctrl_step(&snr, 58, 0.2f, 34.0f, 3800, 30, ref10) == RATE_ACT_HOLD);
        assert(!snr.cap_probe_active && snr.soft_cap_rung == 10 && snr.cap_backoff_stage == 0);
    }

    /* rate_ctrl_set_max_rung() API: hard clamp + HT20-only clamp */
    {
        rate_ctrl_state_t lim;
        rate_ctrl_init(&lim, 11, true);
        rate_ctrl_set_max_rung(&lim, 9);
        assert(lim.max_rung == 9 && lim.soft_cap_rung == 9 && lim.rung == 9);
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step(&lim, 62, 0.0f, 32.0f, 3500, 30, ref9) == RATE_ACT_HOLD);
            assert(lim.rung == 9);
        }
        rate_ctrl_state_t ht20;
        rate_ctrl_init(&ht20, 5, false);
        rate_ctrl_set_max_rung(&ht20, 12);
        assert(ht20.max_rung == RATE_CTRL_MAX_HT20_RUNG && ht20.soft_cap_rung == RATE_CTRL_MAX_HT20_RUNG);
    }

    /* Adaptive cap (5): 5m Ch13 field regression (learn300 MCS4L lock-in)
     * - Temporary interference drops soft_cap_rung to MCS4L (8) at ~12 Mbps, SNR 45 dB.
     * - When interference clears WITHOUT +6 dB SNR jump (SNR stays 46 dB, MCS4L rises to 22 Mbps),
     *   goodput-recovery unlock re-probes MCS5L (9) and promotes soft_cap_rung back to 9 on
     *   healthy 21-23 Mbps (even with normal +-5% jitter below MCS4L peak).
     * - Also verifies stale RTT p95 window on a clean (PER 0.1%) recovering epoch does NOT demote MCS5L. */
    {
        rate_ctrl_state_t rec5;
        rate_ctrl_init(&rec5, 8, true); /* HT40 MCS4L */
        rec5.fast_ramp_epochs = 0;
        uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8);
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);

        /* 2 failed MCS5L probes during interference (MCS4L ~12 Mbps, SNR 45 dB; 10% tax = 7 ep <= cooldown) */
        for (int attempt = 0; attempt < 2; attempt++) {
            int hold = (attempt == 0) ? 3 : 10;
            for (int i = 0; i < hold; i++) {
                assert(rate_ctrl_step(&rec5, 45, 0.2f, 12.0f, 12000, 28, ref8) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&rec5, 45, 0.2f, 12.0f, 12000, 28, ref8) == RATE_ACT_SLOW_UP);
            assert(rec5.rung == 9);
            assert(rate_ctrl_step(&rec5, 44, 2.8f, 4.0f, 52000, 28, ref9) == RATE_ACT_FAST_DOWN);
            assert(rec5.rung == 8);
        }
        assert(rec5.soft_cap_rung == 8 && rec5.cap_probe_timer == 30 && rec5.cap_gp_mbps > 11.5f);

        /* Interference clears: SNR stays 46 dB (only +2 dB, no SNR unlock), MCS4L rises to 22 Mbps */
        assert(rate_ctrl_step(&rec5, 46, 0.0f, 22.0f, 6500, 29, ref8) == RATE_ACT_HOLD); /* holdoff */
        for (int i = 0; i < 4; i++) {
            assert(rate_ctrl_step(&rec5, 46, 0.0f, 22.0f, 6500, 29, ref8) == RATE_ACT_HOLD);
            assert(rec5.cap_probe_timer > 0);
        }
        /* 6th consecutive clean +25% goodput epoch unlocks cap_probe_timer immediately */
        assert(rate_ctrl_step(&rec5, 46, 0.0f, 22.0f, 6500, 29, ref8) == RATE_ACT_HOLD);
        assert(rec5.cap_probe_timer == 0 && rec5.probe_cooldown[9] == 0);

        /* 3 more clean epochs -> re-probes MCS5L (rung 9) */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&rec5, 46, 0.1f, 22.0f, 6300, 29, ref8) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&rec5, 46, 0.1f, 19.91f, 6300, 29, ref8) == RATE_ACT_SLOW_UP);
        assert(rec5.rung == 9 && rec5.cap_probe_active);

        /* Exact ep=588..590 values (23.32, 21.27, 21.76 Mbps, PER 0.0-0.5%) promote soft_cap_rung -> 9 */
        assert(rate_ctrl_step(&rec5, 47, 0.0f, 23.32f, 6300, 29, ref9) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&rec5, 47, 0.1f, 21.27f, 6300, 28, ref9) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&rec5, 47, 0.5f, 21.76f, 6150, 28, ref9) == RATE_ACT_HOLD);
        assert(!rec5.cap_probe_active && rec5.soft_cap_rung == 9 && rec5.rung == 9);

        /* Stale RTT window on clean recovering MCS5L (PER 0.1%, 18.31M vs 21.5M EWMA) must NOT demote */
        assert(rate_ctrl_step(&rec5, 49, 1.4f, 10.23f, 32466, 22, ref9) == RATE_ACT_HOLD);
        assert(rec5.gp_rev_epochs == 1);
        assert(rate_ctrl_step(&rec5, 51, 0.1f, 18.31f, 32466, 22, ref9) == RATE_ACT_HOLD);
        assert(rec5.rung == 9 && rec5.gp_rev_epochs == 0);
    }

    /* Adaptive cap (6): 5m Ch13 field regression (learn300b HT20 MCS4L lock-in)
     * - HT40 MCS4L (8) fails twice -> soft_cap_rung drops to 7 (resting at HT20 MCS4L = 4).
     * - Fragile HT20 MCS5L (5, 64-QAM) fails twice during cooldown -> must NOT lower soft_cap_rung
     *   below 7 or block the HT20 MCS4L (4) -> HT40 MCS4L (8) shortcut.
     * - On timer expiry, HT20 MCS4L (4) shortcuts directly via BW_HT40_UP -> HT40 MCS4L (8),
     *   promotes soft_cap_rung -> 8, and does not falsely revert healthy HT40 MCS5L (26.44M)
     *   after a single-epoch HT40 MCS4L peak (31.21M). */
    {
        rate_ctrl_state_t ht;
        rate_ctrl_init(&ht, 4, true); /* HT20 MCS4L */
        ht.fast_ramp_epochs = 0;
        uint32_t ref4 = rate_ctrl_ctrl_rtt_ref_us(4);
        uint32_t ref5 = rate_ctrl_ctrl_rtt_ref_us(5);
        uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8);
        uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);

        /* 2 failed HT40 MCS4L (8) probes from HT20 MCS4L (4) -> soft_cap_rung = 7, timer = 30 */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&ht, 50, 0.0f, 15.0f, 9000, 28, ref4) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&ht, 50, 0.0f, 15.0f, 9000, 28, ref4) == RATE_ACT_BW_UP);
        assert(ht.rung == 8);
        assert(rate_ctrl_step(&ht, 46, 0.8f, 5.5f, 31000, 29, ref8) == RATE_ACT_BW_DOWN);
        assert(ht.rung == 4 && ht.cap_fail_cnt[8] == 1 && ht.soft_cap_rung == 12);

        /* Shortcut is not blocked by cooldown -> 2nd HT40 MCS4L (8) probe fails -> soft_cap_rung = 7 */
        assert(rate_ctrl_step(&ht, 50, 0.0f, 15.0f, 9000, 28, ref4) == RATE_ACT_HOLD); /* holdoff */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&ht, 50, 0.0f, 15.0f, 9000, 28, ref4) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&ht, 50, 0.0f, 15.0f, 9000, 28, ref4) == RATE_ACT_BW_UP);
        assert(ht.rung == 8);
        assert(rate_ctrl_step(&ht, 48, 0.5f, 6.0f, 25000, 28, ref8) == RATE_ACT_BW_DOWN);
        assert(ht.rung == 4 && ht.soft_cap_rung == 7 && ht.cap_probe_timer == 30);

        /* Run 35 epochs at HT20 MCS4L (18 Mbps): even if HT20 MCS5L (5) fails again during
         * cap_probe_timer, soft_cap_rung MUST stay 7 and HT40 MCS4L (8) MUST be re-probed! */
        bool reprobed_ht40 = false;
        for (int e = 0; e < 45; e++) {
            rate_ctrl_action_t act = rate_ctrl_step(&ht, 50, 0.0f, 18.0f, 9000, 28, ref4);
            assert(ht.soft_cap_rung >= 7);
            if (ht.rung == 5) {
                /* Simulate fragile HT20 MCS5L collapse (0.34 Mbps, PER 55%) */
                assert(rate_ctrl_step(&ht, 47, 55.6f, 0.34f, 200000, 24, ref5) == RATE_ACT_FAST_DOWN);
                assert(ht.rung == 4 && ht.soft_cap_rung == 7);
            } else if (act == RATE_ACT_BW_UP && ht.rung == 8) {
                reprobed_ht40 = true;
                break;
            }
        }
        assert(reprobed_ht40 && ht.rung == 8 && ht.cap_probe_active);

        /* 3 clean epochs at HT40 MCS4L (23 Mbps) promote soft_cap_rung -> 8 */
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&ht, 49, 0.0f, 23.0f, 5000, 28, ref8) == RATE_ACT_HOLD);
        }
        assert(!ht.cap_probe_active && ht.soft_cap_rung == 8 && ht.rung == 8);

        /* 2 more clean epochs at 23M, then single-epoch peak at HT40 MCS4L (31.21M) -> SLOW_UP to MCS5L;
         * healthy HT40 MCS5L (26.44M, PER 0%) must NOT falsely revert against the single-epoch peak */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&ht, 49, 0.0f, 23.0f, 5000, 28, ref8) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&ht, 49, 0.0f, 31.21f, 4772, 28, ref8) == RATE_ACT_SLOW_UP);
        assert(ht.rung == 9);
        assert(rate_ctrl_step(&ht, 49, 0.0f, 26.44f, 4772, 28, ref9) == RATE_ACT_HOLD);
        assert(ht.rung == 9 && !ht.last_was_probe_revert);
    }

    /* Adaptive cap (7): General bidirectional goodput selection & probe-tax accounting
     * (A) Replay espnow-ch13tpc-1m2-20261219.log (cold start MCS6L, unmeasured MCS5L):
     *     down-probes MCS5L when MCS6L drops below 0.65 * nominal(MCS5L), keeps MCS5L on win,
     *     and caps soft_cap_rung = 9 when MCS6L fails re-probe.
     * (B) External CCA contention (unlike 1m log: MCS6L=15M > MCS5L=12M):
     *     down-probes MCS5L once, sees MCS5L is worse, immediately reverts to MCS6L with backoff.
     * (C) Mid-range HT20 MCS5L collapse (unlike 1m log: HT20 rung 5 at 9M vs rung 4 at 13M):
     *     same rung-agnostic mechanism pulls down to HT20 MCS4L and caps at rung 4.
     * (D) Probe-tax accounting: a catastrophic up-probe (24M -> 2M, 22M loss) defers re-probing
     *     until 5% budget pays off the debt (~18 epochs), bounding amortized probe overhead <= 5%.
     * (E) Non-saturated guard (goodput_mbps == 0.0f): never down-probes or accrues tax debt. */
    {
        /* (A) 1m MCS6L collapse replay */
        rate_ctrl_state_t nr6;
        rate_ctrl_init(&nr6, 10, true); /* Cold start at HT40 MCS6L */
        uint32_t ref9  = rate_ctrl_ctrl_rtt_ref_us(9);
        uint32_t ref10 = rate_ctrl_ctrl_rtt_ref_us(10);
        uint32_t ref11 = rate_ctrl_ctrl_rtt_ref_us(11);

        assert(rate_ctrl_step(&nr6, 48, 0.2f, 26.08f, 12869, 4, ref10) == RATE_ACT_SLOW_UP);
        assert(nr6.rung == 11);
        assert(rate_ctrl_step(&nr6, 50, 0.8f, 21.42f, 25252, 9, ref11) == RATE_ACT_FAST_DOWN);
        assert(nr6.rung == 10 && nr6.last_was_probe_revert && nr6.probe_tax_debt_mbps > 4.0f);

        const float clean_gp[6] = { 29.20f, 28.59f, 28.56f, 28.69f, 28.74f, 26.83f };
        for (int i = 0; i < 6; i++) {
            assert(rate_ctrl_step(&nr6, 49, 0.3f, clean_gp[i], 5800, 29, ref10) == RATE_ACT_HOLD);
        }
        assert(nr6.rung == 10 && nr6.rung_ewma_mbps[9] == 0.0f && nr6.probe_tax_debt_mbps == 0.0f);

        /* MCS6L collapses below 0.50 * nominal(9) = 14.22 Mbps for 2 epochs -> down-probes MCS5L */
        assert(rate_ctrl_step(&nr6, 48, 0.5f, 13.22f, 7868, 26, ref10) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&nr6, 48, 0.5f, 13.50f, 7868, 26, ref10) == RATE_ACT_FAST_DOWN);
        assert(nr6.rung == 9 && nr6.just_probed_down);

        /* Down-probe wins: MCS5L delivers 17.5 Mbps -> stays on MCS5L, sets settling cooldown (no cascade!),
         * backs off MCS6L probe_cooldown[10] = 8, and does NOT prematurely count a cap_fail_cnt strike */
        assert(rate_ctrl_step(&nr6, 48, 0.2f, 17.5f, 4500, 28, ref9) == RATE_ACT_HOLD);
        assert(nr6.rung == 9 && nr6.rung_ewma_mbps[9] > 17.0f && nr6.cap_fail_cnt[10] == 0 &&
               nr6.probe_cooldown[10] == 8 && nr6.down_probe_cooldown[9] == 8);

        /* Even if MCS5L dips to 15.7-16.1 Mbps (as in downprobe-1m log L8-L9), must NOT cascade to MCS4L! */
        assert(rate_ctrl_step(&nr6, 48, 0.1f, 17.6f, 4500, 28, ref9) == RATE_ACT_HOLD); /* holdoff */
        assert(rate_ctrl_step(&nr6, 48, 0.2f, 15.7f, 4500, 28, ref9) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&nr6, 48, 0.2f, 16.1f, 4500, 28, ref9) == RATE_ACT_HOLD);
        assert(nr6.rung == 9);

        /* (B) External CCA contention (MCS6L=13M > MCS5L=10M): down-probe reverts up with backoff */
        rate_ctrl_state_t cca;
        rate_ctrl_init(&cca, 10, true);
        cca.fast_ramp_epochs = 0;
        assert(rate_ctrl_step(&cca, 48, 0.2f, 13.0f, 6000, 28, ref10) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&cca, 48, 0.2f, 13.0f, 6000, 28, ref10) == RATE_ACT_FAST_DOWN);
        assert(cca.rung == 9 && cca.just_probed_down);
        assert(rate_ctrl_step(&cca, 48, 0.2f, 10.0f, 6000, 28, ref9) == RATE_ACT_SLOW_UP);
        assert(cca.rung == 10 && cca.last_was_probe_revert && cca.down_probe_cooldown[10] == 8 && cca.probe_tax_debt_mbps > 2.5f);
        /* Must NOT down-probe again while MCS5L EWMA is known to be lower (10M < 13M) */
        for (int i = 0; i < 12; i++) {
            rate_ctrl_action_t act = rate_ctrl_step(&cca, 48, 0.2f, 13.0f, 6000, 28, ref10);
            assert(act != RATE_ACT_FAST_DOWN && act != RATE_ACT_BW_DOWN);
        }

        /* (C) Mid-range HT20 MCS5L collapse (rung 5 at 7.5M < 0.50*nominal(4)=8.33M, MCS4L=13M) */
        rate_ctrl_state_t ht20;
        rate_ctrl_init(&ht20, 5, false);
        ht20.fast_ramp_epochs = 0;
        uint32_t ref4 = rate_ctrl_ctrl_rtt_ref_us(4);
        uint32_t ref5 = rate_ctrl_ctrl_rtt_ref_us(5);
        assert(rate_ctrl_step(&ht20, 32, 0.3f, 7.5f, 6000, 28, ref5) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&ht20, 32, 0.3f, 7.5f, 6000, 28, ref5) == RATE_ACT_FAST_DOWN);
        assert(ht20.rung == 4 && ht20.just_probed_down);
        assert(rate_ctrl_step(&ht20, 32, 0.2f, 13.0f, 5000, 28, ref4) == RATE_ACT_HOLD);
        assert(ht20.rung == 4 && ht20.probe_cooldown[5] == 8 && ht20.down_probe_cooldown[4] == 8);

        /* (D) Dip-guard + 10% probe-tax accounting:
         * - Launching SLOW_UP is deferred on a < 0.85x dip (like downprobe-1m L21/L77/L94), then fires on recovery.
         * - Catastrophic 24M -> 2M probe (loss=22M) caps debt at 10% budget (10 ep), avoiding 17-30 ep starvation. */
        rate_ctrl_state_t tax;
        rate_ctrl_init(&tax, 9, true);
        tax.fast_ramp_epochs = 0;
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&tax, 56, 0.1f, 24.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        /* 4th epoch dips to 16.0M (< 0.85 * 24M) -> deferred (HOLD), then fires immediately on 24.0M recovery */
        assert(rate_ctrl_step(&tax, 56, 0.1f, 16.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        assert(tax.rung == 9 && tax.clean_epochs == 4);
        assert(rate_ctrl_step(&tax, 56, 0.1f, 24.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(tax.rung == 10);
        assert(rate_ctrl_step(&tax, 56, 2.0f, 2.0f, 15000, 30, ref10) == RATE_ACT_FAST_DOWN);
        assert(tax.rung == 9 && tax.probe_tax_debt_mbps > 19.0f);
        /* 10% budget pays off ~20M loss in 9-10 epochs (right alongside 8-ep cooldown + 4 clean = 10 HOLDs) */
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step(&tax, 56, 0.1f, 24.0f, 4000, 30, ref9) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&tax, 56, 0.1f, 24.0f, 4000, 30, ref9) == RATE_ACT_SLOW_UP);
        assert(tax.rung == 10 && tax.probe_tax_debt_mbps == 0.0f);

        /* (E) Non-saturated guard: goodput_mbps == 0.0f never triggers down-probe or tax debt.
         * Use SNR=44 dB (>= MCS6L min 38, < MCS7L step-up 42+3=45) so SLOW_UP is ineligible. */
        rate_ctrl_state_t ns;
        rate_ctrl_init(&ns, 10, true);
        ns.fast_ramp_epochs = 0;
        for (int i = 0; i < 6; i++) {
            assert(rate_ctrl_step(&ns, 44, 0.5f, 0.0f, 25000, 28, ref10) == RATE_ACT_HOLD);
            assert(ns.rung == 10 && !ns.just_probed_down && ns.down_probe_epochs == 0 && ns.probe_tax_debt_mbps == 0.0f);
        }

        /* (F) Long-run HT20 CCA-contention guard + soft_cap_rung=7 early unlock on HT20 MCS5L..7L
         *     (espnow-b3-300-20261219.log regression):
         *     - On HT20 MCS4L (rung 4) with PER=0% and high SNR (50 dB), a CCA goodput dip
         *       (5.5 Mbps vs stale MCS3L 16 Mbps EWMA) MUST NOT cascade down to MCS3L/MCS2L.
         *     - When soft_cap_rung == 7 (cap_probe_timer == 60, cap_gp_mbps == 15M, cap_snr_db == 50),
         *       clean recovery on HT20 MCS7L (rung 7, 24 Mbps >= 1.25 * 15M, PER=0%) MUST unlock
         *       cap_probe_timer within 6 epochs and shortcut directly back to HT40 MCS4L (8). */
        rate_ctrl_state_t cca20;
        rate_ctrl_init(&cca20, 4, true);
        cca20.fast_ramp_epochs = 0;
        cca20.soft_cap_rung = 7;
        cca20.cap_probe_timer = 60;
        cca20.cap_snr_db = 50;
        cca20.cap_gp_mbps = 15.0f;
        cca20.rung_ewma_mbps[3] = 16.0f;
        cca20.rung_ewma_age[3] = 20;
        cca20.probe_cooldown[5] = 10; /* hold at rung 4 during dip */
        for (int i = 0; i < 6; i++) {
            assert(rate_ctrl_step(&cca20, 50, 0.0f, 5.5f, 32000, 28, ref4) == RATE_ACT_HOLD);
            assert(cca20.rung == 4); /* Must NOT cascade to HT20 MCS3L/2L under 0%-PER CCA dip */
        }
        /* Now simulate operating on HT20 MCS7L (rung 7 == soft_cap_rung) with clean 24 Mbps (>= 1.25 * 15M) */
        cca20.rung = 7;
        cca20.clean_epochs = 0;
        uint32_t ref7 = rate_ctrl_ctrl_rtt_ref_us(7);
        for (int i = 0; i < 5; i++) {
            assert(rate_ctrl_step(&cca20, 46, 0.0f, 24.0f, 9000, 29, ref7) == RATE_ACT_HOLD);
            assert(cca20.cap_probe_timer > 0);
        }
        /* 6th clean epoch unlocks cap_probe_timer immediately (clean_epochs becomes 1) */
        assert(rate_ctrl_step(&cca20, 46, 0.0f, 24.0f, 9000, 29, ref7) == RATE_ACT_HOLD);
        assert(cca20.cap_probe_timer == 0 && cca20.clean_epochs == 1);
        /* Next 3 clean epochs (4 total including unlock epoch) shortcut 7 -> 8 (HT40 MCS4L) */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&cca20, 46, 0.0f, 24.0f, 9000, 29, ref7) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&cca20, 46, 0.0f, 24.0f, 9000, 29, ref7) == RATE_ACT_BW_UP);
        assert(cca20.rung == 8 && cca20.cap_probe_active);

        /* (G) Down-probe hitting hard PER collapse (espnow-b4-300 L3: 45.8% PER on MCS7L)
         *     must fall through to SEVERE_DOWN / FAST_DOWN and NEVER step UP to MCS7S! */
        rate_ctrl_state_t dp_col;
        rate_ctrl_init(&dp_col, 12, true);
        dp_col.fast_ramp_epochs = 0;
        uint32_t ref12 = rate_ctrl_ctrl_rtt_ref_us(12);
        assert(rate_ctrl_step(&dp_col, 55, 0.0f, 5.8f, 0, 0, ref12) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&dp_col, 55, 0.0f, 5.8f, 0, 0, ref12) == RATE_ACT_FAST_DOWN);
        assert(dp_col.rung == 11 && dp_col.just_probed_down);
        assert(rate_ctrl_step(&dp_col, 46, 45.8f, 0.61f, 0, 0, ref11) == RATE_ACT_FAST_DOWN);
        assert(dp_col.rung == 9); /* Severe PER (>=35%) drops 11 -> 9, never up to 12 */

        /* (G2) Candidate 3: RETRY-regime down-probe (link_obs LINK_OBS_RETRY hint):
         * - CLEAN/CCA (retry_regime=false) never triggers down-probe when gp >= 0.50*nominal(dr)
         * - 2 consecutive LINK_OBS_RETRY epochs trigger a reversible 1-ep down-probe
         * - Lower rung win (>=95%) keeps lower rung & backs off upper rung
         * - Lower rung loss reverts immediately & sets exponential down_probe_cooldown + tax */
        {
            rate_ctrl_state_t rdp;
            rate_ctrl_init(&rdp, 9, true); /* HT40 MCS5L (dr=MCS4L nominal ~25.4M, 50%=12.7M) */
            rate_ctrl_set_max_rung(&rdp, 9); /* Isolate down-probe behavior from steady-state SLOW_UP */
            rdp.fast_ramp_epochs = 0;
            uint32_t r9 = rate_ctrl_ctrl_rtt_ref_us(9);
            uint32_t r8 = rate_ctrl_ctrl_rtt_ref_us(8);

            for (int i = 0; i < 4; i++) {
                rate_ctrl_note_retry_regime(&rdp, false);
                assert(rate_ctrl_step(&rdp, 52, 0.0f, 15.8f, 3500, 28, r9) == RATE_ACT_HOLD);
                assert(rdp.rung == 9 && !rdp.just_probed_down);
            }

            rate_ctrl_note_retry_regime(&rdp, true);
            assert(rate_ctrl_step(&rdp, 52, 0.0f, 15.8f, 3500, 28, r9) == RATE_ACT_HOLD);
            assert(rdp.rung == 9 && rdp.down_probe_epochs == 1);
            rate_ctrl_note_retry_regime(&rdp, true);
            assert(rate_ctrl_step(&rdp, 52, 0.0f, 15.8f, 3500, 28, r9) == RATE_ACT_FAST_DOWN);
            assert(rdp.rung == 8 && rdp.just_probed_down && rdp.pre_probe_rung == 9);

            assert(rate_ctrl_step(&rdp, 52, 0.0f, 20.5f, 3200, 28, r8) == RATE_ACT_HOLD);
            assert(rdp.rung == 8 && rdp.probe_cooldown[9] == 8 && rdp.down_probe_cooldown[8] == 8);

            rate_ctrl_state_t rdp2;
            rate_ctrl_init(&rdp2, 9, true);
            rate_ctrl_set_max_rung(&rdp2, 9);
            rdp2.fast_ramp_epochs = 0;
            rate_ctrl_note_retry_regime(&rdp2, true);
            assert(rate_ctrl_step(&rdp2, 52, 0.0f, 16.0f, 3500, 28, r9) == RATE_ACT_HOLD);
            rate_ctrl_note_retry_regime(&rdp2, true);
            assert(rate_ctrl_step(&rdp2, 52, 0.0f, 16.0f, 3500, 28, r9) == RATE_ACT_FAST_DOWN);
            assert(rdp2.rung == 8 && rdp2.just_probed_down);
            assert(rate_ctrl_step(&rdp2, 52, 0.0f, 11.0f, 3500, 28, r8) == RATE_ACT_SLOW_UP);
            assert(rdp2.rung == 9 && rdp2.last_was_probe_revert);
            assert(rdp2.down_probe_fail_cnt[9] == 1 && rdp2.down_probe_cooldown[9] == 8);
            assert(rdp2.probe_tax_debt_mbps > 0.0f && !rdp2.retry_regime_hint);
            rate_ctrl_note_retry_regime(&rdp2, true);
            assert(rate_ctrl_step(&rdp2, 52, 0.0f, 16.0f, 3500, 28, r9) == RATE_ACT_HOLD);
            assert(rdp2.rung == 9);
        }

        /* (H) Robust HT20 up-probe under 0%-PER CCA jitter (espnow-b4-300 L16-17: MCS3L 6.36M -> MCS4L 5.13M)
         *     must NOT revert on mild 19% CCA dip, while severe >35% collapse still reverts. */
        rate_ctrl_state_t h20p;
        rate_ctrl_init(&h20p, 3, true);
        h20p.fast_ramp_epochs = 0;
        uint32_t ref3 = rate_ctrl_ctrl_rtt_ref_us(3);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&h20p, 51, 0.0f, 6.36f, 0, 0, ref3) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&h20p, 51, 0.0f, 6.36f, 0, 0, ref3) == RATE_ACT_SLOW_UP);
        assert(h20p.rung == 4 && h20p.just_stepped_up);
        assert(rate_ctrl_step(&h20p, 52, 0.0f, 5.13f, 0, 0, ref4) == RATE_ACT_HOLD);
        assert(h20p.rung == 4 && !h20p.last_was_probe_revert && h20p.probe_cooldown[4] == 0);

        /* (I) Rung-agnostic LINK_OBS_CCA protection:
         *     - Under CCA (PER < 2%), HT40 64-QAM rungs skip gp_rev, down_probe, and EWMA poisoning,
         *       and pause cap_probe_active evaluation without burning cap_probe_bad_epochs.
         *     - Hard PER collapse (>= 10%) still triggers FAST_DOWN even if cca_regime is set. */
        {
            rate_ctrl_state_t cca_any;
            rate_ctrl_init(&cca_any, 11, true); /* HT40 MCS7L */
            cca_any.fast_ramp_epochs = 0;
            cca_any.rung_ewma_mbps[10] = 32.0f;
            cca_any.rung_ewma_age[10] = 5;
            cca_any.rung_ewma_mbps[11] = 34.0f;
            cca_any.rung_ewma_age[11] = 1;
            for (int i = 0; i < 4; i++) {
                rate_ctrl_note_cca_regime(&cca_any, true);
                assert(rate_ctrl_step(&cca_any, 52, 0.2f, 12.0f, 18000, 28, ref11) == RATE_ACT_HOLD);
                assert(cca_any.rung == 11 && cca_any.gp_rev_epochs == 0 && cca_any.down_probe_epochs == 0);
                assert(cca_any.rung_ewma_mbps[11] > 33.9f); /* CCA dip must not poison EWMA */
            }
            /* Pause cap_probe_active under CCA, then promote cleanly once CCA clears */
            cca_any.soft_cap_rung = 10;
            cca_any.cap_probe_active = true;
            cca_any.cap_probe_good_epochs = 1;
            cca_any.cap_probe_bad_epochs = 0;
            for (int i = 0; i < 4; i++) {
                rate_ctrl_note_cca_regime(&cca_any, true);
                assert(rate_ctrl_step(&cca_any, 52, 0.2f, 15.0f, 18000, 28, ref11) == RATE_ACT_HOLD);
                assert(cca_any.cap_probe_active && cca_any.cap_probe_good_epochs == 1 && cca_any.cap_probe_bad_epochs == 0);
            }
            for (int i = 0; i < 2; i++) {
                rate_ctrl_note_cca_regime(&cca_any, false);
                assert(rate_ctrl_step(&cca_any, 52, 0.1f, 33.0f, 4000, 28, ref11) == RATE_ACT_HOLD);
            }
            assert(!cca_any.cap_probe_active && cca_any.soft_cap_rung == 11 && cca_any.rung == 11);
            /* Hard PER >= 10% still triggers immediate FAST_DOWN even if CCA flag is set */
            rate_ctrl_note_cca_regime(&cca_any, true);
            assert(rate_ctrl_step(&cca_any, 52, 15.0f, 12.0f, 18000, 28, ref11) == RATE_ACT_FAST_DOWN);
            assert(cca_any.rung == 10);
        }

        /* (J) Counterfactual soft-cap strike rollback (works even without RTT/CCA hints):
         *     - (J1) External burst hits cap re-probe on MCS7L (20 -> 22M) and continues onto MCS6L (17.3M):
         *       stepping down did not improve goodput and MCS6L is depressed -> roll back backoff escalation
         *       (no 30 s lockout!), keep 2 s breather, and re-probe MCS7L cleanly once burst clears.
         *     - (J2) Permanent interference where lower rung is NOT depressed relative to its own EWMA:
         *       strike remains confirmed (no oscillation). */
        {
            rate_ctrl_state_t cb;
            rate_ctrl_init(&cb, 10, true); /* HT40 MCS6L */
            cb.fast_ramp_epochs = 0;
            cb.rung_ewma_mbps[10] = 32.0f;
            cb.soft_cap_rung = 10;
            cb.cap_probe_timer = 0;
            cb.cap_backoff_stage = 0;
            for (int i = 0; i < 3; i++) {
                assert(rate_ctrl_step(&cb, 52, 0.1f, 32.0f, 4000, 28, ref10) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&cb, 52, 0.1f, 32.0f, 4000, 28, ref10) == RATE_ACT_SLOW_UP);
            assert(cb.rung == 11 && cb.cap_probe_active);
            assert(rate_ctrl_step(&cb, 52, 0.1f, 33.0f, 4000, 28, ref11) == RATE_ACT_HOLD);
            assert(cb.cap_probe_good_epochs == 1);
            /* Burst hits without CCA hint: 20M then 22M triggers gp_rev -> FAST_DOWN + stage 1 (60 ep) */
            assert(rate_ctrl_step(&cb, 52, 0.2f, 20.0f, 28000, 30, ref11) == RATE_ACT_HOLD);
            assert(rate_ctrl_step(&cb, 52, 0.1f, 22.0f, 28000, 30, ref11) == RATE_ACT_FAST_DOWN);
            assert(cb.rung == 10 && cb.cap_backoff_stage == 1 && cb.cap_probe_timer == 60 && cb.cap_undo_valid);
            /* Immediate next epoch on MCS6L is ALSO depressed (17.3M <= 1.05*22M and < 0.80*32M) -> rollback! */
            assert(rate_ctrl_step(&cb, 52, 0.0f, 17.3f, 28000, 29, ref10) == RATE_ACT_HOLD);
            assert(cb.cap_backoff_stage == 0 && cb.cap_probe_timer == 0 && !cb.cap_undo_valid);
            assert(cb.probe_cooldown[11] == 4 && cb.rung_ewma_mbps[10] > 31.5f);
            /* Burst clears -> re-probes MCS7L within 7 clean epochs (3.5 s), not 60 epochs (30 s)! */
            bool reprobed = false;
            for (int i = 0; i < 8; i++) {
                rate_ctrl_action_t a = rate_ctrl_step(&cb, 52, 0.1f, 32.0f, 4000, 28, ref10);
                if (a == RATE_ACT_SLOW_UP && cb.rung == 11) {
                    reprobed = true;
                    break;
                }
            }
            assert(reprobed && cb.rung == 11 && cb.cap_probe_active);

            /* (J2) Permanent cap: lo EWMA=20M (> 0.5*nom(8)=12.68M), hi fails at 16.5M (< 0.85*20M),
             *      lo holds 17.2M (<= 1.05*16.5M, but >= 0.80*20M -> not depressed) -> strike confirmed */
            rate_ctrl_state_t perm;
            rate_ctrl_init(&perm, 9, true);
            perm.fast_ramp_epochs = 0;
            perm.rung_ewma_mbps[9] = 20.0f;
            for (int i = 0; i < 3; i++) {
                assert(rate_ctrl_step(&perm, 52, 0.1f, 20.0f, 4000, 28, ref9) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&perm, 52, 0.1f, 20.0f, 4000, 28, ref9) == RATE_ACT_SLOW_UP);
            assert(rate_ctrl_step(&perm, 52, 0.2f, 16.5f, 4000, 28, ref10) == RATE_ACT_FAST_DOWN);
            assert(perm.rung == 9 && perm.cap_fail_cnt[10] == 1 && perm.cap_undo_valid);
            assert(rate_ctrl_step(&perm, 52, 0.1f, 17.2f, 4000, 28, ref9) == RATE_ACT_HOLD);
            assert(perm.cap_fail_cnt[10] == 1 && !perm.cap_undo_valid);
        }
    }
}

static void test_tx_probe_acct(void) {
    /* P2-2: Probe-only success + all-data-fail must report 0 goodput and fire watchdog */
    tx_probe_acct_t st;
    tx_probe_acct_init(&st);

    for (int epoch = 1; epoch <= 4; epoch++) {
        for (int p = 0; p < 10; p++) {
            assert(tx_probe_acct_on_cb(&st, true, true) == true);
        }
        for (int d = 0; d < 50; d++) {
            assert(tx_probe_acct_on_cb(&st, false, false) == false);
        }
        tx_epoch_summary_t s = tx_probe_acct_finish_epoch(&st, 1458, 0.5, 4);
        assert(s.data_ok == 0);
        assert(s.data_fail == 50);
        assert(s.probe_ok == 10 && s.probe_fail == 0);
        assert(fabs(s.goodput_mbps) < 1e-9);
        assert(fabsf(s.per_pct - 100.0f) < 1e-4f);
        assert(s.watchdog_triggered == (epoch == 4));
    }
    assert(st.olla_cdb == -600); /* Probe successes did not inflate OLLA; floor clamped at -6 dB */
    /* Verify 5%-PER OLLA step ratio (-19 fail / +1 success) */
    {
        tx_probe_acct_t ot;
        tx_probe_acct_init(&ot);
        tx_probe_acct_on_cb(&ot, false, false);
        assert(ot.olla_cdb == -19);
        for (int k = 0; k < 19; k++) {
            tx_probe_acct_on_cb(&ot, false, true);
        }
        assert(ot.olla_cdb == 0);
    }

    /* P2-A regression (non-draining): missing/delayed probe CB never hijacks data CBs */
    tx_probe_acct_init(&st);
    /* Probe sent with no CB yet; 10 data CBs arrive concurrently -> all attributed to data */
    for (int d = 0; d < 10; d++) {
        assert(tx_probe_acct_on_cb(&st, false, true) == false);
    }
    /* Delayed probe CB arrives later -> attributed solely to probe_fail, zero effect on data/OLLA */
    int32_t olla_before = st.olla_cdb;
    assert(tx_probe_acct_on_cb(&st, true, false) == true);
    assert(st.olla_cdb == olla_before);
    tx_epoch_summary_t s = tx_probe_acct_finish_epoch(&st, 1458, 0.5, 4);
    assert(s.data_ok == 10 && s.data_fail == 0);
    assert(s.probe_ok == 0 && s.probe_fail == 1);
    assert(fabsf(s.per_pct) < 1e-4f);
}

static void test_vid_adapt(void) {
    vid_adapt_state_t st;
    vid_adapt_init(&st, VID_TIER_FHD, 16);

    /* 1. RF congestion raises Q (+4) first without dropping resolution immediately */
    vid_adapt_action_t a = vid_adapt_update(&st, 15.0f, 40, 2, 4);
    assert(a.changed_quality && !a.changed_tier && a.new_quality == 20);

    /* Saturate Q (16 -> 36) and trigger bad epochs -> downgrade 1080p -> 720p */
    for (int i = 0; i < 8 && st.tier == VID_TIER_FHD; i++) {
        a = vid_adapt_update(&st, 18.0f, 35, 3, 3);
    }
    assert(st.tier == VID_TIER_HD && st.jpeg_quality == 20);

    /* Clean high-rung epochs improve Q first, then upgrade back to 1080p conservatively (Q=24) */
    for (int i = 0; i < 25 && st.tier == VID_TIER_HD; i++) {
        vid_adapt_update(&st, 0.5f, 200, 0, 8);
    }
    assert(st.tier == VID_TIER_FHD && st.jpeg_quality == 24);

    /* 2. Frame-size budget control (USB CDC ~710 KB/s ceiling, 18..28 KB target deadband):
     *    Clean RF (PER=0%, rung=12, rx_fps=13.9) with 38 KB avg / 103 KB max spike MUST raise Q */
    vid_adapt_init(&st, VID_TIER_FHD, 20);
    a = vid_adapt_update_ex(&st, 0.0f, 139, 0, 12, 38300U, 103500U);
    assert(a.changed_quality && !a.changed_tier && a.new_quality == 24);

    /* Moderate overshoot (30 KB avg, 42 KB max) steps Q gently (+2) */
    a = vid_adapt_update_ex(&st, 0.0f, 210, 0, 12, 30000U, 42000U);
    assert(a.changed_quality && !a.changed_tier && a.new_quality == 26);

    /* Target deadband (22 KB avg, 30 KB max, 25 FPS): holds Q steady without oscillating */
    for (int i = 0; i < 10; i++) {
        a = vid_adapt_update_ex(&st, 0.0f, 250, 0, 12, 22000U, 30000U);
        assert(!a.changed_quality && !a.changed_tier && st.jpeg_quality == 26);
    }

    /* Simple scene below lower bound (14 KB avg, 20 KB max, 25 FPS): improves Q (-2) after 3 clean epochs */
    for (int i = 0; i < 2; i++) {
        a = vid_adapt_update_ex(&st, 0.0f, 250, 0, 12, 14000U, 20000U);
        assert(!a.changed_quality);
    }
    a = vid_adapt_update_ex(&st, 0.0f, 250, 0, 12, 14000U, 20000U);
    assert(a.changed_quality && a.new_quality == 24);

    /* Persistent oversized frames saturating q_max=36 on 1080p downgrade to 720p after 6 bad epochs */
    vid_adapt_init(&st, VID_TIER_FHD, 36);
    for (int i = 0; i < 5; i++) {
        a = vid_adapt_update_ex(&st, 0.0f, 130, 0, 12, 36000U, 50000U);
        assert(!a.changed_tier);
    }
    a = vid_adapt_update_ex(&st, 0.0f, 130, 0, 12, 36000U, 50000U);
    assert(a.changed_tier && a.new_tier == VID_TIER_HD && a.new_quality == 20);

    /* 2b. 480p Q32 fallback recovers directly to 720p Q24 in 6 clean epochs (3s) at rung>=7 */
    vid_adapt_init(&st, VID_TIER_VGA, 32);
    for (int i = 0; i < 5; i++) {
        a = vid_adapt_update_ex(&st, 0.0f, 300, 0, 7, 7500U, 7600U);
        assert(!a.changed_tier && st.tier == VID_TIER_VGA);
    }
    a = vid_adapt_update_ex(&st, 0.0f, 300, 0, 7, 7500U, 7600U);
    assert(a.changed_tier && a.new_tier == VID_TIER_HD && a.new_quality == 24);

    /* 3. High-budget (RX flash recording) mode: lifts USB 28 KB cap & locks 1080p tier */
    vid_adapt_init(&st, VID_TIER_FHD, 20);
    a = vid_adapt_update_mode(&st, 0.0f, 120, 0, 12, 45000U, 65000U, true);
    assert(!a.changed_quality && !a.changed_tier && st.jpeg_quality == 20 && st.tier == VID_TIER_FHD);
    /* Even if Q saturates at 36 on 90 KB frames during recording, resolution tier must NOT drop */
    vid_adapt_init(&st, VID_TIER_FHD, 36);
    for (int i = 0; i < 5; i++) {
        a = vid_adapt_update_mode(&st, 0.0f, 120, 0, 12, 90000U, 98000U, true);
        assert(!a.changed_tier && st.tier == VID_TIER_FHD);
    }

    /* 3b. High-rate budget (RX null-sink/no-USB): lifts dynamic-Q ceiling to 40..54 KB */
    vid_adapt_init(&st, VID_TIER_FHD, 20);
    a = vid_adapt_update_budget(&st, 0.0f, 150, 0, 12, 45000U, 50000U, VID_ADAPT_BUDGET_HIGH_RATE);
    assert(!a.changed_quality && !a.changed_tier && st.jpeg_quality == 20 && st.tier == VID_TIER_FHD);
    a = vid_adapt_update_budget(&st, 0.0f, 150, 0, 12, 57000U, 60000U, VID_ADAPT_BUDGET_HIGH_RATE);
    assert(a.changed_quality && a.new_quality == 22);
    vid_adapt_init(&st, VID_TIER_HD, 30);
    for (int i = 0; i < 2; i++) {
        a = vid_adapt_update_budget(&st, 0.0f, 300, 0, 12, 30000U, 40000U, VID_ADAPT_BUDGET_HIGH_RATE);
        assert(!a.changed_quality);
    }
    a = vid_adapt_update_budget(&st, 0.0f, 300, 0, 12, 30000U, 40000U, VID_ADAPT_BUDGET_HIGH_RATE);
    assert(a.changed_quality && a.new_quality == 28);

    /* 4. Flash recorder header CRC & bounds validation */
    vid_rec_hdr_t rh;
    vid_flash_rec_hdr_init(&rh, 512000U, 75U, 3000U);
    assert(vid_flash_rec_hdr_valid(&rh, 0x1E0000U));
    assert(!vid_flash_rec_hdr_valid(&rh, 4096U));          /* Partition too small */
    assert(!vid_flash_rec_hdr_valid(&rh, 512000U));        /* data_bytes > part_size - 4096 */
    rh.frame_count = 76U;                                  /* Tamper breaks CRC */
    assert(!vid_flash_rec_hdr_valid(&rh, 0x1E0000U));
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

static void test_chan_select(void) {
    /* JP 2.4 GHz range validation (1..13) */
    assert(!chan_select_is_valid_jp(0));
    for (uint8_t ch = 1; ch <= 13; ch++) {
        assert(chan_select_is_valid_jp(ch));
    }
    assert(!chan_select_is_valid_jp(14));
    assert(!chan_select_is_valid_jp(255));

    /* Deterministic HT40 secondary channel for all JP Ch 1..13 */
    assert(chan_select_ht40_secondary(0, true) == CHAN_SEC_NONE);
    assert(chan_select_ht40_secondary(14, true) == CHAN_SEC_NONE);
    for (uint8_t ch = 1; ch <= 13; ch++) {
        assert(chan_select_ht40_secondary(ch, false) == CHAN_SEC_NONE);
        chan_sec_t sec = chan_select_ht40_secondary(ch, true);
        if (ch <= 7) {
            assert(sec == CHAN_SEC_ABOVE);
            assert(ch + 4 <= 13);
        } else {
            assert(sec == CHAN_SEC_BELOW);
            assert(ch - 4 >= 1);
        }
    }

    /* Auto-scan mode (rx=0, tx=0): picks lowest joint score across 6 JP candidates */
    const uint16_t tx_sc[CHAN_SELECT_NUM_CANDS] = { 100, 40, 20, 80, 90, 95 };
    const uint16_t rx_sc[CHAN_SELECT_NUM_CANDS] = {  50, 90, 10, 30, 85, 90 };
    chan_select_result_t r = chan_select_resolve(0, 0, tx_sc, rx_sc, true);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);

    /* No artificial Ch 12/13 penalty: cleanest measured JP channel (Ch 13-) wins directly even in HT40 */
    const uint16_t tx_sc_mild[CHAN_SELECT_NUM_CANDS] = { 300, 250, 220, 180, 60, 15 };
    const uint16_t rx_sc_mild[CHAN_SELECT_NUM_CANDS] = { 280, 240, 200, 190, 50, 10 };
    r = chan_select_resolve(0, 0, tx_sc_mild, rx_sc_mild, true);
    assert(r.primary_ch == 13 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);

    /* When Ch 12- is cleanest, Ch 12- wins cleanly */
    const uint16_t tx_sc_jp12[CHAN_SELECT_NUM_CANDS] = { 3000, 2800, 2600, 2400, 20, 90 };
    const uint16_t rx_sc_jp12[CHAN_SELECT_NUM_CANDS] = { 2800, 2600, 2400, 2200, 25, 80 };
    r = chan_select_resolve(0, 0, tx_sc_jp12, rx_sc_jp12, true);
    assert(r.primary_ch == 12 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);

    /* Severe Ch 1/6/11/12 congestion: JP Ch 13- selected as final escape valve even for HT40 */
    const uint16_t tx_sc_jp[CHAN_SELECT_NUM_CANDS] = { 3000, 2800, 2600, 2400, 1800, 15 };
    const uint16_t rx_sc_jp[CHAN_SELECT_NUM_CANDS] = { 2800, 2600, 2400, 2200, 1700, 10 };
    r = chan_select_resolve(0, 0, tx_sc_jp, rx_sc_jp, true);
    assert(r.primary_ch == 13 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);
    r = chan_select_resolve(0, 0, tx_sc_jp, rx_sc_jp, false);
    assert(r.primary_ch == 13 && r.second_ch == CHAN_SEC_NONE);

    r = chan_select_resolve(0, 0, tx_sc, rx_sc, false);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_NONE);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);

    /* Both fixed to same channel (Ch 6 HT40 -> ABOVE, HT20 -> NONE) */
    r = chan_select_resolve(6, 6, tx_sc, rx_sc, true);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_ABOVE);
    assert(r.source == CHAN_SRC_RX_FIXED && !r.fixed_mismatch);

    r = chan_select_resolve(6, 6, tx_sc, rx_sc, false);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_NONE);
    assert(r.source == CHAN_SRC_RX_FIXED && !r.fixed_mismatch);

    /* Both fixed to different channels: RX wins and flags fixed_mismatch */
    r = chan_select_resolve(11, 6, tx_sc, rx_sc, true);
    assert(r.primary_ch == 11 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_RX_FIXED && r.fixed_mismatch);

    /* Mixed: RX fixed (Ch 13), TX auto (0) -> RX fixed wins */
    r = chan_select_resolve(13, 0, tx_sc, rx_sc, true);
    assert(r.primary_ch == 13 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_RX_FIXED && !r.fixed_mismatch);

    /* Mixed: RX auto (0), TX fixed (Ch 1) -> TX fixed honored */
    r = chan_select_resolve(0, 1, tx_sc, rx_sc, true);
    assert(r.primary_ch == 1 && r.second_ch == CHAN_SEC_ABOVE);
    assert(r.source == CHAN_SRC_TX_FIXED && !r.fixed_mismatch);

    /* Out-of-range channel values (>13) safely treated as auto */
    r = chan_select_resolve(14, 255, tx_sc, rx_sc, true);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);
}

static void test_chan_retreat(void) {
    /* Ranked order with zero Ch12/13 penalty: Ch6-(200) < Ch11-(350) < Ch6+(400) < Ch1+(500) < Ch12-(600) < Ch13-(700) */
    const uint16_t tx_sc[CHAN_SELECT_NUM_CANDS] = { 250, 200, 100, 180, 300, 350 };
    const uint16_t rx_sc[CHAN_SELECT_NUM_CANDS] = { 250, 200, 100, 170, 300, 350 };

    chan_retreat_state_t st;
    chan_retreat_init(&st, tx_sc, rx_sc, 6, CHAN_SEC_BELOW, true, true, 3, 4);
    assert(st.enabled && st.active_ch == 6 && st.switch_count == 0);

    uint8_t nch = 0;
    chan_sec_t nsec = CHAN_SEC_NONE;

    /* Clean epochs never trigger */
    for (int i = 0; i < 5; i++) {
        assert(!chan_retreat_update(&st, 1.0f, 0, &nch, &nsec));
    }
    /* 2 bad epochs then 2 clean epochs decay bad_epochs back to 0 (leaky bucket) */
    assert(!chan_retreat_update(&st, 20.0f, 0, &nch, &nsec));
    assert(!chan_retreat_update(&st, 22.0f, 0, &nch, &nsec));
    assert(st.bad_epochs == 2);
    assert(!chan_retreat_update(&st, 1.0f, 0, &nch, &nsec));
    assert(st.bad_epochs == 1);
    assert(!chan_retreat_update(&st, 1.0f, 0, &nch, &nsec));
    assert(st.bad_epochs == 0);

    /* 3 consecutive bad epochs trigger retreat to next-cleanest distinct channel: Ch 11- */
    assert(!chan_retreat_update(&st, 18.0f, 0, &nch, &nsec));
    assert(!chan_retreat_update(&st, 19.0f, 0, &nch, &nsec));
    assert(chan_retreat_update(&st, 20.0f, 0, &nch, &nsec));
    assert(nch == 11 && nsec == CHAN_SEC_BELOW && st.active_ch == 11 && st.switch_count == 1);
    assert(st.last_reason == CHAN_RETREAT_REASON_PER);

    /* Cooldown suppresses retreat for 4 epochs even under severe interference */
    for (int i = 0; i < 4; i++) {
        assert(!chan_retreat_update(&st, 50.0f, 5, &nch, &nsec));
    }
    /* Next 3 bad epochs (including corroborated unrecovered_drops >= 3 && PER >= 10%) retreat to Ch 6+ */
    assert(!chan_retreat_update(&st, 25.0f, 0, &nch, &nsec));
    assert(!chan_retreat_update(&st, 12.0f, 3, &nch, &nsec));
    assert(chan_retreat_update(&st, 25.0f, 0, &nch, &nsec));
    assert(nch == 6 && nsec == CHAN_SEC_ABOVE && st.active_ch == 6 && st.switch_count == 2);

    /* Disabled mode (fixed channel) never triggers */
    chan_retreat_state_t dis;
    chan_retreat_init(&dis, tx_sc, rx_sc, 6, CHAN_SEC_NONE, false, false, 2, 2);
    for (int i = 0; i < 10; i++) {
        assert(!chan_retreat_update(&dis, 80.0f, 10, &nch, &nsec));
    }
    assert(dis.switch_count == 0);

    /* Replay Ch 11 CCA starvation trace from espnow-tpc2b-1m-20261219.log:
     * Healthy epochs (goodput 8-12 Mbps, ok 400-650, p50 5-16 ms) must NOT retreat;
     * CCA starvation epochs (PER 0.0-1.4%, goodput 0.34-3.01 Mbps, ok 16-141, p50 14.5-66.9 ms)
     * MUST trigger retreat onto Ch 13- within 6 epochs (~3 s) even at ~0% PER! */
    {
        const uint16_t sc_tx[CHAN_SELECT_NUM_CANDS] = { 400, 350, 320, 80, 200, 100 };
        const uint16_t sc_rx[CHAN_SELECT_NUM_CANDS] = { 400, 350, 320, 70, 200,  90 };
        chan_retreat_state_t cca;
        chan_retreat_init(&cca, sc_tx, sc_rx, 11, CHAN_SEC_BELOW, true, true,
                          CHAN_RETREAT_DEFAULT_TRIGGER_EPOCHS, CHAN_RETREAT_DEFAULT_COOLDOWN_EPOCHS);

        /* Healthy baseline epochs on Ch 11 (lines 21..32 of espnow-tpc2b-1m-20261219.log) */
        const struct { float mbps; uint32_t ok; float per; uint32_t p50; uint32_t n; } trace[] = {
            /* Healthy Ch 11 epochs (0..5) */
            { 11.60f, 603, 0.7f, 15627, 28 },
            { 11.04f, 576, 0.3f, 13851, 29 },
            { 12.64f, 654, 0.3f, 11688, 29 },
            { 11.58f, 601, 0.2f, 10111, 29 },
            { 14.98f, 779, 0.4f,  9299, 29 },
            {  8.49f, 445, 0.9f,  5552, 29 },
            /* CCA starvation onset (lines 33..41 of espnow-tpc2b-1m-20261219.log, PER 0.0%!) */
            {  1.31f,  68, 0.0f, 14500, 27 },
            {  1.98f, 102, 0.0f, 17090, 27 },
            {  2.46f, 128, 0.0f, 29581, 27 },
            {  1.52f,  79, 0.0f, 51098, 27 },
            {  3.01f, 141, 0.0f, 57820, 27 },
            {  2.71f, 126, 0.0f, 66892, 26 },
            {  2.44f, 115, 0.0f, 58242, 27 },
            {  0.75f,  35, 5.4f, 59078, 24 },
            {  0.34f,  16, 5.9f, 66892, 21 },
        };
        uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8); /* HT40 MCS4L ref = 9360 us */
        int switched_at = -1;
        for (size_t i = 0; i < sizeof(trace) / sizeof(trace[0]); i++) {
            chan_retreat_metrics_t m = {
                .per_pct           = trace[i].per,
                .unrecovered_drops = 0U,
                .goodput_mbps      = trace[i].mbps,
                .tx_ok_pkts        = trace[i].ok,
                .ctrl_rtt_p50_us   = trace[i].p50,
                .ctrl_rtt_ref_us   = ref8,
                .ctrl_rtt_samples  = trace[i].n,
                .saturated         = true,
            };
            bool sw = chan_retreat_update_metrics(&cca, &m, &nch, &nsec);
            if (i < 6) {
                assert(!sw); /* Healthy epochs must never trigger retreat */
            } else if (sw) {
                switched_at = (int)i;
                break;
            }
        }
        assert(switched_at == 11); /* Exactly 6 starvation epochs (indices 6..11) */
        assert(nch == 13 && nsec == CHAN_SEC_BELOW && cca.active_ch == 13 && cca.switch_count == 1);
        assert(cca.last_reason == CHAN_RETREAT_REASON_RTT_CCA || cca.last_reason == CHAN_RETREAT_REASON_GOODPUT);
    }

    /* Clean far-range HT20 MCS0L (3.5 Mbps, ok=180, p50=11 ms, PER=0%) must NOT false-trigger */
    {
        chan_retreat_state_t far_st;
        chan_retreat_init(&far_st, tx_sc, rx_sc, 13, CHAN_SEC_NONE, false, true, 6, 20);
        uint32_t ref0 = rate_ctrl_ctrl_rtt_ref_us(0);
        for (int i = 0; i < 20; i++) {
            chan_retreat_metrics_t m = {
                .per_pct           = 0.2f,
                .unrecovered_drops = 0U,
                .goodput_mbps      = 3.5f,
                .tx_ok_pkts        = 180U,
                .ctrl_rtt_p50_us   = 11000U,
                .ctrl_rtt_ref_us   = ref0,
                .ctrl_rtt_samples  = 25U,
                .saturated         = true,
            };
            assert(!chan_retreat_update_metrics(&far_st, &m, &nch, &nsec));
        }
        assert(far_st.switch_count == 0);
    }

    /* Multi-pass scan combination: bursty 80% load in pass 2 penalizes channel via peak-biased blend */
    {
        chan_airtime_summary_t p[2] = {
            { .score = 100, .promisc_busy_pm = 0,   .bss_load_pm = 10,  .combined_load_pm = 10,  .frame_count = 10, .beacon_count = 1 },
            { .score = 8020, .promisc_busy_pm = 800, .bss_load_pm = 200, .combined_load_pm = 800, .frame_count = 90, .beacon_count = 2 },
        };
        chan_airtime_summary_t comb = chan_airtime_combine_passes(p, 2);
        /* avg=400, peak=800 -> blended = (400+800)/2 = 600 pm (60%), bss_max=200 */
        assert(comb.promisc_busy_pm == 600);
        assert(comb.bss_load_pm == 200);
        assert(comb.combined_load_pm == 600);
        assert(comb.frame_count == 100 && comb.beacon_count == 3);
        assert(comb.score >= 6000 && comb.score <= 6200);
    }
}

static void test_chan_airtime(void) {
    /* Rate mapping & frame air-time bounds */
    bool is_11b = false;
    assert(chan_airtime_rate_kbps(0x00, false, 0, false, &is_11b) == 1000 && is_11b);
    assert(chan_airtime_rate_kbps(0x0B, false, 0, false, &is_11b) == 6000 && !is_11b);
    assert(chan_airtime_rate_kbps(0x00, true, 7, true, &is_11b) == 135000 && !is_11b);
    assert(chan_airtime_frame_us(1500, 6000, false) == 2036); /* 36 + 1500*8000/6000 */
    assert(chan_airtime_frame_us(1500, 1000, true) == 5484);  /* clamped to 802.11 max PPDU */

    /* NAV Duration/ID parsing */
    const uint8_t nav_ok[4]    = { 0x88, 0x00, 0x2C, 0x01 }; /* 300 us */
    const uint8_t nav_huge[4]  = { 0x88, 0x00, 0xFF, 0x7F }; /* 32767 -> clamped to 6000 */
    const uint8_t nav_aid[4]   = { 0xA4, 0x00, 0x01, 0xC0 }; /* bit15=1 (PS-Poll AID) -> 0 */
    assert(chan_airtime_parse_nav_us(nav_ok, sizeof(nav_ok)) == 300);
    assert(chan_airtime_parse_nav_us(nav_huge, sizeof(nav_huge)) == CHAN_AIRTIME_MAX_NAV_US);
    assert(chan_airtime_parse_nav_us(nav_aid, sizeof(nav_aid)) == 0);
    assert(chan_airtime_parse_nav_us(nav_ok, 2) == 0);

    /* 802.11e/k BSS Load IE (Element ID 11, len 5) parsing */
    uint8_t beacon[64];
    memset(beacon, 0, sizeof(beacon));
    beacon[0] = 0x80; /* Beacon */
    /* IE 0: SSID (len 4) at offset 36 */
    beacon[36] = 0; beacon[37] = 4;
    /* IE 11: BSS Load (len 5) at offset 42: sta_cnt=5, chan_util=128 (~50.2%), adm=0 */
    beacon[42] = 11; beacon[43] = 5;
    beacon[44] = 5; beacon[45] = 0; beacon[46] = 128; beacon[47] = 0; beacon[48] = 0;
    uint8_t util = 0;
    assert(chan_airtime_parse_bss_load(beacon, 49, &util) && util == 128);
    /* Truncated beacon must fail safely */
    assert(!chan_airtime_parse_bss_load(beacon, 46, &util));
    /* Non-beacon (data frame 0x08) must return false */
    beacon[0] = 0x08;
    assert(!chan_airtime_parse_bss_load(beacon, 49, &util));
    beacon[0] = 0x80;

    /* RSSI weighting for BSS Load: >= -70 dBm full, <= -85 dBm ignored */
    assert(chan_airtime_weight_bss_load_pm(255, -60) == 1000);
    assert(chan_airtime_weight_bss_load_pm(255, -85) == 0);
    assert(chan_airtime_weight_bss_load_pm(255, -77) > 400 && chan_airtime_weight_bss_load_pm(255, -77) < 600);

    /* Interval-union virtual carrier sense: overlapping TXOP NAV + ACK must NEVER double-count */
    chan_airtime_acc_t acc;
    chan_airtime_init(&acc, 1000000LL);
    /* Frame 1 at t=+1000 us, frame_us=500, nav_us=1000 -> busy [500, 2000] = 1500 us */
    chan_airtime_on_frame(&acc, 1001000LL, 500, 1000, -50, NULL, 0);
    /* Frame 2 (ACK inside NAV) at t=+1300 us, frame_us=100, nav_us=0 -> already inside [500, 2000] */
    chan_airtime_on_frame(&acc, 1001300LL, 100, 0, -50, NULL, 0);
    /* Frame 3 extends NAV to t=+2500 us -> adds only 500 us (total 2000 us) */
    chan_airtime_on_frame(&acc, 1002200LL, 400, 300, -50, NULL, 0);
    assert(acc.busy_us == 2000ULL);

    /* Field scenario: Ch6 has strong idle AP (-40 dBm, 1% busy) vs Ch11 weaker busy AP (-75 dBm, 30% busy) */
    chan_airtime_acc_t ch6_idle, ch11_busy;
    chan_airtime_init(&ch6_idle, 0);
    chan_airtime_init(&ch11_busy, 0);
    /* Ch6: 20 strong beacons (-40 dBm) with 0% BSS Load, ~1% total air time over 150 ms */
    beacon[46] = 0;
    for (int i = 0; i < 20; i++) {
        chan_airtime_on_frame(&ch6_idle, (int64_t)(i + 1) * 7000LL, 75, 0, -40, beacon, 49);
    }
    /* Ch11: 30% promiscuous busy time (45 ms in 150 ms dwell) at -75 dBm */
    for (int i = 0; i < 30; i++) {
        chan_airtime_on_frame(&ch11_busy, (int64_t)(i + 1) * 4500LL, 1000, 500, -75, NULL, 0);
    }
    chan_airtime_summary_t s6  = chan_airtime_finalize(&ch6_idle, 150000ULL);
    chan_airtime_summary_t s11 = chan_airtime_finalize(&ch11_busy, 150000ULL);
    assert(s6.promisc_busy_pm == 10 && s11.promisc_busy_pm == 300);
    assert(s6.score < s11.score); /* Ch6 (~300) beats Ch11 (~3000) despite stronger idle APs */

    /* Hidden-node BSS Load IE elevates score even when promiscuous frames are few */
    chan_airtime_acc_t hidden;
    chan_airtime_init(&hidden, 0);
    beacon[46] = 153; /* 60% channel utilization */
    chan_airtime_on_frame(&hidden, 50000LL, 200, 0, -65, beacon, 49);
    chan_airtime_summary_t sh = chan_airtime_finalize(&hidden, 150000ULL);
    assert(sh.bss_load_pm == 600 && sh.combined_load_pm == 600 && sh.score >= 6000);
}


static void test_still_session(void) {
    assert(sizeof(still_usb_hdr_t) == 32);
    assert(sizeof(still_chunk_hdr_t) == 24);
    assert(STILL_CHUNK_PAYLOAD_MAX == 1446U);
    assert(STILL_MAX_CHUNKS == 136U);

    /* 1. 30s capture schedule & 5-min (300s) stop timer */
    const int64_t t0 = 10000000LL; /* 10s */
    assert(still_session_next_capture_us(t0, 0, 30) == t0);
    assert(still_session_next_capture_us(t0, 1, 30) == t0 + 30000000LL);
    assert(still_session_next_capture_us(t0, 9, 30) == t0 + 270000000LL);
    assert(!still_session_should_stop(t0, t0 + 299999999LL, 300));
    assert(still_session_should_stop(t0, t0 + 300000000LL, 300));
    assert(still_session_should_stop(t0, t0 + 305000000LL, 300));

    /* 2. QXGA-sized (~140 KB) streaming RS(10,2) photo reassembly */
    const uint32_t frame_len = 140000U;
    const uint8_t fec_k = 10;
    const uint8_t fec_m = 2;
    const uint16_t total_chunks = (uint16_t)((frame_len + STILL_CHUNK_PAYLOAD_MAX - 1U) / STILL_CHUNK_PAYLOAD_MAX);
    assert(total_chunks == 97U);

    uint8_t *src = (uint8_t *)malloc(frame_len);
    uint8_t *rx_buf = (uint8_t *)malloc(STILL_MAX_PHOTO_BYTES);
    assert(src && rx_buf);
    for (uint32_t i = 0; i < frame_len; i++) {
        src[i] = (uint8_t)((i * 37U + 11U) & 0xFFU);
    }
    src[0] = 0xFF; src[1] = 0xD8;
    src[frame_len - 2] = 0xFF; src[frame_len - 1] = 0xD9;

    still_reasm_t r;
    still_reasm_init(&r, rx_buf, STILL_MAX_PHOTO_BYTES);
    assert(still_reasm_begin(&r, 7, frame_len, total_chunks, fec_k, fec_m, 1000LL));

    uint8_t p0[STILL_CHUNK_PAYLOAD_MAX];
    uint8_t p1[STILL_CHUNK_PAYLOAD_MAX];
    uint8_t padded[STILL_CHUNK_PAYLOAD_MAX];

    for (uint16_t blk_start = 0, blk_id = 0; blk_start < total_chunks; blk_start += fec_k, blk_id++) {
        uint8_t cnt = (uint8_t)((total_chunks - blk_start) > fec_k ? fec_k : (total_chunks - blk_start));
        const uint8_t *ptrs[FEC_RS2_MAX_K];
        for (uint8_t j = 0; j < cnt; j++) {
            uint16_t cidx = (uint16_t)(blk_start + j);
            size_t off = (size_t)cidx * STILL_CHUNK_PAYLOAD_MAX;
            size_t rem = frame_len - off;
            size_t clen = rem > STILL_CHUNK_PAYLOAD_MAX ? STILL_CHUNK_PAYLOAD_MAX : rem;
            if (clen == STILL_CHUNK_PAYLOAD_MAX) {
                ptrs[j] = src + off;
            } else {
                memcpy(padded, src + off, clen);
                memset(padded + clen, 0, STILL_CHUNK_PAYLOAD_MAX - clen);
                ptrs[j] = padded;
            }

            bool drop = (cidx == 3) || (cidx == 20) || (cidx == 27) ||
                        (cidx == total_chunks - 2) || (cidx == total_chunks - 1);
            if (!drop) {
                still_chunk_hdr_t h = {
                    .magic = STILL_CHUNK_MAGIC,
                    .photo_id = 7,
                    .frame_len = frame_len,
                    .tx_ts_ms = 500,
                    .chunk_idx = cidx,
                    .total_chunks = total_chunks,
                    .fec_k = fec_k,
                    .fec_m = fec_m,
                    .flags = 0,
                    .reserved = 0,
                };
                still_reasm_on_chunk(&r, &h, src + off, clen, 2000LL + cidx * 100LL);
            }
        }
        fec_rs2_encode(ptrs, cnt, STILL_CHUNK_PAYLOAD_MAX, p0, p1);
        for (uint8_t pidx = 0; pidx < fec_m; pidx++) {
            still_chunk_hdr_t ph = {
                .magic = STILL_CHUNK_MAGIC,
                .photo_id = 7,
                .frame_len = frame_len,
                .tx_ts_ms = 500,
                .chunk_idx = (uint16_t)((blk_id << 2) | pidx),
                .total_chunks = total_chunks,
                .fec_k = fec_k,
                .fec_m = fec_m,
                .flags = (uint8_t)(STILL_FLAG_PARITY | (pidx ? STILL_FLAG_PARITY_P1 : 0)),
                .reserved = 0,
            };
            still_reasm_on_chunk(&r, &ph, pidx == 0 ? p0 : p1, STILL_CHUNK_PAYLOAD_MAX, 5000LL + blk_id * 100LL);
        }
    }

    assert(still_reasm_finalize(&r));
    assert(r.completed);
    assert(r.received_chunks == total_chunks);
    assert(r.fec_recovered == 5);
    assert(memcmp(rx_buf, src, frame_len) == 0);

    /* 3. Unrecoverable 3-chunk loss in a single block must fail finalize */
    assert(still_reasm_begin(&r, 8, 10U * STILL_CHUNK_PAYLOAD_MAX, 10, 10, 2, 10000LL));
    for (uint16_t cidx = 3; cidx < 10; cidx++) {
        still_chunk_hdr_t h = {
            .magic = STILL_CHUNK_MAGIC,
            .photo_id = 8,
            .frame_len = 10U * STILL_CHUNK_PAYLOAD_MAX,
            .tx_ts_ms = 600,
            .chunk_idx = cidx,
            .total_chunks = 10,
            .fec_k = 10,
            .fec_m = 2,
            .flags = 0,
            .reserved = 0,
        };
        still_reasm_on_chunk(&r, &h, src + cidx * STILL_CHUNK_PAYLOAD_MAX, STILL_CHUNK_PAYLOAD_MAX, 11000LL);
    }
    assert(!still_reasm_finalize(&r));
    assert(!r.completed);
    assert(r.received_chunks == 7);

    /* 4. Oversized photo (> STILL_MAX_PHOTO_BYTES) rejected cleanly */
    assert(!still_reasm_begin(&r, 9, STILL_MAX_PHOTO_BYTES + 1U, 137, 10, 2, 12000LL));

    /* 5. Early PHOTO_ACK matching & cached ACK lookup for duplicate PHOTO_DONE */
    still_ack_cache_t ac;
    still_ack_cache_init(&ac);
    still_ctrl_pkt_t ack_out;
    assert(!still_ack_cache_lookup(&ac, 0U, &ack_out));

    still_ctrl_pkt_t ack0;
    memset(&ack0, 0, sizeof(ack0));
    ack0.magic         = STILL_CTRL_MAGIC;
    ack0.msg_type      = STILL_MSG_PHOTO_ACK;
    ack0.photo_id      = 7U;
    ack0.status        = STILL_STATUS_OK;
    ack0.measured_rssi = -42;
    still_ack_cache_store(&ac, 7U, &ack0);

    assert(still_ack_cache_lookup(&ac, 7U, &ack_out));
    assert(ack_out.photo_id == 7U && ack_out.measured_rssi == -42 && ack_out.status == STILL_STATUS_OK);
    assert(!still_ack_cache_lookup(&ac, 6U, &ack_out));
    assert(!still_ack_cache_lookup(&ac, 8U, &ack_out));

    assert(still_tx_photo_ack_matches(true, &ack_out, 7U));
    assert(!still_tx_photo_ack_matches(false, &ack_out, 7U));
    assert(!still_tx_photo_ack_matches(true, &ack_out, 8U));
    ack_out.msg_type = STILL_MSG_START;
    assert(!still_tx_photo_ack_matches(true, &ack_out, 7U));

    /* 6. Still TX re-handshake trigger (post-OTA, peer reboot, dead link 100% PER / 2x no-ACK) */
    assert(still_tx_rehandshake_needed(true,  false, true,  0.0f,   0U));
    assert(still_tx_rehandshake_needed(false, true,  true,  0.0f,   0U));
    assert(still_tx_rehandshake_needed(false, false, false, 100.0f, 1U));
    assert(still_tx_rehandshake_needed(false, false, false, 90.0f,  1U));
    assert(!still_tx_rehandshake_needed(false, false, false, 0.7f,  1U));
    assert(still_tx_rehandshake_needed(false, false, false, 0.7f,   2U));
    assert(!still_tx_rehandshake_needed(false, false, true,  10.0f, 0U));

    free(src);
    free(rx_buf);
}


static void test_fec_rs4_cauchy(size_t k, size_t len) {
    assert(k >= 4 && k <= FEC_RS_MAX_K);
    uint8_t orig[FEC_RS_MAX_K][256];
    uint8_t work[FEC_RS_MAX_K][256];
    uint8_t par[FEC_RS_MAX_M][256];
    assert(len <= sizeof(orig[0]));

    const uint8_t *enc_ptrs[FEC_RS_MAX_K];
    uint8_t *par_out[FEC_RS_MAX_M];
    for (size_t i = 0; i < k; i++) {
        for (size_t b = 0; b < len; b++) {
            orig[i][b] = (uint8_t)(((i * 53U + b * 29U + 17U) ^ (i << 3)) & 0xFFU);
        }
        enc_ptrs[i] = orig[i];
    }
    for (size_t r = 0; r < FEC_RS_MAX_M; r++) {
        par_out[r] = par[r];
    }
    fec_rs_encode(enc_ptrs, k, FEC_RS_MAX_M, len, par_out);

    /* 1. Single erasure recovered by ANY single parity P0, P1, P2, or P3 */
    for (size_t p_use = 0; p_use < FEC_RS_MAX_M; p_use++) {
        uint8_t *ptrs[FEC_RS_MAX_K];
        bool pres[FEC_RS_MAX_K];
        const uint8_t *p_in[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
        p_in[p_use] = par[p_use];
        size_t drop = (p_use * 2 + 1) % k;
        for (size_t i = 0; i < k; i++) {
            memcpy(work[i], orig[i], len);
            ptrs[i] = work[i];
            pres[i] = (i != drop);
            if (!pres[i]) memset(work[i], 0xCC, len);
        }
        int rec = fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in);
        assert(rec == 1 && pres[drop]);
        assert(memcmp(work[drop], orig[drop], len) == 0);
    }

    /* 2. 2-erasure recovered from non-consecutive parity subset {P1, P3} */
    {
        uint8_t *ptrs[FEC_RS_MAX_K];
        bool pres[FEC_RS_MAX_K];
        const uint8_t *p_in[FEC_RS_MAX_M] = { NULL, par[1], NULL, par[3] };
        for (size_t i = 0; i < k; i++) {
            memcpy(work[i], orig[i], len);
            ptrs[i] = work[i];
            pres[i] = (i != 0 && i != k - 1);
            if (!pres[i]) memset(work[i], 0xAA, len);
        }
        int rec = fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in);
        assert(rec == 2 && pres[0] && pres[k - 1]);
        assert(memcmp(work[0], orig[0], len) == 0);
        assert(memcmp(work[k - 1], orig[k - 1], len) == 0);
    }

    /* 3. 3-erasure recovered from non-consecutive parity subset {P0, P2, P3} */
    {
        uint8_t *ptrs[FEC_RS_MAX_K];
        bool pres[FEC_RS_MAX_K];
        const uint8_t *p_in[FEC_RS_MAX_M] = { par[0], NULL, par[2], par[3] };
        size_t d0 = 0, d1 = k / 2, d2 = k - 1;
        for (size_t i = 0; i < k; i++) {
            memcpy(work[i], orig[i], len);
            ptrs[i] = work[i];
            pres[i] = (i != d0 && i != d1 && i != d2);
            if (!pres[i]) memset(work[i], 0x55, len);
        }
        int rec = fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in);
        assert(rec == 3 && pres[d0] && pres[d1] && pres[d2]);
        assert(memcmp(work[d0], orig[d0], len) == 0);
        assert(memcmp(work[d1], orig[d1], len) == 0);
        assert(memcmp(work[d2], orig[d2], len) == 0);
    }

    /* 4. Full 4-erasure recovered from {P0, P1, P2, P3} */
    {
        uint8_t *ptrs[FEC_RS_MAX_K];
        bool pres[FEC_RS_MAX_K];
        const uint8_t *p_in[FEC_RS_MAX_M] = { par[0], par[1], par[2], par[3] };
        for (size_t i = 0; i < k; i++) {
            memcpy(work[i], orig[i], len);
            ptrs[i] = work[i];
            pres[i] = (i >= 4);
            if (!pres[i]) memset(work[i], 0xEE, len);
        }
        int rec = fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in);
        assert(rec == 4);
        for (size_t i = 0; i < 4; i++) {
            assert(pres[i]);
            assert(memcmp(work[i], orig[i], len) == 0);
        }
    }

    /* 5. Unrecoverable: 3 missing with only 2 parities, and 5 missing with 4 parities */
    if (k >= 5) {
        uint8_t *ptrs[FEC_RS_MAX_K];
        bool pres[FEC_RS_MAX_K];
        const uint8_t *p_in2[FEC_RS_MAX_M] = { par[0], par[1], NULL, NULL };
        for (size_t i = 0; i < k; i++) {
            memcpy(work[i], orig[i], len);
            ptrs[i] = work[i];
            pres[i] = (i >= 3);
        }
        assert(fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in2) == -1);

        const uint8_t *p_in4[FEC_RS_MAX_M] = { par[0], par[1], par[2], par[3] };
        for (size_t i = 0; i < k; i++) {
            pres[i] = (i >= 5);
        }
        assert(fec_rs_decode(ptrs, pres, k, FEC_RS_MAX_M, len, p_in4) == -1);
    }
}

static void test_fec_adapt(void) {
    fec_adapt_state_t st;
    /* Default adaptive init: lean Level 0 RS(12,1) D=1 (8.3% overhead) */
    fec_adapt_init(&st, 8, 4, 2, true);
    assert(st.level == 0 && st.fec_k == 12 && st.fec_m == 1 && st.interleave == 1);

    /* Moderate loss (PER >= 10% or rx_drops >= 1) -> gradual +1 step-up to Level 1 RS(10,2) D=2 */
    assert(fec_adapt_update(&st, 11.0f, 0, 2, true));
    assert(st.level == 1 && st.fec_k == 10 && st.fec_m == 2 && st.interleave == 2);

    /* Severe burst drops (rx_drops >= 4) -> step up +2 to Level 3 RS(8,4) D=2 */
    assert(fec_adapt_update(&st, 3.0f, 4, 5, true));
    assert(st.level == 3 && st.fec_k == 8 && st.fec_m == 4 && st.interleave == 2);

    /* Heavy FEC recoveries (>4) hold Level 3 */
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update(&st, 1.0f, 0, 8, true));
    }
    assert(st.level == 3);

    /* Sparse recoveries (<=4) with 0 drops & PER<5% step down from heavy Level 3 (2 holdoff + 3 clean = 5) */
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update(&st, 1.0f, 0, 2, true));
    }
    assert(st.level == 3);
    assert(fec_adapt_update(&st, 1.0f, 0, 2, true));
    assert(st.level == 2 && st.fec_m == 3);

    /* Continue clean epochs all the way down to Level 0 RS(12,1) D=1 */
    for (int i = 0; i < 8; i++) {
        fec_adapt_update(&st, 0.0f, 0, 0, true);
    }
    assert(st.level == 0 && st.fec_k == 12 && st.fec_m == 1 && st.interleave == 1);

    /* Ceiling clamping (max_m=2, max_interleave=1) */
    fec_adapt_init(&st, 8, 2, 1, true);
    assert(st.level == 0 && st.fec_m == 1 && st.interleave == 1);
    fec_adapt_update(&st, 28.0f, 5, 0, true);
    assert(st.fec_m == 2 && st.interleave == 1);

    /* Level 1 RS(10,2) steps down to Level 0 RS(12,1) even with isolated recoveries (rec <= 2, PER < 2%) */
    fec_adapt_init(&st, 8, 2, 2, true);
    assert(fec_adapt_update(&st, 0.5f, 1, 0, true));
    assert(st.level == 1 && st.fec_m == 2);
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update(&st, 0.4f, 0, 2, true));
    }
    assert(fec_adapt_update(&st, 0.4f, 0, 2, true));
    assert(st.level == 0 && st.fec_k == 12 && st.fec_m == 1 && st.interleave == 1);
    /* With allow_zero_m=false (video/still/broadcast default), stays at min_m=1 even when clean */
    for (int i = 0; i < 6; i++) {
        assert(!fec_adapt_update(&st, 0.0f, 0, 0, true));
    }
    assert(st.level == 0 && st.fec_m == 1 && !st.bypass);

    /* Unicast M=0 bypass mode (allow_zero_m=true): ignores isolated residual drops, engages on burst/PER */
    fec_adapt_init(&st, 8, 2, 2, true);
    fec_adapt_set_allow_zero_m(&st, true);
    assert(st.bypass && st.fec_m == 0 && st.interleave == 1);
    /* Isolated unicast drops (1..7 pkts out of ~1000 at <5% PER) stay in M=0 bypass */
    assert(!fec_adapt_update(&st, 0.3f, 3, 0, true));
    assert(!fec_adapt_update(&st, 0.7f, 7, 0, true));
    assert(st.bypass && st.fec_m == 0);
    /* Burst drops (>= 8) or elevated PER (>= 5%) engage Level 0 RS(12,1) D=1 */
    assert(fec_adapt_update(&st, 1.0f, 8, 0, true));
    assert(!st.bypass && st.level == 0 && st.fec_k == 12 && st.fec_m == 1 && st.interleave == 1);
    /* Sparse recoveries (rec <= 3, PER < 2%, 0 drops) return to M=0 bypass after 2 holdoff + 3 clean */
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update(&st, 0.3f, 0, 2, true));
    }
    assert(fec_adapt_update(&st, 0.3f, 0, 2, true));
    assert(st.bypass && st.fec_m == 0 && st.interleave == 1);
    /* Severe burst (>= 16 drops or >= 25% PER) from bypass jumps straight to Level 1 RS(10,2) D=2 */
    assert(fec_adapt_update(&st, 6.0f, 16, 0, true));
    assert(!st.bypass && st.level == 1 && st.fec_k == 10 && st.fec_m == 2 && st.interleave == 2);
    /* Warm-1m regression: 10/2D2 with 0.5% PER and rec=5 (<=6) MUST step down to RS(12,1) after 5 epochs */
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update(&st, 0.5f, 0, 5, true));
    }
    assert(fec_adapt_update(&st, 0.5f, 0, 5, true));
    assert(!st.bypass && st.level == 0 && st.fec_k == 12 && st.fec_m == 1 && st.interleave == 1);

    /* Ratio-based Level 0 -> M=0 bypass (allow_zero_m=true):
     * High-rate stream (ok=1200) with rec=6 (0.5% < 1.0%) and rx_drops=0 steps down to M=0 bypass */
    for (int i = 0; i < 2; i++) {
        assert(!fec_adapt_update_ex(&st, 0.5f, 0, 6, 1200, true));
    }
    assert(fec_adapt_update_ex(&st, 0.5f, 0, 6, 1200, true));
    assert(st.bypass && st.fec_m == 0 && st.interleave == 1);

    /* Re-engage Level 0; verify >= 1.0% recovery (rec=12 / ok=1200) holds RS(12,1) */
    assert(fec_adapt_update_ex(&st, 1.0f, 8, 0, 1200, true));
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);
    for (int i = 0; i < 6; i++) {
        assert(!fec_adapt_update_ex(&st, 1.0f, 0, 12, 1200, true));
    }
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* Low-rate stream (ok=200) with rec=3 (1.5% >= 1.0%) also stays protected in RS(12,1) */
    for (int i = 0; i < 6; i++) {
        assert(!fec_adapt_update_ex(&st, 1.0f, 0, 3, 200, true));
    }
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* Any rx_drops > 0 blocks Level 0 -> M=0 bypass even when rec < 1% */
    for (int i = 0; i < 6; i++) {
        assert(!fec_adapt_update_ex(&st, 0.5f, 1, 5, 1200, true));
    }
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* allow_zero_m=false (video/still/broadcast) stays at min_m=1 even with fec_adapt_update_ex */
    fec_adapt_init(&st, 8, 2, 2, true);
    for (int i = 0; i < 6; i++) {
        assert(!fec_adapt_update_ex(&st, 0.0f, 0, 0, 1500, true));
    }
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* Cross-layer rate-down FEC recovery (allow_zero_m=true):
     * (A) Failed speculative probe revert restores pre-probe M=0 bypass immediately */
    fec_adapt_init(&st, 8, 2, 2, true);
    fec_adapt_set_allow_zero_m(&st, true);
    assert(st.bypass && st.fec_m == 0);
    fec_adapt_save_pre_probe(&st);
    assert(fec_adapt_update_ex(&st, 6.0f, 16, 0, 400, true));
    assert(!st.bypass && st.level == 1 && st.fec_m == 2);
    assert(fec_adapt_on_rate_down(&st, true, true));
    assert(st.bypass && st.fec_m == 0 && !st.fast_return);

    /* (B) Non-probe FAST_DOWN (e.g. MCS7S collapse -> MCS7L): clears holdoff & steps down
     *     1 level per clean epoch (RS(10,2) -> RS(12,1) -> M=0 in 2 clean epochs instead of 8) */
    assert(fec_adapt_update_ex(&st, 4.0f, 20, 0, 500, true));
    assert(!st.bypass && st.level == 1 && st.fec_m == 2 && st.holdoff_epochs == 2);
    assert(!fec_adapt_on_rate_down(&st, false, true)); /* arms fast_return, does not drop before lower rung proves clean */
    assert(!st.bypass && st.level == 1 && st.holdoff_epochs == 0 && st.fast_return);
    assert(fec_adapt_update_ex(&st, 0.0f, 0, 0, 1500, true)); /* 1st clean ep -> Level 0 RS(12,1) */
    assert(!st.bypass && st.level == 0 && st.fec_m == 1 && st.fast_return);
    assert(fec_adapt_update_ex(&st, 0.0f, 0, 0, 1500, true)); /* 2nd clean ep -> M=0 bypass */
    assert(st.bypass && st.fec_m == 0 && !st.fast_return);

    /* (C) Safety: if lower rung STILL has loss after FAST_DOWN, fast_return aborts and normal 3-ep hysteresis applies */
    assert(fec_adapt_update_ex(&st, 4.0f, 20, 0, 500, true));
    assert(!st.bypass && st.level == 1 && st.fec_m == 2);
    fec_adapt_on_rate_down(&st, false, true);
    assert(st.fast_return);
    /* Lower rung still sees rx_drops=2 -> fast_return aborted, stays at Level 1 */
    assert(!fec_adapt_update_ex(&st, 0.5f, 2, 0, 1000, true));
    assert(!st.bypass && st.level == 1 && !st.fast_return);
    /* Now requires full 3 clean epochs (not 1) to step down to Level 0 */
    assert(!fec_adapt_update_ex(&st, 0.0f, 0, 0, 1200, true));
    assert(!fec_adapt_update_ex(&st, 0.0f, 0, 0, 1200, true));
    assert(fec_adapt_update_ex(&st, 0.0f, 0, 0, 1200, true));
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* (D) allow_zero_m=false, packet_stream=false (video/still) is completely unaffected by fec_adapt_on_rate_down */
    fec_adapt_init(&st, 8, 2, 2, true);
    assert(fec_adapt_update_ex(&st, 11.0f, 1, 0, 500, true));
    assert(st.level == 1 && st.holdoff_epochs == 2);
    fec_adapt_save_pre_probe(&st);
    assert(!fec_adapt_on_rate_down(&st, true, true));
    assert(!fec_adapt_on_rate_down(&st, false, true));
    assert(st.level == 1 && st.holdoff_epochs == 2 && !st.fast_return && !st.bypass);

    /* (E) Broadcast packet stream (allow_zero_m=false, packet_stream=true):
     *     - Starts lean at RS(12,1) floor (never drops to M=0 bypass)
     *     - Ignores 1..7 isolated pkt drops (doesn't lock into RS(10,2) 394us encode)
     *     - Escalates cleanly on >=8 burst drops to RS(10,2) and >=16 to RS(8,4)
     *     - Recovers back to RS(12,1) when clean, supports probe-revert & fast_return */
    fec_adapt_init(&st, 8, 4, 2, true);
    fec_adapt_set_packet_stream(&st, true);
    assert(!st.bypass && st.level == 0 && st.fec_k == 12 && st.fec_m == 1);
    assert(!fec_adapt_update_ex(&st, 0.2f, 3, 2, 1500, true));
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);
    /* Burst >=8 drops -> step up to Level 1 RS(10,2) D=2 */
    assert(fec_adapt_update_ex(&st, 1.0f, 10, 5, 1500, true));
    assert(!st.bypass && st.level == 1 && st.fec_k == 10 && st.fec_m == 2 && st.interleave == 2);
    /* Clean epochs allow stepping back to RS(12,1) even with 5 isolated recoveries, NEVER M=0 */
    for (int i = 0; i < 6; i++) {
        (void)fec_adapt_update_ex(&st, 0.0f, 0, 5, 1500, true);
    }
    assert(!st.bypass && st.level == 0 && st.fec_k == 12 && st.fec_m == 1);
    /* Scale-invariant RS(10,2) -> RS(12,1) step-down at high packet rates (rec=10 / ok=1300 = 0.77% < 2%) */
    assert(fec_adapt_update_ex(&st, 1.0f, 10, 0, 1300, true));
    assert(!st.bypass && st.level == 1 && st.fec_k == 10 && st.fec_m == 2);
    for (int i = 0; i < 4; i++) {
        assert(!fec_adapt_update_ex(&st, 0.0f, 0, 10, 1300, true));
    }
    assert(fec_adapt_update_ex(&st, 0.0f, 0, 10, 1300, true));
    assert(!st.bypass && st.level == 0 && st.fec_k == 12 && st.fec_m == 1);
    /* Probe revert restores RS(12,1) immediately */
    fec_adapt_save_pre_probe(&st);
    assert(fec_adapt_update_ex(&st, 3.0f, 20, 0, 1000, true));
    assert(!st.bypass && st.level == 2 && st.fec_m == 3);
    assert(fec_adapt_on_rate_down(&st, true, true));
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);
    /* Non-probe FAST_DOWN clears holdoff & arms fast_return back to RS(12,1) */
    assert(fec_adapt_update_ex(&st, 1.0f, 10, 0, 1000, true));
    assert(st.level == 1 && st.holdoff_epochs == 2);
    assert(!fec_adapt_on_rate_down(&st, false, true));
    assert(st.holdoff_epochs == 0 && st.fast_return);
    assert(fec_adapt_update_ex(&st, 0.0f, 0, 0, 1500, true));
    assert(!st.bypass && st.level == 0 && st.fec_m == 1);

    /* Fixed (non-adaptive) mode never changes */
    fec_adapt_init(&st, 8, 4, 2, false);
    assert(st.fec_k == 8 && st.fec_m == 4 && st.interleave == 2);
    assert(!fec_adapt_update(&st, 0.0f, 0, 0, false));
    assert(st.fec_k == 8 && st.fec_m == 4 && st.interleave == 2);
}

static void test_still_session_rs4_interleaved(void) {
    /* Simulate 140 KB QXGA photo with RS(8,4) + D=2 inter-block interleaving.
     * Verify:
     *  - 8-packet consecutive burst loss across Block 0 & Block 1 recovers 100%
     *  - 6-packet consecutive burst spanning data->parity boundary of Block 2 & 3 recovers 100%
     *  - 4-packet loss in final partial/padded block recovers 100%
     */
    const uint32_t frame_len = 140000U;
    const uint8_t fec_k = 8;
    const uint8_t fec_m = 4;
    const uint16_t total_chunks = (uint16_t)((frame_len + STILL_CHUNK_PAYLOAD_MAX - 1U) / STILL_CHUNK_PAYLOAD_MAX);
    assert(total_chunks == 97U);

    uint8_t *src = (uint8_t *)malloc(frame_len);
    uint8_t *rx_buf = (uint8_t *)malloc(STILL_MAX_PHOTO_BYTES);
    assert(src && rx_buf);
    for (uint32_t i = 0; i < frame_len; i++) {
        src[i] = (uint8_t)((i * 73U + 29U) & 0xFFU);
    }
    src[0] = 0xFF; src[1] = 0xD8;
    src[frame_len - 2] = 0xFF; src[frame_len - 1] = 0xD9;

    still_reasm_t r;
    still_reasm_init(&r, rx_buf, STILL_MAX_PHOTO_BYTES);
    assert(still_reasm_begin(&r, 42, frame_len, total_chunks, fec_k, fec_m, 1000LL));

    uint8_t par[2][FEC_RS_MAX_M][STILL_CHUNK_PAYLOAD_MAX];
    uint8_t padded[STILL_CHUNK_PAYLOAD_MAX];
    uint32_t air_pkt_seq = 0;

    uint16_t block_id = 0;
    uint16_t blk_cursor = 0;
    while (blk_cursor < total_chunks) {
        uint8_t n_blks = 0;
        uint16_t blk_start[2] = { 0, 0 };
        uint16_t blk_len[2] = { 0, 0 };
        const uint8_t *blk_ptrs[2][FEC_RS_MAX_K];
        uint16_t max_bi = 0;

        for (uint8_t g = 0; g < 2 && blk_cursor < total_chunks; g++) {
            uint16_t len_g = total_chunks - blk_cursor;
            if (len_g > fec_k) len_g = fec_k;
            blk_start[g] = blk_cursor;
            blk_len[g] = len_g;
            if (len_g > max_bi) max_bi = len_g;
            for (uint16_t bi = 0; bi < len_g; bi++) {
                uint16_t ci = (uint16_t)(blk_start[g] + bi);
                size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
                size_t rem = frame_len - off;
                size_t clen = rem > STILL_CHUNK_PAYLOAD_MAX ? STILL_CHUNK_PAYLOAD_MAX : rem;
                if (clen < STILL_CHUNK_PAYLOAD_MAX) {
                    memcpy(padded, src + off, clen);
                    memset(padded + clen, 0, STILL_CHUNK_PAYLOAD_MAX - clen);
                    blk_ptrs[g][bi] = padded;
                } else {
                    blk_ptrs[g][bi] = src + off;
                }
            }
            blk_cursor = (uint16_t)(blk_cursor + len_g);
            n_blks++;
        }

        /* Interleaved data pass */
        for (uint16_t bi = 0; bi < max_bi; bi++) {
            for (uint8_t g = 0; g < n_blks; g++) {
                if (bi >= blk_len[g]) continue;
                uint16_t ci = (uint16_t)(blk_start[g] + bi);
                size_t off = (size_t)ci * STILL_CHUNK_PAYLOAD_MAX;
                size_t rem = frame_len - off;
                size_t clen = rem > STILL_CHUNK_PAYLOAD_MAX ? STILL_CHUNK_PAYLOAD_MAX : rem;

                /* Burst 1: 8 consecutive air packets dropped in group 0 (air_pkt_seq 4..11)
                 * Burst 2: 6 consecutive air packets spanning data->parity boundary of group 1 (air_pkt_seq 36..41)
                 * Tail: drop the final partial chunk (total_chunks - 1) */
                bool drop = (air_pkt_seq >= 4U && air_pkt_seq <= 11U) ||
                            (air_pkt_seq >= 36U && air_pkt_seq <= 41U) ||
                            (ci == total_chunks - 1U);
                air_pkt_seq++;
                if (!drop) {
                    still_chunk_hdr_t h = {
                        .magic = STILL_CHUNK_MAGIC,
                        .photo_id = 42,
                        .frame_len = frame_len,
                        .tx_ts_ms = 900,
                        .chunk_idx = ci,
                        .total_chunks = total_chunks,
                        .fec_k = fec_k,
                        .fec_m = fec_m,
                        .flags = 0,
                        .reserved = 0,
                    };
                    still_reasm_on_chunk(&r, &h, src + off, clen, 2000LL + (int64_t)air_pkt_seq * 100LL);
                }
            }
        }

        /* Interleaved Cauchy RS(8,4) parity pass */
        for (uint8_t g = 0; g < n_blks; g++) {
            uint8_t *p_out[FEC_RS_MAX_M] = { par[g][0], par[g][1], par[g][2], par[g][3] };
            fec_rs_encode(blk_ptrs[g], blk_len[g], fec_m, STILL_CHUNK_PAYLOAD_MAX, p_out);
        }
        for (uint8_t pi = 0; pi < fec_m; pi++) {
            for (uint8_t g = 0; g < n_blks; g++) {
                uint16_t bid = (uint16_t)(block_id + g);
                bool drop = (air_pkt_seq >= 36U && air_pkt_seq <= 41U);
                air_pkt_seq++;
                if (!drop) {
                    still_chunk_hdr_t ph = {
                        .magic = STILL_CHUNK_MAGIC,
                        .photo_id = 42,
                        .frame_len = frame_len,
                        .tx_ts_ms = 900,
                        .chunk_idx = (uint16_t)((bid << 2) | (pi & 0x3U)),
                        .total_chunks = total_chunks,
                        .fec_k = fec_k,
                        .fec_m = fec_m,
                        .flags = (uint8_t)(STILL_FLAG_PARITY | STILL_FLAG_RS4 | ((pi == 1) ? STILL_FLAG_PARITY_P1 : 0)),
                        .reserved = 0,
                    };
                    still_reasm_on_chunk(&r, &ph, par[g][pi], STILL_CHUNK_PAYLOAD_MAX,
                                         2000LL + (int64_t)air_pkt_seq * 100LL);
                }
            }
        }

        block_id = (uint16_t)(block_id + n_blks);
    }

    assert(still_reasm_finalize(&r));
    assert(r.completed);
    assert(r.received_chunks == total_chunks);
    assert(r.fec_recovered == 13); /* 8 (burst 1) + 4 (data part of burst 2) + 1 (tail partial) */
    assert(memcmp(rx_buf, src, frame_len) == 0);

    free(src);
    free(rx_buf);
}


static void test_bench_fec(void) {
    printf("[TEST] bench_fec streaming Cauchy RS(K,M) + D=2 interleave...\n");
    bench_fec_tx_t *tx = calloc(1, sizeof(*tx));
    bench_fec_rx_t *rx = calloc(1, sizeof(*rx));
    assert(tx && rx);

    const size_t plen = 1024;
    bench_fec_tx_init(tx, plen);
    bench_fec_rx_reset(rx);

    assert(bench_fec_tx_prepare_group(tx, 8, 4, 2));
    uint8_t pkt[sizeof(bench_fec_hdr_t) + 1024];
    size_t len = 0;
    bool is_par = false;
    uint32_t delivered = 0, recov = 0, drops = 0;
    uint64_t bytes = 0;
    int emitted = 0;
    while (bench_fec_tx_next_pkt(tx, pkt, sizeof(pkt), &len, &is_par)) {
        bench_fec_rx_ev_t ev;
        assert(bench_fec_rx_on_pkt(rx, pkt, len, &ev));
        delivered += ev.data_pkts_delivered;
        bytes += ev.data_bytes_delivered;
        recov += ev.fec_recovered;
        drops += ev.unrecovered_drops;
        emitted++;
    }
    bench_fec_rx_ev_t fl = {0};
    bench_fec_rx_flush_all(rx, &fl);
    delivered += fl.data_pkts_delivered;
    bytes += fl.data_bytes_delivered;
    recov += fl.fec_recovered;
    drops += fl.unrecovered_drops;
    assert(emitted == 24);
    assert(delivered == 16);
    assert(bytes == 16ULL * plen);
    assert(recov == 0);
    assert(drops == 0);

    bench_fec_rx_reset(rx);
    assert(bench_fec_tx_prepare_group(tx, 8, 4, 2));
    delivered = recov = drops = 0;
    bytes = 0;
    int idx = 0;
    while (bench_fec_tx_next_pkt(tx, pkt, sizeof(pkt), &len, &is_par)) {
        bool drop_this = (idx >= 2 && idx < 10);
        idx++;
        if (drop_this) continue;
        bench_fec_rx_ev_t ev;
        assert(bench_fec_rx_on_pkt(rx, pkt, len, &ev));
        delivered += ev.data_pkts_delivered;
        bytes += ev.data_bytes_delivered;
        recov += ev.fec_recovered;
        drops += ev.unrecovered_drops;
    }
    memset(&fl, 0, sizeof(fl));
    bench_fec_rx_flush_all(rx, &fl);
    delivered += fl.data_pkts_delivered;
    bytes += fl.data_bytes_delivered;
    recov += fl.fec_recovered;
    drops += fl.unrecovered_drops;
    assert(delivered == 16);
    assert(bytes == 16ULL * plen);
    assert(recov == 8);
    assert(drops == 0);

    bench_fec_rx_reset(rx);
    assert(bench_fec_tx_prepare_group(tx, 8, 4, 1));
    delivered = recov = drops = 0;
    uint8_t max_burst = 0;
    idx = 0;
    while (bench_fec_tx_next_pkt(tx, pkt, sizeof(pkt), &len, &is_par)) {
        bool drop_this = (idx >= 1 && idx < 6);
        idx++;
        if (drop_this) continue;
        bench_fec_rx_ev_t ev;
        assert(bench_fec_rx_on_pkt(rx, pkt, len, &ev));
        delivered += ev.data_pkts_delivered;
        bytes += ev.data_bytes_delivered;
        recov += ev.fec_recovered;
        drops += ev.unrecovered_drops;
        if (ev.max_burst_drop > max_burst) max_burst = ev.max_burst_drop;
    }
    memset(&fl, 0, sizeof(fl));
    bench_fec_rx_flush_all(rx, &fl);
    delivered += fl.data_pkts_delivered;
    bytes += fl.data_bytes_delivered;
    recov += fl.fec_recovered;
    drops += fl.unrecovered_drops;
    if (fl.max_burst_drop > max_burst) max_burst = fl.max_burst_drop;
    assert(delivered == 3);
    assert(recov == 0);
    assert(drops == 5);
    assert(max_burst == 5);

    /* Rewind test: simulate esp_now_send() failure + retry without permanent drop */
    bench_fec_tx_init(tx, 1000);
    bench_fec_rx_reset(rx);
    assert(!bench_fec_tx_rewind_pkt(NULL));
    assert(!bench_fec_tx_rewind_pkt(tx));
    assert(bench_fec_tx_prepare_group(tx, 8, 2, 2));
    uint8_t retry_buf[BENCH_FEC_MAX_PAYLOAD + sizeof(bench_fec_hdr_t)];
    delivered = 0;
    recov = 0;
    drops = 0;
    emitted = 0;
    size_t rw_len = 0;
    while (bench_fec_tx_next_pkt(tx, pkt, sizeof(pkt), &rw_len, &is_par)) {
        if (emitted == 3 || emitted == 11) {
            size_t retry_len = 0;
            bool retry_par = false;
            assert(bench_fec_tx_rewind_pkt(tx));
            assert(bench_fec_tx_next_pkt(tx, retry_buf, sizeof(retry_buf), &retry_len, &retry_par));
            assert(retry_len == rw_len);
            assert(retry_par == is_par);
            assert(memcmp(retry_buf, pkt, rw_len) == 0);
        }
        bench_fec_rx_ev_t ev;
        assert(bench_fec_rx_on_pkt(rx, pkt, rw_len, &ev));
        delivered += ev.data_pkts_delivered;
        recov += ev.fec_recovered;
        drops += ev.unrecovered_drops;
        emitted++;
    }
    memset(&fl, 0, sizeof(fl));
    bench_fec_rx_flush_all(rx, &fl);
    delivered += fl.data_pkts_delivered;
    recov += fl.fec_recovered;
    drops += fl.unrecovered_drops;
    assert(emitted == 20);
    assert(delivered == 16);
    assert(recov == 0);
    assert(drops == 0);

    /* Metadata-only slot clear: verify poisoned reused slots recover bit-exact data
     * across 1-loss XOR, 1-loss GF, and 4-loss RS decode without clearing unused payload tail. */
    const size_t reuse_plen = 512;
    bench_fec_tx_init(tx, reuse_plen);
    bench_fec_rx_reset(rx);
    for (size_t s = 0; s < BENCH_FEC_RX_SLOTS; s++) {
        memset(rx->slots[s].data, 0xDE, sizeof(rx->slots[s].data));
        memset(rx->slots[s].parity, 0xAD, sizeof(rx->slots[s].parity));
    }
    for (int grp = 0; grp < 4; grp++) {
        assert(bench_fec_tx_prepare_group(tx, 8, 4, 2));
        delivered = 0;
        recov = 0;
        drops = 0;
        int p_i = 0;
        while (bench_fec_tx_next_pkt(tx, pkt, sizeof(pkt), &len, &is_par)) {
            bool drop_this = false;
            if (grp == 0) {
                /* 1-loss per block (P0 XOR path): drop pkt_idx 0 of both blocks */
                drop_this = (p_i == 0 || p_i == 1);
            } else if (grp == 1) {
                /* 1-loss per block with P0 also dropped (P1 GF path) */
                drop_this = (p_i == 2 || p_i == 3 || p_i == 16 || p_i == 17);
            } else {
                /* 4-loss per block (multi-loss GF path) across wrapped/reused slots */
                drop_this = (p_i >= 4 && p_i < 12);
            }
            p_i++;
            if (drop_this) continue;
            bench_fec_rx_ev_t ev;
            assert(bench_fec_rx_on_pkt(rx, pkt, len, &ev));
            delivered += ev.data_pkts_delivered;
            recov += ev.fec_recovered;
            drops += ev.unrecovered_drops;
        }
        memset(&fl, 0, sizeof(fl));
        bench_fec_rx_flush_all(rx, &fl);
        delivered += fl.data_pkts_delivered;
        recov += fl.fec_recovered;
        drops += fl.unrecovered_drops;
        assert(delivered == 16);
        assert(drops == 0);
        uint32_t exp_rec = (grp < 2) ? 2U : 8U;
        assert(recov == exp_rec);
        /* Verify recovered payload bytes match TX deterministic pattern and untouched tail stays poisoned */
        for (size_t s = 0; s < BENCH_FEC_RX_SLOTS; s++) {
            bench_fec_rx_slot_t *sl = &rx->slots[s];
            if (sl->k == 8 && sl->payload_len == reuse_plen) {
                uint8_t b = (uint8_t)(sl->block_id & 1U);
                for (uint8_t i = 0; i < 8; i++) {
                    uint8_t exp_pat = (uint8_t)(0xA5U ^ (uint8_t)((b << 4) | i));
                    assert(sl->present[i]);
                    assert(sl->data[i][0] == exp_pat);
                    assert(sl->data[i][reuse_plen - 1] == exp_pat);
                    /* Unused tail beyond payload_len must remain untouched (proves no 29 KB memset) */
                    assert(sl->data[i][reuse_plen] == 0xDE);
                }
            }
        }
    }

    free(tx);
    free(rx);
}

static void test_tx_tpc(void) {
    tx_tpc_state_t rx_tpc, tx_tpc;
    bool changed = false;

    /* 1. Unambiguous desk saturation (> -25 dBm) reduces immediately even without goodput telemetry */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    int8_t p = tx_tpc_update(&rx_tpc, -20, &changed);
    assert(changed && p == TX_TPC_NEAR_MIN_QDBM && tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc));
    assert(tx_tpc_sync_target(&tx_tpc, p, -20, &changed) == TX_TPC_NEAR_MIN_QDBM && changed && tx_tpc_is_reduced(&tx_tpc));

    /* 1b. Cross-channel handshake seed (rendezvous -> data channel hop):
     *     Only unambiguous near-field overload (> TX_TPC_SAT_RSSI_DBM + 4 dB = -21 dBm)
     *     reduces immediately across a hop; ambiguous strong RSSI (-21..-52 dBm) must stay
     *     at max power and NOT pollute the data-channel RSSI EWMA. */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    p = tx_tpc_seed_from_handshake(&rx_tpc, -18, false, &changed);
    assert(changed && p == TX_TPC_NEAR_MIN_QDBM && tx_tpc_is_reduced(&rx_tpc) && rx_tpc.rssi_valid);
    /* Re-calling on the same state is idempotent (no oscillation). */
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -18, false, &changed) == TX_TPC_NEAR_MIN_QDBM && !changed);

    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -21, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !rx_tpc.rssi_valid);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -22, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !rx_tpc.rssi_valid);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -37, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !rx_tpc.rssi_valid);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -47, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !rx_tpc.rssi_valid);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -65, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !rx_tpc.rssi_valid);

    /* Same-channel handshake delegates to tx_tpc_update(). */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -20, true, &changed) == TX_TPC_NEAR_MIN_QDBM && changed);
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -30, true, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && rx_tpc.rssi_valid);

    /* Disabled TPC holds max power even on unambiguous cross-channel overload. */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, false);
    assert(tx_tpc_seed_from_handshake(&rx_tpc, -10, false, &changed) == TX_TPC_DEFAULT_MAX_QDBM && !changed && !tx_tpc_is_reduced(&rx_tpc));

    /* 2. Ambiguous zone (-52..-25 dBm, including -35..-25 dBm Ch 6 HELLO from cap-auto-1m) with NO goodput
     *    must stay at max power and require the normal goodput-verified reversible probe */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_update(&rx_tpc, -34, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    assert(tx_tpc_update(&rx_tpc, -30, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    assert(tx_tpc_update(&rx_tpc, -25, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    assert(tx_tpc_update(&rx_tpc, -47, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    /* -30 dBm with saturated goodput goes through normal 4-epoch baseline -> 15.0 dBm (60) reversible probe */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 3; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -30, 14.0f, &changed) == 78 && !changed);
    }
    assert(tx_tpc_update_ex(&rx_tpc, -30, 14.0f, &changed) == 60 && changed && tx_tpc_is_probing(&rx_tpc));

    /* 3. 1 m overpower saturation (-49 dBm, 19.5 dBm -> 11.8M, 15.0 dBm -> 20.0M):
     *    4 stable baseline epochs -> enters PROBING at 15.0 dBm (60) -> 2 probe epochs show +70% gain -> locks REDUCED */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 3; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -49, 11.8f, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    }
    p = tx_tpc_update_ex(&rx_tpc, -49, 11.8f, &changed);
    assert(changed && p == 60 && tx_tpc_is_probing(&rx_tpc) && tx_tpc_is_reduced(&rx_tpc));
    assert(tx_tpc_sync_target(&tx_tpc, p, -49, &changed) == 60 && changed);
    /* Probe epoch 1 (transition) + epoch 2 (confirmed 20.0 Mbps >= 1.05 * 11.8) -> locks REDUCED */
    assert(tx_tpc_update_ex(&rx_tpc, -54, 18.0f, &changed) == 60 && !changed && tx_tpc_is_probing(&rx_tpc));
    assert(tx_tpc_update_ex(&rx_tpc, -55, 20.0f, &changed) == 60 && !changed && tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc));
    /* Post-reduction RSSI (-55..-57 dBm) with healthy 20 Mbps stays reduced at 15.0 dBm without oscillating */
    assert(tx_tpc_update_ex(&rx_tpc, -57, 20.0f, &changed) == 60 && !changed && tx_tpc_is_reduced(&rx_tpc));

    /* 4. 5 m high-gain u.FL (-47 dBm, 19.5 dBm -> 29.0M, 15.0 dBm -> 19.0M):
     *    Probes gently at 15.0 dBm (60, never 14.0 dBm), detects regression, reverts to 19.5 dBm
     *    and backs off 30 -> 60 -> 120 epochs so 5 m stays at 19.5 dBm! */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    tx_tpc_init(&tx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 3; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -47, 29.0f, &changed) == 78 && !changed);
    }
    p = tx_tpc_update_ex(&rx_tpc, -47, 29.0f, &changed);
    assert(changed && p == 60 && tx_tpc_is_probing(&rx_tpc));
    assert(tx_tpc_update_ex(&rx_tpc, -54, 21.0f, &changed) == 60 && !changed && tx_tpc_is_probing(&rx_tpc));
    p = tx_tpc_update_ex(&rx_tpc, -57, 19.0f, &changed);
    assert(changed && p == 78 && !tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc));
    assert(rx_tpc.probe_cooldown == 30 && rx_tpc.probe_stage == 1);
    assert(tx_tpc_sync_target(&tx_tpc, p, -57, &changed) == 78 && !tx_tpc_is_reduced(&tx_tpc));
    /* Must hold 19.5 dBm across all 30 cooldown epochs at -47 dBm (epoch 30 expires cooldown & logs base 1) */
    for (int i = 0; i < 30; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -47, 29.0f, &changed) == 78 && !changed);
    }
    /* 3 more baseline epochs -> re-probes at 60; failing again doubles backoff to 60 epochs */
    for (int i = 0; i < 2; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -47, 29.0f, &changed) == 78 && !changed);
    }
    assert(tx_tpc_update_ex(&rx_tpc, -47, 29.0f, &changed) == 60 && changed && tx_tpc_is_probing(&rx_tpc));
    assert(tx_tpc_update_ex(&rx_tpc, -55, 19.0f, &changed) == 60 && !changed);
    assert(tx_tpc_update_ex(&rx_tpc, -57, 19.0f, &changed) == 78 && changed && rx_tpc.probe_cooldown == 60);

    /* 5. Early unlock when moving 5 m -> 1 m (+6 dB RSSI jump clears 60-epoch backoff immediately) */
    for (int i = 0; i < 8; i++) {
        float gp = tx_tpc_is_probing(&rx_tpc) ? 20.0f : 12.0f;
        tx_tpc_update_ex(&rx_tpc, -40, gp, &changed);
    }
    assert(rx_tpc.probe_cooldown == 0 && tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc));

    /* 6. Moving 1 m -> 5 m: deadband goodput regression (<= -56 dBm, < 0.80x base) restores 19.5 dBm */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 4; i++) {
        tx_tpc_update_ex(&rx_tpc, -49, 15.0f, &changed);
    }
    assert(tx_tpc_is_probing(&rx_tpc));
    tx_tpc_update_ex(&rx_tpc, -53, 21.0f, &changed);
    tx_tpc_update_ex(&rx_tpc, -53, 21.0f, &changed); /* locks REDUCED (60) */
    assert(tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc));
    for (int i = 0; i < 10; i++) {
        tx_tpc_update_ex(&rx_tpc, -59, 10.0f, &changed);
        if (!tx_tpc_is_reduced(&rx_tpc)) break;
    }
    assert(tx_tpc_current(&rx_tpc) == 78 && !tx_tpc_is_reduced(&rx_tpc));

    /* 6b. Post-settle severe goodput collapse (< 0.70x base for 6 epochs) in strong non-saturated zone
     *     (-56 < RSSI <= -25 dBm): transient 2-epoch dip must NOT flap; sustained 6-epoch collapse reverts
     *     to max power with exponential cooldown; desk saturation (> -25 dBm) must NEVER revert on drop. */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 4; i++) {
        tx_tpc_update_ex(&rx_tpc, -44, 32.0f, &changed);
    }
    assert(tx_tpc_is_probing(&rx_tpc));
    tx_tpc_update_ex(&rx_tpc, -45, 35.0f, &changed);
    tx_tpc_update_ex(&rx_tpc, -45, 35.0f, &changed); /* locks REDUCED at 60 (15.0 dBm), base=32.0 */
    assert(tx_tpc_is_reduced(&rx_tpc) && !tx_tpc_is_probing(&rx_tpc) && tx_tpc_current(&rx_tpc) == 60);
    /* Transient 2-epoch dip (19.0 < 0.70*32.0=22.4) resets cleanly when healthy goodput returns */
    assert(tx_tpc_update_ex(&rx_tpc, -45, 19.0f, &changed) == 60 && !changed && rx_tpc.degrade_count == 1);
    assert(tx_tpc_update_ex(&rx_tpc, -45, 19.0f, &changed) == 60 && !changed && rx_tpc.degrade_count == 2);
    assert(tx_tpc_update_ex(&rx_tpc, -45, 33.0f, &changed) == 60 && !changed && rx_tpc.degrade_count == 0);
    /* Sustained 6-epoch collapse reverts 15.0 -> 19.5 dBm with cooldown */
    for (int i = 0; i < 5; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -45, 19.0f, &changed) == 60 && !changed && tx_tpc_is_reduced(&rx_tpc));
    }
    assert(tx_tpc_update_ex(&rx_tpc, -45, 19.0f, &changed) == 78 && changed &&
           !tx_tpc_is_reduced(&rx_tpc) && rx_tpc.probe_cooldown == TX_TPC_PROBE_BASE_COOLDOWN &&
           rx_tpc.probe_stage == 1);
    /* Step-further guard (>= -44 dBm): must NOT step 15 -> 13 dBm while goodput is collapsed, reverts after 6 */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    for (int i = 0; i < 4; i++) {
        tx_tpc_update_ex(&rx_tpc, -44, 30.0f, &changed);
    }
    tx_tpc_update_ex(&rx_tpc, -44, 33.0f, &changed);
    tx_tpc_update_ex(&rx_tpc, -44, 33.0f, &changed);
    assert(tx_tpc_is_reduced(&rx_tpc) && tx_tpc_current(&rx_tpc) == 60);
    for (int i = 0; i < 5; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -43, 18.0f, &changed) == 60 && !changed);
    }
    assert(tx_tpc_update_ex(&rx_tpc, -43, 18.0f, &changed) == 78 && changed && !tx_tpc_is_reduced(&rx_tpc));
    /* Unambiguous desk saturation (> -25 dBm) must NEVER revert even on sustained low goodput */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_update_ex(&rx_tpc, -20, 30.0f, &changed) == TX_TPC_NEAR_MIN_QDBM && changed);
    rx_tpc.base_mbps = 30.0f;
    for (int i = 0; i < 10; i++) {
        assert(tx_tpc_update_ex(&rx_tpc, -20, 10.0f, &changed) == TX_TPC_NEAR_MIN_QDBM && !changed);
    }

    /* 7. Far-range RSSI restore (<= -64 dBm sustained, or <= -70 dBm fast restore):
     *    From -20 dBm -> -66 dBm (46 dB step), alpha=1/4 EWMA crosses -64 dBm on step 12
     *    (weak_count=1) and restores max power on step 13 (weak_count=2). */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_update(&rx_tpc, -20, &changed) == 52 && changed);
    for (int i = 0; i < 13; i++) {
        tx_tpc_update(&rx_tpc, -66, &changed);
    }
    assert(tx_tpc_current(&rx_tpc) == 78 && !tx_tpc_is_reduced(&rx_tpc));

    /* 8. Reset restores max power, clears RSSI EWMA (channel hop) and clears probe backoff */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_update(&rx_tpc, -20, &changed) == 52 && changed);
    assert(tx_tpc_reset(&rx_tpc, &changed) == 78 && changed && !tx_tpc_is_reduced(&rx_tpc) &&
           !rx_tpc.rssi_valid && rx_tpc.probe_cooldown == 0 && rx_tpc.probe_stage == 0);

    /* 9. Disabled (Kconfig = n): ignores saturation, probes, and remote targets */
    tx_tpc_init(&rx_tpc, 78, false);
    assert(tx_tpc_update_ex(&rx_tpc, -20, 10.0f, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));
    assert(tx_tpc_sync_target(&rx_tpc, 52, -20, &changed) == 78 && !changed && !tx_tpc_is_reduced(&rx_tpc));

    /* 10. Respects lower max_pwr_qdbm cap and legacy fallback (target_pwr_qdbm == 0) */
    tx_tpc_init(&tx_tpc, 56, true);
    assert(tx_tpc_sync_target(&tx_tpc, 60, -49, &changed) == 56 && !changed);
    assert(tx_tpc_sync_target(&tx_tpc, 52, -40, &changed) == 52 && changed && tx_tpc_is_reduced(&tx_tpc));
    tx_tpc_init(&tx_tpc, 78, true);
    assert(tx_tpc_sync_target(&tx_tpc, 0, -20, &changed) == 52 && changed && tx_tpc_is_reduced(&tx_tpc));

    /* 11. Coupled 64-QAM rate+power probe (hardware- and placement-agnostic):
     *     (A) Clean-PA board: MCS4L -> MCS5L succeeds at 19.5 dBm -> stays IDLE at 78 (zero backoff!).
     *     (B) EVM-limited PA (5 m tpcfix5m): MCS5L regresses at 19.5 dBm with SNR=50 (>=33+8) & PER=0%
     *         -> arms ARMED -> next MCS4L->MCS5L probes at 78-16=62 (15.5 dBm) -> holds -> LOCKED!
     *         RX feedback (78) preserves 62 on MCS5L; dropping to MCS4L restores 78; tight SNR (<33+4)
     *         releases LOCKED -> IDLE (78).
     *     (C) Non-EVM failure (e.g. multipath): coupled probe at 62 STILL regresses -> aborts to IDLE
     *         with 30-epoch cooldown and restores 78.
     *     (D) Cold-start MCS6L -> MCS5L regression at high SNR probes MCS5L immediately at 62. */
    assert(!rate_ctrl_rung_is_64qam(4) && !rate_ctrl_rung_is_64qam(8));
    assert(rate_ctrl_rung_is_64qam(5) && rate_ctrl_rung_is_64qam(7) &&
           rate_ctrl_rung_is_64qam(9) && rate_ctrl_rung_is_64qam(12));

    /* (A) Clean-PA board: zero backoff */
    tx_tpc_init(&tx_tpc, 78, true);
    assert(tx_tpc_sync_target(&tx_tpc, 78, -48, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 50, 0.1f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 50, 0.1f, &changed) == 78 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_IDLE);

    /* (B) EVM-limited PA: arm on high-SNR low-PER 64-QAM regression -> probe -4 dB -> lock */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 50, 0.0f, &changed) == 78 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_ARMED);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 50, 0.0f, &changed) == 62 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_PROBING && tx_tpc_is_probing(&tx_tpc));
    /* MCS5L holds at 15.5 dBm (62) -> promotes to LOCKED */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 44, 0.1f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && !tx_tpc_is_probing(&tx_tpc));
    /* RX feedback at 78 does not clobber locked 64-QAM backoff */
    assert(tx_tpc_sync_target(&tx_tpc, 78, -56, &changed) == 62 && !changed);
    /* Dropping to 16-QAM (MCS4L) immediately restores 19.5 dBm (78), keeping LOCKED for next 64-QAM */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 44, 0.1f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 44, 0.1f, &changed) == 62 && changed);
    /* Post-backoff SNR=36 dB (min_snr(9)+3, as in espnow-b2-5m L61/L91 at 25.58 Mbps)
     * MUST stay LOCKED at 62 (15.5 dBm) without slamming back into PA EVM compression! */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 36, 0.3f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED);
    /* Single-epoch dip below min_snr(9)=33 while holding MCS5L is debounced; 2 consecutive release LOCKED -> IDLE */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 32, 0.5f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_low_snr_cnt == 1);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 32, 0.5f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_IDLE && tx_tpc.qam64_low_snr_cnt == 0);
    /* Thermal FAST_DOWN (MCS5L 9 -> MCS4L 8 at SNR=30 < 33, cap-b7-1m L27) releases LOCKED immediately
     * so next MCS4L -> MCS5L retry runs at full 19.5 dBm (78) instead of repeating 15.5 dBm thermal collapse */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 50, 0.0f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 50, 0.0f, &changed) == 62 && changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 44, 0.1f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 30, 9.2f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_IDLE && tx_tpc.qam64_level == 0);

    /* (C) Non-EVM failure: coupled probe still regresses -> aborts to IDLE + 30-ep cooldown */
    tx_tpc_init(&tx_tpc, 78, true);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 50, 0.2f, &changed) == 78 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_ARMED);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 50, 0.2f, &changed) == 62 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_PROBING);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 46, 1.0f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_IDLE && tx_tpc.qam64_cooldown == 30 && tx_tpc.qam64_stage == 1);

    /* (D) Rung-scoped Stage 1 (-4.0 dB) & Stage 2 (-6.5 dB):
     *     - cap-ch12.out replay: MCS5L (9) healthy at 19.5 dBm (78), MCS7L (11) fails -> ARMS Stage 1
     *       for rung >= 11 while keeping healthy MCS5L at 19.5 dBm (78)!
     *     - Re-attempting MCS7L (9 -> 11) probes 62 (15.5 dBm); holding locks Stage 1 for rung >= 11;
     *       dropping back to MCS5L (11 -> 9) or MCS6L (10) stays at 19.5 dBm (78).
     *     - If a lower unreduced rung (MCS5L=9) later fails at 19.5 dBm with high SNR, Stage 1 widens
     *       scope downward to rung >= 9; if that probe fails, reverts scope cleanly back to rung >= 11.
     *     - Stage 2 escalation: when MCS6L (10) already at Stage 1 (62) fails with >= +12 dB margin
     *       (SNR=54 >= 38+12=50), ARMS Stage 2 for rung >= 10 while keeping MCS5L at Stage 1 (62)
     *       (or 78 if Stage 1 scope was >= 10). */
    tx_tpc_init(&tx_tpc, 78, true);
    /* cap-ch12.out: MCS5L healthy at 78, steps up to MCS7L (11) which fails (11 -> 9) */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 11, 60, 0.0f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 11, 9, 59, 5.0f, &changed) == 78 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_ARMED && tx_tpc.qam64_level == 1 && tx_tpc.qam64_stage1_rung == 11);
    /* Staying on healthy MCS5L (9) or stepping to MCS6L (10) keeps full 19.5 dBm (78) */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 58, 0.0f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 10, 58, 0.0f, &changed) == 78 && !changed);
    /* Re-attempting MCS7L (10 -> 11) triggers Stage 1 probe at 62 (15.5 dBm); holding locks for >= 11 */
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 11, 58, 0.0f, &changed) == 62 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_PROBING && tx_tpc.qam64_level == 1);
    assert(tx_tpc_on_rate_step(&tx_tpc, 11, 11, 54, 0.1f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 1 && tx_tpc.qam64_stage1_rung == 11);
    /* Dropping back to MCS5L (9) at SNR=48 (< 40+12=52) restores 78 (19.5 dBm), keeping Stage 1 locked for >= 11 */
    assert(tx_tpc_on_rate_step(&tx_tpc, 11, 9, 48, 0.1f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_stage1_rung == 11);
    /* Widening Stage 1 downward: if MCS5L (9) at 78 fails EVM-limited (9 -> 8), arms scope >= 9 */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 54, 0.2f, &changed) == 78 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_ARMED && tx_tpc.qam64_stage1_rung == 9 && tx_tpc.qam64_prev_stage1_rung == 11);
    /* Probing MCS5L (8 -> 9) at 62: if it fails (9 -> 8), reverts scope back to >= 11 + cooldown */
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 54, 0.2f, &changed) == 62 && changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 50, 1.0f, &changed) == 78 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 1 &&
           tx_tpc.qam64_stage1_rung == 11 && tx_tpc.qam64_cooldown == 30);

    /* Stage 2 escalation on rung-scoped Stage 1 (MCS5L locked at Stage 1, MCS6L escalates to Stage 2) */
    tx_tpc_init(&tx_tpc, 78, true);
    /* Lock Stage 1 for rung >= 9 (MCS5L failed 9 -> 8, then probed & held 8 -> 9 -> 9 at 62) */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 48, 2.0f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 48, 0.1f, &changed) == 62 && changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 44, 0.1f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 1 && tx_tpc.qam64_stage1_rung == 9);
    /* 5 m MCS6L failure at SNR=45 (< 38+12=50) must NOT escalate to 13.0 dBm */
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 9, 45, 1.5f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 1);
    /* 1 m MCS6L failure at SNR=54 (>= 38+12=50) ARMS stage 2 for rung >= 10 while keeping MCS5L at 62 */
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 9, 54, 1.0f, &changed) == 62 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_ARMED && tx_tpc.qam64_level == 2 && tx_tpc.qam64_stage2_rung == 10);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 52, 0.2f, &changed) == 62 && !changed);
    /* Re-probing MCS6L (9 -> 10) launches Stage 2 at 52 (13.0 dBm); holding MCS6L locks Stage 2 */
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 10, 52, 0.2f, &changed) == 52 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_PROBING && tx_tpc.qam64_level == 2);
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 10, 49, 0.2f, &changed) == 52 && !changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 2);
    /* Failed stage 2 probe on MCS6L (10 -> 9) reverts cleanly to Stage 1 (62 = 15.5 dBm) + 30-ep cooldown */
    tx_tpc_init(&tx_tpc, 78, true);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 8, 48, 2.0f, &changed) == 78 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 8, 9, 48, 0.1f, &changed) == 62 && changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 9, 48, 0.1f, &changed) == 62 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 9, 54, 1.0f, &changed) == 62 && !changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 9, 10, 52, 0.2f, &changed) == 52 && changed);
    assert(tx_tpc_on_rate_step(&tx_tpc, 10, 9, 49, 1.0f, &changed) == 62 && changed);
    assert(tx_tpc.qam64_state == TX_TPC_64QAM_LOCKED && tx_tpc.qam64_level == 1 && tx_tpc.qam64_cooldown == 30);

    /* 12. Replay espnow-b5m startup confound & double-backoff prevention:
     *     - Startup swing (2.96 -> 7.82 -> 13.31 -> 23.42 Mbps at -47..-48 dBm) resets baseline
     *       and MUST NOT prematurely drop power to 14.0 dBm during MCS transition.
     *     - Once reduced to 15.0 dBm (60), RSSI -47 dBm stays at 15.0 dBm (never jumps to 14.0 dBm);
     *       only post-reduction RSSI >= -44 dBm steps further down to 13.0 dBm (52). */
    tx_tpc_init(&rx_tpc, TX_TPC_DEFAULT_MAX_QDBM, true);
    assert(tx_tpc_update_ex(&rx_tpc, -47,  2.96f, &changed) == 78 && !changed);
    assert(tx_tpc_update_ex(&rx_tpc, -48,  7.82f, &changed) == 78 && !changed && rx_tpc.base_epochs == 1);
    assert(tx_tpc_update_ex(&rx_tpc, -48, 13.31f, &changed) == 78 && !changed && rx_tpc.base_epochs == 1);
    assert(tx_tpc_update_ex(&rx_tpc, -48, 23.42f, &changed) == 78 && !changed && rx_tpc.base_epochs == 1);
    /* After 3 more stable epochs at ~23M, probes gently at 60 (15.0 dBm), never 56 (14.0 dBm) */
    assert(tx_tpc_update_ex(&rx_tpc, -48, 23.5f, &changed) == 78 && !changed);
    assert(tx_tpc_update_ex(&rx_tpc, -48, 23.5f, &changed) == 78 && !changed);
    assert(tx_tpc_update_ex(&rx_tpc, -48, 23.5f, &changed) == 60 && changed && tx_tpc_is_probing(&rx_tpc));
    /* If confirmed at 28M with RSSI -47 dBm, stays at 60 (15.0 dBm); only >= -44 dBm steps to 52 */
    assert(tx_tpc_update_ex(&rx_tpc, -47, 28.0f, &changed) == 60 && !changed);
    assert(tx_tpc_update_ex(&rx_tpc, -47, 28.0f, &changed) == 60 && !changed && !tx_tpc_is_probing(&rx_tpc));
    assert(tx_tpc_update_ex(&rx_tpc, -47, 28.0f, &changed) == 60 && !changed);
    for (int i = 0; i < 6; i++) {
        tx_tpc_update_ex(&rx_tpc, -40, 28.0f, &changed);
    }
    assert(tx_tpc_current(&rx_tpc) == 52);

    /* 13. Smoothed RSSI into rate_ctrl (cap-b8-5m L104 single-packet -92 dBm outlier regression):
     *     - Steady -50 dBm (nf=-97 -> SNR=47) + 1-packet -92 dBm outlier smooths to -61 dBm (SNR=36 >= 29)
     *       so HT40 MCS4L (rung 8) holds instead of firing false BW_HT20_DOWN.
     *     - Real sustained fade to -75 dBm (true SNR=22 < 29) crosses below min_snr within 4 epochs
     *       and triggers BW_HT20_DOWN cleanly.
     *     - Works identically when TPC is disabled (enabled=false still updates RSSI EWMA). */
    for (int en = 0; en <= 1; en++) {
        tx_tpc_state_t sm_tpc;
        rate_ctrl_state_t sm_rc;
        tx_tpc_init(&sm_tpc, TX_TPC_DEFAULT_MAX_QDBM, en != 0);
        rate_ctrl_init(&sm_rc, 8, true); /* HT40 MCS4L, min_snr=29 */
        sm_rc.fast_ramp_epochs = 0;
        sm_rc.soft_cap_rung = 8; /* keep at rung 8 during test */
        sm_rc.cap_probe_timer = 30;
        sm_rc.cap_snr_db = 47;
        tx_tpc_sync_target(&sm_tpc, 78, -50, NULL);
        assert(sm_tpc.rssi_valid && tx_tpc_smoothed_rssi(&sm_tpc) == -50);
        /* Single-packet -92 dBm outlier -> smoothed -61 dBm -> SNR=36 >= 29 -> HOLD on HT40 MCS4L */
        tx_tpc_sync_target(&sm_tpc, 78, -92, NULL);
        int8_t sm_r = tx_tpc_smoothed_rssi(&sm_tpc);
        assert(sm_r == -61);
        int sm_snr = (int)sm_r - (-97);
        assert(sm_snr == 36);
        assert(rate_ctrl_step(&sm_rc, sm_snr, 0.0f, 29.68f, 0, 0, 0) == RATE_ACT_HOLD);
        assert(sm_rc.rung == 8);
        /* Real sustained fade to -75 dBm -> crosses SNR < 29 within 4 epochs -> BW_HT20_DOWN */
        tx_tpc_sync_target(&sm_tpc, 78, -50, NULL);
        tx_tpc_sync_target(&sm_tpc, 78, -50, NULL);
        bool stepped_down = false;
        for (int i = 0; i < 6; i++) {
            tx_tpc_sync_target(&sm_tpc, 78, -75, NULL);
            int snr_f = (int)tx_tpc_smoothed_rssi(&sm_tpc) - (-97);
            rate_ctrl_action_t a = rate_ctrl_step(&sm_rc, snr_f, 0.0f, 15.0f, 0, 0, 0);
            if (a == RATE_ACT_BW_DOWN) {
                stepped_down = true;
                break;
            }
        }
        assert(stepped_down && sm_rc.rung == 4);
    }

    /* 14. Orthogonal decoupling of tx_tpc 64-QAM probes & rate_ctrl soft-cap strikes:
     *     - CCA step-down (tx_tpc_note_cca_regime(true)) must NOT arm 64-QAM PA backoff.
     *     - When tx_tpc IS probing reduced power during a rate_ctrl up-probe (bench-20261223 L79-L84),
     *       a confounded regression aborts the TPC probe (30-ep cooldown) WITHOUT burning a
     *       rate_ctrl soft-cap strike or cooldown, so rate_ctrl cleanly re-probes at full 19.5 dBm. */
    {
        tx_tpc_state_t ctpc;
        rate_ctrl_state_t crc;
        uint32_t ref10 = rate_ctrl_ctrl_rtt_ref_us(10);
        uint32_t ref11 = rate_ctrl_ctrl_rtt_ref_us(11);
        tx_tpc_init(&ctpc, 78, true);
        rate_ctrl_init(&crc, 10, true); /* HT40 MCS6L */
        crc.fast_ramp_epochs = 0;

        /* CCA step-down must NOT arm 64-QAM PA backoff */
        tx_tpc_note_cca_regime(&ctpc, true);
        assert(tx_tpc_on_rate_step(&ctpc, 11, 10, 52, 0.0f, &changed) == 78 && !changed);
        assert(ctpc.qam64_state == TX_TPC_64QAM_IDLE);

        /* Non-CCA step-down arms Stage 1 for rung >= 11; simulate 1 prior strike on rung 11 */
        assert(tx_tpc_on_rate_step(&ctpc, 11, 10, 52, 0.0f, &changed) == 78 && !changed);
        assert(ctpc.qam64_state == TX_TPC_64QAM_ARMED && ctpc.qam64_stage1_rung == 11);
        crc.cap_fail_cnt[11] = 1;
        crc.rung_ewma_mbps[10] = 31.0f;

        /* 4 clean epochs on MCS6L -> SLOW_UP to MCS7L; TPC simultaneously enters PROBING at 15.5 dBm */
        for (int i = 0; i < 3; i++) {
            rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
            assert(rate_ctrl_step(&crc, 52, 0.0f, 31.0f, 4100, 24, ref10) == RATE_ACT_HOLD);
            tx_tpc_on_rate_step(&ctpc, 10, 10, 52, 0.0f, &changed);
        }
        rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
        assert(rate_ctrl_step(&crc, 52, 0.0f, 31.0f, 4100, 24, ref10) == RATE_ACT_SLOW_UP);
        assert(crc.rung == 11);
        assert(tx_tpc_on_rate_step(&ctpc, 10, 11, 52, 0.0f, &changed) == 62 && changed && tx_tpc_is_probing(&ctpc));

        /* Confounded 15.5 dBm probe dips to 22.97M: reverts cleanly WITHOUT soft-cap strike or lockout */
        rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
        assert(rate_ctrl_step(&crc, 52, 0.2f, 22.97f, 18181, 23, ref11) == RATE_ACT_FAST_DOWN);
        assert(crc.rung == 10 && crc.last_was_probe_revert);
        assert(crc.cap_fail_cnt[11] == 1 && crc.soft_cap_rung == 12 &&
               crc.cap_probe_timer == 0 && crc.probe_cooldown[11] == 0);
        assert(tx_tpc_on_rate_step(&ctpc, 11, 10, 52, 0.2f, &changed) == 78 && changed &&
               !tx_tpc_is_probing(&ctpc) && ctpc.qam64_cooldown == 30);

        /* 1 holdoff + 4 clean epochs at full 19.5 dBm -> re-probes MCS7L unconfounded and holds! */
        for (int i = 0; i < 4; i++) {
            rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
            assert(rate_ctrl_step(&crc, 52, 0.0f, 31.0f, 4100, 24, ref10) == RATE_ACT_HOLD);
            tx_tpc_on_rate_step(&ctpc, 10, 10, 52, 0.0f, &changed);
        }
        rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
        assert(rate_ctrl_step(&crc, 52, 0.0f, 31.0f, 4100, 24, ref10) == RATE_ACT_SLOW_UP);
        assert(crc.rung == 11);
        assert(tx_tpc_on_rate_step(&ctpc, 10, 11, 52, 0.0f, &changed) == 78 && !changed && !tx_tpc_is_probing(&ctpc));
        rate_ctrl_note_tpc_probing(&crc, tx_tpc_is_probing(&ctpc));
        assert(rate_ctrl_step(&crc, 52, 0.1f, 33.4f, 4100, 24, ref11) == RATE_ACT_HOLD);
        assert(crc.rung == 11 && crc.cap_fail_cnt[11] == 0 && crc.soft_cap_rung == 12);
    }
}

static void test_link_obs(void) {
    /* 1. Clean saturated HT40 MCS7S (cap-b8-1m: 1550 pkts / 500ms, ideal=320us -> ~1.01x CLEAN) */
    uint32_t ref12 = rate_ctrl_ctrl_rtt_ref_us(12);
    link_obs_t o = link_obs_compute(12, 1550, 0, 500000ULL, 0.0f, 3600, 28, ref12, 0, 0);
    assert(o.ideal_pkt_us == 320 && o.actual_pkt_us == 322);
    assert(o.air_infl > 1.00f && o.air_infl < 1.05f);
    assert(!o.has_hw_retry && o.hw_retry_pct < 0.0f);
    assert(o.regime == LINK_OBS_CLEAN && strcmp(link_obs_regime_name(o.regime), "CLEAN") == 0);

    /* 2. Hidden MAC HW retries / PA EVM compression (cap-b2-5m L92: HT40 MCS5L 303 ok + 4 fail / 500ms,
     *    ideal=410us -> 3.97x inflation while ctrl_rtt p50=3013us <= ref9=8560us -> RETRY) */
    uint32_t ref9 = rate_ctrl_ctrl_rtt_ref_us(9);
    o = link_obs_compute(9, 303, 4, 500000ULL, 1.3f, 3013, 29, ref9, 0, 0);
    assert(o.air_infl > 3.9f && o.regime == LINK_OBS_RETRY);
    assert(strcmp(link_obs_regime_name(o.regime), "RETRY") == 0);

    /* 3. External CCA contention (cap-b7-1m L80: HT20 MCS4L 310 pkts / 500ms, ideal=700us -> 2.30x
     *    inflation AND ctrl_rtt p50=21487us > ref4=13200us -> CCA) */
    uint32_t ref4 = rate_ctrl_ctrl_rtt_ref_us(4);
    o = link_obs_compute(4, 310, 0, 500000ULL, 0.0f, 21487, 29, ref4, 0, 0);
    assert(o.air_infl > 2.2f && o.regime == LINK_OBS_CCA);
    assert(strcmp(link_obs_regime_name(o.regime), "CCA") == 0);

    /* 4. Optional C6 HW TX retry counter confirms RETRY even without RTT probe (legacy RX) */
    o = link_obs_compute(9, 400, 0, 500000ULL, 0.0f, 0, 0, 0, 120, 400);
    assert(o.has_hw_retry && o.hw_retry_pct > 29.0f && o.hw_retry_pct < 31.0f);
    assert(o.regime == LINK_OBS_RETRY);

    /* 4b. Inflated airtime with verified low HW TX retry % (<15%) -> external CCA without RTT probe */
    o = link_obs_compute(9, 400, 0, 500000ULL, 0.0f, 0, 0, 0, 8, 400);
    assert(o.has_hw_retry && o.hw_retry_pct < 3.0f);
    assert(o.regime == LINK_OBS_CCA);

    /* 5. Inflated airtime without RTT or HW retry disambiguation -> INFL */
    o = link_obs_compute(9, 400, 0, 500000ULL, 0.0f, 0, 0, 0, 0, 0);
    assert(o.air_infl > 3.0f && o.regime == LINK_OBS_INFLATED);
    assert(strcmp(link_obs_regime_name(o.regime), "INFL") == 0);

    /* 6. Visible post-retry loss (PER >= 5%) -> LOSS */
    o = link_obs_compute(9, 200, 20, 500000ULL, 9.1f, 3500, 20, ref9, 0, 0);
    assert(o.regime == LINK_OBS_LOSS && strcmp(link_obs_regime_name(o.regime), "LOSS") == 0);

    /* 7. Idle / zero-packet epoch + out-of-range rung clamping -> IDLE */
    o = link_obs_compute(99, 0, 0, 500000ULL, 0.0f, 0, 0, 0, 0, 0);
    assert(o.regime == LINK_OBS_IDLE && o.air_infl == 0.0f && o.ideal_pkt_us == 320);
}

static void test_rt_cfg(void) {
    /* 1. Resolver: NVS overrides Kconfig when valid; Kconfig fallback when unset or corrupt */
    assert(rt_cfg_resolve_fixed_ch(13, false, 0) == 13);
    assert(rt_cfg_resolve_fixed_ch(0,  false, 11) == 0);
    assert(rt_cfg_resolve_fixed_ch(13, true,  0) == 0);   /* NVS 'auto' overrides fixed Kconfig */
    assert(rt_cfg_resolve_fixed_ch(0,  true,  13) == 13); /* NVS '13' overrides auto Kconfig */
    assert(rt_cfg_resolve_fixed_ch(13, true,  14) == 13); /* Corrupt NVS (>13) falls back to Kconfig */
    assert(rt_cfg_resolve_fixed_ch(99, false, 0) == 0);   /* Corrupt Kconfig falls back to auto (0) */

    /* 2. Formatter */
    char buf[8];
    assert(strcmp(rt_cfg_format_ch(0, buf, sizeof(buf)), "auto") == 0);
    assert(strcmp(rt_cfg_format_ch(13, buf, sizeof(buf)), "13") == 0);

    /* 3. Line parser: valid commands (case-insensitive, leading/trailing whitespace) */
    rt_cfg_cmd_t c;
    c = rt_cfg_parse_line("");
    assert(c.type == RT_CFG_CMD_NONE);
    c = rt_cfg_parse_line("   \t\r\n ");
    assert(c.type == RT_CFG_CMD_NONE);
    c = rt_cfg_parse_line("chan");
    assert(c.type == RT_CFG_CMD_SHOW);
    c = rt_cfg_parse_line("  CHAN show  ");
    assert(c.type == RT_CFG_CMD_SHOW);
    c = rt_cfg_parse_line("chan ?");
    assert(c.type == RT_CFG_CMD_SHOW);
    c = rt_cfg_parse_line("chan 13");
    assert(c.type == RT_CFG_CMD_SET && c.channel == 13);
    c = rt_cfg_parse_line("CHAN 1");
    assert(c.type == RT_CFG_CMD_SET && c.channel == 1);
    c = rt_cfg_parse_line("chan auto");
    assert(c.type == RT_CFG_CMD_SET && c.channel == 0);
    c = rt_cfg_parse_line("chan 0");
    assert(c.type == RT_CFG_CMD_SET && c.channel == 0);
    c = rt_cfg_parse_line("chan reset");
    assert(c.type == RT_CFG_CMD_CLEAR);
    c = rt_cfg_parse_line("chan default");
    assert(c.type == RT_CFG_CMD_CLEAR);
    c = rt_cfg_parse_line("reboot");
    assert(c.type == RT_CFG_CMD_REBOOT);
    c = rt_cfg_parse_line("HELP");
    assert(c.type == RT_CFG_CMD_HELP);
    c = rt_cfg_parse_line("?");
    assert(c.type == RT_CFG_CMD_HELP);

    /* 4. Line parser: invalid inputs (out-of-range JP channel, extra args, garbage) */
    assert(rt_cfg_parse_line("chan 14").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("chan -1").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("chan 999").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("chan 13 extra").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("chan abc").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("reboot now").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("foo").type == RT_CFG_CMD_INVALID);

    /* 5. Bench role & peer MAC resolution + parsing */
    assert(rt_cfg_resolve_role(false, false, 0) == RT_CFG_ROLE_RX);
    assert(rt_cfg_resolve_role(true,  false, 0) == RT_CFG_ROLE_TX);
    assert(rt_cfg_resolve_role(false, true,  RT_CFG_ROLE_TX) == RT_CFG_ROLE_TX);
    assert(rt_cfg_resolve_role(true,  true,  RT_CFG_ROLE_RX) == RT_CFG_ROLE_RX);
    assert(rt_cfg_resolve_role(true,  true,  99) == RT_CFG_ROLE_TX); /* invalid NVS -> Kconfig */

    c = rt_cfg_parse_line("role");
    assert(c.type == RT_CFG_CMD_ROLE_SHOW);
    c = rt_cfg_parse_line("ROLE tx");
    assert(c.type == RT_CFG_CMD_ROLE_SET && c.role == RT_CFG_ROLE_TX);
    c = rt_cfg_parse_line("role rx");
    assert(c.type == RT_CFG_CMD_ROLE_SET && c.role == RT_CFG_ROLE_RX);
    c = rt_cfg_parse_line("role reset");
    assert(c.type == RT_CFG_CMD_ROLE_CLR);
    assert(rt_cfg_parse_line("role admin").type == RT_CFG_CMD_INVALID);

    c = rt_cfg_parse_line("peer");
    assert(c.type == RT_CFG_CMD_PEER_SHOW);
    c = rt_cfg_parse_line("PEER AA:BB:CC:DD:EE:FF");
    assert(c.type == RT_CFG_CMD_PEER_SET && strcmp(c.mac_str, "aa:bb:cc:dd:ee:ff") == 0 &&
           c.mac[0] == 0xaa && c.mac[5] == 0xff);
    c = rt_cfg_parse_line("peer reset");
    assert(c.type == RT_CFG_CMD_PEER_CLR);
    assert(rt_cfg_parse_line("peer badmac").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("peer aa:bb:cc:dd:ee").type == RT_CFG_CMD_INVALID);

    /* Unified firmware app-mode helpers & console parser */
    assert(strcmp(rt_cfg_app_mode_name(RT_CFG_APP_MODE_BENCH), "bench") == 0);
    assert(strcmp(rt_cfg_app_mode_name(RT_CFG_APP_MODE_VIDEO), "video") == 0);
    assert(strcmp(rt_cfg_app_mode_name(RT_CFG_APP_MODE_STILL), "still") == 0);
    assert(strcmp(rt_cfg_app_mode_name(99U), "unknown") == 0);

    uint8_t m = 99U;
    assert(rt_cfg_parse_app_mode("bench", &m) && m == RT_CFG_APP_MODE_BENCH);
    assert(rt_cfg_parse_app_mode("P2P", &m) && m == RT_CFG_APP_MODE_BENCH);
    assert(rt_cfg_parse_app_mode("0", &m) && m == RT_CFG_APP_MODE_BENCH);
    assert(rt_cfg_parse_app_mode("VIDEO", &m) && m == RT_CFG_APP_MODE_VIDEO);
    assert(rt_cfg_parse_app_mode("vid", &m) && m == RT_CFG_APP_MODE_VIDEO);
    assert(rt_cfg_parse_app_mode("still", &m) && m == RT_CFG_APP_MODE_STILL);
    assert(rt_cfg_parse_app_mode("photo", &m) && m == RT_CFG_APP_MODE_STILL);
    assert(rt_cfg_parse_app_mode("2", &m) && m == RT_CFG_APP_MODE_STILL);
    assert(!rt_cfg_parse_app_mode("3", &m));
    assert(!rt_cfg_parse_app_mode("bogus", &m));

    assert(rt_cfg_resolve_app_mode(RT_CFG_APP_MODE_BENCH, false, 0U) == RT_CFG_APP_MODE_BENCH);
    assert(rt_cfg_resolve_app_mode(RT_CFG_APP_MODE_BENCH, true, RT_CFG_APP_MODE_VIDEO) == RT_CFG_APP_MODE_VIDEO);
    assert(rt_cfg_resolve_app_mode(RT_CFG_APP_MODE_STILL, true, 99U) == RT_CFG_APP_MODE_STILL);
    assert(rt_cfg_resolve_app_mode(99U, false, 0U) == RT_CFG_APP_MODE_BENCH);

    assert(rt_cfg_app_mode_needs_reboot(RT_CFG_APP_MODE_BENCH, RT_CFG_APP_MODE_VIDEO));
    assert(rt_cfg_app_mode_needs_reboot(RT_CFG_APP_MODE_VIDEO, RT_CFG_APP_MODE_BENCH));
    assert(!rt_cfg_app_mode_needs_reboot(RT_CFG_APP_MODE_VIDEO, RT_CFG_APP_MODE_VIDEO));
    assert(!rt_cfg_app_mode_needs_reboot(RT_CFG_APP_MODE_BENCH, 99U));

    c = rt_cfg_parse_line("mode");
    assert(c.type == RT_CFG_CMD_APP_MODE_SHOW);
    c = rt_cfg_parse_line("mode show");
    assert(c.type == RT_CFG_CMD_APP_MODE_SHOW);
    c = rt_cfg_parse_line("mode ?");
    assert(c.type == RT_CFG_CMD_APP_MODE_SHOW);
    c = rt_cfg_parse_line("MODE VIDEO");
    assert(c.type == RT_CFG_CMD_APP_MODE_SET && c.app_mode == RT_CFG_APP_MODE_VIDEO);
    c = rt_cfg_parse_line("mode still");
    assert(c.type == RT_CFG_CMD_APP_MODE_SET && c.app_mode == RT_CFG_APP_MODE_STILL);
    c = rt_cfg_parse_line("mode bench");
    assert(c.type == RT_CFG_CMD_APP_MODE_SET && c.app_mode == RT_CFG_APP_MODE_BENCH);
    c = rt_cfg_parse_line("mode reset");
    assert(c.type == RT_CFG_CMD_APP_MODE_CLR);
    c = rt_cfg_parse_line("mode default");
    assert(c.type == RT_CFG_CMD_APP_MODE_CLR);
    assert(rt_cfg_parse_line("mode invalid").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("mode video extra").type == RT_CFG_CMD_INVALID);

    /* OTA host console ping & fail-fast malformed OTA host line detector */
    assert(rt_cfg_parse_line("ota ping").type == RT_CFG_CMD_OTA_PING);
    assert(rt_cfg_parse_line("OTA PING").type == RT_CFG_CMD_OTA_PING);
    assert(rt_cfg_line_looks_like_ota_host("junk ota bpush 100 13 deadbeef"));
    assert(rt_cfg_line_looks_like_ota_host("OTA PUSH bad"));
    assert(rt_cfg_line_looks_like_ota_host("ota ping extra"));
    assert(!rt_cfg_line_looks_like_ota_host("chan 13"));
    assert(!rt_cfg_line_looks_like_ota_host("mode video"));
}

static void test_ota_proto(void) {
    /* 1. CRC-32 IEEE 802.3 known vector ("123456789" == 0xCBF43926) */
    const uint8_t vec[] = "123456789";
    assert(espnow_ota_crc32(vec, 9) == 0xCBF43926U);

    /* 2. BEGIN validation: valid, size overflow, chip mismatch, chunk count mismatch */
    uint8_t sha[32];
    memset(sha, 0x5A, sizeof(sha));
    espnow_ota_begin_pkt_t b = {
        .magic = ESPNOW_OTA_MAGIC,
        .msg_type = ESPNOW_OTA_MSG_BEGIN,
        .chip_id = 5, /* ESP32-C6 */
        .chunk_size = 1024,
        .image_size = 2500,
        .total_chunks = 3,
    };
    memcpy(b.sha256, sha, sizeof(sha));
    assert(espnow_ota_aligned_erase_size(0U) == 0U);
    assert(espnow_ota_aligned_erase_size(1U) == 4096U);
    assert(espnow_ota_aligned_erase_size(4096U) == 4096U);
    assert(espnow_ota_aligned_erase_size(786512U) == 790528U); /* 12*64KB + 1*4KB */
    assert(espnow_ota_aligned_erase_size(0xFFFFFFFFU) == 0U);

    assert(espnow_ota_validate_begin(&b, 0x1E0000U, 5) == ESPNOW_OTA_ERR_NONE);
    assert(espnow_ota_validate_begin(&b, 4096U, 5) == ESPNOW_OTA_ERR_NONE);
    assert(espnow_ota_validate_begin(&b, 2500U, 5) == ESPNOW_OTA_ERR_SIZE); /* < 4KB aligned erase */
    assert(espnow_ota_validate_begin(&b, 2000U, 5) == ESPNOW_OTA_ERR_SIZE);
    assert(espnow_ota_validate_begin(&b, 0x1E0000U, 3) == ESPNOW_OTA_ERR_CHIP);
    b.total_chunks = 2;
    assert(espnow_ota_validate_begin(&b, 0x1E0000U, 5) == ESPNOW_OTA_ERR_SIZE);

    /* 3. First-chunk ESP-IDF image header magic & chip check */
    uint8_t bad_hdr[16] = {0};
    bad_hdr[0] = 0x00;
    assert(espnow_ota_validate_first_chunk(bad_hdr, sizeof(bad_hdr), 5) == ESPNOW_OTA_ERR_APP_MAGIC);
    uint8_t good_hdr[16] = {0};
    good_hdr[0] = ESPNOW_OTA_APP_MAGIC;
    good_hdr[12] = 0x09; /* ESP32-S3 = 0x0009 at bytes 12..13 */
    good_hdr[13] = 0x00;
    assert(espnow_ota_validate_first_chunk(good_hdr, sizeof(good_hdr), 0x0009) == ESPNOW_OTA_ERR_NONE);
    assert(espnow_ota_validate_first_chunk(good_hdr, sizeof(good_hdr), 0x000D) == ESPNOW_OTA_ERR_CHIP);

    /* 4. Digest equality & hex parsing */
    uint8_t sha2[32];
    memcpy(sha2, sha, sizeof(sha));
    assert(espnow_ota_sha256_equal(sha, sha2));
    sha2[31] ^= 1U;
    assert(!espnow_ota_sha256_equal(sha, sha2));

    uint8_t parsed_sha[32];
    const char *hex64 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
    assert(espnow_ota_parse_sha256_hex(hex64, parsed_sha));
    assert(parsed_sha[0] == 0x01 && parsed_sha[7] == 0xef && parsed_sha[31] == 0xef);
    assert(!espnow_ota_parse_sha256_hex("short", parsed_sha));
    assert(!espnow_ota_parse_sha256_hex("zzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzz", parsed_sha));

    /* 5. Base64 decode */
    uint8_t b64_out[16];
    assert(espnow_ota_b64_decode("SGVsbG8=", b64_out, sizeof(b64_out)) == 5);
    assert(memcmp(b64_out, "Hello", 5) == 0);
    assert(espnow_ota_b64_decode("YWJj", b64_out, sizeof(b64_out)) == 3);
    assert(memcmp(b64_out, "abc", 3) == 0);
    assert(espnow_ota_b64_decode("bad!", b64_out, sizeof(b64_out)) == -1);
    assert(espnow_ota_b64_decode("SGVsbG8=", b64_out, 4) == -1);

    /* 6. Console parser: ota push / chunk / commit */
    rt_cfg_cmd_t oc = rt_cfg_parse_line("ota push 884224 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef");
    assert(oc.type == RT_CFG_CMD_OTA_PUSH && oc.ota_size == 884224 && oc.ota_chip_id == 9 && oc.ota_sha256[0] == 0x01);
    oc = rt_cfg_parse_line("ota chunk 42 SGVsbG8=");
    assert(oc.type == RT_CFG_CMD_OTA_CHUNK && oc.ota_seq == 42 && strcmp(oc.ota_b64, "SGVsbG8=") == 0);
    oc = rt_cfg_parse_line("ota commit");
    assert(oc.type == RT_CFG_CMD_OTA_COMMIT);
    assert(rt_cfg_parse_line("ota push 0 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("ota chunk abc SGVsbG8=").type == RT_CFG_CMD_INVALID);

    /* 7. OTA RX ring buffer: FIFO ordering, wrap-around, ring_free, full-queue rejection */
    espnow_ota_rx_ring_t ring;
    espnow_ota_rx_ring_init(&ring);
    assert(espnow_ota_rx_ring_free(&ring) == ESPNOW_OTA_RX_RING_DEPTH);
    uint8_t mac[6] = { 0x10, 0xbd, 0xa3, 0xa0, 0xc4, 0x48 };
    espnow_ota_rx_item_t out;
    assert(!espnow_ota_rx_ring_pop(&ring, &out));
    for (uint8_t i = 0; i < ESPNOW_OTA_RX_RING_DEPTH; i++) {
        uint8_t pkt[4] = { i, 0xAA, 0xBB, 0xCC };
        assert(espnow_ota_rx_ring_push(&ring, mac, pkt, sizeof(pkt)));
        assert(espnow_ota_rx_ring_free(&ring) == (uint16_t)(ESPNOW_OTA_RX_RING_DEPTH - (i + 1U)));
    }
    /* Pushing into full ring must fail and increment dropped without overwriting slot 0 */
    uint8_t extra[4] = { 0xFF, 0x11, 0x22, 0x33 };
    assert(!espnow_ota_rx_ring_push(&ring, mac, extra, sizeof(extra)));
    assert(ring.dropped == 1U && ring.count == ESPNOW_OTA_RX_RING_DEPTH);
    assert(espnow_ota_rx_ring_free(&ring) == 0U);
    /* Pop 2, push 2 to exercise wrap-around */
    assert(espnow_ota_rx_ring_pop(&ring, &out) && out.len == 4 && out.data[0] == 0);
    assert(espnow_ota_rx_ring_pop(&ring, &out) && out.len == 4 && out.data[0] == 1);
    assert(espnow_ota_rx_ring_free(&ring) == 2U);
    uint8_t pw0[4] = { 100, 1, 2, 3 };
    uint8_t pw1[4] = { 101, 1, 2, 3 };
    assert(espnow_ota_rx_ring_push(&ring, mac, pw0, sizeof(pw0)));
    assert(espnow_ota_rx_ring_push(&ring, mac, pw1, sizeof(pw1)));
    assert(espnow_ota_rx_ring_free(&ring) == 0U);
    for (uint8_t i = 2; i < ESPNOW_OTA_RX_RING_DEPTH; i++) {
        assert(espnow_ota_rx_ring_pop(&ring, &out) && out.data[0] == i);
    }
    assert(espnow_ota_rx_ring_pop(&ring, &out) && out.data[0] == 100);
    assert(espnow_ota_rx_ring_pop(&ring, &out) && out.data[0] == 101);
    assert(!espnow_ota_rx_ring_pop(&ring, &out) && ring.count == 0U);
    assert(espnow_ota_rx_ring_free(&ring) == ESPNOW_OTA_RX_RING_DEPTH);

    /* 8. Console parser: ota bpush (default window, explicit window, invalid args) */
    oc = rt_cfg_parse_line("ota bpush 786512 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef");
    assert(oc.type == RT_CFG_CMD_OTA_BPUSH && oc.ota_size == 786512 && oc.ota_chip_id == 9 &&
           oc.ota_window == 0 && oc.ota_sha256[0] == 0x01);
    oc = rt_cfg_parse_line("OTA BPUSH 786512 13 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef 12");
    assert(oc.type == RT_CFG_CMD_OTA_BPUSH && oc.ota_size == 786512 && oc.ota_chip_id == 13 &&
           oc.ota_window == 12);
    assert(rt_cfg_parse_line("ota bpush 0 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef 8").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("ota bpush 1000 9 badsha 8").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("ota bpush 1000 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef 300").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("ota bpush 1000 9 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef abc").type == RT_CFG_CMD_INVALID);

    /* 9. Sliding-window TX tracker: clamp, AIMD cwnd, cumulative ACK, SACK, rx_free, RTO/NACK */
    assert(ESPNOW_OTA_WIN_DEFAULT == 8U);
    assert(espnow_ota_clamp_window(0) == 8U);
    assert(espnow_ota_clamp_window(1) == 1U);
    assert(espnow_ota_clamp_window(8) == 8U);
    assert(espnow_ota_clamp_window(16) == 16U);
    assert(espnow_ota_clamp_window(99) == ESPNOW_OTA_WIN_MAX);

    espnow_ota_tx_win_t win;
    espnow_ota_tx_win_init(&win, 1440, 4); /* ceiling=4, cwnd clamped to min(4, 8)=4 */
    assert(win.chunk_size == 1440 && win.win_size == 4 && win.cwnd == 4);
    assert(espnow_ota_tx_win_in_flight(&win) == 0U && espnow_ota_tx_win_can_push(&win));
    assert(espnow_ota_tx_win_eff_window(&win) == 4U);

    uint8_t dummy[1440];
    memset(dummy, 0xA5, sizeof(dummy));
    uint32_t dcrc = espnow_ota_crc32(dummy, sizeof(dummy));

    /* Push 4 chunks (seq 0..3) at t = 1000..4000 us */
    for (uint32_t s = 0; s < 4; s++) {
        espnow_ota_tx_slot_t *sl = espnow_ota_tx_win_push(&win, s, dummy, 1440, dcrc, (int64_t)(s + 1U) * 1000LL);
        assert(sl != NULL && sl->seq == s && sl->offset == s * 1440U);
    }
    assert(espnow_ota_tx_win_in_flight(&win) == 4U && !espnow_ota_tx_win_can_push(&win));
    /* Full window rejects push; wrong seq rejects push */
    assert(espnow_ota_tx_win_push(&win, 4, dummy, 1440, dcrc, 5000LL) == NULL);

    /* Cumulative ACK for chunks 0 & 1 (next_offset = 2880) + SACK for chunk 3 (bit 0 = base+1 = seq 3) */
    uint32_t ret = espnow_ota_tx_win_on_ack(&win, 2880U, 0x0001U);
    assert(ret == 2U && win.base_seq == 2U && win.acked_bytes == 2880U);
    assert(espnow_ota_tx_win_in_flight(&win) == 2U && espnow_ota_tx_win_can_push(&win));
    assert(!win.slots[2 % ESPNOW_OTA_WIN_MAX].acked);
    assert(win.slots[3 % ESPNOW_OTA_WIN_MAX].acked);

    /* RTO selection: before RTO returns NULL; at RTO returns seq 2 (not SACKed seq 3) */
    assert(espnow_ota_tx_win_next_retry(&win, 100000LL, 250000LL, false, 15000LL) == NULL);
    espnow_ota_tx_slot_t *rslot = espnow_ota_tx_win_next_retry(&win, 260000LL, 250000LL, false, 15000LL);
    assert(rslot != NULL && rslot->seq == 2U);
    /* Force immediate (NACK) respects min_gap_us */
    rslot->last_tx_us = 260000LL;
    assert(espnow_ota_tx_win_next_retry(&win, 265000LL, 250000LL, true, 15000LL) == NULL);
    rslot = espnow_ota_tx_win_next_retry(&win, 280000LL, 250000LL, true, 15000LL);
    assert(rslot != NULL && rslot->seq == 2U);

    /* rx_free flow control: throttles effective window below win_size, never deadlocks at 0 */
    espnow_ota_tx_win_set_rx_free(&win, 2U);
    assert(espnow_ota_tx_win_eff_window(&win) == 2U);
    assert(!espnow_ota_tx_win_can_push(&win)); /* 2 in flight, eff_window == 2 */
    espnow_ota_tx_win_set_rx_free(&win, 0U);
    assert(espnow_ota_tx_win_eff_window(&win) == 1U);
    assert(!espnow_ota_tx_win_can_push(&win)); /* 2 in flight, eff_window == 1 */
    /* Retire remaining 2 chunks -> 0 in flight, even with rx_free==0 allows 1 probe */
    ret = espnow_ota_tx_win_on_ack(&win, 5760U, 0U);
    assert(ret == 2U && win.base_seq == 4U && espnow_ota_tx_win_in_flight(&win) == 0U);
    assert(espnow_ota_tx_win_can_push(&win));
    espnow_ota_tx_win_set_rx_free(&win, ESPNOW_OTA_RX_RING_DEPTH);
    assert(espnow_ota_tx_win_eff_window(&win) == 4U);
    /* Wrong seq (skipping seq 4) rejected */
    assert(espnow_ota_tx_win_push(&win, 5, dummy, 512, dcrc, 300000LL) == NULL);
    assert(espnow_ota_tx_win_push(&win, 4, dummy, 512, dcrc, 300000LL) != NULL);

    /* 10. AIMD growth (+1 per 2*cwnd at/above ssthresh, +1 per cwnd in slow-start) & multiplicative decrease */
    espnow_ota_tx_win_t aw;
    espnow_ota_tx_win_init(&aw, 1440, 12);
    assert(aw.cwnd == 8U && aw.ssthresh == 12U);
    uint32_t seq = 0U;
    uint32_t off = 0U;
    for (int i = 0; i < 8; i++) {
        assert(espnow_ota_tx_win_push(&aw, seq, dummy, 1440, dcrc, (int64_t)(seq + 1U) * 1000LL) != NULL);
        seq++;
        off += 1440U;
        assert(espnow_ota_tx_win_on_ack(&aw, off, 0U) == 1U);
    }
    assert(aw.cwnd == 9U); /* Slow-start grew 8 -> 9 after 8 (1*8) clean chunks */

    /* Push 4 chunks (seq 8..11), trigger loss -> cwnd halves 9 -> 4 once, second loss in same epoch ignored */
    for (int i = 0; i < 4; i++) {
        assert(espnow_ota_tx_win_push(&aw, seq, dummy, 1440, dcrc, 100000LL + i * 1000LL) != NULL);
        seq++;
    }
    espnow_ota_tx_win_on_loss(&aw, 120000LL);
    assert(aw.cwnd == 4U && aw.ssthresh == 4U && aw.loss_recover_seq == 12U);
    espnow_ota_tx_win_on_loss(&aw, 121000LL); /* Same recovery epoch: must NOT halve again */
    assert(aw.cwnd == 4U);
    /* Post-loss slot 8 is immediately eligible for fast retransmit after min_gap_us (not 250ms RTO) */
    espnow_ota_tx_slot_t *fr = espnow_ota_tx_win_next_retry(&aw, 125000LL, 250000LL, false, 15000LL);
    assert(fr != NULL && fr->seq == 8U);
    /* Retiring all 4 exits recovery; 8 (2*4, congestion avoidance) clean chunks then grow cwnd 4 -> 5 */
    assert(espnow_ota_tx_win_on_ack(&aw, off + 4U * 1440U, 0U) == 4U);
    off += 4U * 1440U;
    assert(aw.base_seq == 12U && aw.cwnd == 4U);
    for (int i = 0; i < 8; i++) {
        assert(espnow_ota_tx_win_push(&aw, seq, dummy, 1440, dcrc, 200000LL + i * 1000LL) != NULL);
        seq++;
        off += 1440U;
        assert(espnow_ota_tx_win_on_ack(&aw, off, 0U) == 1U);
    }
    assert(aw.cwnd == 5U);

    /* 9. Control handshake (BEGIN / COMMIT) retry cadence, dirty-erase deferral & fallback:
     *    - BEGIN retries every 600 ms across a 15 s erase budget -> >=6 attempts land inside
     *      the 4 s RX link watchdog even if attempt #1 drops (fixes BEGIN_0x107 timeout race).
     *    - Fallback threshold ESPNOW_OTA_BEGIN_FALLBACK_AT (5) triggers at 3.0 s (>2.8 s dirty
     *      flash erase on legacy peers, still <4.0 s RX watchdog so 6 Mbps lands at 3.0 s & 3.6 s).
     *    - Pre-erase progress ACK calls espnow_ota_ctrl_retry_defer(): suppresses 6 Mbps downgrade
     *      and defers retransmissions by 4 s while peer erases flash. */
    {
        espnow_ota_ctrl_retry_t cr;
        int64_t t0 = 1000000LL;
        espnow_ota_ctrl_retry_init(&cr, t0, ESPNOW_OTA_BEGIN_RETRY_US, ESPNOW_OTA_BEGIN_TIMEOUT_US);
        assert(!espnow_ota_ctrl_retry_expired(&cr, t0));
        assert(espnow_ota_ctrl_retry_should_tx(&cr, t0));
        assert(!espnow_ota_ctrl_retry_should_fallback(&cr, ESPNOW_OTA_BEGIN_FALLBACK_AT));
        assert(espnow_ota_ctrl_retry_wait_ms(&cr, t0) == 0U);

        /* Attempt 0 sent at t0 -> next retry in 600 ms */
        espnow_ota_ctrl_retry_mark_tx(&cr, t0);
        assert(cr.attempts == 1U);
        assert(!espnow_ota_ctrl_retry_should_tx(&cr, t0 + 599999LL));
        assert(espnow_ota_ctrl_retry_wait_ms(&cr, t0 + 200000LL) == 400U);
        assert(espnow_ota_ctrl_retry_should_tx(&cr, t0 + 600000LL));

        /* Unanswered peer: >=6 attempts inside 4 s watchdog; 6 Mbps fallback triggers at 3.0 s (attempt 5) */
        int64_t t = t0 + ESPNOW_OTA_BEGIN_RETRY_US;
        int64_t fallback_at_us = -1LL;
        while (t < t0 + 4000000LL) {
            if (espnow_ota_ctrl_retry_should_tx(&cr, t)) {
                if (fallback_at_us < 0LL &&
                    espnow_ota_ctrl_retry_should_fallback(&cr, ESPNOW_OTA_BEGIN_FALLBACK_AT)) {
                    fallback_at_us = t - t0;
                }
                espnow_ota_ctrl_retry_mark_tx(&cr, t);
            }
            t += 100000LL;
        }
        assert(cr.attempts >= 6U);
        assert(fallback_at_us == 3000000LL); /* 3.0 s: avoids downgrading during 2.4-2.8 s dirty erase */

        /* Pre-erase progress ACK suppresses 6 Mbps fallback and defers retries by 4 s */
        espnow_ota_ctrl_retry_t er;
        espnow_ota_ctrl_retry_init(&er, t0, ESPNOW_OTA_BEGIN_RETRY_US, ESPNOW_OTA_BEGIN_TIMEOUT_US);
        espnow_ota_ctrl_retry_mark_tx(&er, t0);
        espnow_ota_ctrl_retry_defer(&er, t0 + 20000LL, ESPNOW_OTA_BEGIN_ERASE_DEFER_US);
        assert(er.fallback_suppressed);
        assert(!espnow_ota_ctrl_retry_should_tx(&er, t0 + 2500000LL));
        assert(espnow_ota_ctrl_retry_should_tx(&er, t0 + 4020000LL));
        er.attempts = 10U;
        assert(!espnow_ota_ctrl_retry_should_fallback(&er, ESPNOW_OTA_BEGIN_FALLBACK_AT));

        /* Near end of 15 s total budget: wait_ms clamps to remaining total budget (not full 600 ms) */
        espnow_ota_ctrl_retry_mark_tx(&cr, t0 + 14800000LL);
        assert(!espnow_ota_ctrl_retry_expired(&cr, t0 + 14850000LL));
        assert(espnow_ota_ctrl_retry_wait_ms(&cr, t0 + 14850000LL) == 150U);

        /* At/past 15 s total budget: expired, no more transmits, wait_ms == 0 */
        assert(espnow_ota_ctrl_retry_expired(&cr, t0 + ESPNOW_OTA_BEGIN_TIMEOUT_US));
        assert(!espnow_ota_ctrl_retry_should_tx(&cr, t0 + ESPNOW_OTA_BEGIN_TIMEOUT_US));
        assert(espnow_ota_ctrl_retry_wait_ms(&cr, t0 + ESPNOW_OTA_BEGIN_TIMEOUT_US) == 0U);
    }
}

static void test_remote_cfg(void) {
    /* 1. CRC-32 IEEE 802.3 known vector */
    const uint8_t vec[] = "123456789";
    assert(remote_cfg_crc32(vec, 9) == 0xCBF43926U);

    /* 2. Request encode/decode round-trip for all valid ops */
    uint8_t buf[64];
    remote_cfg_req_t req;
    size_t n = remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_CHAN, 6, 42);
    assert(n == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, n, &req));
    assert(req.magic == REMOTE_CFG_MAGIC && req.version == REMOTE_CFG_VERSION &&
           req.msg_type == REMOTE_CFG_MSG_REQ && req.op == REMOTE_CFG_OP_SET_CHAN &&
           req.arg0 == 6 && req.seq == 42);

    /* Auto channel (0), role tx/rx, show, reboot */
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_CHAN, 0, 1) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.arg0 == 0);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_ROLE, 1, 2) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SET_ROLE && req.arg0 == 1);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SHOW, 0, 3) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SHOW);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_REBOOT, 0, 4) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_REBOOT);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_SLEEP, 60, 5) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_SLEEP && req.arg0 == 60 && req.seq == 5);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_SLEEP, 3600, 6) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_SLEEP && req.arg0 == 3600);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_SLEEP, 0, 7) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_SLEEP && req.arg0 == 0);

    /* 3. Request validation rejects invalid ops/args, bad CRC, bad magic, bad version, short buf */
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_CHAN, 14, 5) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_ROLE, 2, 5) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_SLEEP, 9, 5) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_SLEEP, 3601, 5) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SHOW, 1, 5) == 0U);
    assert(remote_cfg_encode_req(buf, 4, REMOTE_CFG_OP_SHOW, 0, 5) == 0U);

    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_CHAN, 13, 99) == sizeof(remote_cfg_req_t));
    assert(!remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t) - 1U, &req));
    buf[7] ^= 0x01U; /* corrupt arg0 -> CRC mismatch */
    assert(!remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req));
    buf[7] ^= 0x01U;
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req));
    buf[0] ^= 0xFFU; /* bad magic */
    assert(!remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req));

    /* 4. ACK encode/decode round-trip + CRC check */
    remote_cfg_ack_t ack_in, ack_out;
    memset(&ack_in, 0, sizeof(ack_in));
    ack_in.op = REMOTE_CFG_OP_SHOW;
    ack_in.status = REMOTE_CFG_STATUS_OK;
    ack_in.seq = 42;
    ack_in.active_ch = 13;
    ack_in.next_fixed_ch = 6;
    ack_in.active_role = 0;
    ack_in.next_role = 1;
    uint8_t pmac[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    memcpy(ack_in.peer_mac, pmac, 6);
    ack_in.will_reboot = 1;
    ack_in.flags = REMOTE_CFG_FLAG_CH_NVS | REMOTE_CFG_FLAG_PEER_SET | REMOTE_CFG_FLAG_SLEEP_NVS;
    ack_in.uptime_ms = 123456U;
    ack_in.sleep_timeout_s = 600U;
    n = remote_cfg_encode_ack(buf, sizeof(buf), &ack_in);
    assert(n == sizeof(remote_cfg_ack_t));
    assert(remote_cfg_decode_ack(buf, n, &ack_out));
    assert(ack_out.op == REMOTE_CFG_OP_SHOW && ack_out.status == REMOTE_CFG_STATUS_OK &&
           ack_out.seq == 42 && ack_out.active_ch == 13 && ack_out.next_fixed_ch == 6 &&
           ack_out.active_role == 0 && ack_out.next_role == 1 && ack_out.will_reboot == 1 &&
           ack_out.uptime_ms == 123456U && ack_out.sleep_timeout_s == 600U &&
           (ack_out.flags & REMOTE_CFG_FLAG_SLEEP_NVS) != 0 &&
           memcmp(ack_out.peer_mac, pmac, 6) == 0);
    buf[20] ^= 0x80U; /* corrupt payload -> CRC fail */
    assert(!remote_cfg_decode_ack(buf, n, &ack_out));

    /* 5. Peer-MAC access control check */
    uint8_t other[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x61 };
    uint8_t zero[6]  = { 0, 0, 0, 0, 0, 0 };
    uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    assert(remote_cfg_peer_mac_allowed(pmac, pmac, true));
    assert(!remote_cfg_peer_mac_allowed(other, pmac, true));
    assert(!remote_cfg_peer_mac_allowed(pmac, pmac, false));
    assert(!remote_cfg_peer_mac_allowed(zero, zero, true));
    assert(!remote_cfg_peer_mac_allowed(bcast, bcast, true));

    /* 5b. Placeholder Kconfig peer MAC & Bench RX linked-peer fallback resolution */
    uint8_t placeholder[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
    uint8_t resolved[6]    = { 0 };
    assert(remote_cfg_is_placeholder_mac(placeholder));
    assert(!remote_cfg_is_placeholder_mac(pmac));
    assert(!remote_cfg_is_placeholder_mac(NULL));
    /* Placeholder from Kconfig (not NVS) falls back to active linked peer */
    assert(remote_cfg_resolve_rx_peer(placeholder, true, false, pmac, true, resolved));
    assert(memcmp(resolved, pmac, 6) == 0);
    /* Placeholder from Kconfig when unlinked -> rejected (no peer) */
    assert(!remote_cfg_resolve_rx_peer(placeholder, true, false, pmac, false, resolved));
    /* Explicit NVS peer (even if matching placeholder) is enforced over linked peer */
    assert(remote_cfg_resolve_rx_peer(placeholder, true, true, pmac, true, resolved));
    assert(memcmp(resolved, placeholder, 6) == 0);
    /* Explicit non-placeholder Kconfig peer is enforced over linked peer */
    assert(remote_cfg_resolve_rx_peer(other, true, false, pmac, true, resolved));
    assert(memcmp(resolved, other, 6) == 0);
    /* Unconfigured peer falls back to linked peer; invalid linked MACs rejected */
    assert(remote_cfg_resolve_rx_peer(zero, false, false, pmac, true, resolved));
    assert(memcmp(resolved, pmac, 6) == 0);
    assert(!remote_cfg_resolve_rx_peer(zero, false, false, zero, true, resolved));
    assert(!remote_cfg_resolve_rx_peer(zero, false, false, bcast, true, resolved));

    /* 5c. Extended RX peer resolver (NVS bonded last_peer fallback) & Ch 11 rendezvous fallback */
    uint8_t bonded[6] = { 0x24, 0xEC, 0x4A, 0x01, 0x02, 0x03 };
    /* Placeholder Kconfig + unlinked -> falls back to bonded last_peer (cross-mode / post-OTA) */
    assert(remote_cfg_resolve_rx_peer_ex(placeholder, true, false, zero, false, bonded, true, resolved));
    assert(memcmp(resolved, bonded, 6) == 0);
    /* Live linked peer takes priority over bonded last_peer */
    assert(remote_cfg_resolve_rx_peer_ex(placeholder, true, false, pmac, true, bonded, true, resolved));
    assert(memcmp(resolved, pmac, 6) == 0);
    /* Explicit NVS peer takes priority over both linked and bonded */
    assert(remote_cfg_resolve_rx_peer_ex(other, true, true, pmac, true, bonded, true, resolved));
    assert(memcmp(resolved, other, 6) == 0);
    /* Placeholder/zero/bcast bonded MAC rejected */
    assert(!remote_cfg_resolve_rx_peer_ex(placeholder, true, false, zero, false, placeholder, true, resolved));
    assert(!remote_cfg_resolve_rx_peer_ex(placeholder, true, false, zero, false, zero, true, resolved));
    assert(!remote_cfg_resolve_rx_peer_ex(placeholder, true, false, zero, false, bcast, true, resolved));
    /* Rendezvous Ch 11 fallback decision */
    assert(remote_cfg_should_try_rendezvous(13U, 11U, false));
    assert(!remote_cfg_should_try_rendezvous(11U, 11U, false));
    assert(!remote_cfg_should_try_rendezvous(13U, 11U, true));
    assert(!remote_cfg_should_try_rendezvous(13U, 0U, false));

    /* 6. Console parser: remote show / chan / role / reboot */
    rt_cfg_cmd_t rc = rt_cfg_parse_line("remote show");
    assert(rc.type == RT_CFG_CMD_REMOTE_SHOW);
    rc = rt_cfg_parse_line("remote");
    assert(rc.type == RT_CFG_CMD_REMOTE_SHOW);
    rc = rt_cfg_parse_line("REMOTE CHAN 6");
    assert(rc.type == RT_CFG_CMD_REMOTE_CHAN && rc.channel == 6);
    rc = rt_cfg_parse_line("remote chan auto");
    assert(rc.type == RT_CFG_CMD_REMOTE_CHAN && rc.channel == 0);
    rc = rt_cfg_parse_line("remote chan 0");
    assert(rc.type == RT_CFG_CMD_REMOTE_CHAN && rc.channel == 0);
    rc = rt_cfg_parse_line("remote role tx");
    assert(rc.type == RT_CFG_CMD_REMOTE_ROLE && rc.role == RT_CFG_ROLE_TX);
    rc = rt_cfg_parse_line("remote role rx");
    assert(rc.type == RT_CFG_CMD_REMOTE_ROLE && rc.role == RT_CFG_ROLE_RX);
    rc = rt_cfg_parse_line("remote reboot");
    assert(rc.type == RT_CFG_CMD_REMOTE_REBOOT);
    rc = rt_cfg_parse_line("remote sleep 60");
    assert(rc.type == RT_CFG_CMD_REMOTE_SLEEP && rc.sleep_sec == 60U);
    rc = rt_cfg_parse_line("REMOTE SLEEP OFF");
    assert(rc.type == RT_CFG_CMD_REMOTE_SLEEP && rc.sleep_sec == 0U);
    rc = rt_cfg_parse_line("remote sleep 0");
    assert(rc.type == RT_CFG_CMD_REMOTE_SLEEP && rc.sleep_sec == 0U);
    rc = rt_cfg_parse_line("remote sleep 3600");
    assert(rc.type == RT_CFG_CMD_REMOTE_SLEEP && rc.sleep_sec == 3600U);
    assert(rt_cfg_parse_line("remote sleep 5").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote sleep 3601").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote sleep").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote chan 14").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote chan").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote role ap").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("remote foo").type == RT_CFG_CMD_INVALID);

    /* 7. Video TX local & remote config commands (res / q / fb) + ACK packing */
    assert(rt_cfg_parse_line("vid").type == RT_CFG_CMD_VID_SHOW);
    assert(rt_cfg_parse_line("vid show").type == RT_CFG_CMD_VID_SHOW);
    assert(rt_cfg_parse_line("vid reset").type == RT_CFG_CMD_VID_CLR_ALL);
    rc = rt_cfg_parse_line("res 1080p");
    assert(rc.type == RT_CFG_CMD_VID_RES_SET && rc.vid_res == RT_CFG_VID_RES_1080P);
    rc = rt_cfg_parse_line("res 720p");
    assert(rc.type == RT_CFG_CMD_VID_RES_SET && rc.vid_res == RT_CFG_VID_RES_720P);
    rc = rt_cfg_parse_line("res vga");
    assert(rc.type == RT_CFG_CMD_VID_RES_SET && rc.vid_res == RT_CFG_VID_RES_VGA);
    assert(rt_cfg_parse_line("res reset").type == RT_CFG_CMD_VID_RES_CLR);
    assert(rt_cfg_parse_line("res 4k").type == RT_CFG_CMD_INVALID);
    rc = rt_cfg_parse_line("q 20");
    assert(rc.type == RT_CFG_CMD_VID_Q_SET && rc.vid_q == 20U);
    rc = rt_cfg_parse_line("quality 63");
    assert(rc.type == RT_CFG_CMD_VID_Q_SET && rc.vid_q == 63U);
    assert(rt_cfg_parse_line("q 3").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("q 64").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("q reset").type == RT_CFG_CMD_VID_Q_CLR);
    rc = rt_cfg_parse_line("fb 6");
    assert(rc.type == RT_CFG_CMD_VID_FB_SET && rc.vid_fb == 6U);
    rc = rt_cfg_parse_line("fb_count 1");
    assert(rc.type == RT_CFG_CMD_VID_FB_SET && rc.vid_fb == 1U);
    assert(rt_cfg_parse_line("fb 0").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("fb 7").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("fb reset").type == RT_CFG_CMD_VID_FB_CLR);

    rc = rt_cfg_parse_line("remote res 1080p");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_RES && rc.vid_res == RT_CFG_VID_RES_1080P);
    rc = rt_cfg_parse_line("remote res reset");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_RES && rc.vid_res == RT_CFG_VID_RES_RESET);
    rc = rt_cfg_parse_line("remote q 32");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_Q && rc.vid_q == 32U);
    rc = rt_cfg_parse_line("remote q default");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_Q && rc.vid_q == 0U);
    rc = rt_cfg_parse_line("remote fb 4");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_FB && rc.vid_fb == 4U);
    rc = rt_cfg_parse_line("remote fb reset");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_FB && rc.vid_fb == 0U);

    assert(rt_cfg_resolve_vid_res(RT_CFG_VID_RES_720P, true, RT_CFG_VID_RES_1080P) == RT_CFG_VID_RES_1080P);
    assert(rt_cfg_resolve_vid_res(RT_CFG_VID_RES_720P, true, 99U) == RT_CFG_VID_RES_720P);
    assert(rt_cfg_resolve_vid_q(45U, true, 18U) == 18U);
    assert(rt_cfg_resolve_vid_q(45U, true, 2U) == 45U);
    assert(rt_cfg_resolve_vid_fb(6U, true, 3U) == 3U);
    assert(rt_cfg_resolve_vid_fb(6U, true, 9U) == 6U);

    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_RES, 2, 10) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SET_VID_RES && req.arg0 == 2);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_RES, REMOTE_CFG_VID_RESET_ARG, 11) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_RES, 3, 12) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_Q, 25, 13) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_Q, 3, 14) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FB, 6, 15) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FB, 7, 16) == 0U);
    uint16_t packed = remote_cfg_pack_vid(RT_CFG_VID_RES_1080P, 28U, 4U);
    uint8_t ur = 0U, uq = 0U, ufb = 0U;
    assert(remote_cfg_unpack_vid(packed, &ur, &uq, &ufb) && ur == RT_CFG_VID_RES_1080P && uq == 28U && ufb == 4U);
    assert(!remote_cfg_unpack_vid(0U, &ur, &uq, &ufb));

    /* 8. Video TX local & remote FPS command + ACK FPS packing */
    assert(rt_cfg_parse_line("fps").type == RT_CFG_CMD_VID_SHOW);
    rc = rt_cfg_parse_line("fps 30");
    assert(rc.type == RT_CFG_CMD_VID_FPS_SET && rc.vid_fps == 30U);
    rc = rt_cfg_parse_line("fps auto");
    assert(rc.type == RT_CFG_CMD_VID_FPS_SET && rc.vid_fps == 0U);
    rc = rt_cfg_parse_line("fps 0");
    assert(rc.type == RT_CFG_CMD_VID_FPS_SET && rc.vid_fps == 0U);
    assert(rt_cfg_parse_line("fps reset").type == RT_CFG_CMD_VID_FPS_CLR);
    assert(rt_cfg_parse_line("fps 4").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("fps 61").type == RT_CFG_CMD_INVALID);
    rc = rt_cfg_parse_line("remote fps 20");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_FPS && rc.vid_fps == 20U);
    rc = rt_cfg_parse_line("remote fps auto");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_FPS && rc.vid_fps == 0U);
    rc = rt_cfg_parse_line("remote fps reset");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_FPS && rc.vid_fps == RT_CFG_VID_FPS_RESET);
    assert(rt_cfg_parse_line("remote fps 3").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_resolve_vid_fps(0U, true, 25U) == 25U);
    assert(rt_cfg_resolve_vid_fps(0U, true, 2U) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FPS, 30, 17) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SET_VID_FPS && req.arg0 == 30);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FPS, 0, 18) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FPS, REMOTE_CFG_VID_RESET_ARG, 19) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FPS, 4, 20) == 0U);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_FPS, 61, 21) == 0U);
    remote_cfg_ack_t fack;
    memset(&fack, 0, sizeof(fack));
    fack.vid_cfg_packed = remote_cfg_pack_vid(RT_CFG_VID_RES_720P, 45U, 6U);
    remote_cfg_ack_set_vid_fps(&fack, 30U);
    uint8_t ufps = 0U;
    assert(remote_cfg_unpack_vid(fack.vid_cfg_packed, &ur, &uq, &ufb) && ur == RT_CFG_VID_RES_720P && uq == 45U && ufb == 6U);
    assert(remote_cfg_ack_get_vid_fps(&fack, &ufps) && ufps == 30U);

    /* Remote TX stop/start (pause/resume) */
    rc = rt_cfg_parse_line("remote stop");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_STOP);
    rc = rt_cfg_parse_line("remote pause");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_STOP);
    rc = rt_cfg_parse_line("remote tx stop");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_STOP);
    rc = rt_cfg_parse_line("remote start");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_START);
    rc = rt_cfg_parse_line("remote resume");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_START);
    rc = rt_cfg_parse_line("remote tx start");
    assert(rc.type == RT_CFG_CMD_REMOTE_TX_START);
    rc = rt_cfg_parse_line("remote tx bogus");
    assert(rc.type == RT_CFG_CMD_INVALID);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_TX_RUN, 0, 22) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SET_TX_RUN && req.arg0 == 0);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_TX_RUN, 1, 23) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) && req.op == REMOTE_CFG_OP_SET_TX_RUN && req.arg0 == 1);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_TX_RUN, 2, 24) == 0U);
    assert(strcmp(remote_cfg_op_name(REMOTE_CFG_OP_SET_TX_RUN), "tx") == 0);
    fack.vid_cfg_packed |= 0x1000U;
    assert(remote_cfg_unpack_vid(fack.vid_cfg_packed, &ur, &uq, &ufb) && ur == RT_CFG_VID_RES_720P && uq == 45U && ufb == 6U);
    assert(remote_cfg_ack_get_vid_fps(&fack, &ufps) && ufps == 30U);

    /* 8. Remote unified app-mode switching (bench / video / still / reset) + v2 HMAC auth */
    rc = rt_cfg_parse_line("remote mode video");
    assert(rc.type == RT_CFG_CMD_REMOTE_APP_MODE && rc.app_mode == RT_CFG_APP_MODE_VIDEO);
    rc = rt_cfg_parse_line("remote mode still");
    assert(rc.type == RT_CFG_CMD_REMOTE_APP_MODE && rc.app_mode == RT_CFG_APP_MODE_STILL);
    rc = rt_cfg_parse_line("remote mode bench");
    assert(rc.type == RT_CFG_CMD_REMOTE_APP_MODE && rc.app_mode == RT_CFG_APP_MODE_BENCH);
    rc = rt_cfg_parse_line("remote mode reset");
    assert(rc.type == RT_CFG_CMD_REMOTE_APP_MODE && rc.app_mode == RT_CFG_APP_MODE_RESET);
    rc = rt_cfg_parse_line("remote mode bogus");
    assert(rc.type == RT_CFG_CMD_INVALID);

    rc = rt_cfg_parse_line("remote moq on");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_MOQ && rc.vid_moq == 1U);
    rc = rt_cfg_parse_line("remote moq off");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_MOQ && rc.vid_moq == 0U);
    rc = rt_cfg_parse_line("remote moq reset");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_MOQ && rc.vid_moq == 0xFFU);
    rc = rt_cfg_parse_line("remote moq default");
    assert(rc.type == RT_CFG_CMD_REMOTE_VID_MOQ && rc.vid_moq == 0xFFU);
    rc = rt_cfg_parse_line("remote moq bogus");
    assert(rc.type == RT_CFG_CMD_INVALID);

    assert(strcmp(remote_cfg_op_name(REMOTE_CFG_OP_SET_VID_MOQ), "moq") == 0);
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_VID_MOQ, 0U));
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_VID_MOQ, 1U));
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_VID_MOQ, REMOTE_CFG_VID_RESET_ARG));
    assert(!remote_cfg_op_valid(REMOTE_CFG_OP_SET_VID_MOQ, 2U));
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_VID_MOQ, 1U, 29) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_VID_MOQ && req.arg0 == 1U && req.seq == 29);

    assert(strcmp(remote_cfg_op_name(REMOTE_CFG_OP_SET_APP_MODE), "mode") == 0);
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_APP_MODE, RT_CFG_APP_MODE_BENCH));
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_APP_MODE, RT_CFG_APP_MODE_VIDEO));
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_APP_MODE, RT_CFG_APP_MODE_STILL));
    assert(remote_cfg_op_valid(REMOTE_CFG_OP_SET_APP_MODE, REMOTE_CFG_VID_RESET_ARG));
    assert(!remote_cfg_op_valid(REMOTE_CFG_OP_SET_APP_MODE, 3U));

    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_APP_MODE, RT_CFG_APP_MODE_VIDEO, 25) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_APP_MODE && req.arg0 == RT_CFG_APP_MODE_VIDEO && req.seq == 25);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_APP_MODE, REMOTE_CFG_VID_RESET_ARG, 26) == sizeof(remote_cfg_req_t));
    assert(remote_cfg_decode_req(buf, sizeof(remote_cfg_req_t), &req) &&
           req.op == REMOTE_CFG_OP_SET_APP_MODE && req.arg0 == REMOTE_CFG_VID_RESET_ARG);
    assert(remote_cfg_encode_req(buf, sizeof(buf), REMOTE_CFG_OP_SET_APP_MODE, 3U, 27) == 0U);

    uint8_t auth_buf[sizeof(remote_cfg_auth_req_t)];
    mega_auth_state_t ma;
    mega_auth_init(&ma);
    uint8_t psk[MEGA_AUTH_PSK_LEN];
    for (size_t i = 0; i < sizeof(psk); i++) psk[i] = (uint8_t)(0xA5U ^ i);
    mega_auth_set_psk(&ma, psk, true);
    size_t alen = remote_cfg_encode_auth_req(auth_buf, sizeof(auth_buf),
                                             REMOTE_CFG_OP_SET_APP_MODE, RT_CFG_APP_MODE_STILL, 28,
                                             1001ULL, psk);
    assert(alen == sizeof(remote_cfg_auth_req_t));
    uint64_t got_nonce = 0ULL;
    assert(remote_cfg_decode_req_ex(auth_buf, alen, &ma, &req, &got_nonce));
    assert(req.op == REMOTE_CFG_OP_SET_APP_MODE && req.arg0 == RT_CFG_APP_MODE_STILL && got_nonce == 1001ULL);
}

static void test_idle_sleep(void) {
    /* 1. Timeout validation & NVS/Kconfig resolution */
    assert(idle_sleep_timeout_valid(0U));
    assert(!idle_sleep_timeout_valid(1U));
    assert(!idle_sleep_timeout_valid(9U));
    assert(idle_sleep_timeout_valid(10U));
    assert(idle_sleep_timeout_valid(60U));
    assert(idle_sleep_timeout_valid(3600U));
    assert(!idle_sleep_timeout_valid(3601U));

    assert(idle_sleep_resolve_timeout(0, false, 0) == 0U);
    assert(idle_sleep_resolve_timeout(0, true, 120) == 120U);
    assert(idle_sleep_resolve_timeout(60, true, 0) == 0U);      /* explicit NVS off overrides default */
    assert(idle_sleep_resolve_timeout(60, true, 5) == 60U);     /* invalid NVS falls back to default */

    /* 2. Console parser: sleep show / off / <sec> / reset / invalid */
    rt_cfg_cmd_t sc = rt_cfg_parse_line("sleep");
    assert(sc.type == RT_CFG_CMD_SLEEP_SHOW);
    sc = rt_cfg_parse_line("sleep show");
    assert(sc.type == RT_CFG_CMD_SLEEP_SHOW);
    sc = rt_cfg_parse_line("SLEEP OFF");
    assert(sc.type == RT_CFG_CMD_SLEEP_SET && sc.sleep_sec == 0U);
    sc = rt_cfg_parse_line("sleep 0");
    assert(sc.type == RT_CFG_CMD_SLEEP_SET && sc.sleep_sec == 0U);
    sc = rt_cfg_parse_line("sleep 60");
    assert(sc.type == RT_CFG_CMD_SLEEP_SET && sc.sleep_sec == 60U);
    sc = rt_cfg_parse_line("sleep reset");
    assert(sc.type == RT_CFG_CMD_SLEEP_CLR);
    sc = rt_cfg_parse_line("sleep usb on");
    assert(sc.type == RT_CFG_CMD_SLEEP_USB && sc.sleep_usb_inhibit == true);
    sc = rt_cfg_parse_line("SLEEP USB OFF");
    assert(sc.type == RT_CFG_CMD_SLEEP_USB && sc.sleep_usb_inhibit == false);
    assert(rt_cfg_parse_line("sleep usb maybe").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("sleep usb").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("sleep 5").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("sleep 9999").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("sleep abc").type == RT_CFG_CMD_INVALID);
    assert(rt_cfg_parse_line("sleep 60 extra").type == RT_CFG_CMD_INVALID);

    /* 3. Disabled state never sleeps (default usb_inhibit = false) */
    assert(IDLE_SLEEP_USB_INHIBIT_DEFAULT == false);
    idle_sleep_cfg_t cfg = {
        .timeout_s = 0, .listen_s = IDLE_SLEEP_LISTEN_WINDOW_S,
        .usb_listen_s = IDLE_SLEEP_USB_LISTEN_WINDOW_S,
        .sleep_s = 15, .console_grace_s = 60,
        .inhibit_on_usb = IDLE_SLEEP_USB_INHIBIT_DEFAULT
    };
    idle_sleep_state_t st;
    idle_sleep_eval_t ev;
    idle_sleep_init(&st, &cfg, false, 0);
    idle_sleep_inputs_t in = {
        .now_us = 100000000LL, .link_active = false, .ota_active = false,
        .remote_active = false, .usb_connected = false, .last_console_us = -1
    };
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_DISABLED);

    /* 4. Normal boot with timeout=30s: waits 30s, then enters deep sleep for 15s */
    cfg.timeout_s = 30;
    idle_sleep_init(&st, &cfg, false, 1000000LL);
    in.now_us = 20000000LL; /* 19s elapsed */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_TIMEOUT && ev.remaining_s == 11U);
    in.now_us = 31000000LL; /* 30s elapsed */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP && ev.reason == IDLE_SLEEP_REASON_IDLE_EXPIRED && ev.sleep_s == 15U);

    /* 5. Timer wake: RF-only uses listen_s (12s); reset_window shifts baseline after scan without leaving listen_window */
    assert(IDLE_SLEEP_LISTEN_WINDOW_S == 12U);
    idle_sleep_init(&st, &cfg, true, 0LL);
    idle_sleep_reset_window(&st, 2000000LL); /* e.g. 2s scan finished -> full 12s listen starts at t=2s */
    assert(st.in_listen_window);
    in.usb_connected = false;
    in.now_us = 4000000LL; /* 2s into listen window */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW && ev.remaining_s == 10U);
    in.now_us = 14000000LL; /* 12s after reset_window -> RF-only sleeps */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP && ev.sleep_s == 15U);

    /* 5b. Timer wake with delayed USB enumeration (inhibit_on_usb=false):
     *     Starts usb_connected=false, enumerates at t=4s -> latches usb_seen_in_window (20s),
     *     stays awake even if usb_connected glitches false at t=14s, and sleeps at t=20s to cool down. */
    assert(IDLE_SLEEP_USB_LISTEN_WINDOW_S == 20U);
    idle_sleep_init(&st, &cfg, true, 0LL);
    in.usb_connected = false;
    in.now_us = 2000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.remaining_s == 10U && !st.usb_seen_in_window);
    in.usb_connected = true;
    in.now_us = 4000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW &&
           ev.remaining_s == 16U && st.usb_seen_in_window);
    in.usb_connected = false; /* Brief USB glitch does not shrink window back to 12s */
    in.now_us = 14000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_LISTEN_WINDOW &&
           ev.remaining_s == 6U);
    in.usb_connected = true;
    in.now_us = 20000000LL; /* 20s elapsed -> USB-connected still sleeps to cool down */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP && ev.sleep_s == 15U);
    /* Console input during USB listen window promotes to 60s grace */
    in.now_us = 12000000LL;
    in.last_console_us = 12000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_CONSOLE_RECENT && !st.in_listen_window);
    in.last_console_us = -1;
    in.usb_connected = false;

    /* 6. Inhibitors & promotion out of listen window: link, OTA, remote, USB, console grace */
    idle_sleep_init(&st, &cfg, true, 0LL);
    in.now_us = 1000000LL;
    in.link_active = true;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_LINK_ACTIVE);
    assert(!st.in_listen_window); /* Promoted out of short listen window */
    in.link_active = false;
    in.now_us = 6000000LL; /* 5s after link ended: must wait full 30s, not 4s */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_TIMEOUT && ev.remaining_s == 25U);

    in.ota_active = true;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_OTA_ACTIVE);
    in.ota_active = false;

    in.remote_active = true;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_REMOTE_ACTIVE);
    in.remote_active = false;

    /* Default (inhibit_on_usb=false): USB enumeration alone does NOT inhibit sleep */
    in.usb_connected = true;
    in.now_us = 40000000LL; /* >30s idle since link ended at 1s */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP && ev.reason == IDLE_SLEEP_REASON_IDLE_EXPIRED);
    /* Optional opt-in (sleep usb on): USB host DOES inhibit sleep */
    idle_sleep_set_usb_inhibit(&st, true);
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_USB_CONNECTED);
    /* Turning usb_inhibit back off restores sleeping on USB */
    idle_sleep_set_usb_inhibit(&st, false);
    in.now_us = 70000000LL; /* 30s after last inhibited tick at 40s */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP && ev.reason == IDLE_SLEEP_REASON_IDLE_EXPIRED);
    in.usb_connected = false;
    in.now_us = 6000000LL;

    /* Console grace (60s): still inhibits even when usb_connected=true & inhibit_on_usb=false */
    in.usb_connected = true;
    in.now_us = 10000000LL;
    in.last_console_us = 10000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_CONSOLE_RECENT);
    in.now_us = 69000000LL; /* 59s since console */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_CONSOLE_RECENT && ev.remaining_s == 1U);
    in.now_us = 70000000LL; /* 60s since console: grace expired, now waiting timeout_s (30s) from 69s */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_WAITING_TIMEOUT);
    in.now_us = 99000000LL; /* 30s after last inhibited tick (69s) -> sleep */
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_ENTER_DEEP_SLEEP);

    /* 7. Live set_timeout(0) disables immediately */
    idle_sleep_set_timeout(&st, 0U, 100000000LL);
    in.now_us = 200000000LL;
    idle_sleep_step(&st, &in, &ev);
    assert(ev.decision == IDLE_SLEEP_STAY_AWAKE && ev.reason == IDLE_SLEEP_REASON_DISABLED);
}

static void test_async_log_ring(void) {
    async_log_ring_t r;
    async_log_ring_init(&r);
    assert(async_log_ring_count(&r) == 0U && r.dropped == 0U);

    char out[ASYNC_LOG_LINE_MAX];
    assert(!async_log_ring_pop(&r, out, sizeof(out)));

    /* Fill all ASYNC_LOG_RING_SLOTS slots; next push drops cleanly without blocking or corrupting */
    for (uint32_t i = 0; i < ASYNC_LOG_RING_SLOTS; i++) {
        char msg[32];
        snprintf(msg, sizeof(msg), "line-%lu\n", (unsigned long)i);
        assert(async_log_ring_push(&r, msg));
    }
    assert(async_log_ring_count(&r) == ASYNC_LOG_RING_SLOTS && r.dropped == 0U);
    assert(!async_log_ring_push(&r, "overflow\n"));
    assert(r.dropped == 1U && async_log_ring_count(&r) == ASYNC_LOG_RING_SLOTS);

    /* FIFO order preserved across wrap-around */
    for (uint32_t i = 0; i < 4U; i++) {
        char expect[32];
        snprintf(expect, sizeof(expect), "line-%lu\n", (unsigned long)i);
        assert(async_log_ring_pop(&r, out, sizeof(out)));
        assert(strcmp(out, expect) == 0);
    }
    assert(async_log_ring_count(&r) == ASYNC_LOG_RING_SLOTS - 4U);
    for (uint32_t i = 0; i < 4U; i++) {
        assert(async_log_ring_push(&r, "wrap\n"));
    }
    assert(async_log_ring_count(&r) == ASYNC_LOG_RING_SLOTS);
    for (uint32_t i = 4U; i < ASYNC_LOG_RING_SLOTS; i++) {
        char expect[32];
        snprintf(expect, sizeof(expect), "line-%lu\n", (unsigned long)i);
        assert(async_log_ring_pop(&r, out, sizeof(out)));
        assert(strcmp(out, expect) == 0);
    }
    for (uint32_t i = 0; i < 4U; i++) {
        assert(async_log_ring_pop(&r, out, sizeof(out)));
        assert(strcmp(out, "wrap\n") == 0);
    }
    assert(async_log_ring_count(&r) == 0U);
}

static void test_rtt_probe_ctrl(void) {
    rtt_probe_ctrl_t st;
    rtt_probe_ctrl_init(&st);
    assert(st.mode == RTT_PROBE_MODE_ACTIVE && rtt_probe_ctrl_interval_us(&st) == RTT_PROBE_ACTIVE_US);

    /* 1. Startup warmup (6 clean epochs) holds 10 Hz (100 ms) */
    for (uint32_t i = 0; i < RTT_PROBE_WARMUP_EPOCHS; i++) {
        uint32_t iv = rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U);
        assert(iv == RTT_PROBE_ACTIVE_US && st.mode == RTT_PROBE_MODE_ACTIVE);
    }

    /* 2. 4 clean epochs after warmup -> RELAXED 4 Hz (250 ms) */
    for (uint32_t i = 0; i < RTT_PROBE_RELAXED_EPOCHS - 1U; i++) {
        assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.2f, false, 3500U, 8400U) == RTT_PROBE_ACTIVE_US);
    }
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.2f, false, 3500U, 8400U) == RTT_PROBE_RELAXED_US);
    assert(st.mode == RTT_PROBE_MODE_RELAXED);

    /* 3. Reaching 12 clean epochs -> QUIET 2 Hz (500 ms) */
    for (uint32_t i = RTT_PROBE_RELAXED_EPOCHS; i < RTT_PROBE_QUIET_EPOCHS - 1U; i++) {
        assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U) == RTT_PROBE_RELAXED_US);
    }
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U) == RTT_PROBE_QUIET_US);
    assert(st.mode == RTT_PROBE_MODE_QUIET && strcmp(rtt_probe_mode_name(st.mode), "2Hz") == 0);

    /* 4. Any anomaly (RETRY/CCA regime, PER >= 1%, rate change, or RTT p95 > 2*ref) snaps back to 10 Hz */
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CCA, 0.0f, false, 15000U, 8400U) == RTT_PROBE_ACTIVE_US);
    assert(st.mode == RTT_PROBE_MODE_ACTIVE && st.clean_epochs == 0U);

    /* Re-enter RELAXED then snap back on rate_changed */
    for (uint32_t i = 0; i < RTT_PROBE_RELAXED_EPOCHS; i++) {
        rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U);
    }
    assert(st.mode == RTT_PROBE_MODE_RELAXED);
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, true, 3500U, 8400U) == RTT_PROBE_ACTIVE_US);
    assert(st.mode == RTT_PROBE_MODE_ACTIVE);

    /* Snap back on PER >= 1.0% and on elevated RTT p95 > 2*ref */
    for (uint32_t i = 0; i < RTT_PROBE_RELAXED_EPOCHS; i++) {
        rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U);
    }
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 1.0f, false, 3500U, 8400U) == RTT_PROBE_ACTIVE_US);
    for (uint32_t i = 0; i < RTT_PROBE_RELAXED_EPOCHS; i++) {
        rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 3500U, 8400U);
    }
    assert(rtt_probe_ctrl_update(&st, LINK_OBS_CLEAN, 0.0f, false, 16801U, 8400U) == RTT_PROBE_ACTIVE_US);

    /* Reset restores full warmup at 10 Hz */
    rtt_probe_ctrl_reset(&st);
    assert(st.mode == RTT_PROBE_MODE_ACTIVE && st.warmup_epochs == RTT_PROBE_WARMUP_EPOCHS);
}

static void test_ota_service(void) {
    uint8_t msg_type = 0xFFU;
    /* Null / short frames must never match */
    assert(!ota_service_is_ota_frame(NULL, 16, &msg_type));
    uint8_t short_buf[7] = { 0 };
    assert(!ota_service_is_ota_frame(short_buf, 7, &msg_type));

    /* Non-OTA magic (e.g. bench/video/still control or JPEG data) rejected cleanly */
    uint8_t non_ota[16] = { 0x57, 0x4F, 0x4E, 0x46, 0x01, 0x02, 0x00, 0x00 };
    assert(!ota_service_is_ota_frame(non_ota, (int)sizeof(non_ota), &msg_type));

    /* Valid ESPNOW_OTA_MAGIC packet classified with exact msg_type (offset 4) */
    espnow_ota_ack_pkt_t ack;
    memset(&ack, 0, sizeof(ack));
    ack.magic = ESPNOW_OTA_MAGIC;
    ack.msg_type = (uint8_t)ESPNOW_OTA_MSG_ACK;
    ack.status = (uint8_t)ESPNOW_OTA_STATUS_OK;
    assert(ota_service_is_ota_frame((const uint8_t *)&ack, (int)sizeof(ack), &msg_type));
    assert(msg_type == (uint8_t)ESPNOW_OTA_MSG_ACK);

    espnow_ota_begin_pkt_t beg;
    memset(&beg, 0, sizeof(beg));
    beg.magic = ESPNOW_OTA_MAGIC;
    beg.msg_type = (uint8_t)ESPNOW_OTA_MSG_BEGIN;
    beg.window_size = 4U;
    assert(ota_service_is_ota_frame((const uint8_t *)&beg, (int)sizeof(beg), &msg_type));
    assert(msg_type == (uint8_t)ESPNOW_OTA_MSG_BEGIN);
    assert(ota_service_is_ota_frame((const uint8_t *)&beg, (int)sizeof(beg), NULL));
}

static void test_rx_fb_trig(void) {
    rx_fb_trig_t tr;
    bool urgent = false;

    /* 1. Bench unicast mode (burst_thresh=8): periodic 500 ms baseline, isolated drops do not trigger early */
    rx_fb_trig_init(&tr, 8U, 1000000LL);
    assert(!rx_fb_trig_should_send(&tr, 1499999LL, &urgent));
    assert(!rx_fb_trig_on_loss(&tr, 3U, 3U));
    assert(!rx_fb_trig_should_send(&tr, 1200000LL, &urgent));
    assert(rx_fb_trig_should_send(&tr, 1500000LL, &urgent) && !urgent);
    rx_fb_trig_mark_sent(&tr, 1500000LL);
    assert(tr.pending_drops == 0U && !tr.urgent);

    /* 2. Burst >= 8 raises urgent edge; rate-limited to >= 100 ms */
    assert(rx_fb_trig_on_loss(&tr, 8U, 8U));
    assert(!rx_fb_trig_on_loss(&tr, 2U, 2U));
    assert(!rx_fb_trig_should_send(&tr, 1599999LL, &urgent));
    assert(rx_fb_trig_should_send(&tr, 1600000LL, &urgent) && urgent);
    rx_fb_trig_mark_sent(&tr, 1600000LL);
    assert(!rx_fb_trig_should_send(&tr, 1750000LL, &urgent));

    /* 3. Video mode (burst_thresh=1): single frame drop triggers immediate feedback after 100 ms */
    rx_fb_trig_init(&tr, 1U, 2000000LL);
    assert(rx_fb_trig_on_loss(&tr, 1U, 1U));
    assert(!rx_fb_trig_should_send(&tr, 2050000LL, &urgent));
    assert(rx_fb_trig_should_send(&tr, 2100000LL, &urgent) && urgent);
    rx_fb_trig_mark_sent(&tr, 2100000LL);
    assert(!tr.urgent && tr.pending_drops == 0U);
}

static void test_mega_auth_and_security(void) {
    /* 1. FIPS 180-4 SHA-256("abc") */
    uint8_t digest[MEGA_AUTH_SHA256_LEN];
    static const uint8_t sha_abc[32] = {
        0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
        0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad
    };
    mega_sha256((const uint8_t *)"abc", 3U, digest);
    assert(memcmp(digest, sha_abc, 32) == 0);

    /* 2. RFC 4231 HMAC-SHA256 Test Case 2 (key="Jefe", data="what do ya want for nothing?") */
    static const uint8_t hmac_tc2[32] = {
        0x5b,0xdc,0xc1,0x46,0xbf,0x60,0x75,0x4e,0x6a,0x04,0x24,0x26,0x08,0x95,0x75,0xc7,
        0x5a,0x00,0x3f,0x08,0x9d,0x27,0x39,0x83,0x9d,0xec,0x58,0xb9,0x64,0xec,0x38,0x43
    };
    const char *msg = "what do ya want for nothing?";
    mega_hmac_sha256((const uint8_t *)"Jefe", 4U, (const uint8_t *)msg, strlen(msg), digest);
    assert(memcmp(digest, hmac_tc2, 32) == 0);

    /* 3. PSK hex parsing */
    uint8_t psk[MEGA_AUTH_PSK_LEN], bad_psk[MEGA_AUTH_PSK_LEN];
    const char *psk_hex = "00112233445566778899aabbccddeeff0123456789abcdefdeadbeefcafebabe";
    assert(mega_auth_parse_psk_hex(psk_hex, psk));
    assert(!mega_auth_parse_psk_hex("0011", bad_psk));
    memset(bad_psk, 0xFF, sizeof(bad_psk));

    /* 4. 64-bit sliding anti-replay window */
    mega_replay_win_t rw;
    mega_replay_win_reset(&rw);
    assert(!mega_replay_win_check_and_update(&rw, 0U)); /* nonce 0 always rejected */
    assert(mega_replay_win_check_and_update(&rw, 100U));
    assert(!mega_replay_win_check_and_update(&rw, 100U)); /* duplicate */
    assert(mega_replay_win_check_and_update(&rw, 98U));   /* in-window reorder */
    assert(!mega_replay_win_check_and_update(&rw, 98U));  /* dup reordered */
    assert(!mega_replay_win_check_and_update(&rw, 36U));  /* delta=64 -> stale */
    assert(mega_replay_win_check_and_update(&rw, 200U));  /* forward jump */
    assert(!mega_replay_win_check_and_update(&rw, 100U)); /* now stale */

    /* 5. Authenticated remote_cfg v2 REQ & ACK (tamper, wrong PSK, replay, legacy reject) */
    mega_auth_state_t rx_auth, tx_auth;
    mega_auth_init(&rx_auth);
    mega_auth_init(&tx_auth);
    assert(mega_auth_set_psk(&rx_auth, psk, true));
    assert(mega_auth_set_psk(&tx_auth, psk, true));

    uint8_t wire[128];
    uint64_t n1 = 0x0000000100000001ULL;
    size_t req_len = remote_cfg_encode_auth_req(wire, sizeof(wire), REMOTE_CFG_OP_SET_TX_RUN, 0U, 7U, n1, psk);
    assert(req_len == sizeof(remote_cfg_auth_req_t));

    remote_cfg_req_t out_req;
    uint64_t out_nonce = 0U;
    /* Tampered byte rejected without advancing replay window */
    wire[10] ^= 0x01U;
    assert(!remote_cfg_decode_req_ex(wire, req_len, &rx_auth, &out_req, &out_nonce));
    wire[10] ^= 0x01U;
    /* Valid auth REQ succeeds once, replay rejected second time */
    assert(remote_cfg_decode_req_ex(wire, req_len, &rx_auth, &out_req, &out_nonce));
    assert(out_req.op == REMOTE_CFG_OP_SET_TX_RUN && out_req.arg0 == 0U && out_req.seq == 7U && out_nonce == n1);
    assert(!remote_cfg_decode_req_ex(wire, req_len, &rx_auth, &out_req, &out_nonce));
    /* Wrong PSK rejected */
    size_t bad_len = remote_cfg_encode_auth_req(wire, sizeof(wire), REMOTE_CFG_OP_SHOW, 0U, 8U, n1 + 1U, bad_psk);
    assert(!remote_cfg_decode_req_ex(wire, bad_len, &rx_auth, &out_req, &out_nonce));
    /* Legacy v1 rejected when auth required */
    size_t v1_len = remote_cfg_encode_req(wire, sizeof(wire), REMOTE_CFG_OP_SHOW, 0U, 9U);
    assert(!remote_cfg_decode_req_ex(wire, v1_len, &rx_auth, &out_req, &out_nonce));
    /* Legacy v1 accepted when auth optional */
    rx_auth.required = false;
    assert(remote_cfg_decode_req_ex(wire, v1_len, &rx_auth, &out_req, &out_nonce));

    /* Authenticated ACK bound to expected nonce */
    remote_cfg_ack_t ack_in, ack_out;
    memset(&ack_in, 0, sizeof(ack_in));
    ack_in.op = REMOTE_CFG_OP_SET_TX_RUN;
    ack_in.status = REMOTE_CFG_STATUS_OK;
    ack_in.seq = 7U;
    ack_in.active_ch = 13U;
    size_t ack_len = remote_cfg_encode_auth_ack(wire, sizeof(wire), &ack_in, n1, psk);
    assert(ack_len == sizeof(remote_cfg_auth_ack_t));
    assert(!remote_cfg_decode_ack_ex(wire, ack_len, &tx_auth, n1 + 1U, &ack_out)); /* wrong nonce */
    assert(remote_cfg_decode_ack_ex(wire, ack_len, &tx_auth, n1, &ack_out));
    assert(ack_out.seq == 7U && ack_out.active_ch == 13U);

    /* 6. OTA control packet HMAC-SHA256 signing/verification & domain separation */
    espnow_ota_begin_pkt_t begin;
    memset(&begin, 0, sizeof(begin));
    begin.magic = ESPNOW_OTA_MAGIC;
    begin.msg_type = (uint8_t)ESPNOW_OTA_MSG_BEGIN;
    begin.window_size = 12U;
    begin.chip_id = 0x0009U;
    begin.chunk_size = ESPNOW_OTA_CHUNK_MAX;
    begin.image_size = 819200U;
    begin.total_chunks = 569U;
    memset(begin.sha256, 0xAB, sizeof(begin.sha256));
    uint8_t obuf[sizeof(begin) + ESPNOW_OTA_AUTH_TRAILER_LEN];
    memcpy(obuf, &begin, sizeof(begin));
    size_t olen = espnow_ota_auth_append(psk, "OTA1-BEGIN", obuf, sizeof(begin), sizeof(obuf), 0x123456789ABCDEF0ULL);
    assert(olen == sizeof(obuf));
    assert(espnow_ota_pkt_has_auth(obuf, olen, sizeof(begin)));
    uint64_t ononce = 0U;
    assert(espnow_ota_auth_verify(psk, "OTA1-BEGIN", obuf, olen, sizeof(begin), &ononce));
    assert(ononce == 0x123456789ABCDEF0ULL);
    assert(!espnow_ota_auth_verify(psk, "OTA1-COMMIT", obuf, olen, sizeof(begin), &ononce)); /* domain sep */
    assert(!espnow_ota_auth_verify(bad_psk, "OTA1-BEGIN", obuf, olen, sizeof(begin), &ononce)); /* wrong key */
    obuf[offsetof(espnow_ota_begin_pkt_t, sha256)] ^= 0x01U;
    assert(!espnow_ota_auth_verify(psk, "OTA1-BEGIN", obuf, olen, sizeof(begin), &ononce)); /* tampered hash */
}

static void test_mega_vec(void) {
    /* Backend query sanity */
    assert(mega_vec_active_backend() == MEGA_VEC_BACKEND_C);
    assert(mega_vec_backend_name() != NULL && strlen(mega_vec_backend_name()) > 0U);

    /* 1. Exhaustive GF(2^8) check: all 256 coeffs x all 256 byte values vs *_ref */
    uint8_t all_vals[256];
    for (int v = 0; v < 256; v++) {
        all_vals[v] = (uint8_t)v;
    }
    for (int c = 0; c < 256; c++) {
        uint8_t dst_opt[256];
        uint8_t dst_ref[256];
        for (int v = 0; v < 256; v++) {
            uint8_t init = (uint8_t)((v * 37 + c * 13) & 0xFF);
            dst_opt[v] = init;
            dst_ref[v] = init;
        }
        mega_vec_gf256_mul_acc(dst_opt, all_vals, (uint8_t)c, sizeof(all_vals));
        mega_vec_gf256_mul_acc_ref(dst_ref, all_vals, (uint8_t)c, sizeof(all_vals));
        assert(memcmp(dst_opt, dst_ref, sizeof(all_vals)) == 0);
    }

    /*
     * 2. Boundary lengths & unaligned offsets (0..15):
     *    - `src` is allocated with exact size `src_off + len` (min 1 B) so that
     *      `s_ptr + len` sits directly on the ASan heap redzone boundary; any
     *      1-byte source over-read immediately triggers an ASan error.
     *    - `dst` uses 32 B front/back guard canaries to catch dst under/over-write
     *      even in non-ASan builds.
     */
    const size_t lens[] = { 0U, 1U, 2U, 3U, 4U, 5U, 7U, 8U, 15U, 16U, 17U, 31U, 32U, 33U, 63U, 64U, 65U, 1446U, 1456U };
    const size_t n_lens = sizeof(lens) / sizeof(lens[0]);
    const size_t guard = 32U;
    const size_t max_len = 1456U;
    const size_t buf_sz = guard + 16U + max_len + guard;

    uint8_t *dst_opt_buf = (uint8_t *)malloc(buf_sz);
    uint8_t *dst_ref_buf = (uint8_t *)malloc(buf_sz);
    assert(dst_opt_buf && dst_ref_buf);

    /* 2a. mega_vec_xor_acc across all lengths & alignment pairs with exact-size src */
    for (size_t li = 0; li < n_lens; li++) {
        size_t len = lens[li];
        size_t off_step = (len <= 65U || len == 1446U || len == 1456U) ? 1U : 3U;
        for (size_t src_off = 0U; src_off < 16U; src_off += off_step) {
            size_t exact_sz = (src_off + len > 0U) ? (src_off + len) : 1U;
            uint8_t *src_exact = (uint8_t *)malloc(exact_sz);
            assert(src_exact);
            for (size_t i = 0; i < exact_sz; i++) {
                src_exact[i] = (uint8_t)((i * 73U + li * 11U + 19U) & 0xFFU);
            }
            const uint8_t *s_ptr = src_exact + src_off;

            for (size_t dst_off = 0U; dst_off < 16U; dst_off += off_step) {
                memset(dst_opt_buf, 0xA5, buf_sz);
                memset(dst_ref_buf, 0xA5, buf_sz);
                uint8_t *d_opt = dst_opt_buf + guard + dst_off;
                uint8_t *d_ref = dst_ref_buf + guard + dst_off;
                for (size_t b = 0; b < len; b++) {
                    uint8_t v = (uint8_t)((b * 29U + dst_off * 7U + src_off * 3U) & 0xFFU);
                    d_opt[b] = v;
                    d_ref[b] = v;
                }
                mega_vec_xor_acc(d_opt, s_ptr, len);
                mega_vec_xor_acc_ref(d_ref, s_ptr, len);
                assert(memcmp(dst_opt_buf, dst_ref_buf, buf_sz) == 0);
            }
            free(src_exact);
        }
    }

    /* 2b. Single mega_vec_gf256_mul_acc with unaligned offsets & exact-size src */
    const uint8_t single_coeffs[] = { 0U, 1U, 0x55U, 0xFFU, 0x37U /* non-precomp */ };
    for (size_t li = 0; li < n_lens; li++) {
        size_t len = lens[li];
        size_t src_off = (li * 5U) & 15U;
        size_t dst_off = (li * 3U + 1U) & 15U;
        size_t exact_sz = (src_off + len > 0U) ? (src_off + len) : 1U;
        uint8_t *src_exact = (uint8_t *)malloc(exact_sz);
        assert(src_exact);
        for (size_t i = 0; i < exact_sz; i++) {
            src_exact[i] = (uint8_t)((i * 59U + 7U) & 0xFFU);
        }
        const uint8_t *s_ptr = src_exact + src_off;
        for (size_t ci = 0; ci < sizeof(single_coeffs); ci++) {
            memset(dst_opt_buf, 0xC3, buf_sz);
            memset(dst_ref_buf, 0xC3, buf_sz);
            uint8_t *d_opt = dst_opt_buf + guard + dst_off;
            uint8_t *d_ref = dst_ref_buf + guard + dst_off;
            for (size_t b = 0; b < len; b++) {
                uint8_t v = (uint8_t)((b * 31U + ci * 13U) & 0xFFU);
                d_opt[b] = v;
                d_ref[b] = v;
            }
            mega_vec_gf256_mul_acc(d_opt, s_ptr, single_coeffs[ci], len);
            mega_vec_gf256_mul_acc_ref(d_ref, s_ptr, single_coeffs[ci], len);
            assert(memcmp(dst_opt_buf, dst_ref_buf, buf_sz) == 0);
        }
        free(src_exact);
    }

    /*
     * 3. Multi-parity accumulation:
     *    Covers m = 1..6 (including m > 4), Cauchy, Vandermonde, duplicate 1s,
     *    coeff=1 at non-zero index, arbitrary non-precomputed coeffs, NULL slots,
     *    and exact-size src allocations.
     */
    const uint8_t coeff_sets[][6] = {
        { 1U, 0x55U, 0x5EU, 0x26U, 0x1AU, 0x3BU }, /* Cauchy j=0 + extra */
        { 1U, 0x1AU, 0x3BU, 0xFFU, 0xF4U, 0xD3U }, /* Cauchy j=1 + extra */
        { 1U, 0x02U, 0x04U, 0x08U, 0x10U, 0x20U }, /* Vandermonde */
        { 1U, 1U,    0x55U, 1U,    0x5EU, 0x26U }, /* Duplicate coeff == 1 */
        { 0x55U, 1U, 0x37U, 0x99U, 0x00U, 0x01U }, /* act_c[0] != 1 + non-precomp + 0 + 1 */
        { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U }, /* All zeros */
    };
    const size_t n_sets = sizeof(coeff_sets) / sizeof(coeff_sets[0]);

    uint8_t *m_opt[6];
    uint8_t *m_ref[6];
    for (int r = 0; r < 6; r++) {
        m_opt[r] = (uint8_t *)malloc(buf_sz);
        m_ref[r] = (uint8_t *)malloc(buf_sz);
        assert(m_opt[r] && m_ref[r]);
    }

    const size_t multi_lens[] = { 0U, 1U, 2U, 3U, 4U, 15U, 16U, 17U, 63U, 64U, 65U, 1446U, 1456U };
    for (size_t li = 0; li < sizeof(multi_lens) / sizeof(multi_lens[0]); li++) {
        size_t len = multi_lens[li];
        for (size_t si = 0; si < n_sets; si++) {
            for (size_t m = 1U; m <= 6U; m++) {
                size_t src_off = (li + si + m) & 15U;
                size_t exact_sz = (src_off + len > 0U) ? (src_off + len) : 1U;
                uint8_t *src_exact = (uint8_t *)malloc(exact_sz);
                assert(src_exact);
                for (size_t i = 0; i < exact_sz; i++) {
                    src_exact[i] = (uint8_t)((i * 97U + si * 23U + m) & 0xFFU);
                }
                const uint8_t *s_ptr = src_exact + src_off;

                uint8_t *d_opt_ptrs[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
                uint8_t *d_ref_ptrs[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
                for (size_t r = 0; r < m; r++) {
                    size_t dst_off = (r * 3U + li) & 15U;
                    memset(m_opt[r], 0x5A, buf_sz);
                    memset(m_ref[r], 0x5A, buf_sz);
                    d_opt_ptrs[r] = m_opt[r] + guard + dst_off;
                    d_ref_ptrs[r] = m_ref[r] + guard + dst_off;
                    for (size_t b = 0; b < len; b++) {
                        uint8_t v = (uint8_t)((b * 17U + r * 41U + si * 5U) & 0xFFU);
                        d_opt_ptrs[r][b] = v;
                        d_ref_ptrs[r][b] = v;
                    }
                }
                if (m >= 3U && si == 4U) {
                    d_opt_ptrs[1] = NULL;
                    d_ref_ptrs[1] = NULL;
                }
                mega_vec_gf256_mul_acc_multi(d_opt_ptrs, coeff_sets[si], m, s_ptr, len);
                mega_vec_gf256_mul_acc_multi_ref(d_ref_ptrs, coeff_sets[si], m, s_ptr, len);
                for (size_t r = 0; r < m; r++) {
                    assert(memcmp(m_opt[r], m_ref[r], buf_sz) == 0);
                }
                free(src_exact);
            }
        }
    }

    for (int r = 0; r < 6; r++) {
        free(m_opt[r]);
        free(m_ref[r]);
    }
    free(dst_opt_buf);
    free(dst_ref_buf);
}

/* Output-stationary linear combination: alignment, NULLs, m=1..6, tail guards */
static void test_mega_vec_lincomb(void) {
    const size_t lens[] = { 0U, 1U, 2U, 3U, 15U, 16U, 17U, 31U, 32U, 33U, 63U, 64U, 65U, 1446U, 1456U };
    const size_t n_lens = sizeof(lens) / sizeof(lens[0]);
    const size_t guard = 32U;
    const size_t max_len = 1456U;
    const size_t buf_sz = guard + 16U + max_len + guard;
    const size_t max_srcs = 4U;
    const size_t max_m = 6U;

    uint8_t *out_opt[6];
    uint8_t *out_ref[6];
    for (size_t r = 0; r < max_m; r++) {
        out_opt[r] = (uint8_t *)malloc(buf_sz);
        out_ref[r] = (uint8_t *)malloc(buf_sz);
        assert(out_opt[r] && out_ref[r]);
    }

    for (size_t li = 0; li < n_lens; li++) {
        size_t len = lens[li];
        for (size_t nsrcs = 1U; nsrcs <= max_srcs; nsrcs++) {
            const uint8_t *src_exact[4];
            uint8_t *src_raw[4];
            for (size_t j = 0; j < nsrcs; j++) {
                size_t src_off = (li * 3U + j * 5U) & 15U;
                size_t exact_sz = (src_off + len > 0U) ? (src_off + len) : 1U;
                uint8_t *raw = (uint8_t *)malloc(exact_sz);
                assert(raw);
                for (size_t b = 0; b < exact_sz; b++) {
                    raw[b] = (uint8_t)((b * 71U + j * 29U + li * 7U) & 0xFFU);
                }
                src_raw[j] = raw;
                src_exact[j] = raw + src_off;
            }
            const uint8_t *srcs[4] = { src_exact[0], src_exact[1], src_exact[2], src_exact[3] };
            if (nsrcs >= 2U && (li & 3U) == 1U) {
                srcs[1] = NULL;
            }
            for (size_t m = 1U; m <= max_m; m++) {
                uint8_t coeffs[4 * 6];
                for (size_t j = 0; j < nsrcs; j++) {
                    for (size_t r = 0; r < m; r++) {
                        uint8_t c = (uint8_t)((j * 53U + r * 97U + li * 13U + 0x37U) & 0xFFU);
                        if (j == 0U && r == 0U) c = 0U;
                        else if (j == 1U && r == 0U) c = 1U;
                        else if ((j + r) % 5U == 3U) c = 1U;
                        else if ((j + r) % 5U == 4U) c = 0x37U;
                        else if (j + 1U == nsrcs && r + 1U == m) c = 0x99U;
                        coeffs[j * m + r] = c;
                    }
                }
                uint8_t *d_opt_ptrs[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
                uint8_t *d_ref_ptrs[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
                for (size_t r = 0; r < m; r++) {
                    size_t dst_off = (r * 3U + li + nsrcs) & 15U;
                    memset(out_opt[r], 0x5A, buf_sz);
                    memset(out_ref[r], 0x5A, buf_sz);
                    d_opt_ptrs[r] = out_opt[r] + guard + dst_off;
                    d_ref_ptrs[r] = out_ref[r] + guard + dst_off;
                }
                if (m >= 3U && (li & 1U) == 0U) {
                    d_opt_ptrs[m - 1U] = NULL;
                    d_ref_ptrs[m - 1U] = NULL;
                }
                mega_vec_gf256_lincomb(d_opt_ptrs, srcs, coeffs, nsrcs, m, len);
                mega_vec_gf256_lincomb_ref(d_ref_ptrs, srcs, coeffs, nsrcs, m, len);
                for (size_t r = 0; r < m; r++) {
                    assert(memcmp(out_opt[r], out_ref[r], buf_sz) == 0);
                }
            }
            for (size_t j = 0; j < nsrcs; j++) {
                free(src_raw[j]);
            }
        }
    }

    for (size_t r = 0; r < max_m; r++) {
        free(out_opt[r]);
        free(out_ref[r]);
    }
}

/* Verify fec_rs_encode / fec_rs_decode on realistic unaligned contiguous frame slices (1446 B, 1456 B) */
static void test_fec_rs_chunk_boundaries(void) {
    const size_t chunk_lens[] = { 1446U, 1456U };
    const size_t cfgs[][2] = { { 12U, 1U }, { 10U, 2U }, { 8U, 4U } };

    for (size_t li = 0; li < sizeof(chunk_lens) / sizeof(chunk_lens[0]); li++) {
        size_t len = chunk_lens[li];
        for (size_t ci = 0; ci < sizeof(cfgs) / sizeof(cfgs[0]); ci++) {
            size_t k = cfgs[ci][0];
            size_t m = cfgs[ci][1];
            /* Unaligned base offset (+1 byte) + odd chunk strides (1446 % 4 == 2) */
            uint8_t *orig_raw = (uint8_t *)malloc(k * len + 16U);
            uint8_t *work_raw = (uint8_t *)malloc(k * len + 16U);
            uint8_t *par_raw  = (uint8_t *)malloc(m * len + 16U);
            assert(orig_raw && work_raw && par_raw);

            uint8_t *orig = orig_raw + 1U;
            uint8_t *work = work_raw + 3U;
            uint8_t *par  = par_raw + 2U;

            for (size_t i = 0; i < k * len; i++) {
                orig[i] = (uint8_t)((i * 131U + ci * 17U + li * 7U) & 0xFFU);
            }

            const uint8_t *enc_ptrs[FEC_RS_MAX_K];
            uint8_t *dec_ptrs[FEC_RS_MAX_K];
            uint8_t *par_out[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
            const uint8_t *par_in[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
            for (size_t j = 0; j < k; j++) {
                enc_ptrs[j] = orig + j * len;
                dec_ptrs[j] = work + j * len;
            }
            for (size_t r = 0; r < m; r++) {
                par_out[r] = par + r * len;
                par_in[r]  = par_out[r];
            }

            fec_rs_encode(enc_ptrs, k, m, len, par_out);

            /* Test 1-loss with P0, and max m-loss recovery */
            bool present[FEC_RS_MAX_K];
            memcpy(work, orig, k * len);
            for (size_t j = 0; j < k; j++) present[j] = true;
            present[3] = false;
            memset(dec_ptrs[3], 0xEE, len);
            assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == 1);
            assert(present[3] && memcmp(work, orig, k * len) == 0);

            if (m >= 2U) {
                memcpy(work, orig, k * len);
                for (size_t j = 0; j < k; j++) present[j] = true;
                for (size_t l = 0; l < m; l++) {
                    size_t idx = (l * 2U) % k;
                    present[idx] = false;
                    memset(dec_ptrs[idx], 0xCC, len);
                }
                assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == (int)m);
                assert(memcmp(work, orig, k * len) == 0);

                /* Also test 1-loss using P1 only (exercises e == 1, prow[0] != 0 path) */
                const uint8_t *p1_only[FEC_RS_MAX_M] = { NULL, par_in[1], NULL, NULL };
                memcpy(work, orig, k * len);
                for (size_t j = 0; j < k; j++) present[j] = true;
                present[5] = false;
                memset(dec_ptrs[5], 0xDD, len);
                assert(fec_rs_decode(dec_ptrs, present, k, m, len, p1_only) == 1);
                assert(present[5] && memcmp(work, orig, k * len) == 0);
            }

            free(orig_raw);
            free(work_raw);
            free(par_raw);
        }
    }
}


/* Exhaustive e=2,3,4 missing-chunk recovery for RS(8,4) (28+56+70 = 154 patterns),
 * e=2 for RS(10,2) (45 patterns), and non-P0 parity subsets (P0 lost). */
static void test_fec_rs_exhaustive_multi_loss(void) {
    /* RS(8,4) at unaligned 65 B (exercises peel + vector + tail) */
    {
        const size_t k = 8U, m = 4U, len = 65U;
        uint8_t *orig_raw = (uint8_t *)malloc(k * len + 32U);
        uint8_t *work_raw = (uint8_t *)malloc(k * len + 32U);
        uint8_t *par_raw  = (uint8_t *)malloc(m * len + 32U);
        assert(orig_raw && work_raw && par_raw);

        uint8_t *orig = orig_raw + 3U;
        uint8_t *work = work_raw + 5U;
        uint8_t *par  = par_raw + 7U;
        for (size_t i = 0; i < k * len; i++) {
            orig[i] = (uint8_t)((i * 73U + 0x3BU) & 0xFFU);
        }

        const uint8_t *enc_ptrs[FEC_RS_MAX_K];
        uint8_t *dec_ptrs[FEC_RS_MAX_K];
        uint8_t *par_out[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
        const uint8_t *par_in[FEC_RS_MAX_M] = { NULL, NULL, NULL, NULL };
        for (size_t j = 0; j < k; j++) {
            enc_ptrs[j] = orig + j * len;
            dec_ptrs[j] = work + j * len;
        }
        for (size_t r = 0; r < m; r++) {
            par_out[r] = par + r * len;
            par_in[r]  = par_out[r];
        }
        fec_rs_encode(enc_ptrs, k, m, len, par_out);

        bool present[FEC_RS_MAX_K];
        const uint8_t *par_no_p0[FEC_RS_MAX_M] = { NULL, par_in[1], par_in[2], par_in[3] };
        /* All C(8,2) = 28 patterns (with P0..P3, plus P0-lost {P1,P2,P3}) */
        for (size_t a = 0; a < k; a++) {
            for (size_t b = a + 1U; b < k; b++) {
                memcpy(work, orig, k * len);
                for (size_t j = 0; j < k; j++) present[j] = true;
                present[a] = present[b] = false;
                memset(dec_ptrs[a], 0x11, len);
                memset(dec_ptrs[b], 0x22, len);
                assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == 2);
                assert(present[a] && present[b] && memcmp(work, orig, k * len) == 0);

                memcpy(work, orig, k * len);
                for (size_t j = 0; j < k; j++) present[j] = true;
                present[a] = present[b] = false;
                memset(dec_ptrs[a], 0x33, len);
                memset(dec_ptrs[b], 0x44, len);
                assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_no_p0) == 2);
                assert(present[a] && present[b] && memcmp(work, orig, k * len) == 0);
            }
        }

        /* All C(8,3) = 56 patterns (with P0..P3, plus P0-lost {P1,P2,P3}) */
        for (size_t a = 0; a < k; a++) {
            for (size_t b = a + 1U; b < k; b++) {
                for (size_t c = b + 1U; c < k; c++) {
                    memcpy(work, orig, k * len);
                    for (size_t j = 0; j < k; j++) present[j] = true;
                    present[a] = present[b] = present[c] = false;
                    memset(dec_ptrs[a], 0x55, len);
                    memset(dec_ptrs[b], 0x66, len);
                    memset(dec_ptrs[c], 0x77, len);
                    assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == 3);
                    assert(present[a] && present[b] && present[c] && memcmp(work, orig, k * len) == 0);

                    memcpy(work, orig, k * len);
                    for (size_t j = 0; j < k; j++) present[j] = true;
                    present[a] = present[b] = present[c] = false;
                    memset(dec_ptrs[a], 0x88, len);
                    memset(dec_ptrs[b], 0x99, len);
                    memset(dec_ptrs[c], 0xAA, len);
                    assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_no_p0) == 3);
                    assert(present[a] && present[b] && present[c] && memcmp(work, orig, k * len) == 0);
                }
            }
        }

        /* All C(8,4) = 70 patterns */
        for (size_t a = 0; a < k; a++) {
            for (size_t b = a + 1U; b < k; b++) {
                for (size_t c = b + 1U; c < k; c++) {
                    for (size_t d = c + 1U; d < k; d++) {
                        memcpy(work, orig, k * len);
                        for (size_t j = 0; j < k; j++) present[j] = true;
                        present[a] = present[b] = present[c] = present[d] = false;
                        memset(dec_ptrs[a], 0xBB, len);
                        memset(dec_ptrs[b], 0xCC, len);
                        memset(dec_ptrs[c], 0xDD, len);
                        memset(dec_ptrs[d], 0xEE, len);
                        assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == 4);
                        assert(present[a] && present[b] && present[c] && present[d]);
                        assert(memcmp(work, orig, k * len) == 0);
                    }
                }
            }
        }

        free(orig_raw);
        free(work_raw);
        free(par_raw);
    }

    /* RS(10,2) all C(10,2) = 45 patterns at unaligned 1446 B */
    {
        const size_t k = 10U, m = 2U, len = 1446U;
        uint8_t *orig_raw = (uint8_t *)malloc(k * len + 16U);
        uint8_t *work_raw = (uint8_t *)malloc(k * len + 16U);
        uint8_t *par_raw  = (uint8_t *)malloc(m * len + 16U);
        assert(orig_raw && work_raw && par_raw);

        uint8_t *orig = orig_raw + 1U;
        uint8_t *work = work_raw + 2U;
        uint8_t *par  = par_raw + 3U;
        for (size_t i = 0; i < k * len; i++) {
            orig[i] = (uint8_t)((i * 109U + 0x17U) & 0xFFU);
        }

        const uint8_t *enc_ptrs[FEC_RS_MAX_K];
        uint8_t *dec_ptrs[FEC_RS_MAX_K];
        uint8_t *par_out[FEC_RS_MAX_M] = { par, par + len, NULL, NULL };
        const uint8_t *par_in[FEC_RS_MAX_M] = { par, par + len, NULL, NULL };
        for (size_t j = 0; j < k; j++) {
            enc_ptrs[j] = orig + j * len;
            dec_ptrs[j] = work + j * len;
        }
        fec_rs_encode(enc_ptrs, k, m, len, par_out);

        bool present[FEC_RS_MAX_K];
        for (size_t a = 0; a < k; a++) {
            for (size_t b = a + 1U; b < k; b++) {
                memcpy(work, orig, k * len);
                for (size_t j = 0; j < k; j++) present[j] = true;
                present[a] = present[b] = false;
                memset(dec_ptrs[a], 0xF0, len);
                memset(dec_ptrs[b], 0x0F, len);
                assert(fec_rs_decode(dec_ptrs, present, k, m, len, par_in) == 2);
                assert(present[a] && present[b] && memcmp(work, orig, k * len) == 0);
            }
        }

        free(orig_raw);
        free(work_raw);
        free(par_raw);
    }
}


static void test_simd_ab_metrics(void) {
    /* 1. Single-core (C6) CPU delta */
    uint32_t prev_idle1[2] = { 1000U, 0U };
    uint32_t cur_idle1[2]  = { 1400U, 0U };
    simd_ab_cpu_t cpu;
    assert(simd_ab_compute_cpu_delta(2000U, 3000U, prev_idle1, cur_idle1, 1U, &cpu));
    assert(cpu.valid);
    assert(cpu.num_cores == 1U);
    assert(cpu.total_pct > 59.9f && cpu.total_pct < 60.1f);
    assert(cpu.core_pct[0] > 59.9f && cpu.core_pct[0] < 60.1f);

    /* 2. Dual-core (S3) CPU delta + 32-bit wrap-around */
    uint32_t prev_idle2[2] = { 0xFFFFFF00U, 0xFFFFFE00U };
    uint32_t cur_idle2[2]  = { 0x00000000U, 0x00000100U }; /* d_idle = 256, 768 */
    assert(simd_ab_compute_cpu_delta(0xFFFFFC00U, 0x00000000U, prev_idle2, cur_idle2, 2U, &cpu)); /* d_total = 1024 */
    assert(cpu.valid);
    assert(cpu.num_cores == 2U);
    assert(cpu.core_pct[0] > 74.9f && cpu.core_pct[0] < 75.1f); /* 1 - 256/1024 = 75% */
    assert(cpu.core_pct[1] > 24.9f && cpu.core_pct[1] < 25.1f); /* 1 - 768/1024 = 25% */
    assert(cpu.total_pct   > 49.9f && cpu.total_pct   < 50.1f); /* avg = 50% */

    /* 3. Zero delta & invalid args */
    assert(!simd_ab_compute_cpu_delta(5000U, 5000U, prev_idle1, cur_idle1, 1U, &cpu));
    assert(!cpu.valid);
    assert(!simd_ab_compute_cpu_delta(1000U, 2000U, prev_idle1, cur_idle1, 0U, &cpu));
    assert(!simd_ab_compute_cpu_delta(1000U, 2000U, prev_idle1, cur_idle1, 3U, &cpu));

    /* 4. FEC cycle counters */
    simd_ab_fec_reset();
    simd_ab_fec_record_encode_cycles(2400U); /* 10 us @ 240 MHz */
    simd_ab_fec_record_encode_cycles(4800U); /* 20 us @ 240 MHz */
    simd_ab_fec_record_decode_cycles(7200U); /* 30 us @ 240 MHz */
    simd_ab_fec_snap_t snap;
    simd_ab_fec_snapshot(&snap);
    assert(snap.enc_calls == 2ULL && snap.enc_cycles == 7200ULL);
    assert(snap.dec_calls == 1ULL && snap.dec_cycles == 7200ULL);

    /* 5. Line formatting (S3 dual-core PIE) */
    simd_ab_cpu_t s3_cpu = { .valid = true, .num_cores = 2U, .total_pct = 42.5f, .core_pct = { 65.0f, 20.0f } };
    simd_ab_temp_t temp = { .valid = true, .celsius = 54.2f };
    simd_ab_fec_snap_t win = { .enc_calls = 1ULL, .enc_cycles = 4800ULL, .dec_calls = 0ULL, .dec_cycles = 0ULL };
    char line[280];
    int n = simd_ab_format_line(line, sizeof(line), "BENCH_TX", "esp32s3_pie", 25.40,
                                &s3_cpu, &temp, &snap, &win, 240U);
    assert(n > 0 && (size_t)n < sizeof(line));
    assert(strstr(line, "SIMD_AB[BENCH_TX backend=esp32s3_pie]") != NULL);
    assert(strstr(line, "tp=25.40Mbps") != NULL);
    assert(strstr(line, "cpu=42.5%(c0=65.0%,c1=20.0%)") != NULL);
    assert(strstr(line, "temp=54.2C") != NULL);
    assert(strstr(line, "fec_enc: n=2 cum=30us avg=15.00us (win: n=1 avg=20.00us)") != NULL);
    assert(strstr(line, "fec_dec: n=1 cum=30us avg=30.00us") != NULL);

    /* 6. Line formatting (C6 single-core C-opt + n/a fallbacks) */
    simd_ab_cpu_t c6_cpu = { .valid = false };
    simd_ab_temp_t no_temp = { .valid = false };
    n = simd_ab_format_line(line, sizeof(line), "BENCH_RX", "c_opt", 21.70,
                            &c6_cpu, &no_temp, &snap, NULL, 160U);
    assert(n > 0 && (size_t)n < sizeof(line));
    assert(strstr(line, "SIMD_AB[BENCH_RX backend=c_opt]") != NULL);
    assert(strstr(line, "cpu=n/a") != NULL);
    assert(strstr(line, "temp=n/a") != NULL);

    simd_ab_fec_reset();
    simd_ab_fec_snapshot(&snap);
    assert(snap.enc_calls == 0ULL && snap.dec_calls == 0ULL);
}


static void test_video_fps_and_rate_fixes(void) {
    /* 1. 500 ms epoch FPS normalization: 15 frames in 0.5 s == 30.0 FPS */
    double fps = vid_adapt_compute_tx_fps(15U, 0.5);
    assert(fps > 29.9 && fps < 30.1);
    assert(vid_adapt_compute_tx_fps(16U, 0.5) > 31.9 && vid_adapt_compute_tx_fps(16U, 0.5) < 32.1);
    assert(vid_adapt_compute_tx_fps(15U, 0.0) == 0.0);

    /* 2. Unsaturated app-limited video (5.25 Mbps, PER=0%, stale=0) must NOT feed goodput to rate_ctrl */
    assert(vid_adapt_rate_ctrl_goodput_mbps(5.25, 0.0f, 0U) == 0.0f);
    assert(vid_adapt_rate_ctrl_goodput_mbps(5.25, 1.9f, 0U) == 0.0f);
    /* Congested/lossy video MUST feed goodput to rate_ctrl */
    assert(vid_adapt_rate_ctrl_goodput_mbps(5.25, 2.0f, 0U) > 5.2f);
    assert(vid_adapt_rate_ctrl_goodput_mbps(5.25, 0.0f, 1U) > 5.2f);

    /* End-to-end check: unsaturated 5.25 Mbps at HT20 MCS7L (rung 7, HT20 ceiling) with PER=0%, SNR=31 dB must HOLD, not down-probe */
    rate_ctrl_state_t rc;
    rate_ctrl_init(&rc, 7, false);
    for (int i = 0; i < 12; i++) {
        float gp = vid_adapt_rate_ctrl_goodput_mbps(5.25, 0.0f, 0U);
        rate_ctrl_action_t act = rate_ctrl_step_ex(&rc, 31, 0.0f, gp, 0U, 0U, 0U, 31);
        assert(act == RATE_ACT_HOLD);
        assert(rc.rung == 7);
    }

    /* Contrast: feeding ungated 5.25 Mbps into rate_ctrl_step_ex triggers false down-probe within 2 epochs */
    rate_ctrl_state_t rc_ungated;
    rate_ctrl_init(&rc_ungated, 7, false);
    bool down_probed = false;
    for (int i = 0; i < 4; i++) {
        rate_ctrl_action_t act = rate_ctrl_step_ex(&rc_ungated, 31, 0.0f, 5.25f, 0U, 0U, 0U, 31);
        if (act == RATE_ACT_FAST_DOWN && rc_ungated.rung < 7) {
            down_probed = true;
            break;
        }
    }
    assert(down_probed);

    /* 3. With allow_ht40=true from initial HT20 MCS7L, clean epoch upgrades to HT40 MCS4L (rung 8) at SNR>=32 dB */
    rate_ctrl_state_t rc_ht40;
    rate_ctrl_init(&rc_ht40, 7, true);
    bool upgraded_ht40 = false;
    for (int i = 0; i < 8; i++) {
        float gp = vid_adapt_rate_ctrl_goodput_mbps(5.25, 0.0f, 0U);
        rate_ctrl_action_t act = rate_ctrl_step_ex(&rc_ht40, 36, 0.0f, gp, 0U, 0U, 0U, 36);
        if (act == RATE_ACT_BW_UP && rc_ht40.rung == 8) {
            upgraded_ht40 = true;
            break;
        }
    }
    assert(upgraded_ht40);

    /* 4. H1: Low-SNR link (23..31 dB) with allow_ht40=true must NOT jump to HT40 MCS4L (rung 8);
     *    rungs 4..6 may still step up within HT20 when SNR supports the next HT20 rung. */
    const int low_snrs[] = { 23, 25, 28, 31 };
    for (size_t s = 0; s < sizeof(low_snrs) / sizeof(low_snrs[0]); s++) {
        int snr = low_snrs[s];
        int init_r = rate_ctrl_choose_initial_rung(snr, true);
        assert(init_r <= RATE_CTRL_MAX_HT20_RUNG);
        rate_ctrl_state_t rc_low;
        rate_ctrl_init(&rc_low, init_r, true);
        for (int i = 0; i < 12; i++) {
            float gp = vid_adapt_rate_ctrl_goodput_mbps(5.25, 0.0f, 0U);
            rate_ctrl_action_t act = rate_ctrl_step_ex(&rc_low, snr, 0.0f, gp, 0U, 0U, 0U, snr);
            assert(act != RATE_ACT_BW_UP);
            assert(rc_low.rung <= RATE_CTRL_MAX_HT20_RUNG);
        }
    }

    /* 5. H2: RX HT40 listening secondary channel across handshake and VID_MSG_CH_SWITCH */
    assert(chan_select_rx_listen_sec(1U, false, CHAN_SEC_NONE) == CHAN_SEC_ABOVE);
    assert(chan_select_rx_listen_sec(6U, false, CHAN_SEC_NONE) == CHAN_SEC_ABOVE);
    assert(chan_select_rx_listen_sec(11U, false, CHAN_SEC_NONE) == CHAN_SEC_BELOW);
    assert(chan_select_rx_listen_sec(13U, false, CHAN_SEC_NONE) == CHAN_SEC_BELOW);
    /* Preserve explicit HT40 secondary (e.g. Ch6- from auto-scan candidate) */
    assert(chan_select_rx_listen_sec(6U, true, CHAN_SEC_BELOW) == CHAN_SEC_BELOW);
    /* Fallback to deterministic JP secondary if HT40 flag set but sec is NONE */
    assert(chan_select_rx_listen_sec(13U, true, CHAN_SEC_NONE) == CHAN_SEC_BELOW);
    assert(chan_select_rx_listen_sec(0U, false, CHAN_SEC_NONE) == CHAN_SEC_NONE);

    /* 6. M1: Clean unsaturated video still preserves link_obs airtime telemetry (CLEAN, not IDLE)
     *    and shares the same saturation predicate for chan_retreat. */
    assert(!vid_adapt_is_link_saturated(0.0f, 0U));
    assert(!vid_adapt_is_link_saturated(1.9f, 0U));
    assert(vid_adapt_is_link_saturated(2.0f, 0U));
    assert(vid_adapt_is_link_saturated(0.0f, 1U));
    /* Simulate 200 packets at HT20 MCS7L (ideal 520 us/pkt) taking 104 ms active airtime -> CLEAN */
    link_obs_t clean_obs = link_obs_compute(7, 200U, 0U, 104000ULL, 0.0f, 0U, 0U, 0U, 0U, 200U);
    assert(clean_obs.regime == LINK_OBS_CLEAN);
    assert(clean_obs.air_infl > 0.9f && clean_obs.air_infl < 1.1f);
}


static void test_sleep_now_cmd_and_remote(void) {
    /* 1. Duration resolution: explicit > saved NVS > default IDLE_SLEEP_WAKE_PERIOD_S (15 s) */
    assert(idle_sleep_resolve_now_sec(0U, 0U) == IDLE_SLEEP_WAKE_PERIOD_S);
    assert(idle_sleep_resolve_now_sec(0U, 120U) == 120U);
    assert(idle_sleep_resolve_now_sec(60U, 120U) == 60U);
    assert(idle_sleep_resolve_now_sec(5U, 120U) == 120U);  /* < min_s ignored -> saved */
    assert(idle_sleep_resolve_now_sec(5U, 0U) == IDLE_SLEEP_WAKE_PERIOD_S);

    /* 2. CLI parsing: local `sleep now [sec]` and `remote sleep now [sec]` */
    rt_cfg_cmd_t c = rt_cfg_parse_line("sleep now");
    assert(c.type == RT_CFG_CMD_SLEEP_NOW && c.sleep_sec == 0U);
    c = rt_cfg_parse_line("SLEEP NOW 300");
    assert(c.type == RT_CFG_CMD_SLEEP_NOW && c.sleep_sec == 300U);
    c = rt_cfg_parse_line("sleep now 5");
    assert(c.type == RT_CFG_CMD_INVALID);
    c = rt_cfg_parse_line("sleep now 0");
    assert(c.type == RT_CFG_CMD_INVALID);

    c = rt_cfg_parse_line("remote sleep now");
    assert(c.type == RT_CFG_CMD_REMOTE_SLEEP_NOW && c.sleep_sec == 0U);
    c = rt_cfg_parse_line("remote sleep now 180");
    assert(c.type == RT_CFG_CMD_REMOTE_SLEEP_NOW && c.sleep_sec == 180U);
    c = rt_cfg_parse_line("remote sleep now 5");
    assert(c.type == RT_CFG_CMD_INVALID);

    /* 3. Remote cfg wire encode/decode (plain & HMAC-SHA256 auth) */
    assert(remote_cfg_op_valid((uint8_t)REMOTE_CFG_OP_SLEEP_NOW, 0U));
    assert(remote_cfg_op_valid((uint8_t)REMOTE_CFG_OP_SLEEP_NOW, 60U));
    assert(!remote_cfg_op_valid((uint8_t)REMOTE_CFG_OP_SLEEP_NOW, 5U));
    assert(strcmp(remote_cfg_op_name(REMOTE_CFG_OP_SLEEP_NOW), "sleep_now") == 0);

    uint8_t wire[sizeof(remote_cfg_auth_req_t)];
    size_t n = remote_cfg_encode_req(wire, sizeof(wire), REMOTE_CFG_OP_SLEEP_NOW, 0U, 42U);
    assert(n == sizeof(remote_cfg_req_t));
    remote_cfg_req_t req;
    assert(remote_cfg_decode_req(wire, n, &req));
    assert(req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW && req.arg0 == 0U && req.seq == 42U);

    uint8_t psk[32];
    memset(psk, 0x5A, sizeof(psk));
    n = remote_cfg_encode_auth_req(wire, sizeof(wire), REMOTE_CFG_OP_SLEEP_NOW, 90U, 43U, 0x12345678ULL, psk);
    assert(n == sizeof(remote_cfg_auth_req_t));
    mega_auth_state_t ctx;
    mega_auth_init(&ctx);
    assert(mega_auth_set_psk(&ctx, psk, true));
    uint64_t nonce_out = 0U;
    assert(remote_cfg_decode_req_ex(wire, n, &ctx, &req, &nonce_out));
    assert(req.op == (uint8_t)REMOTE_CFG_OP_SLEEP_NOW && req.arg0 == 90U && nonce_out == 0x12345678ULL);
}

static void test_bcast_beacon(void) {
    assert(sizeof(bcast_beacon_t) == 28U);
    assert(sizeof(bcast_beacon_auth_t) == 52U);

    bcast_beacon_t in;
    memset(&in, 0, sizeof(in));
    in.group_id  = 7U;
    in.stream_id = BCAST_STREAM_VIDEO;
    in.channel   = 13U;
    in.second_ch = (uint8_t)CHAN_SEC_BELOW;
    in.bw        = BCAST_BW_HT40;
    in.rung      = 9U;
    in.fec_k     = 8U;
    in.fec_m     = 2U;
    in.fec_d     = 2U;
    in.pace_us   = 120U;
    in.seq       = 42U;
    in.flags     = BCAST_BEACON_FLAG_LEADER_FB;

    /* 1. Unauthenticated v1 encode/decode round-trip */
    uint8_t wire[sizeof(bcast_beacon_auth_t)];
    size_t n = bcast_beacon_encode(wire, sizeof(wire), &in);
    assert(n == sizeof(bcast_beacon_t));
    bcast_beacon_t out;
    assert(bcast_beacon_decode(wire, n, &out));
    assert(out.magic == BCAST_BEACON_MAGIC && out.version == BCAST_BEACON_VERSION);
    assert(out.group_id == 7U && out.stream_id == BCAST_STREAM_VIDEO);
    assert(out.channel == 13U && out.second_ch == (uint8_t)CHAN_SEC_BELOW && out.bw == BCAST_BW_HT40);
    assert(out.rung == 9U && out.fec_k == 8U && out.fec_m == 2U && out.fec_d == 2U);
    assert(out.pace_us == 120U && out.seq == 42U);
    assert((out.flags & BCAST_BEACON_FLAG_HT40) != 0U);
    assert((out.flags & BCAST_BEACON_FLAG_LEADER_FB) != 0U);
    assert((out.flags & BCAST_BEACON_FLAG_AUTH) == 0U);

    /* CRC corruption & truncation rejected */
    wire[10] ^= 0x01U;
    assert(!bcast_beacon_decode(wire, n, &out));
    wire[10] ^= 0x01U;
    assert(!bcast_beacon_decode(wire, n - 1U, &out));

    /* 2. HT20 valid + invalid field rejections */
    bcast_beacon_t ht20 = in;
    ht20.bw = BCAST_BW_HT20;
    ht20.second_ch = (uint8_t)CHAN_SEC_NONE;
    ht20.rung = 7U;
    assert(bcast_beacon_encode(wire, sizeof(wire), &ht20) == sizeof(bcast_beacon_t));
    assert(bcast_beacon_decode(wire, sizeof(bcast_beacon_t), &out));
    assert((out.flags & BCAST_BEACON_FLAG_HT40) == 0U);

    bcast_beacon_t bad = in;
    bad.channel = 0U;   assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.channel = 14U; assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.bw = 0U;       assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.second_ch = (uint8_t)CHAN_SEC_NONE; assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = ht20; bad.second_ch = (uint8_t)CHAN_SEC_BELOW; assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.rung = 13U;    assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.fec_k = 3U;    assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.fec_m = 5U;    assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.fec_d = 0U;    assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);
    bad = in; bad.fec_d = 3U;    assert(bcast_beacon_encode(wire, sizeof(wire), &bad) == 0U);

    /* 3. Authenticated v2 (mega_auth HMAC-SHA256 + anti-replay window) */
    uint8_t psk[MEGA_AUTH_PSK_LEN], bad_psk[MEGA_AUTH_PSK_LEN];
    for (size_t i = 0U; i < MEGA_AUTH_PSK_LEN; i++) {
        psk[i] = (uint8_t)(0x30U + i);
        bad_psk[i] = (uint8_t)(0xA0U + i);
    }
    mega_auth_state_t rx_auth;
    mega_auth_init(&rx_auth);
    assert(mega_auth_set_psk(&rx_auth, psk, true));

    uint64_t n1 = ((uint64_t)1U << 32) | 10U;
    size_t an = bcast_beacon_encode_auth(wire, sizeof(wire), &in, n1, psk);
    assert(an == sizeof(bcast_beacon_auth_t));
    uint64_t got_nonce = 0U;
    assert(bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce));
    assert(got_nonce == n1 && out.version == BCAST_BEACON_VERSION_AUTH);
    assert((out.flags & BCAST_BEACON_FLAG_AUTH) != 0U);

    /* Replay rejected */
    assert(!bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce));
    /* Out-of-order within 64-entry window accepted once */
    uint64_t n_old = ((uint64_t)1U << 32) | 9U;
    an = bcast_beacon_encode_auth(wire, sizeof(wire), &in, n_old, psk);
    assert(bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce) && got_nonce == n_old);
    assert(!bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce));

    /* Tampered payload and wrong PSK rejected */
    uint64_t n2 = ((uint64_t)1U << 32) | 11U;
    an = bcast_beacon_encode_auth(wire, sizeof(wire), &in, n2, psk);
    wire[6] ^= 0x01U; /* tamper group_id */
    assert(!bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce));
    an = bcast_beacon_encode_auth(wire, sizeof(wire), &in, n2, bad_psk);
    assert(!bcast_beacon_decode_ex(wire, an, &rx_auth, &out, &got_nonce));

    /* Plain v1 rejected when required=true, accepted when required=false */
    size_t pn = bcast_beacon_encode(wire, sizeof(wire), &in);
    assert(!bcast_beacon_decode_ex(wire, pn, &rx_auth, &out, &got_nonce));
    rx_auth.required = false;
    assert(bcast_beacon_decode_ex(wire, pn, &rx_auth, &out, &got_nonce) && got_nonce == 0U);

    /* 4. Group & stream filtering + FVI2 chunk group tag */
    bcast_group_filter_t flt;
    bcast_group_filter_init(&flt, 7U, BCAST_STREAM_VIDEO);
    assert(bcast_beacon_matches_filter(&in, &flt));
    assert(bcast_chunk_group_matches(bcast_group_chunk_tag(7U), &flt));
    assert(!bcast_chunk_group_matches(bcast_group_chunk_tag(8U), &flt));
    assert(!bcast_chunk_group_matches(0U, &flt));

    bcast_beacon_t other = in;
    other.group_id = 8U;
    assert(!bcast_beacon_matches_filter(&other, &flt));
    other = in; other.stream_id = BCAST_STREAM_STILL;
    assert(!bcast_beacon_matches_filter(&other, &flt));

    bcast_group_filter_init(&flt, BCAST_GROUP_ANY, BCAST_STREAM_ANY);
    assert(bcast_beacon_matches_filter(&in, &flt));
    assert(bcast_beacon_matches_filter(&other, &flt));
    assert(bcast_chunk_group_matches(0U, &flt));
    assert(bcast_chunk_group_matches(42U, &flt));

    /* 5. Passive/null-sink RX performance stats packet (BSTS v1/v2) */
    assert(sizeof(bcast_rx_stats_t) == 52U);
    assert(sizeof(bcast_rx_stats_auth_t) == 76U);
    bcast_rx_stats_t st_in;
    memset(&st_in, 0, sizeof(st_in));
    st_in.flags         = BCAST_STATS_FLAG_NULL_SINK | BCAST_STATS_FLAG_PASSIVE;
    st_in.group_id      = 1U;
    st_in.stream_id     = BCAST_STREAM_VIDEO;
    st_in.channel       = 13U;
    st_in.rssi_dbm      = -58;
    st_in.fps_x10       = 295U;
    st_in.reasm_avg_ms  = 7U;
    st_in.reasm_p95_ms  = 16U;
    st_in.reasm_max_ms  = 24U;
    st_in.join_ms       = 420U;
    st_in.frames_ok     = 1770U;
    st_in.frames_drop   = 5U;
    st_in.chunks_ok     = 24780U;
    st_in.chunks_lost   = 42U;
    st_in.fec_recovered = 37U;
    st_in.uptime_s      = 60U;

    uint8_t swire[sizeof(bcast_rx_stats_auth_t)];
    size_t sn = bcast_rx_stats_encode(swire, sizeof(swire), &st_in);
    assert(sn == sizeof(bcast_rx_stats_t));
    bcast_rx_stats_t st_out;
    assert(bcast_rx_stats_decode(swire, sn, &st_out));
    assert(st_out.magic == BCAST_STATS_MAGIC && st_out.version == BCAST_STATS_VERSION);
    assert(st_out.rssi_dbm == -58 && st_out.fps_x10 == 295U && st_out.join_ms == 420U);
    assert(st_out.frames_ok == 1770U && st_out.frames_drop == 5U);
    assert(st_out.chunks_ok == 24780U && st_out.chunks_lost == 42U && st_out.fec_recovered == 37U);
    assert(st_out.reasm_avg_ms == 7U && st_out.reasm_p95_ms == 16U && st_out.reasm_max_ms == 24U);
    swire[12] ^= 0x01U;
    assert(!bcast_rx_stats_decode(swire, sn, &st_out));

    mega_auth_state_t st_auth;
    mega_auth_init(&st_auth);
    assert(mega_auth_set_psk(&st_auth, psk, true));
    uint64_t sn1 = ((uint64_t)2U << 32) | 1U;
    size_t san = bcast_rx_stats_encode_auth(swire, sizeof(swire), &st_in, sn1, psk);
    assert(san == sizeof(bcast_rx_stats_auth_t));
    assert(bcast_rx_stats_decode_ex(swire, san, &st_auth, &st_out, &got_nonce));
    assert(got_nonce == sn1 && (st_out.flags & BCAST_STATS_FLAG_AUTH) != 0U);
    assert(!bcast_rx_stats_decode_ex(swire, san, &st_auth, &st_out, &got_nonce)); /* replay */
    assert(!bcast_rx_stats_decode_ex(swire, sn, &st_auth, &st_out, &got_nonce)); /* truncated/plain */
}

static void test_bcast_adapt(void) {
    bcast_adapt_state_t st;
    bcast_adapt_init(&st, 8U);
    assert(st.fec_m == 2U && st.pace_level == 0U && st.pace_us == 220U && !st.want_mcs_down);

    /* 1. Simultaneous M step-up (2->3) AND burst pace widen (220->400) on run>=2 */
    bcast_adapt_input_t in = {
        .pre_fec_loss_pct = 20.0f,
        .fec_recovered    = 4U,
        .residual_drops   = 1U,
        .rssi_dbm         = -60,
        .max_loss_run     = 3U,
        .est_chunks       = 20U,
        .has_feedback     = true,
    };
    assert(bcast_adapt_update(&st, &in));
    assert(st.fec_m == 3U && st.pace_level == 1U && st.pace_us == 400U && !st.want_mcs_down);

    /* 2. Dwell holds for 2 windows, then 3rd window steps M 3->4 and pace 400->700 */
    assert(!bcast_adapt_update(&st, &in));
    assert(!bcast_adapt_update(&st, &in));
    assert(bcast_adapt_update(&st, &in));
    assert(st.fec_m == 4U && st.pace_level == 2U && st.pace_us == 700U && !st.want_mcs_down);

    /* 3. After dwell at M=4 + pace=700, residual drops assert want_mcs_down */
    assert(!bcast_adapt_update(&st, &in));
    assert(!bcast_adapt_update(&st, &in));
    assert(bcast_adapt_update(&st, &in));
    assert(st.want_mcs_down);

    /* 4. Spread cap: 60 chunks -> max_pace = 30000/60 = 500 us */
    assert(bcast_adapt_pace_for_level(2U, 60U) == 500U);

    /* 5. Clean windows step pace down (700->400->220) and M down (4->3->2) */
    bcast_adapt_input_t clean = {
        .pre_fec_loss_pct = 0.5f,
        .fec_recovered    = 0U,
        .residual_drops   = 0U,
        .rssi_dbm         = -55,
        .max_loss_run     = 0U,
        .est_chunks       = 20U,
        .has_feedback     = true,
    };
    for (int i = 0; i < 12; i++) (void)bcast_adapt_update(&st, &clean);
    assert(st.fec_m == 2U && st.pace_level == 0U && st.pace_us == 220U && !st.want_mcs_down);

    /* 6. Leaderless fallback decays from M=3, pace=400 back to RS(8,2)D2 / 220us */
    assert(bcast_adapt_update(&st, &in));
    assert(st.fec_m == 3U && st.pace_level == 1U);
    bcast_adapt_input_t nofb = { .est_chunks = 20U, .has_feedback = false };
    for (int i = 0; i < 12; i++) (void)bcast_adapt_update(&st, &nofb);
    assert(st.fec_m == 2U && st.pace_level == 0U && st.pace_us == 220U);
}

int main(void) {
    test_simd_ab_metrics();
    test_mega_vec();
    test_mega_vec_lincomb();
    test_fec_rs_exhaustive_multi_loss();
    test_fec_rs_chunk_boundaries();
    test_fec_rs2_block(8, 256);
    test_fec_rs2_block(10, 197);
    test_fec_rs2_block(4, 33);
    test_fec_rs2_boundaries();
    test_vid_pacing_table();
    test_rate_ctrl();
    test_tx_tpc();
    test_link_obs();
    test_async_log_ring();
    test_rtt_probe_ctrl();
    test_rt_cfg();
    test_ota_proto();
    test_ota_service();
    test_mega_auth_and_security();
    test_bcast_beacon();
    test_bcast_adapt();
    test_rx_fb_trig();
    test_remote_cfg();
    test_idle_sleep();
    test_sleep_now_cmd_and_remote();
    test_tx_probe_acct();
    test_vid_adapt();
    test_video_fps_and_rate_fixes();
    test_latency_stats();
    test_chan_select();
    test_chan_retreat();
    test_bench_fec();
    test_chan_airtime();
    test_still_session();
    test_fec_rs4_cauchy(8, 256);
    test_fec_rs4_cauchy(12, 197);
    test_fec_rs4_cauchy(4, 33);
    test_fec_adapt();
    test_still_session_rs4_interleaved();
    extern void test_moq_now_all(void);
    test_moq_now_all();
    printf("ALL CORE UNIT TESTS PASSED (RS(K,2) & Cauchy RS(K,4) FEC, adaptive FEC, D=2 burst interleaving, pacing, PER-driven MCS/BW, near-range immunity, non-draining probe isolation, legacy RX, fixed channel)\n");
    return 0;
}
