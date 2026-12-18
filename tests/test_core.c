// SPDX-License-Identifier: Apache-2.0
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chan_select.h"
#include "still_session.h"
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
    static const uint32_t ladder_pkt_us[9] = {
        2300, 1350, 1050, 850, 700, 600, 520, 460, 420
    };
    struct {
        int      rung;
        float    per_pct;
        bool     adaptive;
        uint32_t expected_us;
    } cases[] = {
        /* Lower HT20 rungs 0..6 always use ladder pkt_us regardless of PER / adaptive */
        { 0,  0.0f, true,  2300 },
        { 1,  0.0f, true,  1350 },
        { 2,  5.0f, true,  1050 },
        { 3, 12.0f, true,   850 },
        { 4,  0.0f, true,   700 },
        { 5,  0.0f, true,   600 },
        { 6,  0.0f, true,   520 },
        { 6, 20.0f, false,  520 },
        /* Rung 7 (HT40 MCS5) adaptive PER boundaries */
        { 7,  0.0f, true,     0 },
        { 7, 1.99f, true,     0 },
        { 7,  2.0f, true,   200 },
        { 7, 7.99f, true,   200 },
        { 7,  8.0f, true,   350 },
        { 7, 30.0f, true,   350 },
        /* Rung 8 (HT40 MCS7S) adaptive PER boundaries */
        { 8,  0.0f, true,     0 },
        { 8, 1.99f, true,     0 },
        { 8,  2.0f, true,   200 },
        { 8, 7.99f, true,   200 },
        { 8,  8.0f, true,   350 },
        /* Adaptive disabled falls back to ladder pkt_us even on rung 7..8 */
        { 7,  0.0f, false,  460 },
        { 8,  0.0f, false,  420 },
        { 8, 10.0f, false,  420 },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint32_t got = vid_pacing_compute_us(
            cases[i].rung, cases[i].per_pct, cases[i].adaptive,
            ladder_pkt_us[cases[i].rung]);
        assert(got == cases[i].expected_us);
    }
}

static void test_rate_ctrl(void) {
    /* Near-range (SNR >= 50 dB -> HT40 MCS7S, 44..49 dB -> HT40 MCS5); mid-range (<44 dB) caps at HT20 MCS2 */
    assert(rate_ctrl_choose_initial_rung(55, true) == 8);
    assert(rate_ctrl_choose_initial_rung(50, true) == 8);
    assert(rate_ctrl_choose_initial_rung(45, true) == 7);
    assert(rate_ctrl_choose_initial_rung(44, true) == 7);
    assert(rate_ctrl_choose_initial_rung(45, false) == 6);
    assert(rate_ctrl_choose_initial_rung(42, true) == 2); /* 5m RSSI -57 dBm -> HT20 MCS2 (no startup collapse) */
    assert(rate_ctrl_choose_initial_rung(30, true) == 2);
    assert(!rate_ctrl_rung_is_ht40(rate_ctrl_choose_initial_rung(30, true)));
    assert(rate_ctrl_choose_initial_rung(15, true) == 1); /* HT20 MCS1 */
    assert(rate_ctrl_choose_initial_rung(10, true) == 0); /* HT20 MCS0 */

    /* P3-1: agreed_bw <-> agreed_rung HT40 invariant across SNR -10..80 (HT40 starts at 44 dB) */
    for (int snr = -10; snr <= 80; snr++) {
        int r_ht40 = rate_ctrl_choose_initial_rung(snr, true);
        int r_ht20 = rate_ctrl_choose_initial_rung(snr, false);
        assert(!rate_ctrl_rung_is_ht40(r_ht20));
        if (snr < 44) {
            assert(!rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 <= 2);
        } else {
            assert(rate_ctrl_rung_is_ht40(r_ht40));
            assert(r_ht40 >= RATE_CTRL_FIRST_HT40_RUNG);
        }
    }

    /* Field regression: near-range PER 0%, SNR 80 dB, ctrl_rtt p95 = 10.7 ms (or even 25 ms)
     * must NEVER trigger FAST_DOWN when PER < 5% */
    {
        rate_ctrl_state_t near_st;
        rate_ctrl_init(&near_st, 8, true);
        uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8);
        for (int i = 0; i < 20; i++) {
            assert(rate_ctrl_step(&near_st, 80, 0.0f, 0.0f, 10700, 35, ref8) == RATE_ACT_HOLD);
            assert(near_st.rung == 8);
        }
        assert(rate_ctrl_step(&near_st, 80, 4.9f, 0.0f, 25000, 35, ref8) == RATE_ACT_HOLD);
        assert(near_st.rung == 8);
    }

    /* P3-1a: Initial HT20 session (e.g. 5m SNR 30 dB -> rung 2, allow_ht40=false) caps max_rung=6;
     * BW_UP is intentionally unreachable without re-handshake (RX remains on 20 MHz). */
    {
        int init_r = rate_ctrl_choose_initial_rung(30, true);
        assert(init_r == 2 && !rate_ctrl_rung_is_ht40(init_r));
        rate_ctrl_state_t ht20_st;
        rate_ctrl_init(&ht20_st, init_r, rate_ctrl_rung_is_ht40(init_r));
        assert(ht20_st.max_rung == RATE_CTRL_MAX_HT20_RUNG);
        /* Step up cleanly rung 2 -> 3 -> 4 -> 5 -> 6 (HT20 MCS7S) then stay capped at rung 6 */
        for (int target = 3; target <= 6; target++) {
            uint32_t ref = rate_ctrl_ctrl_rtt_ref_us(ht20_st.rung);
            for (int i = 0; i < 3; i++) {
                assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref) == RATE_ACT_SLOW_UP);
            assert(ht20_st.rung == target);
        }
        uint32_t ref6 = rate_ctrl_ctrl_rtt_ref_us(6);
        for (int i = 0; i < 10; i++) {
            assert(rate_ctrl_step(&ht20_st, 45, 0.0f, 0.0f, 2000, 30, ref6) == RATE_ACT_HOLD);
            assert(ht20_st.rung == 6);
        }
    }

    /* P2-B: Legacy RX path (ctrl_rtt_ref_us == 0, samples == 0) must still slow-up on PER/SNR */
    {
        rate_ctrl_state_t leg;
        rate_ctrl_init(&leg, 6, false);
        assert(rate_ctrl_step(&leg, 40, 20.0f, 0.0f, 0, 0, 0) == RATE_ACT_FAST_DOWN);
        assert(leg.rung == 5);
        assert(rate_ctrl_step(&leg, 40, 0.0f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        assert(rate_ctrl_step(&leg, 40, 0.0f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&leg, 40, 0.5f, 0.0f, 0, 0, 0) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&leg, 40, 0.5f, 0.0f, 0, 0, 0) == RATE_ACT_SLOW_UP);
        assert(leg.rung == 6);
    }

    /* Rung-scaled watermarks: 16/6 (3..8), 8/3 (1..2), 4/2 (0) */
    {
        int hi = 0, lo = 0;
        rate_ctrl_watermarks(8, &hi, &lo); assert(hi == 16 && lo == 6);
        rate_ctrl_watermarks(6, &hi, &lo); assert(hi == 16 && lo == 6);
        rate_ctrl_watermarks(5, &hi, &lo); assert(hi == 16 && lo == 6);
        rate_ctrl_watermarks(4, &hi, &lo); assert(hi == 16 && lo == 6);
        rate_ctrl_watermarks(3, &hi, &lo); assert(hi == 16 && lo == 6);
        rate_ctrl_watermarks(2, &hi, &lo); assert(hi ==  8 && lo == 3);
        rate_ctrl_watermarks(1, &hi, &lo); assert(hi ==  8 && lo == 3);
        rate_ctrl_watermarks(0, &hi, &lo); assert(hi ==  4 && lo == 2);
    }

    /* 5m field regression (MCS2 startup collapse must NEVER skip MCS1 to MCS0):
     * Starting at HT20 MCS2 (rung 2), severe PER=100% MUST step down only 1 rung to
     * HT20 MCS1 (rung 1, 13 Mbps) rather than jumping -2 rungs to MCS0 (6.5 Mbps),
     * and apply a 6-epoch cooldown on MCS2 to prevent immediate ping-pong. */
    {
        rate_ctrl_state_t m2;
        rate_ctrl_init(&m2, 2, false);
        uint32_t ref2 = rate_ctrl_ctrl_rtt_ref_us(2);
        uint32_t ref1 = rate_ctrl_ctrl_rtt_ref_us(1);
        assert(rate_ctrl_step(&m2, 30, 100.0f, 0.0f, 5000, 30, ref2) == RATE_ACT_FAST_DOWN);
        assert(m2.rung == 1); /* Landed on HT20 MCS1, NOT MCS0 */
        /* 2 holdoff + 3 clean epochs stay on MCS1; 4th clean probes MCS2, which if still failing reverts 1 rung with 8-epoch backoff */
        for (int i = 0; i < 5; i++) {
            assert(rate_ctrl_step(&m2, 30, 0.0f, 6.5f, 3000, 30, ref1) == RATE_ACT_HOLD);
            assert(m2.rung == 1);
        }
        assert(rate_ctrl_step(&m2, 30, 0.0f, 6.5f, 3000, 30, ref1) == RATE_ACT_SLOW_UP);
        assert(m2.rung == 2);
        assert(rate_ctrl_step(&m2, 30, 100.0f, 0.0f, 5000, 30, ref2) == RATE_ACT_FAST_DOWN);
        assert(m2.rung == 1 && m2.last_was_probe_revert && m2.probe_cooldown[2] == 8);
    }

    /* 5m field regression (hidden MAC HW retries at PER 0%):
     * MCS2 delivers 10.5 Mbps (PER 0%, SNR 42 dB), steps up to MCS3 where hidden HW retries
     * cut goodput to 5.5 Mbps while PER stays 0.0%. Goodput guard MUST immediately revert 1 rung
     * to MCS2 with exponential cooldown (8 -> 16 epochs) and NEVER promote to MCS4.
     * Conversely, when MCS3 improves goodput (10.5 -> 13.8 Mbps), probe succeeds and clears backoff. */
    {
        rate_ctrl_state_t gp;
        rate_ctrl_init(&gp, 2, false);
        uint32_t ref2 = rate_ctrl_ctrl_rtt_ref_us(2);
        uint32_t ref3 = rate_ctrl_ctrl_rtt_ref_us(3);
        for (int i = 0; i < 3; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(gp.rung == 3);
        /* Probe epoch at MCS3: PER=0.0% but goodput halved to 5.5 Mbps -> instant 1-rung revert */
        assert(rate_ctrl_step(&gp, 42, 0.0f, 5.5f, 4000, 30, ref3) == RATE_ACT_FAST_DOWN);
        assert(gp.rung == 2);
        assert(gp.last_was_probe_revert);
        assert(gp.probe_cooldown[3] == 8);
        /* Must hold at MCS2 during cooldown (8 epochs) and never step to MCS4 */
        for (int i = 0; i < 8; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
            assert(gp.rung == 2);
        }
        /* Next probe at MCS3 after cooldown (epoch 8 already counted 1 clean epoch): 2 more HOLDs then SLOW_UP */
        for (int i = 0; i < 2; i++) {
            assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&gp, 42, 0.0f, 10.5f, 3000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(gp.rung == 3);
        assert(rate_ctrl_step(&gp, 42, 0.0f, 13.8f, 3000, 30, ref3) == RATE_ACT_HOLD);
        assert(gp.rung == 3);
        assert(!gp.last_was_probe_revert);
        assert(gp.probe_fail_cnt[3] == 0);
        assert(gp.probe_cooldown[3] == 0);
    }

    /* 5m field regression (MCS0 deadlock): stuck at HT20 MCS0 (rung 0) with PER 0%, SNR 35 dB,
     * ctrl_rtt p95 = 40.2 ms..69.4 ms (n=38) MUST cleanly step up all the way to HT20 MCS7S (rung 6) */
    {
        rate_ctrl_state_t rec;
        rate_ctrl_init(&rec, 0, false);
        for (int target = 1; target <= RATE_CTRL_MAX_HT20_RUNG; target++) {
            uint32_t ref = rate_ctrl_ctrl_rtt_ref_us(rec.rung);
            for (int e = 0; e < 3; e++) {
                assert(rate_ctrl_step(&rec, 35, 0.0f, 0.0f, 40180, 38, ref) == RATE_ACT_HOLD);
            }
            assert(rate_ctrl_step(&rec, 35, 0.0f, 0.0f, 69380, 38, ref) == RATE_ACT_SLOW_UP);
            assert(rec.rung == target);
        }
    }

    /* Regression: SLOW_UP from MCS1 (rung 1) must step strictly +1 to MCS2 (rung 2), never skip to MCS3 */
    {
        rate_ctrl_state_t step1;
        rate_ctrl_init(&step1, 1, false);
        uint32_t ref1 = rate_ctrl_ctrl_rtt_ref_us(1);
        for (int e = 0; e < 3; e++) {
            assert(rate_ctrl_step(&step1, 29, 0.0f, 0.0f, 5000, 30, ref1) == RATE_ACT_HOLD);
            assert(step1.rung == 1);
        }
        assert(rate_ctrl_step(&step1, 29, 0.0f, 0.0f, 5000, 30, ref1) == RATE_ACT_SLOW_UP);
        assert(step1.rung == 2); /* HT20 MCS2, NOT MCS3 */
    }

    /* 5m field regression (MCS3 probe collapse -> MCS0 sawtooth):
     * Link stable at HT20 MCS2 (rung 2). SLOW_UP probes MCS3 (rung 3), which immediately
     * collapses with PER=85% (>=35%). Must revert ONLY 1 rung to MCS2 (never -2 to MCS0),
     * flag last_was_probe_revert for OLLA restore, and apply exponential cooldown (8->16->32). */
    {
        rate_ctrl_state_t pr;
        rate_ctrl_init(&pr, 2, false);
        uint32_t ref2 = rate_ctrl_ctrl_rtt_ref_us(2);
        uint32_t ref3 = rate_ctrl_ctrl_rtt_ref_us(3);

        /* 4 clean epochs at MCS2 -> SLOW_UP probe to MCS3 */
        for (int e = 0; e < 3; e++) {
            assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(pr.rung == 3 && pr.just_stepped_up);

        /* Probe epoch collapses with 85% PER -> 1-rung revert to MCS2 (NOT MCS0!), cooldown=8 */
        assert(rate_ctrl_step(&pr, 28, 85.0f, 0.0f, 8000, 30, ref3) == RATE_ACT_FAST_DOWN);
        assert(pr.rung == 2);
        assert(pr.last_was_probe_revert);
        assert(pr.probe_fail_cnt[3] == 1 && pr.probe_cooldown[3] == 8);

        /* Hold cleanly at MCS2 during all 8 cooldown epochs + 3 clean epochs (no premature re-probe) */
        for (int e = 0; e < 10; e++) {
            assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_HOLD);
            assert(pr.rung == 2);
        }
        /* Next clean epoch re-probes MCS3 */
        assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(pr.rung == 3);

        /* Second consecutive probe failure doubles cooldown to 16 */
        assert(rate_ctrl_step(&pr, 28, 90.0f, 0.0f, 8000, 30, ref3) == RATE_ACT_FAST_DOWN);
        assert(pr.rung == 2 && pr.last_was_probe_revert);
        assert(pr.probe_fail_cnt[3] == 2 && pr.probe_cooldown[3] == 16);

        /* After cooldown expires and MCS3 later succeeds, backoff resets to 0 */
        for (int e = 0; e < 18; e++) {
            assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_HOLD);
        }
        assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref2) == RATE_ACT_SLOW_UP);
        assert(pr.rung == 3);
        assert(rate_ctrl_step(&pr, 28, 0.0f, 0.0f, 8000, 30, ref3) == RATE_ACT_HOLD);
        assert(pr.rung == 3 && pr.probe_fail_cnt[3] == 0 && pr.probe_cooldown[3] == 0);
    }

    rate_ctrl_state_t st;
    rate_ctrl_init(&st, 8, true);
    uint32_t ref8 = rate_ctrl_ctrl_rtt_ref_us(8); /* 16*420 + 2000 = 8720 */
    assert(ref8 == 8720);

    /* Fast-down on high PER (>= 15%) from HT40 rung 8 -> rung 7 */
    rate_ctrl_action_t a = rate_ctrl_step(&st, 45, 18.0f, 0.0f, 3000, 30, ref8);
    assert(a == RATE_ACT_FAST_DOWN);
    assert(st.rung == 7);

    /* Severe PER (>= 35%) drops 2 rungs across HT40 -> HT20 boundary (7 -> 5) */
    uint32_t ref7 = rate_ctrl_ctrl_rtt_ref_us(7);
    a = rate_ctrl_step(&st, 45, 40.0f, 0.0f, 3000, 30, ref7);
    assert(a == RATE_ACT_BW_DOWN);
    assert(st.rung == 5);

    /* Holdoff suppresses immediate step-up even on clean epochs */
    uint32_t ref5 = rate_ctrl_ctrl_rtt_ref_us(5);
    a = rate_ctrl_step(&st, 45, 0.0f, 0.0f, 2000, 30, ref5);
    assert(a == RATE_ACT_HOLD && st.rung == 5);
    a = rate_ctrl_step(&st, 45, 0.0f, 0.0f, 2000, 30, ref5);
    assert(a == RATE_ACT_HOLD && st.rung == 5);

    /* Slow-up is PER + SNR driven (never blocked by high RTT or low RTT sample count) */
    for (int i = 0; i < 3; i++) {
        assert(rate_ctrl_step(&st, 45, 0.5f, 0.0f, 50000, 5, ref5) == RATE_ACT_HOLD);
    }
    a = rate_ctrl_step(&st, 45, 0.5f, 0.0f, 50000, 5, ref5);
    assert(a == RATE_ACT_SLOW_UP && st.rung == 6);

    /* 4 more clean epochs step up across HT20 -> HT40 boundary (6 -> 7) */
    uint32_t ref6 = rate_ctrl_ctrl_rtt_ref_us(6);
    for (int i = 0; i < 3; i++) {
        assert(rate_ctrl_step(&st, 45, 0.2f, 0.0f, 2000, 25, ref6) == RATE_ACT_HOLD);
    }
    a = rate_ctrl_step(&st, 45, 0.2f, 0.0f, 2000, 25, ref6);
    assert(a == RATE_ACT_BW_UP && st.rung == 7);

    /* RTT bloat fast-down requires PER >= 10% AND p95 > 5*ref AND n >= 20 */
    assert(rate_ctrl_step(&st, 45, 9.9f, 0.0f, ref7 * 6U, RATE_CTRL_MIN_RTT_SAMPLES, ref7) == RATE_ACT_HOLD);
    assert(st.rung == 7);
    assert(rate_ctrl_step(&st, 45, 11.0f, 0.0f, ref7 * 6U, RATE_CTRL_MIN_RTT_SAMPLES - 1, ref7) == RATE_ACT_HOLD);
    assert(st.rung == 7);
    assert(rate_ctrl_step(&st, 45, 11.0f, 0.0f, ref7 * 5U, RATE_CTRL_MIN_RTT_SAMPLES, ref7) == RATE_ACT_HOLD);
    assert(st.rung == 7);
    a = rate_ctrl_step(&st, 45, 11.0f, 0.0f, ref7 * 5U + 1U, RATE_CTRL_MIN_RTT_SAMPLES, ref7);
    assert(a == RATE_ACT_BW_DOWN && st.rung == 6);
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
    assert(st.olla_cdb == -1000); /* Probe successes did not inflate OLLA; floor clamped at -10 dB */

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
        vid_adapt_update(&st, 0.5f, 200, 0, 8);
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

    /* Auto-scan mode (rx=0, tx=0): picks lowest joint score */
    const uint16_t tx_sc[4] = { 100, 40, 20, 80 };
    const uint16_t rx_sc[4] = {  50, 90, 10, 30 };
    chan_select_result_t r = chan_select_resolve(0, 0, tx_sc, rx_sc, true);
    assert(r.primary_ch == 6 && r.second_ch == CHAN_SEC_BELOW);
    assert(r.source == CHAN_SRC_AUTO_SCAN && !r.fixed_mismatch);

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

    free(src);
    free(rx_buf);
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
    test_chan_select();
    test_chan_airtime();
    test_still_session();
    printf("ALL CORE UNIT TESTS PASSED (FEC, pacing, PER-driven MCS/BW, near-range immunity, non-draining probe isolation, legacy RX, fixed channel)\n");
    return 0;
}
