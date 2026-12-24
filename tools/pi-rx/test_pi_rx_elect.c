// SPDX-License-Identifier: Apache-2.0
#include "pi_rx_elect.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static pi_rx_state_t g_agg_master;
static pi_rx_state_t g_agg_vice;

/* Deliver a DIV_HB from `sender` to all other nodes in `nodes[0..n-1]` whose mask bit is set */
static void deliver_hb(pi_rx_elect_state_t *nodes, int n, int sender_idx,
                       uint32_t alive_mask, const pi_rx_div_hb_t *hb, uint32_t now_ms) {
    uint8_t wire[sizeof(pi_rx_div_hb_t)];
    size_t wlen = pi_rx_div_hb_encode(wire, sizeof(wire), hb);
    assert(wlen == sizeof(pi_rx_div_hb_t));

    pi_rx_div_hb_t dec;
    assert(pi_rx_div_hb_decode(wire, wlen, &dec));

    for (int i = 0; i < n; i++) {
        if (i == sender_idx) continue;
        if ((alive_mask & (1U << i)) == 0U) continue;
        (void)pi_rx_elect_on_hb(&nodes[i], &dec, now_ms);
    }
}

/* Simulate a cluster step at `now_ms`: tick all alive nodes and deliver emitted HBs */
static void sim_step(pi_rx_elect_state_t *nodes, int n, uint32_t alive_mask, uint32_t now_ms) {
    pi_rx_div_hb_t emitted[PI_RX_MAX_NODES];
    bool has_emitted[PI_RX_MAX_NODES];
    memset(has_emitted, 0, sizeof(has_emitted));

    for (int i = 0; i < n; i++) {
        if ((alive_mask & (1U << i)) == 0U) continue;
        has_emitted[i] = pi_rx_elect_tick(&nodes[i], now_ms, &emitted[i]);
    }
    for (int i = 0; i < n; i++) {
        if (has_emitted[i]) {
            deliver_hb(nodes, n, i, alive_mask, &emitted[i], now_ms);
        }
    }
}

static void test_hb_wire_roundtrip_and_validation(void) {
    pi_rx_div_hb_t hb;
    memset(&hb, 0, sizeof(hb));
    hb.magic        = PI_RX_HB_MAGIC;
    hb.version      = PI_RX_HB_VERSION;
    hb.node_id      = 2U;
    hb.agg_prio     = PI_RX_PRIO_RADXA_ZERO3W;
    hb.role         = (uint8_t)PI_RX_ROLE_MASTER;
    hb.flags        = PI_RX_HB_FLAG_RF_TX_CAP | PI_RX_HB_FLAG_NON_PREEMPT;
    hb.rx_rssi_dbm  = -54;
    hb.rx_loss_x10  = 45U;
    hb.master_id    = 2U;
    hb.vice_id      = 1U;
    hb.rf_leader_id = 3U;
    hb.epoch        = 7U;
    hb.seq          = 99U;
    hb.instance_id  = 0xDEADBEEFU;

    uint8_t wire[32];
    size_t n = pi_rx_div_hb_encode(wire, sizeof(wire), &hb);
    assert(n == 28U);

    pi_rx_div_hb_t dec;
    assert(pi_rx_div_hb_decode(wire, n, &dec));
    assert(dec.node_id == 2U && dec.agg_prio == 150U && dec.role == PI_RX_ROLE_MASTER);
    assert(dec.rx_rssi_dbm == -54 && dec.rx_loss_x10 == 45U);
    assert(dec.master_id == 2U && dec.vice_id == 1U && dec.rf_leader_id == 3U);
    assert(dec.epoch == 7U && dec.seq == 99U && dec.instance_id == 0xDEADBEEFU);

    /* Reject truncated, bad magic, bad node_id, bad role, zero instance_id */
    assert(!pi_rx_div_hb_decode(wire, 27U, &dec));
    wire[0] ^= 0xFFU;
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));
    wire[0] ^= 0xFFU;
    wire[5] = PI_RX_MAX_NODES;
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));
    wire[5] = 2U;
    wire[7] = 9U;
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));
    wire[7] = (uint8_t)PI_RX_ROLE_MASTER;
    wire[24] = wire[25] = wire[26] = wire[27] = 0U; /* instance_id == 0 */
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));

    /* Semantic invariants: MASTER with agg_prio=0, MASTER with wrong master_id, FORWARD with prio>0, loss>1000 */
    pi_rx_div_hb_t bad = hb;
    bad.agg_prio = 0U;
    assert(pi_rx_div_hb_encode(wire, sizeof(wire), &bad) == 28U);
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));

    bad = hb;
    bad.master_id = 1U;
    assert(pi_rx_div_hb_encode(wire, sizeof(wire), &bad) == 28U);
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));

    bad = hb;
    bad.role = (uint8_t)PI_RX_ROLE_FORWARD;
    bad.agg_prio = 50U;
    assert(pi_rx_div_hb_encode(wire, sizeof(wire), &bad) == 28U);
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));

    bad = hb;
    bad.rx_loss_x10 = 1001U;
    assert(pi_rx_div_hb_encode(wire, sizeof(wire), &bad) == 28U);
    assert(!pi_rx_div_hb_decode(wire, 28U, &dec));
}

static void test_cold_boot_priority_and_tiebreak(void) {
    /* 4 nodes: X390 (id=0, prio=200), Radxa (id=1, prio=150), Pi3A+ (id=2, prio=100), C6-fwd (id=3, prio=0) */
    pi_rx_elect_state_t nodes[4];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    pi_rx_elect_init(&nodes[2], 2U, PI_RX_PRIO_PI_3APLUS,    true,  true, 0U);
    pi_rx_elect_init(&nodes[3], 3U, PI_RX_PRIO_FORWARD_ONLY, true,  true, 0U);

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 4, 0x0FU, t);
    }

    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[0].master_id == 0U && nodes[0].vice_id == 1U);
    assert(nodes[1].role == PI_RX_ROLE_VICE   && nodes[1].master_id == 0U);
    assert(nodes[2].role == PI_RX_ROLE_BACKUP && nodes[2].master_id == 0U);
    assert(nodes[3].role == PI_RX_ROLE_FORWARD && nodes[3].master_id == 0U);
    assert(pi_rx_elect_should_subscribe_div1(&nodes[0]) && pi_rx_elect_should_emit_output(&nodes[0]));
    assert(pi_rx_elect_should_subscribe_div1(&nodes[1]) && !pi_rx_elect_should_emit_output(&nodes[1]));
    assert(!pi_rx_elect_should_subscribe_div1(&nodes[2]) && !pi_rx_elect_should_emit_output(&nodes[2]));
    assert(!pi_rx_elect_should_subscribe_div1(&nodes[3]) && !pi_rx_elect_should_emit_output(&nodes[3]));

    /* Equal-priority tie-break: lowest node_id wins */
    pi_rx_elect_state_t tie[2];
    pi_rx_elect_init(&tie[0], 1U, 150U, false, true, 0U);
    pi_rx_elect_init(&tie[1], 4U, 150U, false, true, 0U);
    for (uint32_t t = 0U; t <= 1500U; t += 10U) {
        sim_step(tie, 2, 0x03U, t);
    }
    assert(tie[0].role == PI_RX_ROLE_MASTER && tie[0].vice_id == 4U);
    assert(tie[1].role == PI_RX_ROLE_VICE   && tie[1].master_id == 1U);
}

static void test_two_node_failover_and_non_preemptive_rejoin(void) {
    pi_rx_elect_state_t nodes[2];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,      false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_PI_3APLUS, true,  true, 0U);

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[0].vice_id == 1U);
    assert(nodes[1].role == PI_RX_ROLE_VICE);

    /* Kill MASTER (Node 0) after t=1200ms -> VICE (Node 1) promotes exactly 300ms after last HB */
    uint32_t promote_at = nodes[1].last_master_hb_ms + PI_RX_HB_VICE_TIMEOUT_MS;
    assert(promote_at > 1200U && promote_at <= 1500U);
    for (uint32_t t = 1210U; t < promote_at; t += 10U) {
        sim_step(nodes, 2, 0x02U, t);
        assert(nodes[1].role == PI_RX_ROLE_VICE);
    }
    sim_step(nodes, 2, 0x02U, promote_at);
    assert(nodes[1].role == PI_RX_ROLE_MASTER);
    assert(nodes[1].master_id == 1U && nodes[1].promotions == 1U && nodes[1].epoch == 2U);

    /* Node 0 (higher prio 200) reboots at t=2000ms in sticky non-preemptive mode */
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390, false, true, 2000U);
    for (uint32_t t = 2000U; t <= 3200U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    /* Node 1 MUST stay MASTER (no glitch); Node 0 becomes warm VICE */
    assert(nodes[1].role == PI_RX_ROLE_MASTER && nodes[1].vice_id == 0U && nodes[1].demotions == 0U);
    assert(nodes[0].role == PI_RX_ROLE_VICE   && nodes[0].master_id == 1U && nodes[0].promotions == 0U);
}

static void test_preemptive_override(void) {
    pi_rx_elect_state_t nodes[2];
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_PI_3APLUS, false, true, 0U);
    for (uint32_t t = 0U; t <= 2000U; t += 10U) {
        sim_step(nodes, 2, 0x02U, t);
    }
    assert(nodes[1].role == PI_RX_ROLE_MASTER);

    /* Higher-priority Node 0 joins with non_preemptive=false -> takes MASTER cleanly */
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390, false, false, 2200U);
    for (uint32_t t = 2200U; t <= 2800U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[0].vice_id == 1U);
    assert(nodes[1].role == PI_RX_ROLE_VICE   && nodes[1].master_id == 0U && nodes[1].demotions == 1U);
}

static void test_double_failure_and_custom_priority_monotonic_skew(void) {
    /* 1. Strictly monotonic timeout formula across all custom priorities 1..255 and node_ids 0..7 */
    for (uint16_t p = 1U; p < 255U; p++) {
        uint32_t hi_worst = pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, (uint8_t)(p + 1U), PI_RX_MAX_NODES - 1U);
        uint32_t lo_best  = pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, (uint8_t)p, 0U);
        assert(hi_worst < lo_best);
    }
    /* Specifically verify REVIEW-elect M2 cases: (155, id=3) < (150, id=0) and (155, id=1) < (150, id=0) */
    assert(pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, 155U, 3U) <
           pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, 150U, 0U));
    assert(pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, 155U, 1U) <
           pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, 150U, 0U));

    /* 2. Double failure with custom priorities: Master(200,id=2) + Vice(156,id=1) die;
     *    survivors Backup(155,id=3) vs Backup(150,id=0) -> higher-priority (155,id=3) MUST win! */
    pi_rx_elect_state_t cnodes[4];
    pi_rx_elect_init(&cnodes[0], 0U, 150U, false, true, 0U);
    pi_rx_elect_init(&cnodes[1], 1U, 156U, false, true, 0U);
    pi_rx_elect_init(&cnodes[2], 2U, 200U, false, true, 0U);
    pi_rx_elect_init(&cnodes[3], 3U, 155U, false, true, 0U);
    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(cnodes, 4, 0x0FU, t);
    }
    assert(cnodes[2].role == PI_RX_ROLE_MASTER && cnodes[1].role == PI_RX_ROLE_VICE);
    for (uint32_t t = 1210U; t <= 3000U; t += 10U) {
        sim_step(cnodes, 4, 0x09U, t); /* only nodes 0(prio=150) & 3(prio=155) survive */
    }
    assert(cnodes[3].role == PI_RX_ROLE_MASTER && cnodes[3].vice_id == 0U && cnodes[3].split_brain_resolved == 0U);
    assert(cnodes[0].role == PI_RX_ROLE_VICE   && cnodes[0].master_id == 3U && cnodes[0].promotions == 0U);

    /* 3. Standard hardware tiers double failure (0=200, 1=150 die -> 2=100 beats 3=50) */
    pi_rx_elect_state_t nodes[4];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    pi_rx_elect_init(&nodes[2], 2U, PI_RX_PRIO_PI_3APLUS,    false, true, 0U);
    pi_rx_elect_init(&nodes[3], 3U, PI_RX_PRIO_PI_ZERO2W,    false, true, 0U);

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 4, 0x0FU, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[1].role == PI_RX_ROLE_VICE);
    for (uint32_t t = 1210U; t <= 3200U; t += 10U) {
        sim_step(nodes, 4, 0x0CU, t);
    }
    assert(nodes[2].role == PI_RX_ROLE_MASTER && nodes[2].vice_id == 3U && nodes[2].split_brain_resolved == 0U);
    assert(nodes[3].role == PI_RX_ROLE_VICE   && nodes[3].master_id == 2U && nodes[3].promotions == 0U);

    /* 4. Triple failure: 5 nodes, kill 0,1,2 -> 3 elects 4 as VICE */
    pi_rx_elect_state_t tnodes[5];
    pi_rx_elect_init(&tnodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&tnodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    pi_rx_elect_init(&tnodes[2], 2U, 120U,                    false, true, 0U);
    pi_rx_elect_init(&tnodes[3], 3U, PI_RX_PRIO_PI_3APLUS,    false, true, 0U);
    pi_rx_elect_init(&tnodes[4], 4U, PI_RX_PRIO_PI_ZERO2W,    false, true, 0U);
    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(tnodes, 5, 0x1FU, t);
    }
    assert(tnodes[0].role == PI_RX_ROLE_MASTER && tnodes[1].role == PI_RX_ROLE_VICE);
    for (uint32_t t = 1210U; t <= 3200U; t += 10U) {
        sim_step(tnodes, 5, 0x18U, t);
    }
    assert(tnodes[3].role == PI_RX_ROLE_MASTER && tnodes[3].vice_id == 4U && tnodes[3].split_brain_resolved == 0U);
    assert(tnodes[4].role == PI_RX_ROLE_VICE   && tnodes[4].master_id == 3U && tnodes[4].promotions == 0U);
}

static void test_split_brain_heal(void) {
    pi_rx_elect_state_t nodes[3];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    pi_rx_elect_init(&nodes[2], 2U, PI_RX_PRIO_PI_3APLUS,    false, true, 0U);

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[1].role == PI_RX_ROLE_VICE);

    /* Partition LAN: {0} isolated from {1, 2} for 1000ms */
    for (uint32_t t = 1210U; t <= 2200U; t += 10U) {
        sim_step(nodes, 3, 0x01U, t);
        sim_step(nodes, 3, 0x06U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER);
    assert(nodes[1].role == PI_RX_ROLE_MASTER && nodes[2].role == PI_RX_ROLE_VICE);
    assert(nodes[1].split_brain_resolved == 0U && nodes[2].promotions == 0U);

    /* Heal LAN -> within 200ms Node 0 stays MASTER and Node 1 demotes to VICE */
    for (uint32_t t = 2210U; t <= 2500U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[0].vice_id == 1U);
    assert(nodes[1].role == PI_RX_ROLE_VICE   && nodes[1].master_id == 0U && nodes[1].demotions == 1U);
    assert(nodes[1].split_brain_resolved >= 1U);
    assert(nodes[2].role == PI_RX_ROLE_BACKUP && nodes[2].master_id == 0U);
}

static void test_graceful_handoff_stale_replay_stray_and_early_clock(void) {
    pi_rx_elect_state_t nodes[3];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    pi_rx_elect_init(&nodes[2], 2U, PI_RX_PRIO_PI_3APLUS,    false, true, 0U);

    /* Capture Node 0's original startup seq=1 HB before it becomes MASTER */
    pi_rx_div_hb_t node0_startup_hb;
    assert(pi_rx_elect_tick(&nodes[0], 0U, &node0_startup_hb));
    assert(node0_startup_hb.seq == 1U && node0_startup_hb.role == PI_RX_ROLE_BACKUP);
    deliver_hb(nodes, 3, 0, 0x07U, &node0_startup_hb, 0U);

    for (uint32_t t = 10U; t <= 1200U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[1].role == PI_RX_ROLE_VICE && nodes[2].role == PI_RX_ROLE_BACKUP);

    /* 1. Stray HANDOFF from non-current master (node 4) MUST NOT promote VICE or disturb BACKUP */
    pi_rx_div_hb_t stray_ho;
    memset(&stray_ho, 0, sizeof(stray_ho));
    stray_ho.magic        = PI_RX_HB_MAGIC;
    stray_ho.version      = PI_RX_HB_VERSION;
    stray_ho.node_id      = 4U;
    stray_ho.agg_prio     = 180U;
    stray_ho.role         = (uint8_t)PI_RX_ROLE_MASTER;
    stray_ho.flags        = PI_RX_HB_FLAG_HANDOFF | PI_RX_HB_FLAG_NON_PREEMPT;
    stray_ho.master_id    = 4U;
    stray_ho.vice_id      = 1U;
    stray_ho.rf_leader_id = PI_RX_NODE_NONE;
    stray_ho.epoch        = 1U;
    stray_ho.seq          = 5U;
    stray_ho.instance_id  = 0x44444444U;

    uint32_t bkp_hb_before = nodes[2].last_master_hb_ms;
    assert(!pi_rx_elect_on_hb(&nodes[1], &stray_ho, 1202U));
    assert(nodes[1].role == PI_RX_ROLE_VICE && nodes[1].master_id == 0U && nodes[1].stale_hb_dropped == 1U);
    assert(!pi_rx_elect_on_hb(&nodes[2], &stray_ho, 1202U));
    assert(nodes[2].role == PI_RX_ROLE_BACKUP && nodes[2].last_master_hb_ms == bkp_hb_before);

    /* 2. Capture a pre-handoff MASTER HB from Node 0 before handoff */
    pi_rx_div_hb_t pre_ho_hb;
    memset(&pre_ho_hb, 0, sizeof(pre_ho_hb));
    pre_ho_hb.magic        = PI_RX_HB_MAGIC;
    pre_ho_hb.version      = PI_RX_HB_VERSION;
    pre_ho_hb.node_id      = 0U;
    pre_ho_hb.agg_prio     = PI_RX_PRIO_X390;
    pre_ho_hb.role         = (uint8_t)PI_RX_ROLE_MASTER;
    pre_ho_hb.flags        = PI_RX_HB_FLAG_NON_PREEMPT;
    pre_ho_hb.master_id    = 0U;
    pre_ho_hb.vice_id      = 1U;
    pre_ho_hb.rf_leader_id = PI_RX_NODE_NONE;
    pre_ho_hb.epoch        = nodes[0].epoch;
    pre_ho_hb.seq          = nodes[0].tx_seq;
    pre_ho_hb.instance_id  = nodes[0].instance_id;

    pi_rx_div_hb_t ho;
    assert(pi_rx_elect_build_handoff(&nodes[0], &ho));
    assert((ho.flags & PI_RX_HB_FLAG_HANDOFF) != 0U);

    /* Genuine HANDOFF promotes Node 1 immediately to MASTER (epoch=2) */
    assert(pi_rx_elect_on_hb(&nodes[1], &ho, 1205U));
    assert(nodes[1].role == PI_RX_ROLE_MASTER && nodes[1].handoffs == 1U && nodes[1].epoch == 2U);

    /* 3. Replaying Node 0's original startup seq=1 HB (same instance_id) MUST be dropped and
     *    MUST NOT clear handoff_active to let pre-handoff MASTER HB back in! (REVIEW-elect H1) */
    assert(!pi_rx_elect_on_hb(&nodes[1], &node0_startup_hb, 1210U));
    assert(nodes[1].peers[0].handoff_active);

    /* 4. Replaying delayed pre-handoff MASTER HB (epoch 1, seq-1 or seq+1) MUST be dropped */
    assert(!pi_rx_elect_on_hb(&nodes[1], &pre_ho_hb, 1215U));
    assert(nodes[1].role == PI_RX_ROLE_MASTER && nodes[1].demotions == 0U);
    pre_ho_hb.seq = ho.seq + 1U;
    assert(!pi_rx_elect_on_hb(&nodes[1], &pre_ho_hb, 1220U));
    assert(nodes[1].role == PI_RX_ROLE_MASTER && nodes[1].demotions == 0U);

    /* 5. Post-HANDOFF backup timer wrap-safety when now_ms < 300 (REVIEW-elect L1) */
    pi_rx_elect_state_t early_bkp;
    pi_rx_elect_init(&early_bkp, 2U, PI_RX_PRIO_X390, false, true, 10U);
    pi_rx_div_hb_t m_hb;
    memset(&m_hb, 0, sizeof(m_hb));
    m_hb.magic = PI_RX_HB_MAGIC; m_hb.version = PI_RX_HB_VERSION;
    m_hb.node_id = 0U; m_hb.agg_prio = 250U; m_hb.role = (uint8_t)PI_RX_ROLE_MASTER;
    m_hb.master_id = 0U; m_hb.vice_id = 1U; m_hb.rf_leader_id = PI_RX_NODE_NONE;
    m_hb.epoch = 1U; m_hb.seq = 1U; m_hb.instance_id = 0x11111111U;
    assert(pi_rx_elect_on_hb(&early_bkp, &m_hb, 20U));
    assert(early_bkp.role == PI_RX_ROLE_BACKUP && early_bkp.master_id == 0U);
    /* Master sends HANDOFF at now_ms = 50 (< 300): backup must promote after exact backup skew (no 250ms stall) */
    m_hb.flags = PI_RX_HB_FLAG_HANDOFF;
    m_hb.seq = 2U;
    assert(pi_rx_elect_on_hb(&early_bkp, &m_hb, 50U));
    uint32_t expected_skew = pi_rx_elect_failover_timeout_ms(PI_RX_ROLE_BACKUP, PI_RX_PRIO_X390, 2U) - PI_RX_HB_VICE_TIMEOUT_MS;
    pi_rx_div_hb_t out_hb;
    assert(!pi_rx_elect_tick(&early_bkp, 50U + expected_skew - 1U, &out_hb) || early_bkp.role == PI_RX_ROLE_BACKUP);
    assert(pi_rx_elect_tick(&early_bkp, 50U + expected_skew, &out_hb));
    assert(early_bkp.role == PI_RX_ROLE_MASTER);
}

static void test_reboot_with_lost_first_hb_recovers_via_instance_id(void) {
    /* REVIEW-elect H1: Node 1 has high prior last_seq (3600) and reboots; its first seq=1 HB is LOST.
     * Because the rebooted process has a fresh 32-bit instance_id, seq=2 MUST immediately re-admit
     * Node 1 as alive and warm VICE! */
    pi_rx_elect_state_t nodes[2];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, true,  true, 0U);

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[0].vice_id == 1U);

    /* Simulate long-running peer seq=3600 before reboot */
    nodes[0].peers[1].last_seq = 3600U;
    nodes[0].peers[1].last_epoch = 5U;

    /* Node 1 reboots at t=2000ms with a new 32-bit instance_id */
    uint32_t old_inst = nodes[1].instance_id;
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, true, true, 2000U);
    assert(nodes[1].instance_id != old_inst);

    /* Drop Node 1's first post-reboot heartbeat (seq=1) on the wire! */
    pi_rx_div_hb_t dropped_first;
    assert(pi_rx_elect_tick(&nodes[1], 2000U, &dropped_first));
    assert(dropped_first.seq == 1U);

    /* Advance cluster so Node 1 emits seq=2 at t=3000ms -> Node 0 MUST accept it & re-elect Node 1 as VICE */
    for (uint32_t t = 2010U; t <= 3500U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    assert(nodes[0].peers[1].alive);
    assert(nodes[0].peers[1].instance_id == nodes[1].instance_id);
    assert(nodes[0].vice_id == 1U && nodes[0].rf_leader_id == 1U);
    assert(nodes[1].role == PI_RX_ROLE_VICE && nodes[1].master_id == 0U);
}

static void test_duplicate_node_id_detection_and_resolution(void) {
    /* Two distinct processes misconfigured with the same node_id=0 (distinct 32-bit instance_ids) */
    pi_rx_elect_state_t dup[2];
    pi_rx_elect_init(&dup[0], 0U, PI_RX_PRIO_X390, false, true, 0U);
    pi_rx_elect_init(&dup[1], 0U, PI_RX_PRIO_X390, false, true, 0U);
    assert(dup[0].instance_id != dup[1].instance_id); /* auto-generated tokens must be distinct */
    pi_rx_elect_set_instance_id(&dup[0], 0x10000001U);
    pi_rx_elect_set_instance_id(&dup[1], 0x20000002U); /* higher instance_id wins tie */

    /* Own loopback (same instance_id) must be ignored cleanly */
    pi_rx_div_hb_t self_hb;
    assert(pi_rx_elect_tick(&dup[0], 0U, &self_hb));
    assert(!pi_rx_elect_on_hb(&dup[0], &self_hb, 0U));
    assert(dup[0].dup_node_id_detected == 0U);

    for (uint32_t t = 10U; t <= 1600U; t += 10U) {
        sim_step(dup, 2, 0x03U, t);
    }

    assert(dup[0].dup_node_id_conflict && dup[0].dup_node_id_detected > 0U);
    assert(dup[1].dup_node_id_conflict && dup[1].dup_node_id_detected > 0U);
    assert(dup[1].role == PI_RX_ROLE_MASTER);
    assert(dup[0].role != PI_RX_ROLE_MASTER);

    /* Third-party observer detects rapid instance_id oscillation on colliding peer node_id=1 */
    pi_rx_elect_state_t obs;
    pi_rx_elect_init(&obs, 2U, PI_RX_PRIO_PI_3APLUS, false, true, 0U);
    pi_rx_div_hb_t pa, pb;
    memset(&pa, 0, sizeof(pa));
    pa.magic = PI_RX_HB_MAGIC; pa.version = PI_RX_HB_VERSION;
    pa.node_id = 1U; pa.agg_prio = 150U; pa.role = (uint8_t)PI_RX_ROLE_BACKUP;
    pa.master_id = PI_RX_NODE_NONE; pa.vice_id = PI_RX_NODE_NONE; pa.rf_leader_id = PI_RX_NODE_NONE;
    pa.seq = 10U; pa.instance_id = 0xAAAAAAAAU;
    pb = pa;
    pb.seq = 11U; pb.instance_id = 0xBBBBBBBBU;
    (void)pi_rx_elect_on_hb(&obs, &pa, 100U);
    (void)pi_rx_elect_on_hb(&obs, &pb, 200U);
    assert(obs.dup_peer_detected == 1U);
}

static void test_rf_leader_election_and_hysteresis(void) {
    pi_rx_elect_state_t nodes[3];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_PI_3APLUS,    true,  true, 0U);
    pi_rx_elect_init(&nodes[2], 2U, PI_RX_PRIO_FORWARD_ONLY, true,  true, 0U);

    pi_rx_elect_set_local_rf(&nodes[1], -52, 20U); /* 2.0% loss */
    pi_rx_elect_set_local_rf(&nodes[2], -65, 50U); /* 5.0% loss */

    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER);
    assert(nodes[0].rf_leader_id == 2U);
    assert(!pi_rx_elect_is_rf_leader(&nodes[0]));
    assert(!pi_rx_elect_is_rf_leader(&nodes[1]));
    assert(pi_rx_elect_is_rf_leader(&nodes[2]));

    /* Small fluctuation (+1.5%) MUST NOT flap (hysteresis is 2.0%) */
    pi_rx_elect_set_local_rf(&nodes[1], -66, 65U);
    for (uint32_t t = 1210U; t <= 2500U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].rf_leader_id == 2U);

    /* Larger degradation (+3.0%) switches rf_leader to node 1 */
    pi_rx_elect_set_local_rf(&nodes[1], -72, 80U);
    for (uint32_t t = 2510U; t <= 3800U; t += 10U) {
        sim_step(nodes, 3, 0x07U, t);
    }
    assert(nodes[0].rf_leader_id == 1U && pi_rx_elect_is_rf_leader(&nodes[1]));

    /* Node 1 dies -> after peer expiry (3000 ms), rf_leader fails over back to Node 2 */
    for (uint32_t t = 3810U; t <= 7200U; t += 10U) {
        sim_step(nodes, 3, 0x05U, t);
    }
    assert(nodes[0].rf_leader_id == 2U && pi_rx_elect_is_rf_leader(&nodes[2]));
}

static size_t make_simple_fvi2_chunk(uint8_t *out, uint32_t frame_id,
                                     const uint8_t *frame, uint32_t frame_len,
                                     uint16_t chunk_idx, uint16_t total_chunks) {
    pi_rx_fvi2_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic        = PI_RX_FVI2_MAGIC;
    h.frame_id     = frame_id;
    h.frame_len    = frame_len;
    h.chunk_idx    = chunk_idx;
    h.total_chunks = total_chunks;
    h.fec_k        = 0U;
    h.fec_m        = 0U;
    h.reserved     = 1U;
    size_t off = (size_t)chunk_idx * PI_RX_CHUNK_PAYLOAD_MAX;
    size_t clen = (size_t)frame_len - off;
    if (clen > PI_RX_CHUNK_PAYLOAD_MAX) clen = PI_RX_CHUNK_PAYLOAD_MAX;
    memcpy(out, &h, sizeof(h));
    memcpy(out + sizeof(h), frame + off, clen);
    return sizeof(h) + clen;
}

static void test_warm_vice_zero_drop_frame_continuity(void) {
    pi_rx_elect_state_t nodes[2];
    pi_rx_elect_init(&nodes[0], 0U, PI_RX_PRIO_X390,         false, true, 0U);
    pi_rx_elect_init(&nodes[1], 1U, PI_RX_PRIO_RADXA_ZERO3W, false, true, 0U);
    for (uint32_t t = 0U; t <= 1200U; t += 10U) {
        sim_step(nodes, 2, 0x03U, t);
    }
    assert(nodes[0].role == PI_RX_ROLE_MASTER && nodes[1].role == PI_RX_ROLE_VICE);

    pi_rx_init(&g_agg_master, 1U, 1U, true);
    pi_rx_init(&g_agg_vice,   1U, 1U, true);

    static uint8_t frame1[2U * PI_RX_CHUNK_PAYLOAD_MAX];
    static uint8_t frame2[2U * PI_RX_CHUNK_PAYLOAD_MAX];
    for (size_t i = 0; i < sizeof(frame1); i++) {
        frame1[i] = (uint8_t)(i & 0xFFU);
        frame2[i] = (uint8_t)((i * 7U + 5U) & 0xFFU);
    }

    uint8_t pkt[PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t src[6] = { 0x24, 0x6F, 0x28, 0x11, 0x22, 0x33 };
    uint32_t emitted_by_master = 0U;
    uint32_t emitted_by_vice = 0U;

    /* Frame 1 arrives at both MASTER and warm VICE -> ONLY MASTER emits output */
    for (uint16_t ci = 0U; ci < 2U; ci++) {
        size_t n = make_simple_fvi2_chunk(pkt, 1U, frame1, sizeof(frame1), ci, 2U);
        const pi_rx_frame_slot_t *dm = NULL, *dv = NULL;
        if (pi_rx_elect_should_subscribe_div1(&nodes[0]) &&
            pi_rx_feed_fvi2_from_node(&g_agg_master, 2U, -55, src, pkt, n, &dm) &&
            pi_rx_elect_should_emit_output(&nodes[0])) {
            emitted_by_master++;
        }
        if (pi_rx_elect_should_subscribe_div1(&nodes[1]) &&
            pi_rx_feed_fvi2_from_node(&g_agg_vice, 2U, -55, src, pkt, n, &dv) &&
            pi_rx_elect_should_emit_output(&nodes[1])) {
            emitted_by_vice++;
        }
    }
    assert(emitted_by_master == 1U && emitted_by_vice == 0U && g_agg_vice.frames_ok == 1U);

    /* Chunk 0 of Frame 2 arrives while Node 1 is still warm VICE (buffered in hot slot) */
    size_t n0 = make_simple_fvi2_chunk(pkt, 2U, frame2, sizeof(frame2), 0U, 2U);
    const pi_rx_frame_slot_t *dv = NULL;
    assert(!pi_rx_feed_fvi2_from_node(&g_agg_vice, 2U, -55, src, pkt, n0, &dv));

    /* Node 0 fails gracefully (handoff) -> Node 1 promotes immediately & emits Frame 2 on chunk 1 */
    pi_rx_div_hb_t ho;
    assert(pi_rx_elect_build_handoff(&nodes[0], &ho));
    assert(pi_rx_elect_on_hb(&nodes[1], &ho, 1220U));
    assert(pi_rx_elect_should_emit_output(&nodes[1]));

    size_t n1 = make_simple_fvi2_chunk(pkt, 2U, frame2, sizeof(frame2), 1U, 2U);
    assert(pi_rx_feed_fvi2_from_node(&g_agg_vice, 2U, -55, src, pkt, n1, &dv));
    assert(dv != NULL && dv->frame_id == 2U && memcmp(dv->buf, frame2, sizeof(frame2)) == 0);
    emitted_by_vice++;
    assert(emitted_by_vice == 1U);
}

int main(void) {
    test_hb_wire_roundtrip_and_validation();
    test_cold_boot_priority_and_tiebreak();
    test_two_node_failover_and_non_preemptive_rejoin();
    test_preemptive_override();
    test_double_failure_and_custom_priority_monotonic_skew();
    test_split_brain_heal();
    test_graceful_handoff_stale_replay_stray_and_early_clock();
    test_reboot_with_lost_first_hb_recovers_via_instance_id();
    test_duplicate_node_id_detection_and_resolution();
    test_rf_leader_election_and_hysteresis();
    test_warm_vice_zero_drop_frame_continuity();
    printf("ALL PI_RX ELECTION & WARM-VICE TESTS PASSED\n");
    return 0;
}
