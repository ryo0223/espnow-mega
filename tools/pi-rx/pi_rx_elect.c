// SPDX-License-Identifier: Apache-2.0
#include "pi_rx_elect.h"

#include <string.h>

static uint32_t s_instance_counter = 0U;

static uint32_t mix32(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7FEB352DU;
    x ^= x >> 15;
    x *= 0x846CA68BU;
    x ^= x >> 16;
    return (x == 0U) ? 1U : x;
}

static inline bool elect_rank_higher(uint8_t prio_a, uint8_t id_a,
                                     uint8_t prio_b, uint8_t id_b) {
    return (prio_a > prio_b) || (prio_a == prio_b && id_a < id_b);
}

static bool elect_existing_master_fresh(const pi_rx_elect_state_t *st,
                                        const pi_rx_div_hb_t *hb,
                                        uint32_t now_ms) {
    if (st->master_id >= PI_RX_MAX_NODES || st->master_id == hb->node_id) {
        return false;
    }
    const pi_rx_elect_peer_t *mp = &st->peers[st->master_id];
    if (!mp->alive || mp->role != (uint8_t)PI_RX_ROLE_MASTER) {
        return false;
    }
    if ((uint32_t)(now_ms - mp->last_seen_ms) >= PI_RX_HB_VICE_TIMEOUT_MS) {
        return false; /* Existing master already missed 3 heartbeats (300 ms) */
    }
    return elect_rank_higher(mp->agg_prio, st->master_id, hb->agg_prio, hb->node_id);
}

size_t pi_rx_div_hb_encode(uint8_t *out, size_t out_cap, const pi_rx_div_hb_t *hb) {
    if (!out || !hb || out_cap < sizeof(pi_rx_div_hb_t) ||
        hb->node_id >= PI_RX_MAX_NODES || hb->instance_id == 0U) {
        return 0U;
    }
    pi_rx_div_hb_t wire = *hb;
    wire.magic    = PI_RX_HB_MAGIC;
    wire.version  = PI_RX_HB_VERSION;
    wire.reserved = 0U;
    memcpy(out, &wire, sizeof(wire));
    return sizeof(wire);
}

bool pi_rx_div_hb_decode(const uint8_t *pkt, size_t pkt_len, pi_rx_div_hb_t *hb_out) {
    if (!pkt || !hb_out || pkt_len < sizeof(pi_rx_div_hb_t)) {
        return false;
    }
    pi_rx_div_hb_t wire;
    memcpy(&wire, pkt, sizeof(wire));
    if (wire.magic != PI_RX_HB_MAGIC ||
        wire.version != PI_RX_HB_VERSION ||
        wire.node_id >= PI_RX_MAX_NODES ||
        wire.role > (uint8_t)PI_RX_ROLE_MASTER ||
        wire.rx_loss_x10 > 1000U ||
        wire.reserved != 0U ||
        wire.instance_id == 0U) {
        return false;
    }
    if ((wire.master_id != PI_RX_NODE_NONE && wire.master_id >= PI_RX_MAX_NODES) ||
        (wire.vice_id != PI_RX_NODE_NONE && wire.vice_id >= PI_RX_MAX_NODES) ||
        (wire.rf_leader_id != PI_RX_NODE_NONE && wire.rf_leader_id >= PI_RX_MAX_NODES)) {
        return false;
    }
    /* Semantic role/priority invariants */
    if (wire.role == (uint8_t)PI_RX_ROLE_FORWARD) {
        if (wire.agg_prio != 0U) return false;
    } else if (wire.role == (uint8_t)PI_RX_ROLE_MASTER) {
        if (wire.agg_prio == 0U ||
            wire.master_id != wire.node_id ||
            wire.vice_id == wire.node_id) {
            return false;
        }
    } else {
        /* BACKUP or VICE must be aggregator-eligible */
        if (wire.agg_prio == 0U) return false;
    }
    *hb_out = wire;
    return true;
}

const char *pi_rx_elect_role_name(pi_rx_elect_role_t role) {
    switch (role) {
        case PI_RX_ROLE_FORWARD: return "FORWARD";
        case PI_RX_ROLE_BACKUP:  return "BACKUP";
        case PI_RX_ROLE_VICE:    return "VICE";
        case PI_RX_ROLE_MASTER:  return "MASTER";
        default:                 return "UNKNOWN";
    }
}

uint32_t pi_rx_elect_failover_timeout_ms(pi_rx_elect_role_t role, uint8_t agg_prio, uint8_t node_id) {
    if (agg_prio == 0U || role == PI_RX_ROLE_FORWARD) {
        return 0xFFFFFFFFU;
    }
    if (role == PI_RX_ROLE_VICE) {
        return PI_RX_HB_VICE_TIMEOUT_MS;
    }
    /*
     * Strictly monotonic across all (agg_prio in 1..255, node_id in 0..7):
     * priority step = 8 ms > max node_id term (7 ms), so higher priority
     * always times out strictly earlier with zero inversions or ties.
     */
    return PI_RX_HB_VICE_TIMEOUT_MS + PI_RX_HB_BACKUP_GUARD_MS +
           (uint32_t)(255U - agg_prio) * PI_RX_MAX_NODES + (uint32_t)node_id;
}

static void elect_fill_hb(pi_rx_elect_state_t *st, uint8_t extra_flags, pi_rx_div_hb_t *out) {
    memset(out, 0, sizeof(*out));
    out->magic        = PI_RX_HB_MAGIC;
    out->version      = PI_RX_HB_VERSION;
    out->node_id      = st->node_id;
    out->agg_prio     = st->agg_prio;
    out->role         = (uint8_t)st->role;
    out->flags        = (uint8_t)((st->rf_tx_cap ? PI_RX_HB_FLAG_RF_TX_CAP : 0U) |
                                  (st->non_preemptive ? PI_RX_HB_FLAG_NON_PREEMPT : 0U) |
                                  extra_flags);
    out->rx_rssi_dbm  = st->local_rssi_dbm;
    out->rx_loss_x10  = st->local_loss_x10;
    out->master_id    = st->master_id;
    out->vice_id      = st->vice_id;
    out->rf_leader_id = st->rf_leader_id;
    out->reserved     = 0U;
    out->epoch        = st->epoch;
    out->seq          = ++st->tx_seq;
    out->instance_id  = st->instance_id;
}

static void elect_master_recompute(pi_rx_elect_state_t *st) {
    /* 1. Designate warm VICE: highest (agg_prio, -node_id) alive eligible peer */
    uint8_t best_vice = PI_RX_NODE_NONE;
    uint8_t best_prio = 0U;
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        if (i == st->node_id) continue;
        const pi_rx_elect_peer_t *p = &st->peers[i];
        if (!p->alive || p->agg_prio == 0U) continue;
        if (best_vice == PI_RX_NODE_NONE || elect_rank_higher(p->agg_prio, i, best_prio, best_vice)) {
            best_vice = i;
            best_prio = p->agg_prio;
        }
    }
    st->vice_id = best_vice;

    /* 2. Designate single RF feedback leader (802.11 LBP-style, weakest-RX aware with hysteresis) */
    bool cur_valid = false;
    uint16_t cur_loss = 0U;
    if (st->rf_leader_id == st->node_id && st->rf_tx_cap) {
        cur_valid = true;
        cur_loss = st->local_loss_x10;
    } else if (st->rf_leader_id < PI_RX_MAX_NODES) {
        const pi_rx_elect_peer_t *cp = &st->peers[st->rf_leader_id];
        if (cp->alive && (cp->flags & PI_RX_HB_FLAG_RF_TX_CAP) != 0U) {
            cur_valid = true;
            cur_loss = cp->rx_loss_x10;
        }
    }

    uint8_t worst_id = PI_RX_NODE_NONE;
    uint16_t worst_loss = 0U;
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        bool cand_ok = false;
        uint16_t cand_loss = 0U;
        if (i == st->node_id) {
            cand_ok = st->rf_tx_cap;
            cand_loss = st->local_loss_x10;
        } else if (st->peers[i].alive && (st->peers[i].flags & PI_RX_HB_FLAG_RF_TX_CAP) != 0U) {
            cand_ok = true;
            cand_loss = st->peers[i].rx_loss_x10;
        }
        if (!cand_ok) continue;
        if (worst_id == PI_RX_NODE_NONE || cand_loss > worst_loss ||
            (cand_loss == worst_loss && i < worst_id)) {
            worst_id = i;
            worst_loss = cand_loss;
        }
    }

    if (worst_id == PI_RX_NODE_NONE) {
        st->rf_leader_id = PI_RX_NODE_NONE;
    } else if (!cur_valid) {
        st->rf_leader_id = worst_id;
    } else if (worst_id != st->rf_leader_id &&
               worst_loss >= (uint16_t)(cur_loss + PI_RX_RF_LEADER_HYST_X10)) {
        st->rf_leader_id = worst_id;
    }
}

static void elect_promote_to_master(pi_rx_elect_state_t *st, uint32_t min_epoch) {
    if (min_epoch > st->epoch) {
        st->epoch = min_epoch;
    }
    st->role        = PI_RX_ROLE_MASTER;
    st->master_id   = st->node_id;
    st->epoch++;
    st->promotions++;
    st->has_sent_hb = false; /* Emit MASTER DIV_HB immediately on next tick */
    elect_master_recompute(st);
}

void pi_rx_elect_init(pi_rx_elect_state_t *st,
                      uint8_t node_id,
                      uint8_t agg_prio,
                      bool rf_tx_cap,
                      bool non_preemptive,
                      uint32_t now_ms) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    s_instance_counter++;
    uint32_t seed = (s_instance_counter * 0x9E3779B9U) ^
                    (now_ms * 0x85EBCA6BU) ^
                    ((uint32_t)node_id * 0xC2B2AE35U) ^
                    (uint32_t)((uintptr_t)st >> 3);
    st->node_id           = (node_id < PI_RX_MAX_NODES) ? node_id : 0U;
    st->instance_id       = mix32(seed);
    st->agg_prio          = agg_prio;
    st->rf_tx_cap         = rf_tx_cap;
    st->non_preemptive    = non_preemptive;
    st->role              = (agg_prio == 0U) ? PI_RX_ROLE_FORWARD : PI_RX_ROLE_BACKUP;
    st->master_id         = PI_RX_NODE_NONE;
    st->vice_id           = PI_RX_NODE_NONE;
    st->rf_leader_id      = PI_RX_NODE_NONE;
    st->last_master_hb_ms = now_ms;
    st->last_tx_hb_ms     = now_ms;
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        st->peers[i].node_id = i;
    }
}

void pi_rx_elect_set_instance_id(pi_rx_elect_state_t *st, uint32_t instance_id) {
    if (!st) return;
    st->instance_id = (instance_id == 0U) ? 1U : instance_id;
}

void pi_rx_elect_set_local_rf(pi_rx_elect_state_t *st, int8_t rssi_dbm, uint16_t loss_x10) {
    if (!st) return;
    st->local_rssi_dbm = rssi_dbm;
    st->local_loss_x10 = (loss_x10 <= 1000U) ? loss_x10 : 1000U;
}

static bool elect_handle_same_node_id(pi_rx_elect_state_t *st,
                                      const pi_rx_div_hb_t *hb,
                                      uint32_t now_ms) {
    /* Distinguish our own multicast loopback from a second process colliding on node_id */
    if (hb->instance_id == st->instance_id) {
        return false;
    }

    bool first_conflict = !st->dup_node_id_conflict;
    pi_rx_elect_role_t prev_role = st->role;
    st->dup_node_id_detected++;
    st->dup_node_id_conflict = true;

    /* Deterministically break permanent dual-MASTER on colliding node_id via (prio, instance_id) */
    if (hb->role == (uint8_t)PI_RX_ROLE_MASTER &&
        (hb->flags & PI_RX_HB_FLAG_HANDOFF) == 0U) {
        bool peer_wins = (hb->agg_prio > st->agg_prio) ||
                         (hb->agg_prio == st->agg_prio && hb->instance_id > st->instance_id);
        if (st->role == PI_RX_ROLE_MASTER) {
            st->split_brain_resolved++;
            if (peer_wins) {
                st->demotions++;
                st->role              = PI_RX_ROLE_BACKUP;
                st->master_id         = PI_RX_NODE_NONE;
                st->vice_id           = PI_RX_NODE_NONE;
                st->rf_leader_id      = PI_RX_NODE_NONE;
                if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                st->last_master_hb_ms = now_ms;
            } else if (hb->epoch > st->epoch) {
                st->epoch = hb->epoch;
            }
        } else if (st->role == PI_RX_ROLE_VICE || st->role == PI_RX_ROLE_BACKUP) {
            if (peer_wins) {
                st->role              = PI_RX_ROLE_BACKUP;
                st->master_id         = PI_RX_NODE_NONE;
                st->vice_id           = PI_RX_NODE_NONE;
                if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                st->last_master_hb_ms = now_ms;
            }
        }
    }

    return first_conflict || (st->role != prev_role);
}

bool pi_rx_elect_on_hb(pi_rx_elect_state_t *st, const pi_rx_div_hb_t *hb, uint32_t now_ms) {
    if (!st || !hb || hb->node_id >= PI_RX_MAX_NODES || hb->instance_id == 0U) {
        return false;
    }
    if (hb->node_id == st->node_id) {
        return elect_handle_same_node_id(st, hb, now_ms);
    }

    pi_rx_elect_peer_t *p = &st->peers[hb->node_id];

    /*
     * Per-peer boot-instance & (epoch, seq) replay protection:
     * 1. Block ANY frame (MASTER or replayed startup seq=1) from a handed-off instance
     *    whose epoch is <= handoff_epoch.
     * 2. If `hb->instance_id` differs from `p->instance_id`, this is a fresh process boot
     *    (or a third-party duplicate node_id collision): reset per-instance sequence tracking
     *    so losing the first post-reboot heartbeat (seq=1) never locks out the rebooted peer!
     * 3. Within the same `instance_id`, enforce strict monotonic (epoch, seq) ordering.
     */
    if (p->handoff_active &&
        hb->instance_id == p->handoff_instance_id &&
        (int32_t)(hb->epoch - p->handoff_epoch) <= 0) {
        st->stale_hb_dropped++;
        return false;
    }

    if (p->has_instance && hb->instance_id != p->instance_id) {
        if (p->alive &&
            (uint32_t)(now_ms - p->last_seen_ms) < PI_RX_HB_PEER_INTV_MS &&
            hb->seq > 3U) {
            st->dup_peer_detected++;
        }
        p->has_seq        = false;
        p->handoff_active = false;
        p->instance_id    = hb->instance_id;
    } else if (p->has_seq) {
        int32_t ep_diff  = (int32_t)(hb->epoch - p->last_epoch);
        int32_t seq_diff = (int32_t)(hb->seq - p->last_seq);
        if (ep_diff < 0 || (ep_diff == 0 && seq_diff <= 0)) {
            st->stale_hb_dropped++;
            return false;
        }
    }

    pi_rx_elect_role_t prev_role = st->role;
    uint8_t prev_master = st->master_id;
    uint8_t prev_vice   = st->vice_id;
    uint8_t prev_rf     = st->rf_leader_id;

    p->alive        = true;
    p->has_seq      = true;
    p->has_instance = true;
    p->instance_id  = hb->instance_id;
    p->node_id      = hb->node_id;
    p->agg_prio     = hb->agg_prio;
    p->role         = hb->role;
    p->flags        = hb->flags;
    p->rx_rssi_dbm  = hb->rx_rssi_dbm;
    p->rx_loss_x10  = hb->rx_loss_x10;
    p->last_seen_ms = now_ms;
    p->last_epoch   = hb->epoch;
    p->last_seq     = hb->seq;

    if (hb->role == (uint8_t)PI_RX_ROLE_MASTER) {
        if ((hb->flags & PI_RX_HB_FLAG_HANDOFF) != 0U) {
            /* Graceful master shutdown: record handoff instance+epoch to block delayed/replayed HBs */
            p->alive               = false;
            p->handoff_active      = true;
            p->handoff_instance_id = hb->instance_id;
            p->handoff_epoch       = hb->epoch;

            if (st->role == PI_RX_ROLE_MASTER) {
                elect_master_recompute(st);
            } else if (st->master_id != hb->node_id) {
                /* Stray HANDOFF from a node that is NOT our active master: ignore for failover */
                st->stale_hb_dropped++;
            } else {
                st->master_id = PI_RX_NODE_NONE;
                if (st->agg_prio > 0U &&
                    (st->role == PI_RX_ROLE_VICE || hb->vice_id == st->node_id)) {
                    st->handoffs++;
                    elect_promote_to_master(st, hb->epoch);
                } else if (st->role == PI_RX_ROLE_BACKUP) {
                    /* Start backup skew timer immediately (wrap-safe even if now_ms < 300) */
                    st->last_master_hb_ms = (uint32_t)(now_ms - PI_RX_HB_VICE_TIMEOUT_MS);
                }
            }
        } else {
            if (p->handoff_active &&
                (hb->instance_id != p->handoff_instance_id ||
                 (int32_t)(hb->epoch - p->handoff_epoch) > 0)) {
                p->handoff_active = false;
            }
            if (st->role == PI_RX_ROLE_MASTER) {
                /* Split-brain heal: deterministic winner is higher (agg_prio, -node_id) */
                st->split_brain_resolved++;
                if (elect_rank_higher(hb->agg_prio, hb->node_id, st->agg_prio, st->node_id)) {
                    st->demotions++;
                    st->master_id         = hb->node_id;
                    st->vice_id           = hb->vice_id;
                    st->rf_leader_id      = hb->rf_leader_id;
                    st->role              = (hb->vice_id == st->node_id)
                                            ? PI_RX_ROLE_VICE : PI_RX_ROLE_BACKUP;
                    if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                    st->last_master_hb_ms = now_ms;
                } else {
                    if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                    elect_master_recompute(st);
                }
            } else if (st->role == PI_RX_ROLE_FORWARD) {
                if (!elect_existing_master_fresh(st, hb, now_ms)) {
                    if (st->master_id < PI_RX_MAX_NODES && st->master_id != hb->node_id &&
                        (uint32_t)(now_ms - st->peers[st->master_id].last_seen_ms) >= PI_RX_HB_VICE_TIMEOUT_MS) {
                        st->peers[st->master_id].alive = false;
                    }
                    st->master_id         = hb->node_id;
                    st->vice_id           = hb->vice_id;
                    st->rf_leader_id      = hb->rf_leader_id;
                    if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                    st->last_master_hb_ms = now_ms;
                }
            } else {
                /* BACKUP or VICE receiving active MASTER HB */
                if (!st->non_preemptive &&
                    elect_rank_higher(st->agg_prio, st->node_id, hb->agg_prio, hb->node_id)) {
                    elect_promote_to_master(st, hb->epoch);
                } else if (!elect_existing_master_fresh(st, hb, now_ms)) {
                    if (st->master_id < PI_RX_MAX_NODES && st->master_id != hb->node_id &&
                        (uint32_t)(now_ms - st->peers[st->master_id].last_seen_ms) >= PI_RX_HB_VICE_TIMEOUT_MS) {
                        st->peers[st->master_id].alive = false;
                    }
                    st->master_id         = hb->node_id;
                    st->vice_id           = hb->vice_id;
                    st->rf_leader_id      = hb->rf_leader_id;
                    if (hb->epoch > st->epoch) st->epoch = hb->epoch;
                    st->last_master_hb_ms = now_ms;
                    st->role              = (hb->vice_id == st->node_id)
                                            ? PI_RX_ROLE_VICE : PI_RX_ROLE_BACKUP;
                }
            }
        }
    } else {
        if (st->master_id == hb->node_id) {
            st->master_id = PI_RX_NODE_NONE;
        }
        if (st->role == PI_RX_ROLE_MASTER) {
            elect_master_recompute(st);
        }
    }

    return (st->role != prev_role) ||
           (st->master_id != prev_master) ||
           (st->vice_id != prev_vice) ||
           (st->rf_leader_id != prev_rf);
}

bool pi_rx_elect_tick(pi_rx_elect_state_t *st, uint32_t now_ms, pi_rx_div_hb_t *hb_out) {
    if (!st || !hb_out) return false;

    /* 1. Expire silent peers */
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        if (st->peers[i].alive &&
            (uint32_t)(now_ms - st->peers[i].last_seen_ms) >= PI_RX_HB_PEER_EXPIRE_MS) {
            st->peers[i].alive = false;
        }
    }

    /* 2. MASTER cadence & dynamic VICE / RF-leader recomputation */
    if (st->role == PI_RX_ROLE_MASTER) {
        elect_master_recompute(st);
        if (!st->has_sent_hb ||
            (uint32_t)(now_ms - st->last_tx_hb_ms) >= PI_RX_HB_MASTER_INTV_MS) {
            elect_fill_hb(st, 0U, hb_out);
            st->last_tx_hb_ms = now_ms;
            st->has_sent_hb = true;
            return true;
        }
        return false;
    }

    /* 3. VICE / BACKUP failover detection */
    if (st->role == PI_RX_ROLE_VICE || st->role == PI_RX_ROLE_BACKUP) {
        uint32_t timeout_ms = pi_rx_elect_failover_timeout_ms(st->role, st->agg_prio, st->node_id);
        if ((uint32_t)(now_ms - st->last_master_hb_ms) >= timeout_ms) {
            bool had_cluster = (st->master_id != PI_RX_NODE_NONE) || (st->vice_id != PI_RX_NODE_NONE);
            if (st->master_id < PI_RX_MAX_NODES) {
                st->peers[st->master_id].alive = false;
            }
            if (st->role == PI_RX_ROLE_BACKUP && had_cluster) {
                /*
                 * BACKUP only times out after VICE's 300 ms window and every
                 * higher-ranked BACKUP's skew window elapsed without promotion.
                 * Mark the silent old VICE and silent higher-ranked peers dead
                 * so elect_master_recompute() immediately elects a live VICE.
                 */
                if (st->vice_id < PI_RX_MAX_NODES && st->vice_id != st->node_id) {
                    st->peers[st->vice_id].alive = false;
                }
                for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
                    if (i == st->node_id) continue;
                    pi_rx_elect_peer_t *pr = &st->peers[i];
                    if (!pr->alive || pr->agg_prio == 0U) continue;
                    if (elect_rank_higher(pr->agg_prio, i, st->agg_prio, st->node_id) &&
                        (uint32_t)(now_ms - pr->last_seen_ms) >= PI_RX_HB_VICE_TIMEOUT_MS) {
                        pr->alive = false;
                    }
                }
            }
            elect_promote_to_master(st, st->epoch);
            elect_fill_hb(st, 0U, hb_out);
            st->last_tx_hb_ms = now_ms;
            st->has_sent_hb = true;
            return true;
        }
    } else if (st->role == PI_RX_ROLE_FORWARD) {
        if (st->master_id != PI_RX_NODE_NONE &&
            (uint32_t)(now_ms - st->last_master_hb_ms) >= PI_RX_HB_PEER_EXPIRE_MS) {
            st->master_id = PI_RX_NODE_NONE;
            st->vice_id = PI_RX_NODE_NONE;
            st->rf_leader_id = PI_RX_NODE_NONE;
        }
    }

    /* 4. Non-master presence + RF-health heartbeat (immediate on boot, then 1 Hz) */
    if (!st->has_sent_hb ||
        (uint32_t)(now_ms - st->last_tx_hb_ms) >= PI_RX_HB_PEER_INTV_MS) {
        elect_fill_hb(st, 0U, hb_out);
        st->last_tx_hb_ms = now_ms;
        st->has_sent_hb = true;
        return true;
    }
    return false;
}

bool pi_rx_elect_build_handoff(pi_rx_elect_state_t *st, pi_rx_div_hb_t *hb_out) {
    if (!st || !hb_out || st->role != PI_RX_ROLE_MASTER) {
        return false;
    }
    elect_fill_hb(st, PI_RX_HB_FLAG_HANDOFF, hb_out);
    st->handoffs++;
    return true;
}

bool pi_rx_elect_should_subscribe_div1(const pi_rx_elect_state_t *st) {
    if (!st) return false;
    return (st->role == PI_RX_ROLE_MASTER || st->role == PI_RX_ROLE_VICE);
}

bool pi_rx_elect_should_emit_output(const pi_rx_elect_state_t *st) {
    if (!st) return false;
    return (st->role == PI_RX_ROLE_MASTER);
}

bool pi_rx_elect_is_rf_leader(const pi_rx_elect_state_t *st) {
    if (!st) return false;
    return st->rf_tx_cap && (st->rf_leader_id == st->node_id);
}
