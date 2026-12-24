// SPDX-License-Identifier: Apache-2.0
#include "bcast_beacon.h"
#include "chan_select.h"
#include "fec_rs2.h"
#include "ota_proto.h"
#include "rate_ctrl.h"

#include <string.h>

static void bcast_put_u64_le(uint8_t out[8], uint64_t v) {
    for (size_t i = 0U; i < 8U; i++) {
        out[i] = (uint8_t)((v >> (i * 8U)) & 0xFFU);
    }
}

static uint64_t bcast_get_u64_le(const uint8_t in[8]) {
    uint64_t v = 0U;
    for (size_t i = 0U; i < 8U; i++) {
        v |= ((uint64_t)in[i]) << (i * 8U);
    }
    return v;
}

uint32_t bcast_beacon_crc32(const uint8_t *data, size_t len) {
    return espnow_ota_crc32(data, len);
}

bool bcast_beacon_fields_valid(const bcast_beacon_t *bcn) {
    if (!bcn) {
        return false;
    }
    if (!chan_select_is_valid_jp(bcn->channel)) {
        return false;
    }
    if (bcn->bw != BCAST_BW_HT20 && bcn->bw != BCAST_BW_HT40) {
        return false;
    }
    if (bcn->bw == BCAST_BW_HT20) {
        if (bcn->second_ch != (uint8_t)CHAN_SEC_NONE) {
            return false;
        }
    } else {
        if (bcn->second_ch != (uint8_t)CHAN_SEC_ABOVE &&
            bcn->second_ch != (uint8_t)CHAN_SEC_BELOW) {
            return false;
        }
    }
    if (bcn->rung >= (uint8_t)RATE_CTRL_LADDER_LEN) {
        return false;
    }
    if (bcn->fec_k > (uint8_t)FEC_RS_MAX_K ||
        (bcn->fec_k > 0U && bcn->fec_k < 4U)) {
        return false;
    }
    if (bcn->fec_m > (uint8_t)FEC_RS_MAX_M) {
        return false;
    }
    if (bcn->fec_d < 1U || bcn->fec_d > 2U) {
        return false;
    }
    return true;
}

size_t bcast_beacon_encode(uint8_t *buf, size_t buf_len, const bcast_beacon_t *bcn) {
    if (!buf || !bcn || buf_len < sizeof(bcast_beacon_t)) {
        return 0U;
    }
    if (!bcast_beacon_fields_valid(bcn)) {
        return 0U;
    }

    bcast_beacon_t pkt = *bcn;
    pkt.magic    = BCAST_BEACON_MAGIC;
    pkt.version  = BCAST_BEACON_VERSION;
    pkt.flags    = (uint8_t)(pkt.flags & (uint8_t)(~BCAST_BEACON_FLAG_AUTH));
    if (pkt.bw == BCAST_BW_HT40) {
        pkt.flags |= BCAST_BEACON_FLAG_HT40;
    } else {
        pkt.flags = (uint8_t)(pkt.flags & (uint8_t)(~BCAST_BEACON_FLAG_HT40));
    }
    pkt.reserved = 0U;
    pkt.crc32    = bcast_beacon_crc32((const uint8_t *)&pkt, offsetof(bcast_beacon_t, crc32));

    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool bcast_beacon_decode(const uint8_t *buf, size_t len, bcast_beacon_t *out) {
    if (!buf || !out || len < sizeof(bcast_beacon_t)) {
        return false;
    }

    bcast_beacon_t pkt;
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != BCAST_BEACON_MAGIC ||
        pkt.version != BCAST_BEACON_VERSION) {
        return false;
    }
    uint32_t expect_crc = bcast_beacon_crc32((const uint8_t *)&pkt, offsetof(bcast_beacon_t, crc32));
    if (pkt.crc32 != expect_crc) {
        return false;
    }
    if (!bcast_beacon_fields_valid(&pkt)) {
        return false;
    }

    *out = pkt;
    return true;
}

size_t bcast_beacon_encode_auth(uint8_t *buf, size_t buf_len,
                                const bcast_beacon_t *bcn,
                                uint64_t nonce,
                                const uint8_t psk[MEGA_AUTH_PSK_LEN]) {
    if (!buf || !bcn || !psk || nonce == 0U || buf_len < sizeof(bcast_beacon_auth_t)) {
        return 0U;
    }
    if (!bcast_beacon_fields_valid(bcn)) {
        return 0U;
    }

    bcast_beacon_auth_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.beacon          = *bcn;
    pkt.beacon.magic    = BCAST_BEACON_MAGIC;
    pkt.beacon.version  = BCAST_BEACON_VERSION_AUTH;
    pkt.beacon.flags   |= BCAST_BEACON_FLAG_AUTH;
    if (pkt.beacon.bw == BCAST_BW_HT40) {
        pkt.beacon.flags |= BCAST_BEACON_FLAG_HT40;
    } else {
        pkt.beacon.flags = (uint8_t)(pkt.beacon.flags & (uint8_t)(~BCAST_BEACON_FLAG_HT40));
    }
    pkt.beacon.reserved = 0U;
    pkt.beacon.crc32    = bcast_beacon_crc32((const uint8_t *)&pkt.beacon,
                                             offsetof(bcast_beacon_t, crc32));

    uint8_t nonce_le[8];
    bcast_put_u64_le(nonce_le, nonce);
    memcpy(&pkt.nonce, nonce_le, sizeof(nonce_le));
    mega_auth_compute_tag(psk, BCAST_BEACON_DOMAIN,
                          (const uint8_t *)&pkt.beacon, sizeof(pkt.beacon),
                          nonce_le, sizeof(nonce_le),
                          pkt.tag);

    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool bcast_beacon_decode_ex(const uint8_t *buf, size_t len,
                            mega_auth_state_t *auth,
                            bcast_beacon_t *out,
                            uint64_t *nonce_out) {
    if (nonce_out) {
        *nonce_out = 0U;
    }
    if (!buf || !out || len < sizeof(bcast_beacon_t)) {
        return false;
    }

    uint8_t ver = buf[4];
    if (ver == BCAST_BEACON_VERSION_AUTH) {
        if (!auth || !auth->enabled || len < sizeof(bcast_beacon_auth_t)) {
            return false;
        }
        bcast_beacon_auth_t pkt;
        memcpy(&pkt, buf, sizeof(pkt));
        if (pkt.beacon.magic != BCAST_BEACON_MAGIC ||
            (pkt.beacon.flags & BCAST_BEACON_FLAG_AUTH) == 0U) {
            return false;
        }
        uint32_t expect_crc = bcast_beacon_crc32((const uint8_t *)&pkt.beacon,
                                                 offsetof(bcast_beacon_t, crc32));
        if (pkt.beacon.crc32 != expect_crc || !bcast_beacon_fields_valid(&pkt.beacon)) {
            return false;
        }

        uint8_t nonce_le[8];
        memcpy(nonce_le, &pkt.nonce, sizeof(nonce_le));
        uint64_t nonce = bcast_get_u64_le(nonce_le);
        if (!mega_replay_win_check_only(&auth->rx_win, nonce)) {
            return false;
        }

        uint8_t expect_tag[MEGA_AUTH_TAG_LEN];
        mega_auth_compute_tag(auth->psk, BCAST_BEACON_DOMAIN,
                              (const uint8_t *)&pkt.beacon, sizeof(pkt.beacon),
                              nonce_le, sizeof(nonce_le),
                              expect_tag);
        if (!mega_auth_ct_equal(pkt.tag, expect_tag, MEGA_AUTH_TAG_LEN)) {
            return false;
        }

        (void)mega_replay_win_check_and_update(&auth->rx_win, nonce);
        *out = pkt.beacon;
        if (nonce_out) {
            *nonce_out = nonce;
        }
        return true;
    }

    if (auth && auth->enabled && auth->required) {
        return false;
    }
    return bcast_beacon_decode(buf, len, out);
}

void bcast_group_filter_init(bcast_group_filter_t *flt, uint16_t group_id, uint16_t stream_id) {
    if (!flt) {
        return;
    }
    flt->group_id  = group_id;
    flt->stream_id = stream_id;
}

bool bcast_beacon_matches_filter(const bcast_beacon_t *bcn, const bcast_group_filter_t *flt) {
    if (!bcn) {
        return false;
    }
    if (!flt) {
        return true;
    }
    if (flt->group_id != BCAST_GROUP_ANY && bcn->group_id != flt->group_id) {
        return false;
    }
    if (flt->stream_id != BCAST_STREAM_ANY && bcn->stream_id != flt->stream_id) {
        return false;
    }
    return true;
}

uint8_t bcast_group_chunk_tag(uint16_t group_id) {
    return (uint8_t)(group_id & 0xFFU);
}

bool bcast_chunk_group_matches(uint8_t chunk_group_tag, const bcast_group_filter_t *flt) {
    if (!flt || flt->group_id == BCAST_GROUP_ANY) {
        return true;
    }
    return chunk_group_tag == bcast_group_chunk_tag(flt->group_id);
}

size_t bcast_rx_stats_encode(uint8_t *buf, size_t buf_len, const bcast_rx_stats_t *st) {
    if (!buf || !st || buf_len < sizeof(bcast_rx_stats_t)) {
        return 0U;
    }
    if (!chan_select_is_valid_jp(st->channel)) {
        return 0U;
    }
    bcast_rx_stats_t pkt = *st;
    pkt.magic   = BCAST_STATS_MAGIC;
    pkt.version = BCAST_STATS_VERSION;
    pkt.flags   = (uint8_t)(pkt.flags & (uint8_t)(~BCAST_STATS_FLAG_AUTH));
    pkt.crc32   = bcast_beacon_crc32((const uint8_t *)&pkt, offsetof(bcast_rx_stats_t, crc32));
    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool bcast_rx_stats_decode(const uint8_t *buf, size_t len, bcast_rx_stats_t *out) {
    if (!buf || !out || len < sizeof(bcast_rx_stats_t)) {
        return false;
    }
    bcast_rx_stats_t pkt;
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != BCAST_STATS_MAGIC ||
        pkt.version != BCAST_STATS_VERSION ||
        !chan_select_is_valid_jp(pkt.channel)) {
        return false;
    }
    uint32_t expect_crc = bcast_beacon_crc32((const uint8_t *)&pkt, offsetof(bcast_rx_stats_t, crc32));
    if (pkt.crc32 != expect_crc) {
        return false;
    }
    *out = pkt;
    return true;
}

size_t bcast_rx_stats_encode_auth(uint8_t *buf, size_t buf_len,
                                  const bcast_rx_stats_t *st,
                                  uint64_t nonce,
                                  const uint8_t psk[MEGA_AUTH_PSK_LEN]) {
    if (!buf || !st || !psk || nonce == 0U || buf_len < sizeof(bcast_rx_stats_auth_t)) {
        return 0U;
    }
    if (!chan_select_is_valid_jp(st->channel)) {
        return 0U;
    }
    bcast_rx_stats_auth_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.stats         = *st;
    pkt.stats.magic   = BCAST_STATS_MAGIC;
    pkt.stats.version = BCAST_STATS_VERSION_AUTH;
    pkt.stats.flags  |= BCAST_STATS_FLAG_AUTH;
    pkt.stats.crc32   = bcast_beacon_crc32((const uint8_t *)&pkt.stats,
                                           offsetof(bcast_rx_stats_t, crc32));
    uint8_t nonce_le[8];
    bcast_put_u64_le(nonce_le, nonce);
    memcpy(&pkt.nonce, nonce_le, sizeof(nonce_le));
    mega_auth_compute_tag(psk, BCAST_STATS_DOMAIN,
                          (const uint8_t *)&pkt.stats, sizeof(pkt.stats),
                          nonce_le, sizeof(nonce_le),
                          pkt.tag);
    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool bcast_rx_stats_decode_ex(const uint8_t *buf, size_t len,
                              mega_auth_state_t *auth,
                              bcast_rx_stats_t *out,
                              uint64_t *nonce_out) {
    if (nonce_out) {
        *nonce_out = 0U;
    }
    if (!buf || !out || len < sizeof(bcast_rx_stats_t)) {
        return false;
    }
    uint8_t ver = buf[4];
    if (ver == BCAST_STATS_VERSION_AUTH) {
        if (!auth || !auth->enabled || len < sizeof(bcast_rx_stats_auth_t)) {
            return false;
        }
        bcast_rx_stats_auth_t pkt;
        memcpy(&pkt, buf, sizeof(pkt));
        if (pkt.stats.magic != BCAST_STATS_MAGIC ||
            (pkt.stats.flags & BCAST_STATS_FLAG_AUTH) == 0U ||
            !chan_select_is_valid_jp(pkt.stats.channel)) {
            return false;
        }
        uint32_t expect_crc = bcast_beacon_crc32((const uint8_t *)&pkt.stats,
                                                 offsetof(bcast_rx_stats_t, crc32));
        if (pkt.stats.crc32 != expect_crc) {
            return false;
        }
        uint8_t nonce_le[8];
        memcpy(nonce_le, &pkt.nonce, sizeof(nonce_le));
        uint64_t nonce = bcast_get_u64_le(nonce_le);
        if (!mega_replay_win_check_only(&auth->rx_win, nonce)) {
            return false;
        }
        uint8_t expect_tag[MEGA_AUTH_TAG_LEN];
        mega_auth_compute_tag(auth->psk, BCAST_STATS_DOMAIN,
                              (const uint8_t *)&pkt.stats, sizeof(pkt.stats),
                              nonce_le, sizeof(nonce_le),
                              expect_tag);
        if (!mega_auth_ct_equal(pkt.tag, expect_tag, MEGA_AUTH_TAG_LEN)) {
            return false;
        }
        (void)mega_replay_win_check_and_update(&auth->rx_win, nonce);
        *out = pkt.stats;
        if (nonce_out) {
            *nonce_out = nonce;
        }
        return true;
    }
    if (auth && auth->enabled && auth->required) {
        return false;
    }
    return bcast_rx_stats_decode(buf, len, out);
}
