// SPDX-License-Identifier: Apache-2.0
#include "remote_cfg.h"
#include "idle_sleep.h"

#include <string.h>

uint32_t remote_cfg_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    if (!data) return 0U;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

bool remote_cfg_op_valid(uint8_t op, uint16_t arg0) {
    switch (op) {
        case REMOTE_CFG_OP_SHOW:
        case REMOTE_CFG_OP_REBOOT:
            return (arg0 == 0U);
        case REMOTE_CFG_OP_SET_CHAN:
            return (arg0 <= 13U); /* 0 = auto, 1..13 = JP fixed */
        case REMOTE_CFG_OP_SET_ROLE:
            return (arg0 <= 1U);  /* 0 = rx, 1 = tx */
        case REMOTE_CFG_OP_SET_SLEEP:
            return idle_sleep_timeout_valid(arg0); /* 0 = off, 10..3600 = sec */
        default:
            return false;
    }
}

size_t remote_cfg_encode_req(uint8_t *buf, size_t buf_len,
                             remote_cfg_op_t op, uint16_t arg0, uint32_t seq) {
    if (!buf || buf_len < sizeof(remote_cfg_req_t)) return 0U;
    if (!remote_cfg_op_valid((uint8_t)op, arg0)) return 0U;

    remote_cfg_req_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic    = REMOTE_CFG_MAGIC;
    pkt.version  = REMOTE_CFG_VERSION;
    pkt.msg_type = (uint8_t)REMOTE_CFG_MSG_REQ;
    pkt.op       = (uint8_t)op;
    pkt.arg0     = arg0;
    pkt.seq      = seq;
    pkt.crc32    = remote_cfg_crc32((const uint8_t *)&pkt, offsetof(remote_cfg_req_t, crc32));

    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool remote_cfg_decode_req(const uint8_t *buf, size_t len, remote_cfg_req_t *out) {
    if (!buf || !out || len < sizeof(remote_cfg_req_t)) return false;

    remote_cfg_req_t pkt;
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != REMOTE_CFG_MAGIC ||
        pkt.version != REMOTE_CFG_VERSION ||
        pkt.msg_type != (uint8_t)REMOTE_CFG_MSG_REQ) {
        return false;
    }
    uint32_t expect_crc = remote_cfg_crc32((const uint8_t *)&pkt, offsetof(remote_cfg_req_t, crc32));
    if (pkt.crc32 != expect_crc) {
        return false;
    }
    if (!remote_cfg_op_valid(pkt.op, pkt.arg0)) {
        return false;
    }
    *out = pkt;
    return true;
}

size_t remote_cfg_encode_ack(uint8_t *buf, size_t buf_len, const remote_cfg_ack_t *ack) {
    if (!buf || !ack || buf_len < sizeof(remote_cfg_ack_t)) return 0U;

    remote_cfg_ack_t pkt = *ack;
    pkt.magic    = REMOTE_CFG_MAGIC;
    pkt.version  = REMOTE_CFG_VERSION;
    pkt.msg_type = (uint8_t)REMOTE_CFG_MSG_ACK;
    pkt.crc32    = remote_cfg_crc32((const uint8_t *)&pkt, offsetof(remote_cfg_ack_t, crc32));

    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool remote_cfg_decode_ack(const uint8_t *buf, size_t len, remote_cfg_ack_t *out) {
    if (!buf || !out || len < sizeof(remote_cfg_ack_t)) return false;

    remote_cfg_ack_t pkt;
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != REMOTE_CFG_MAGIC ||
        pkt.version != REMOTE_CFG_VERSION ||
        pkt.msg_type != (uint8_t)REMOTE_CFG_MSG_ACK) {
        return false;
    }
    uint32_t expect_crc = remote_cfg_crc32((const uint8_t *)&pkt, offsetof(remote_cfg_ack_t, crc32));
    if (pkt.crc32 != expect_crc) {
        return false;
    }
    *out = pkt;
    return true;
}

bool remote_cfg_peer_mac_allowed(const uint8_t src_mac[6],
                                 const uint8_t configured_peer_mac[6],
                                 bool has_configured_peer) {
    if (!has_configured_peer || !src_mac || !configured_peer_mac) {
        return false;
    }
    static const uint8_t zero_mac[6]  = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    if (memcmp(configured_peer_mac, zero_mac, 6) == 0 ||
        memcmp(configured_peer_mac, bcast_mac, 6) == 0) {
        return false;
    }
    return (memcmp(src_mac, configured_peer_mac, 6) == 0);
}

const char *remote_cfg_op_name(remote_cfg_op_t op) {
    switch (op) {
        case REMOTE_CFG_OP_SHOW:     return "show";
        case REMOTE_CFG_OP_SET_CHAN: return "chan";
        case REMOTE_CFG_OP_SET_ROLE: return "role";
        case REMOTE_CFG_OP_REBOOT:    return "reboot";
        case REMOTE_CFG_OP_SET_SLEEP: return "sleep";
        default:                      return "unknown";
    }
}

const char *remote_cfg_status_name(remote_cfg_status_t st) {
    switch (st) {
        case REMOTE_CFG_STATUS_OK:          return "OK";
        case REMOTE_CFG_STATUS_ERR_BAD_ARG: return "ERR_BAD_ARG";
        case REMOTE_CFG_STATUS_ERR_AUTH:    return "ERR_AUTH";
        case REMOTE_CFG_STATUS_ERR_NVS:     return "ERR_NVS";
        case REMOTE_CFG_STATUS_ERR_UNSUP:   return "ERR_UNSUP";
        default:                            return "ERR_UNKNOWN";
    }
}
