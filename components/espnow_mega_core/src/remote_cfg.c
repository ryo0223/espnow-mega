// SPDX-License-Identifier: Apache-2.0
#include "remote_cfg.h"
#include "idle_sleep.h"
#include "ota_proto.h"

#include <string.h>

uint32_t remote_cfg_crc32(const uint8_t *data, size_t len) {
    return espnow_ota_crc32(data, len);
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
        case REMOTE_CFG_OP_SET_VID_RES:
            return (arg0 <= 2U) || (arg0 == REMOTE_CFG_VID_RESET_ARG);
        case REMOTE_CFG_OP_SET_VID_Q:
            return (arg0 >= 4U && arg0 <= 63U) || (arg0 == 0U) || (arg0 == REMOTE_CFG_VID_RESET_ARG);
        case REMOTE_CFG_OP_SET_VID_FB:
            return (arg0 >= 1U && arg0 <= 6U) || (arg0 == 0U) || (arg0 == REMOTE_CFG_VID_RESET_ARG);
        case REMOTE_CFG_OP_SET_VID_FPS:
            return (arg0 == 0U) || (arg0 >= 5U && arg0 <= 60U) || (arg0 == REMOTE_CFG_VID_RESET_ARG);
        case REMOTE_CFG_OP_SET_TX_RUN:
            return (arg0 <= 1U); /* 0 = stop/pause, 1 = start/resume */
        case REMOTE_CFG_OP_SET_APP_MODE:
            return (arg0 <= 2U) || (arg0 == REMOTE_CFG_VID_RESET_ARG); /* 0=bench, 1=video, 2=still, 0xFFFF=reset */
        case REMOTE_CFG_OP_SLEEP_NOW:
            return (arg0 == 0U) || idle_sleep_timeout_valid(arg0); /* 0=saved/default, 10..3600=sec */
        case REMOTE_CFG_OP_SET_VID_MOQ:
            return (arg0 <= 1U) || (arg0 == REMOTE_CFG_VID_RESET_ARG); /* 0=off, 1=on, 0xFFFF=reset */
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

static void rcfg_put_u64_le(uint8_t out[8], uint64_t v) {
    for (size_t i = 0U; i < 8U; i++) {
        out[i] = (uint8_t)((v >> (i * 8U)) & 0xFFU);
    }
}

static uint64_t rcfg_get_u64_le(const uint8_t in[8]) {
    uint64_t v = 0U;
    for (size_t i = 0U; i < 8U; i++) {
        v |= ((uint64_t)in[i]) << (i * 8U);
    }
    return v;
}

size_t remote_cfg_encode_auth_req(uint8_t *buf, size_t buf_len,
                                  remote_cfg_op_t op, uint16_t arg0, uint32_t seq,
                                  uint64_t nonce, const uint8_t psk[MEGA_AUTH_PSK_LEN]) {
    if (!buf || !psk || nonce == 0U || buf_len < sizeof(remote_cfg_auth_req_t)) return 0U;
    if (!remote_cfg_op_valid((uint8_t)op, arg0)) return 0U;

    remote_cfg_auth_req_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.req.magic    = REMOTE_CFG_MAGIC;
    pkt.req.version  = REMOTE_CFG_VERSION_AUTH;
    pkt.req.msg_type = (uint8_t)REMOTE_CFG_MSG_REQ;
    pkt.req.op       = (uint8_t)op;
    pkt.req.arg0     = arg0;
    pkt.req.seq      = seq;
    pkt.req.crc32    = remote_cfg_crc32((const uint8_t *)&pkt.req, offsetof(remote_cfg_req_t, crc32));
    uint8_t nonce_le[8];
    rcfg_put_u64_le(nonce_le, nonce);
    memcpy(&pkt.nonce, nonce_le, sizeof(nonce_le));
    mega_auth_compute_tag(psk, "RCFG-REQ",
                          (const uint8_t *)&pkt.req, sizeof(pkt.req),
                          nonce_le, sizeof(nonce_le),
                          pkt.tag);
    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool remote_cfg_decode_req_ex(const uint8_t *buf, size_t len,
                              mega_auth_state_t *auth,
                              remote_cfg_req_t *out, uint64_t *nonce_out) {
    if (nonce_out) *nonce_out = 0U;
    if (!buf || !out || len < sizeof(remote_cfg_req_t)) return false;

    uint8_t ver = buf[4];
    if (ver == REMOTE_CFG_VERSION_AUTH) {
        if (!auth || !auth->enabled || len < sizeof(remote_cfg_auth_req_t)) return false;
        remote_cfg_auth_req_t pkt;
        memcpy(&pkt, buf, sizeof(pkt));
        if (pkt.req.magic != REMOTE_CFG_MAGIC ||
            pkt.req.msg_type != (uint8_t)REMOTE_CFG_MSG_REQ) {
            return false;
        }
        uint32_t expect_crc = remote_cfg_crc32((const uint8_t *)&pkt.req,
                                               offsetof(remote_cfg_req_t, crc32));
        if (pkt.req.crc32 != expect_crc || !remote_cfg_op_valid(pkt.req.op, pkt.req.arg0)) {
            return false;
        }
        uint8_t nonce_le[8];
        memcpy(nonce_le, &pkt.nonce, sizeof(nonce_le));
        uint64_t nonce = rcfg_get_u64_le(nonce_le);
        if (!mega_replay_win_check_only(&auth->rx_win, nonce)) {
            return false;
        }
        uint8_t expect_tag[MEGA_AUTH_TAG_LEN];
        mega_auth_compute_tag(auth->psk, "RCFG-REQ",
                              (const uint8_t *)&pkt.req, sizeof(pkt.req),
                              nonce_le, sizeof(nonce_le),
                              expect_tag);
        if (!mega_auth_ct_equal(pkt.tag, expect_tag, MEGA_AUTH_TAG_LEN)) {
            return false;
        }
        (void)mega_replay_win_check_and_update(&auth->rx_win, nonce);
        *out = pkt.req;
        if (nonce_out) *nonce_out = nonce;
        return true;
    }

    if (auth && auth->enabled && auth->required) {
        return false;
    }
    return remote_cfg_decode_req(buf, len, out);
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

size_t remote_cfg_encode_auth_ack(uint8_t *buf, size_t buf_len,
                                  const remote_cfg_ack_t *ack,
                                  uint64_t nonce, const uint8_t psk[MEGA_AUTH_PSK_LEN]) {
    if (!buf || !ack || !psk || nonce == 0U || buf_len < sizeof(remote_cfg_auth_ack_t)) return 0U;

    remote_cfg_auth_ack_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.ack          = *ack;
    pkt.ack.magic    = REMOTE_CFG_MAGIC;
    pkt.ack.version  = REMOTE_CFG_VERSION_AUTH;
    pkt.ack.msg_type = (uint8_t)REMOTE_CFG_MSG_ACK;
    pkt.ack.crc32    = remote_cfg_crc32((const uint8_t *)&pkt.ack, offsetof(remote_cfg_ack_t, crc32));
    uint8_t nonce_le[8];
    rcfg_put_u64_le(nonce_le, nonce);
    memcpy(&pkt.nonce, nonce_le, sizeof(nonce_le));
    mega_auth_compute_tag(psk, "RCFG-ACK",
                          (const uint8_t *)&pkt.ack, sizeof(pkt.ack),
                          nonce_le, sizeof(nonce_le),
                          pkt.tag);
    memcpy(buf, &pkt, sizeof(pkt));
    return sizeof(pkt);
}

bool remote_cfg_decode_ack_ex(const uint8_t *buf, size_t len,
                              const mega_auth_state_t *auth,
                              uint64_t expected_nonce,
                              remote_cfg_ack_t *out) {
    if (!buf || !out || len < sizeof(remote_cfg_ack_t)) return false;

    uint8_t ver = buf[4];
    if (ver == REMOTE_CFG_VERSION_AUTH) {
        if (!auth || !auth->enabled || len < sizeof(remote_cfg_auth_ack_t)) return false;
        remote_cfg_auth_ack_t pkt;
        memcpy(&pkt, buf, sizeof(pkt));
        if (pkt.ack.magic != REMOTE_CFG_MAGIC ||
            pkt.ack.msg_type != (uint8_t)REMOTE_CFG_MSG_ACK) {
            return false;
        }
        uint32_t expect_crc = remote_cfg_crc32((const uint8_t *)&pkt.ack,
                                               offsetof(remote_cfg_ack_t, crc32));
        if (pkt.ack.crc32 != expect_crc) {
            return false;
        }
        uint8_t nonce_le[8];
        memcpy(nonce_le, &pkt.nonce, sizeof(nonce_le));
        uint64_t nonce = rcfg_get_u64_le(nonce_le);
        if (expected_nonce != 0U && nonce != expected_nonce) {
            return false;
        }
        uint8_t expect_tag[MEGA_AUTH_TAG_LEN];
        mega_auth_compute_tag(auth->psk, "RCFG-ACK",
                              (const uint8_t *)&pkt.ack, sizeof(pkt.ack),
                              nonce_le, sizeof(nonce_le),
                              expect_tag);
        if (!mega_auth_ct_equal(pkt.tag, expect_tag, MEGA_AUTH_TAG_LEN)) {
            return false;
        }
        *out = pkt.ack;
        return true;
    }

    if (auth && auth->enabled && auth->required) {
        return false;
    }
    return remote_cfg_decode_ack(buf, len, out);
}

static bool rcfg_mac_is_usable(const uint8_t mac[6]) {
    if (!mac) return false;
    static const uint8_t zero_mac[6]  = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    return (memcmp(mac, zero_mac, 6) != 0 && memcmp(mac, bcast_mac, 6) != 0);
}

bool remote_cfg_is_placeholder_mac(const uint8_t mac[6]) {
    if (!mac) return false;
    static const uint8_t placeholder_mac[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
    return (memcmp(mac, placeholder_mac, 6) == 0);
}

bool remote_cfg_resolve_rx_peer_ex(const uint8_t configured_mac[6],
                                   bool has_configured,
                                   bool configured_from_nvs,
                                   const uint8_t linked_mac[6],
                                   bool is_linked,
                                   const uint8_t bonded_mac[6],
                                   bool has_bonded,
                                   uint8_t out_mac[6]) {
    if (has_configured && rcfg_mac_is_usable(configured_mac) &&
        (configured_from_nvs || !remote_cfg_is_placeholder_mac(configured_mac))) {
        if (out_mac) memcpy(out_mac, configured_mac, 6);
        return true;
    }
    if (is_linked && rcfg_mac_is_usable(linked_mac)) {
        if (out_mac) memcpy(out_mac, linked_mac, 6);
        return true;
    }
    if (has_bonded && rcfg_mac_is_usable(bonded_mac) && !remote_cfg_is_placeholder_mac(bonded_mac)) {
        if (out_mac) memcpy(out_mac, bonded_mac, 6);
        return true;
    }
    return false;
}

bool remote_cfg_resolve_rx_peer(const uint8_t configured_mac[6],
                                bool has_configured,
                                bool configured_from_nvs,
                                const uint8_t linked_mac[6],
                                bool is_linked,
                                uint8_t out_mac[6]) {
    return remote_cfg_resolve_rx_peer_ex(configured_mac, has_configured, configured_from_nvs,
                                         linked_mac, is_linked, NULL, false, out_mac);
}

bool remote_cfg_should_try_rendezvous(uint8_t cur_ch, uint8_t rendezvous_ch, bool got_ack) {
    return (!got_ack && rendezvous_ch >= 1U && rendezvous_ch <= 13U && cur_ch != rendezvous_ch);
}

bool remote_cfg_peer_mac_allowed(const uint8_t src_mac[6],
                                 const uint8_t configured_peer_mac[6],
                                 bool has_configured_peer) {
    if (!has_configured_peer || !src_mac || !rcfg_mac_is_usable(configured_peer_mac)) {
        return false;
    }
    return (memcmp(src_mac, configured_peer_mac, 6) == 0);
}

uint16_t remote_cfg_pack_vid(uint8_t res, uint8_t q, uint8_t fb) {
    return (uint16_t)(0x8000U |
                      ((uint16_t)(res & 0x03U)) |
                      ((uint16_t)(q & 0x3FU) << 2) |
                      ((uint16_t)(fb & 0x0FU) << 8));
}

bool remote_cfg_unpack_vid(uint16_t packed, uint8_t *res_out, uint8_t *q_out, uint8_t *fb_out) {
    if ((packed & 0x8000U) == 0U) return false;
    if (res_out) *res_out = (uint8_t)(packed & 0x03U);
    if (q_out)   *q_out   = (uint8_t)((packed >> 2) & 0x3FU);
    if (fb_out)  *fb_out  = (uint8_t)((packed >> 8) & 0x0FU);
    return true;
}

void remote_cfg_ack_set_vid_fps(remote_cfg_ack_t *ack, uint8_t fps) {
    if (!ack) return;
    ack->vid_cfg_packed |= 0x4000U;
    ack->sleep_timeout_s = (uint16_t)fps;
}

bool remote_cfg_ack_get_vid_fps(const remote_cfg_ack_t *ack, uint8_t *fps_out) {
    if (!ack || (ack->vid_cfg_packed & 0xC000U) != 0xC000U) return false;
    if (fps_out) *fps_out = (uint8_t)(ack->sleep_timeout_s & 0xFFU);
    return true;
}

const char *remote_cfg_op_name(remote_cfg_op_t op) {
    switch (op) {
        case REMOTE_CFG_OP_SHOW:        return "show";
        case REMOTE_CFG_OP_SET_CHAN:    return "chan";
        case REMOTE_CFG_OP_SET_ROLE:    return "role";
        case REMOTE_CFG_OP_REBOOT:      return "reboot";
        case REMOTE_CFG_OP_SET_SLEEP:   return "sleep";
        case REMOTE_CFG_OP_SET_VID_RES: return "res";
        case REMOTE_CFG_OP_SET_VID_Q:   return "q";
        case REMOTE_CFG_OP_SET_VID_FB:  return "fb";
        case REMOTE_CFG_OP_SET_VID_FPS: return "fps";
        case REMOTE_CFG_OP_SET_TX_RUN:  return "tx";
        case REMOTE_CFG_OP_SET_APP_MODE: return "mode";
        case REMOTE_CFG_OP_SLEEP_NOW:    return "sleep_now";
        case REMOTE_CFG_OP_SET_VID_MOQ:  return "moq";
        default:                        return "unknown";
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
