// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mega_auth.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Remote runtime configuration over ESP-NOW ("RCFG" v1).
 *
 * Allows a local bench board's serial console to inspect or reconfigure its
 * peer over the existing ESP-NOW link without USB access:
 *   - remote show
 *   - remote chan <1..13|auto>
 *   - remote role <tx|rx>
 *   - remote sleep <10..3600|off>
 *   - remote reboot
 *
 * SECURITY:
 * - v1 (`REMOTE_CFG_VERSION = 1`): unauthenticated source-MAC check only (legacy dev mode
 *   when `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` is empty).
 * - v2 (`REMOTE_CFG_VERSION_AUTH = 2`): appends an 8-byte anti-replay nonce + 16-byte
 *   truncated RFC 2104 HMAC-SHA256 tag (domain-separated "RCFG-REQ" / "RCFG-ACK").
 *   Zero impact on bulk video/bench throughput (control-plane only; <50 us on ESP32-C6/S3).
 */

#define REMOTE_CFG_MAGIC        0x52434647U /* "RCFG" */
#define REMOTE_CFG_VERSION      1U
#define REMOTE_CFG_VERSION_AUTH 2U

typedef enum {
    REMOTE_CFG_MSG_REQ = 1,
    REMOTE_CFG_MSG_ACK = 2,
} remote_cfg_msg_type_t;

typedef enum {
    REMOTE_CFG_OP_SHOW     = 1, /* Query peer chan/role/peer/uptime */
    REMOTE_CFG_OP_SET_CHAN = 2, /* arg0: 0 = auto, 1..13 = JP fixed */
    REMOTE_CFG_OP_SET_ROLE  = 3, /* arg0: 0 = rx, 1 = tx */
    REMOTE_CFG_OP_REBOOT    = 4, /* Reboot peer after ACK */
    REMOTE_CFG_OP_SET_SLEEP   = 5, /* arg0: 0 = off, 10..3600 = idle sleep timeout (s) */
    REMOTE_CFG_OP_SET_VID_RES = 6, /* arg0: 0=vga, 1=720p, 2=1080p, 0xFFFF=reset */
    REMOTE_CFG_OP_SET_VID_Q   = 7, /* arg0: 4..63, or 0/0xFFFF=reset */
    REMOTE_CFG_OP_SET_VID_FB  = 8, /* arg0: 1..6, or 0/0xFFFF=reset */
    REMOTE_CFG_OP_SET_VID_FPS = 9,  /* arg0: 0=auto, 5..60=target fps, 0xFFFF=reset */
    REMOTE_CFG_OP_SET_TX_RUN  = 10, /* arg0: 0=stop/pause TX, 1=start/resume TX */
    REMOTE_CFG_OP_SET_APP_MODE = 11, /* arg0: 0=bench, 1=video, 2=still, 0xFFFF=reset */
    REMOTE_CFG_OP_SLEEP_NOW    = 12, /* arg0: 0=saved/default, 10..3600=immediate deep sleep (s) after ACK */
    REMOTE_CFG_OP_SET_VID_MOQ = 13, /* arg0: 0=off (FVI2 chunks), 1=on (MoQ-Now Lite), 0xFFFF=reset */
} remote_cfg_op_t;

#define REMOTE_CFG_VID_RESET_ARG 0xFFFFU

typedef enum {
    REMOTE_CFG_STATUS_OK          = 0,
    REMOTE_CFG_STATUS_ERR_BAD_ARG = 1,
    REMOTE_CFG_STATUS_ERR_AUTH    = 2,
    REMOTE_CFG_STATUS_ERR_NVS     = 3,
    REMOTE_CFG_STATUS_ERR_UNSUP   = 4,
} remote_cfg_status_t;

#define REMOTE_CFG_FLAG_CH_NVS   (1U << 0)
#define REMOTE_CFG_FLAG_ROLE_NVS (1U << 1)
#define REMOTE_CFG_FLAG_PEER_SET  (1U << 2)
#define REMOTE_CFG_FLAG_SLEEP_NVS (1U << 3)

typedef struct __attribute__((packed)) {
    uint32_t magic;     /* REMOTE_CFG_MAGIC */
    uint8_t  version;   /* REMOTE_CFG_VERSION */
    uint8_t  msg_type;  /* REMOTE_CFG_MSG_REQ */
    uint8_t  op;        /* remote_cfg_op_t */
    uint8_t  reserved;  /* 0 */
    uint16_t arg0;      /* channel (0..13), role (0..1), or sleep_s (0 / 10..3600) */
    uint16_t reserved2; /* 0 */
    uint32_t seq;       /* Request sequence number for ACK matching */
    uint32_t crc32;     /* IEEE 802.3 CRC-32 over preceding 16 bytes */
} remote_cfg_req_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;         /* REMOTE_CFG_MAGIC */
    uint8_t  version;       /* REMOTE_CFG_VERSION */
    uint8_t  msg_type;      /* REMOTE_CFG_MSG_ACK */
    uint8_t  op;            /* Echoed remote_cfg_op_t */
    uint8_t  status;        /* remote_cfg_status_t */
    uint32_t seq;           /* Echoed request seq */
    uint8_t  active_ch;     /* Current Wi-Fi primary channel (1..13) or 0 */
    uint8_t  next_fixed_ch; /* Next-boot fixed channel (0=auto, 1..13=JP) */
    uint8_t  active_role;   /* Current role (0=rx, 1=tx) */
    uint8_t  next_role;     /* Next-boot role (0=rx, 1=tx) */
    uint8_t  peer_mac[6];   /* Configured peer MAC on responder */
    uint8_t  will_reboot;   /* 1 if responder will reboot after sending ACK */
    uint8_t  flags;         /* REMOTE_CFG_FLAG_* bitmask */
    uint32_t uptime_ms;       /* Responder uptime in milliseconds */
    uint16_t sleep_timeout_s; /* Peer idle deep-sleep timeout (0=off, 10..3600=sec) */
    uint16_t vid_cfg_packed;  /* bit15=valid, bit14=fps_valid, bit13=sleep_en, bit12=tx_stopped, [11:8]=fb, [7:2]=q, [1:0]=res; 0 on bench */
    uint32_t crc32;           /* IEEE 802.3 CRC-32 over preceding 32 bytes */
} remote_cfg_ack_t;

/* Authenticated v2 wire envelopes (append 8B nonce + 16B truncated HMAC-SHA256). */
typedef struct __attribute__((packed)) {
    remote_cfg_req_t req;                        /* 20 B, version = REMOTE_CFG_VERSION_AUTH */
    uint64_t         nonce;                      /* Monotonic anti-replay nonce (LE) */
    uint8_t          tag[MEGA_AUTH_TAG_LEN];     /* HMAC-SHA256(psk, "RCFG-REQ\0" || req || nonce)[0..16] */
} remote_cfg_auth_req_t;

typedef struct __attribute__((packed)) {
    remote_cfg_ack_t ack;                        /* 36 B, version = REMOTE_CFG_VERSION_AUTH */
    uint64_t         nonce;                      /* Echoed request nonce (LE) */
    uint8_t          tag[MEGA_AUTH_TAG_LEN];     /* HMAC-SHA256(psk, "RCFG-ACK\0" || ack || nonce)[0..16] */
} remote_cfg_auth_ack_t;

/* Pure-C IEEE 802.3 CRC-32 helper (reuses fast lookup table). */
uint32_t remote_cfg_crc32(const uint8_t *data, size_t len);

/* Validate op and arg0 ranges (SET_CHAN: 0..13; SET_ROLE: 0..1; SET_SLEEP: 0 or 10..3600; SHOW/REBOOT: 0). */
bool remote_cfg_op_valid(uint8_t op, uint16_t arg0);

/* Encode request packet into `buf`. Returns sizeof(remote_cfg_req_t) or 0 on error. */
size_t remote_cfg_encode_req(uint8_t *buf, size_t buf_len,
                             remote_cfg_op_t op, uint16_t arg0, uint32_t seq);

/* Decode & validate request packet (magic, version, type, CRC-32, op/arg0). */
bool remote_cfg_decode_req(const uint8_t *buf, size_t len, remote_cfg_req_t *out);

/* Encode authenticated v2 request packet. Returns sizeof(remote_cfg_auth_req_t) or 0. */
size_t remote_cfg_encode_auth_req(uint8_t *buf, size_t buf_len,
                                  remote_cfg_op_t op, uint16_t arg0, uint32_t seq,
                                  uint64_t nonce, const uint8_t psk[MEGA_AUTH_PSK_LEN]);

/*
 * Decode & verify request packet respecting `auth` policy:
 * - If auth->enabled: accepts valid HMAC-SHA256 v2 packets whose nonce passes `replay_win`.
 *   Legacy v1 packets are accepted ONLY if !auth->required.
 * - If !auth || !auth->enabled: accepts valid v1 packets.
 */
bool remote_cfg_decode_req_ex(const uint8_t *buf, size_t len,
                              mega_auth_state_t *auth,
                              remote_cfg_req_t *out, uint64_t *nonce_out);

/* Encode ACK packet into `buf` (populates magic/version/msg_type/crc32). Returns sizeof(remote_cfg_ack_t) or 0. */
size_t remote_cfg_encode_ack(uint8_t *buf, size_t buf_len, const remote_cfg_ack_t *ack);

/* Decode & validate ACK packet (magic, version, type, CRC-32). */
bool remote_cfg_decode_ack(const uint8_t *buf, size_t len, remote_cfg_ack_t *out);

/* Encode authenticated v2 ACK packet binding `nonce`. Returns sizeof(remote_cfg_auth_ack_t) or 0. */
size_t remote_cfg_encode_auth_ack(uint8_t *buf, size_t buf_len,
                                  const remote_cfg_ack_t *ack,
                                  uint64_t nonce, const uint8_t psk[MEGA_AUTH_PSK_LEN]);

/* Decode & verify ACK packet respecting `auth` policy and expected `req_nonce` (0 = don't match). */
bool remote_cfg_decode_ack_ex(const uint8_t *buf, size_t len,
                              const mega_auth_state_t *auth,
                              uint64_t expected_nonce,
                              remote_cfg_ack_t *out);

/*
 * Check whether `src_mac` matches the configured peer MAC.
 * Rejects unset, all-zero, or broadcast (FF:FF:FF:FF:FF:FF) peer MACs.
 */
bool remote_cfg_peer_mac_allowed(const uint8_t src_mac[6],
                                 const uint8_t configured_peer_mac[6],
                                 bool has_configured_peer);

/* True if `mac` equals the Kconfig placeholder peer MAC (02:00:00:00:00:01). */
bool remote_cfg_is_placeholder_mac(const uint8_t mac[6]);

/*
 * Resolve the effective peer MAC for RX remote-cfg / OTA validation:
 * - Enforces an explicit NVS override or a non-placeholder Kconfig peer MAC.
 * - Treats the Kconfig placeholder (02:00:00:00:00:01) when not from NVS as unset
 *   and falls back to the active linked peer MAC.
 */
bool remote_cfg_resolve_rx_peer(const uint8_t configured_mac[6],
                                bool has_configured,
                                bool configured_from_nvs,
                                const uint8_t linked_mac[6],
                                bool is_linked,
                                uint8_t out_mac[6]);

/*
 * Extended RX peer MAC resolver with NVS-bonded last-peer fallback for cross-mode
 * and post-OTA remote_cfg recovery when RX is unlinked on Rendezvous Ch 11:
 *   1. Explicit NVS peer or non-placeholder Kconfig peer MAC
 *   2. Active live linked peer MAC
 *   3. Bonded NVS last_peer MAC (learned from prior handshake or verified OTA)
 */
bool remote_cfg_resolve_rx_peer_ex(const uint8_t configured_mac[6],
                                   bool has_configured,
                                   bool configured_from_nvs,
                                   const uint8_t linked_mac[6],
                                   bool is_linked,
                                   const uint8_t bonded_mac[6],
                                   bool has_bonded,
                                   uint8_t out_mac[6]);

/* True if TX remote_cfg should fall back to Rendezvous Ch after operating-ch attempts fail. */
bool remote_cfg_should_try_rendezvous(uint8_t cur_ch, uint8_t rendezvous_ch, bool got_ack);

/* Pack/unpack optional video TX config inside remote_cfg_ack_t.vid_cfg_packed (zero wire size change). */
uint16_t remote_cfg_pack_vid(uint8_t res, uint8_t q, uint8_t fb);
bool     remote_cfg_unpack_vid(uint16_t packed, uint8_t *res_out, uint8_t *q_out, uint8_t *fb_out);
/* Store/read optional video target FPS in video ACK (bit14 of vid_cfg_packed + sleep_timeout_s). */
void     remote_cfg_ack_set_vid_fps(remote_cfg_ack_t *ack, uint8_t fps);
bool     remote_cfg_ack_get_vid_fps(const remote_cfg_ack_t *ack, uint8_t *fps_out);

const char *remote_cfg_op_name(remote_cfg_op_t op);
const char *remote_cfg_status_name(remote_cfg_status_t st);

#ifdef __cplusplus
}
#endif
