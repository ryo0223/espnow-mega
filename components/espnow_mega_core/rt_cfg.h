// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef ESP_PLATFORM
#include "esp_err.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Runtime channel configuration (NVS-backed, Kconfig fallback) + lightweight
 * serial console command parser ("chan 13", "chan auto", "chan reset", "chan",
 * "reboot", "help").
 *
 * Design:
 * - Pure-C parser and resolver compile and test on host without ESP-IDF.
 * - NVS namespace "mega_cfg", key "fixed_ch" (uint8_t: 0 = auto scan, 1..13 = JP fixed).
 * - Kconfig CONFIG_FIXED_CHANNEL is used whenever NVS has no valid override.
 * - Changes are persisted to NVS and applied on reboot ("reboot" or reset) so
 *   channel scan, chan_retreat, and rendezvous handshake start cleanly.
 * - Console task runs at priority 1 (50 ms poll) with zero hot-path TX/RX cost;
 *   do NOT start it on binary-USB RX roles (video RX, still RX).
 */

#define RT_CFG_NVS_NAMESPACE   "mega_cfg"
#define RT_CFG_NVS_KEY_CHAN    "fixed_ch"
#define RT_CFG_NVS_KEY_ROLE    "bench_role"
#define RT_CFG_NVS_KEY_PEER    "peer_mac"

typedef enum {
    RT_CFG_ROLE_RX = 0,
    RT_CFG_ROLE_TX = 1,
} rt_cfg_role_t;

typedef enum {
    RT_CFG_CMD_NONE    = 0, /* Empty / whitespace-only line */
    RT_CFG_CMD_SHOW    = 1, /* "chan", "chan show", "chan ?" */
    RT_CFG_CMD_SET     = 2, /* "chan auto", "chan 0", "chan 1..13" */
    RT_CFG_CMD_CLEAR   = 3, /* "chan reset", "chan default" */
    RT_CFG_CMD_REBOOT  = 4, /* "reboot" */
    RT_CFG_CMD_HELP    = 5, /* "help", "?" */
    RT_CFG_CMD_INVALID   = 6, /* Unknown command or out-of-range channel */
    RT_CFG_CMD_ROLE_SHOW = 7, /* "role", "role show", "role ?" */
    RT_CFG_CMD_ROLE_SET  = 8, /* "role tx", "role rx" */
    RT_CFG_CMD_ROLE_CLR  = 9, /* "role reset", "role default" */
    RT_CFG_CMD_PEER_SHOW = 10, /* "peer", "peer show", "peer ?" */
    RT_CFG_CMD_PEER_SET  = 11, /* "peer AA:BB:CC:DD:EE:FF" */
    RT_CFG_CMD_PEER_CLR  = 12, /* "peer reset", "peer default" */
    RT_CFG_CMD_OTA_STATUS = 13, /* "ota status" */
    RT_CFG_CMD_OTA_ROLLBACK = 14, /* "ota rollback" */
    RT_CFG_CMD_OTA_ABORT = 15, /* "ota abort" */
    RT_CFG_CMD_OTA_SEND   = 16, /* "ota send" (same-chip running image) */
    RT_CFG_CMD_OTA_PUSH   = 17, /* "ota push <size> <chip_id> <sha256_hex>" */
    RT_CFG_CMD_OTA_CHUNK  = 18, /* "ota chunk <seq> <base64>" */
    RT_CFG_CMD_OTA_COMMIT = 19, /* "ota commit" */
    RT_CFG_CMD_OTA_BPUSH  = 20, /* "ota bpush <size> <chip_id> <sha256_hex> [win]" */
} rt_cfg_cmd_type_t;

typedef struct {
    rt_cfg_cmd_type_t type;
    uint8_t           channel;     /* Valid when type == RT_CFG_CMD_SET (0=auto, 1..13=JP) */
    rt_cfg_role_t     role;        /* Valid when type == RT_CFG_CMD_ROLE_SET */
    uint8_t           mac[6];      /* Valid when type == RT_CFG_CMD_PEER_SET */
    char              mac_str[18]; /* Normalized lowercase "aa:bb:cc:dd:ee:ff" */
    uint32_t          ota_size;    /* Valid when type == RT_CFG_CMD_OTA_PUSH */
    uint16_t          ota_chip_id; /* Valid when type == RT_CFG_CMD_OTA_PUSH / BPUSH */
    uint8_t           ota_window;  /* Valid when type == RT_CFG_CMD_OTA_BPUSH (0=default) */
    uint32_t          ota_seq;     /* Valid when type == RT_CFG_CMD_OTA_CHUNK */
    uint8_t           ota_sha256[32]; /* Valid when type == RT_CFG_CMD_OTA_PUSH */
    const char       *ota_b64;     /* Pointer into input line for RT_CFG_CMD_OTA_CHUNK */
} rt_cfg_cmd_t;

/* Pure-C resolver: prefers valid NVS value (0 or JP 1..13), else valid Kconfig default, else 0 (auto). */
uint8_t rt_cfg_resolve_fixed_ch(uint8_t kconfig_default, bool has_nvs_val, uint8_t nvs_val);

/* Pure-C case-insensitive line parser for serial console commands. */
rt_cfg_cmd_t rt_cfg_parse_line(const char *line);

/* Format channel value into `buf` ("auto" for 0, "1".."13" for JP fixed). Returns `buf`. */
const char *rt_cfg_format_ch(uint8_t ch, char *buf, size_t buf_len);
const char *rt_cfg_role_name(rt_cfg_role_t role);
bool rt_cfg_parse_mac(const char *str, uint8_t out_mac[6], char out_str[18]);
void rt_cfg_format_mac(const uint8_t mac[6], char out_str[18]);
rt_cfg_role_t rt_cfg_resolve_role(bool kconfig_is_tx, bool has_nvs_val, uint8_t nvs_val);

#ifdef ESP_PLATFORM
/* Load active fixed channel from NVS ("mega_cfg"/"fixed_ch"), falling back to kconfig_default. */
uint8_t rt_cfg_load_fixed_ch(uint8_t kconfig_default, bool *from_nvs_out);
rt_cfg_role_t rt_cfg_load_bench_role(bool kconfig_is_tx, bool *from_nvs_out);
esp_err_t rt_cfg_save_bench_role(rt_cfg_role_t role);
esp_err_t rt_cfg_clear_bench_role(void);
bool rt_cfg_load_peer_mac(const char *kconfig_mac, uint8_t out_mac[6], char out_str[18], bool *from_nvs_out);
esp_err_t rt_cfg_save_peer_mac(const uint8_t mac[6]);
esp_err_t rt_cfg_clear_peer_mac(void);

/* Persist fixed channel (0 = auto, 1..13 = JP fixed) to NVS. Returns ESP_ERR_INVALID_ARG if invalid. */
esp_err_t rt_cfg_save_fixed_ch(uint8_t ch);

/* Erase NVS override so Kconfig default takes effect on next boot. */
esp_err_t rt_cfg_clear_fixed_ch(void);

/*
 * Start low-priority serial console task (reads UART0 / USB-Serial-JTAG RX without
 * conflicting with ESP_LOG/printf output). Safe to call once per boot; no-op if already started.
 * Do NOT call on roles that own USB-Serial/JTAG for binary framing (video RX, still RX).
 */
void rt_cfg_console_configure_bench(bool is_tx, bool kconfig_is_tx, const char *kconfig_peer_mac, const char *active_peer_mac);
typedef void (*rt_cfg_ota_send_cb_t)(void);
typedef esp_err_t (*rt_cfg_ota_push_begin_cb_t)(uint32_t image_size, uint16_t chip_id, const uint8_t sha256[32], uint16_t *chunk_size_out);
typedef esp_err_t (*rt_cfg_ota_push_chunk_cb_t)(uint32_t seq, const uint8_t *payload, uint16_t len, uint32_t *next_off_out);
typedef esp_err_t (*rt_cfg_ota_push_commit_cb_t)(void);
void rt_cfg_console_set_ota_hooks(rt_cfg_ota_send_cb_t send_cb, void (*abort_cb)(void));
void rt_cfg_console_set_ota_push_hooks(rt_cfg_ota_push_begin_cb_t begin_cb,
                                       rt_cfg_ota_push_chunk_cb_t chunk_cb,
                                       rt_cfg_ota_push_commit_cb_t commit_cb);

/* Pipelined binary host-push hooks (`ota bpush` + "OTB1" frames). */
typedef esp_err_t (*rt_cfg_ota_bpush_begin_cb_t)(uint32_t image_size, uint16_t chip_id,
                                                  const uint8_t sha256[32], uint8_t req_win,
                                                  uint16_t *chunk_size_out, uint8_t *eff_win_out);
typedef esp_err_t (*rt_cfg_ota_bpush_chunk_cb_t)(uint32_t seq, const uint8_t *payload,
                                                  uint16_t len, uint32_t crc32,
                                                  uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                                  bool *advanced_out);
typedef esp_err_t (*rt_cfg_ota_bpush_poll_cb_t)(uint32_t *acked_seq_out, uint32_t *acked_off_out,
                                                 bool *advanced_out);
typedef esp_err_t (*rt_cfg_ota_bpush_commit_cb_t)(void);
void rt_cfg_console_set_ota_bpush_hooks(rt_cfg_ota_bpush_begin_cb_t begin_cb,
                                        rt_cfg_ota_bpush_chunk_cb_t chunk_cb,
                                        rt_cfg_ota_bpush_poll_cb_t poll_cb,
                                        rt_cfg_ota_bpush_commit_cb_t commit_cb);
void rt_cfg_console_start(uint8_t kconfig_default, uint8_t active_fixed_ch);
#endif

#ifdef __cplusplus
}
#endif
