// SPDX-License-Identifier: Apache-2.0
#include "rt_cfg.h"
#include "ota_proto.h"
#include "ota_mgr.h"
#include "chan_select.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

static bool is_valid_cfg_ch(uint8_t ch) {
    return (ch == 0U) || chan_select_is_valid_jp(ch);
}

static bool ascii_strieq(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) {
            return false;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

uint8_t rt_cfg_resolve_fixed_ch(uint8_t kconfig_default, bool has_nvs_val, uint8_t nvs_val) {
    if (has_nvs_val && is_valid_cfg_ch(nvs_val)) {
        return nvs_val;
    }
    if (is_valid_cfg_ch(kconfig_default)) {
        return kconfig_default;
    }
    return 0U;
}

const char *rt_cfg_role_name(rt_cfg_role_t role) {
    return (role == RT_CFG_ROLE_TX) ? "tx" : "rx";
}

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool rt_cfg_parse_mac(const char *str, uint8_t out_mac[6], char out_str[18]) {
    if (!str) return false;
    uint8_t tmp[6];
    for (int i = 0; i < 6; i++) {
        int hi = hex_val(str[i * 3]);
        int lo = hex_val(str[i * 3 + 1]);
        if (hi < 0 || lo < 0) return false;
        if (i < 5 && str[i * 3 + 2] != ':') return false;
        tmp[i] = (uint8_t)((hi << 4) | lo);
    }
    if (str[17] != '\0') return false;
    if (out_mac) memcpy(out_mac, tmp, 6);
    if (out_str) rt_cfg_format_mac(tmp, out_str);
    return true;
}

void rt_cfg_format_mac(const uint8_t mac[6], char out_str[18]) {
    if (!out_str) return;
    if (!mac) {
        out_str[0] = '\0';
        return;
    }
    snprintf(out_str, 18, "%02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

rt_cfg_role_t rt_cfg_resolve_role(bool kconfig_is_tx, bool has_nvs_val, uint8_t nvs_val) {
    if (has_nvs_val) {
        if (nvs_val == (uint8_t)RT_CFG_ROLE_TX) return RT_CFG_ROLE_TX;
        if (nvs_val == (uint8_t)RT_CFG_ROLE_RX) return RT_CFG_ROLE_RX;
    }
    return kconfig_is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX;
}

const char *rt_cfg_format_ch(uint8_t ch, char *buf, size_t buf_len) {
    if (!buf || buf_len == 0U) return "";
    if (ch == 0U) {
        snprintf(buf, buf_len, "auto");
    } else {
        snprintf(buf, buf_len, "%u", (unsigned)ch);
    }
    return buf;
}

rt_cfg_cmd_t rt_cfg_parse_line(const char *line) {
    rt_cfg_cmd_t out = { .type = RT_CFG_CMD_NONE, .channel = 0U };
    if (!line) return out;

    /* Fast-path check for long 'ota chunk <seq> <base64>' line (avoid copying 700+ bytes) */
    const char *lp = line;
    while (*lp != '\0' && isspace((unsigned char)*lp)) lp++;
    if (strncasecmp(lp, "ota", 3) == 0 && isspace((unsigned char)lp[3])) {
        const char *p2 = lp + 3;
        while (*p2 != '\0' && isspace((unsigned char)*p2)) p2++;
        if (strncasecmp(p2, "chunk", 5) == 0 && isspace((unsigned char)p2[5])) {
            const char *p3 = p2 + 5;
            while (*p3 != '\0' && isspace((unsigned char)*p3)) p3++;
            if (!isdigit((unsigned char)*p3)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            uint32_t seq = 0U;
            while (isdigit((unsigned char)*p3)) {
                seq = seq * 10U + (uint32_t)(*p3 - '0');
                p3++;
            }
            if (!isspace((unsigned char)*p3)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            while (*p3 != '\0' && isspace((unsigned char)*p3)) p3++;
            if (*p3 == '\0') {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_OTA_CHUNK;
            out.ota_seq = seq;
            out.ota_b64 = p3;
            return out;
        }
    }

    /* Copy up to 127 chars and split into at most 5 whitespace-separated tokens */
    char buf[128];
    size_t n = 0;
    while (line[n] != '\0' && n < sizeof(buf) - 1U) {
        buf[n] = line[n];
        n++;
    }
    buf[n] = '\0';

    char *tok[5] = { NULL, NULL, NULL, NULL, NULL };
    int ntok = 0;
    char *p = buf;
    while (*p != '\0' && ntok < 5) {
        while (*p != '\0' && isspace((unsigned char)*p)) p++;
        if (*p == '\0') break;
        tok[ntok++] = p;
        while (*p != '\0' && !isspace((unsigned char)*p)) p++;
        if (*p != '\0') {
            *p = '\0';
            p++;
        }
    }

    if (ntok == 0) {
        out.type = RT_CFG_CMD_NONE;
        return out;
    }

    if (ascii_strieq(tok[0], "help") || strcmp(tok[0], "?") == 0) {
        out.type = (ntok == 1) ? RT_CFG_CMD_HELP : RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "reboot")) {
        out.type = (ntok == 1) ? RT_CFG_CMD_REBOOT : RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "ota")) {
        if (ntok == 1) {
            out.type = RT_CFG_CMD_OTA_STATUS;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "status")) {
            out.type = RT_CFG_CMD_OTA_STATUS;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "rollback")) {
            out.type = RT_CFG_CMD_OTA_ROLLBACK;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "abort")) {
            out.type = RT_CFG_CMD_OTA_ABORT;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "send")) {
            out.type = RT_CFG_CMD_OTA_SEND;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "commit")) {
            out.type = RT_CFG_CMD_OTA_COMMIT;
            return out;
        }
        if (ntok == 5 && ascii_strieq(tok[1], "push")) {
            /* ota push <size> <chip_id> <sha256_hex> */
            uint32_t sz = 0U;
            const char *s = tok[2];
            if (*s == '\0') { out.type = RT_CFG_CMD_INVALID; return out; }
            for (; *s; s++) {
                if (!isdigit((unsigned char)*s)) { out.type = RT_CFG_CMD_INVALID; return out; }
                sz = sz * 10U + (uint32_t)(*s - '0');
            }
            uint32_t cid = 0U;
            s = tok[3];
            if (*s == '\0') { out.type = RT_CFG_CMD_INVALID; return out; }
            for (; *s; s++) {
                if (!isdigit((unsigned char)*s)) { out.type = RT_CFG_CMD_INVALID; return out; }
                cid = cid * 10U + (uint32_t)(*s - '0');
                if (cid > 65535U) { out.type = RT_CFG_CMD_INVALID; return out; }
            }
            if (sz == 0U || !espnow_ota_parse_sha256_hex(tok[4], out.ota_sha256)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_OTA_PUSH;
            out.ota_size = sz;
            out.ota_chip_id = (uint16_t)cid;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "role")) {
        if (ntok == 1) {
            out.type = RT_CFG_CMD_ROLE_SHOW;
            return out;
        }
        if (ntok > 2) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0) {
            out.type = RT_CFG_CMD_ROLE_SHOW;
            return out;
        }
        if (ascii_strieq(tok[1], "tx")) {
            out.type = RT_CFG_CMD_ROLE_SET;
            out.role = RT_CFG_ROLE_TX;
            return out;
        }
        if (ascii_strieq(tok[1], "rx")) {
            out.type = RT_CFG_CMD_ROLE_SET;
            out.role = RT_CFG_ROLE_RX;
            return out;
        }
        if (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default")) {
            out.type = RT_CFG_CMD_ROLE_CLR;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "peer")) {
        if (ntok == 1) {
            out.type = RT_CFG_CMD_PEER_SHOW;
            return out;
        }
        if (ntok > 2) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0) {
            out.type = RT_CFG_CMD_PEER_SHOW;
            return out;
        }
        if (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default")) {
            out.type = RT_CFG_CMD_PEER_CLR;
            return out;
        }
        if (rt_cfg_parse_mac(tok[1], out.mac, out.mac_str)) {
            out.type = RT_CFG_CMD_PEER_SET;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "chan")) {
        if (ntok == 1) {
            out.type = RT_CFG_CMD_SHOW;
            return out;
        }
        if (ntok > 2) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0) {
            out.type = RT_CFG_CMD_SHOW;
            return out;
        }
        if (ascii_strieq(tok[1], "auto")) {
            out.type = RT_CFG_CMD_SET;
            out.channel = 0U;
            return out;
        }
        if (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default")) {
            out.type = RT_CFG_CMD_CLEAR;
            return out;
        }
        /* Parse non-negative decimal integer (0 = auto, 1..13 = JP fixed) */
        const char *s = tok[1];
        if (*s == '\0') {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        unsigned val = 0U;
        for (; *s != '\0'; s++) {
            if (!isdigit((unsigned char)*s)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            val = val * 10U + (unsigned)(*s - '0');
            if (val > 255U) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
        }
        if (!is_valid_cfg_ch((uint8_t)val)) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        out.type = RT_CFG_CMD_SET;
        out.channel = (uint8_t)val;
        return out;
    }

    out.type = RT_CFG_CMD_INVALID;
    return out;
}

#ifdef ESP_PLATFORM

#include <fcntl.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "soc/soc_caps.h"

/*
 * Poll USB-Serial-JTAG hardware RX FIFO directly whenever USB-Serial-JTAG console
 * is enabled (both primary CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y and secondary
 * CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG=y). In ESP-IDF v5.4, basic VFS
 * usb_serial_jtag read() ignores fcntl(O_NONBLOCK) and blocks until the full
 * requested byte count arrives, which previously hung short commands like 'help'.
 */
#if SOC_USB_SERIAL_JTAG_SUPPORTED && (defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) || defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED) || defined(CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG))
#include "hal/usb_serial_jtag_ll.h"
#define RT_CFG_POLL_USB_JTAG_LL 1
#else
#define RT_CFG_POLL_USB_JTAG_LL 0
#endif

#if defined(CONFIG_ESP_CONSOLE_UART) && !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#define RT_CFG_POLL_STDIN_UART 1
#else
#define RT_CFG_POLL_STDIN_UART 0
#endif

static const char *RT_CFG_TAG = "rt_cfg";
static bool          s_console_started = false;
static uint8_t       s_kconfig_default = 0U;
static uint8_t       s_active_fixed_ch = 0U;
static bool          s_bench_cfg_enabled = false;
static rt_cfg_role_t s_active_role = RT_CFG_ROLE_RX;
static bool          s_kconfig_role_is_tx = false;
static char          s_kconfig_peer_mac[18] = "";
static char          s_active_peer_mac[18] = "";
static rt_cfg_ota_send_cb_t        s_ota_send_cb = NULL;
static void                      (*s_ota_abort_cb)(void) = NULL;
static rt_cfg_ota_push_begin_cb_t  s_ota_push_begin_cb = NULL;
static rt_cfg_ota_push_chunk_cb_t  s_ota_push_chunk_cb = NULL;
static rt_cfg_ota_push_commit_cb_t s_ota_push_commit_cb = NULL;
static bool                        s_ota_push_active = false;

uint8_t rt_cfg_load_fixed_ch(uint8_t kconfig_default, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t nvs_val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_CHAN, &nvs_val) == ESP_OK) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    uint8_t resolved = rt_cfg_resolve_fixed_ch(kconfig_default, has_nvs, nvs_val);
    if (from_nvs_out) {
        *from_nvs_out = has_nvs && is_valid_cfg_ch(nvs_val);
    }
    return resolved;
}

esp_err_t rt_cfg_save_fixed_ch(uint8_t ch) {
    if (!is_valid_cfg_ch(ch)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_CHAN, ch);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_fixed_ch(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_CHAN);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

rt_cfg_role_t rt_cfg_load_bench_role(bool kconfig_is_tx, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t nvs_val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_ROLE, &nvs_val) == ESP_OK &&
            (nvs_val == (uint8_t)RT_CFG_ROLE_RX || nvs_val == (uint8_t)RT_CFG_ROLE_TX)) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_role(kconfig_is_tx, has_nvs, nvs_val);
}

esp_err_t rt_cfg_save_bench_role(rt_cfg_role_t role) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_ROLE, (uint8_t)role);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_bench_role(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_ROLE);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

bool rt_cfg_load_peer_mac(const char *kconfig_mac, uint8_t out_mac[6], char out_str[18], bool *from_nvs_out) {
    bool ok = false;
    bool from_nvs = false;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        char buf[24] = {0};
        size_t len = sizeof(buf);
        if (nvs_get_str(h, RT_CFG_NVS_KEY_PEER, buf, &len) == ESP_OK) {
            if (rt_cfg_parse_mac(buf, out_mac, out_str)) {
                ok = true;
                from_nvs = true;
            }
        }
        nvs_close(h);
    }
    if (!ok && kconfig_mac) {
        ok = rt_cfg_parse_mac(kconfig_mac, out_mac, out_str);
    }
    if (from_nvs_out) *from_nvs_out = from_nvs;
    return ok;
}

esp_err_t rt_cfg_save_peer_mac(const uint8_t mac[6]) {
    if (!mac) return ESP_ERR_INVALID_ARG;
    char s[18];
    rt_cfg_format_mac(mac, s);
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, RT_CFG_NVS_KEY_PEER, s);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_peer_mac(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_PEER);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

void rt_cfg_console_set_ota_hooks(rt_cfg_ota_send_cb_t send_cb, void (*abort_cb)(void)) {
    s_ota_send_cb = send_cb;
    s_ota_abort_cb = abort_cb;
}

void rt_cfg_console_set_ota_push_hooks(rt_cfg_ota_push_begin_cb_t begin_cb,
                                       rt_cfg_ota_push_chunk_cb_t chunk_cb,
                                       rt_cfg_ota_push_commit_cb_t commit_cb) {
    s_ota_push_begin_cb = begin_cb;
    s_ota_push_chunk_cb = chunk_cb;
    s_ota_push_commit_cb = commit_cb;
}

void rt_cfg_console_configure_bench(bool is_tx, bool kconfig_is_tx,
                                    const char *kconfig_peer_mac,
                                    const char *active_peer_mac) {
    s_bench_cfg_enabled = true;
    s_active_role = is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX;
    s_kconfig_role_is_tx = kconfig_is_tx;
    if (kconfig_peer_mac) {
        snprintf(s_kconfig_peer_mac, sizeof(s_kconfig_peer_mac), "%s", kconfig_peer_mac);
    } else {
        s_kconfig_peer_mac[0] = '\0';
    }
    if (active_peer_mac) {
        snprintf(s_active_peer_mac, sizeof(s_active_peer_mac), "%s", active_peer_mac);
    } else {
        s_active_peer_mac[0] = '\0';
    }
}

static void rt_cfg_handle_line(const char *line) {
    rt_cfg_cmd_t cmd = rt_cfg_parse_line(line);
    char act_s[8], nvs_s[8], kc_s[8];

    switch (cmd.type) {
        case RT_CFG_CMD_NONE:
            return;

        case RT_CFG_CMD_SHOW: {
            bool from_nvs = false;
            uint8_t next_ch = rt_cfg_load_fixed_ch(s_kconfig_default, &from_nvs);
            ESP_LOGI(RT_CFG_TAG, "Channel: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                     rt_cfg_format_ch(s_active_fixed_ch, act_s, sizeof(act_s)),
                     rt_cfg_format_ch(next_ch, nvs_s, sizeof(nvs_s)),
                     from_nvs ? "nvs" : "kconfig",
                     rt_cfg_format_ch(s_kconfig_default, kc_s, sizeof(kc_s)));
            return;
        }

        case RT_CFG_CMD_SET: {
            esp_err_t err = rt_cfg_save_fixed_ch(cmd.channel);
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Saved chan=%s to NVS (type 'reboot' or reset to apply; active=%s)",
                         rt_cfg_format_ch(cmd.channel, nvs_s, sizeof(nvs_s)),
                         rt_cfg_format_ch(s_active_fixed_ch, act_s, sizeof(act_s)));
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to save chan to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_CLEAR: {
            esp_err_t err = rt_cfg_clear_fixed_ch();
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Cleared NVS channel override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                         rt_cfg_format_ch(s_kconfig_default, kc_s, sizeof(kc_s)));
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to clear NVS channel: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_REBOOT:
            ESP_LOGI(RT_CFG_TAG, "Rebooting to apply runtime config...");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
            return;

        case RT_CFG_CMD_ROLE_SHOW: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'role' is only supported on p2p_bench");
                return;
            }
            bool from_nvs = false;
            rt_cfg_role_t next_r = rt_cfg_load_bench_role(s_kconfig_role_is_tx, &from_nvs);
            ESP_LOGI(RT_CFG_TAG, "Role: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                     rt_cfg_role_name(s_active_role), rt_cfg_role_name(next_r),
                     from_nvs ? "nvs" : "kconfig",
                     rt_cfg_role_name(s_kconfig_role_is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX));
            return;
        }

        case RT_CFG_CMD_ROLE_SET: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'role' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_save_bench_role(cmd.role);
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Saved role=%s to NVS (type 'reboot' to apply; active=%s)",
                         rt_cfg_role_name(cmd.role), rt_cfg_role_name(s_active_role));
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to save role to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_ROLE_CLR: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'role' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_clear_bench_role();
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Cleared NVS role override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                         rt_cfg_role_name(s_kconfig_role_is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX));
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to clear role in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_PEER_SHOW: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'peer' is only supported on p2p_bench");
                return;
            }
            char next_s[18] = "";
            bool from_nvs = false;
            rt_cfg_load_peer_mac(s_kconfig_peer_mac, NULL, next_s, &from_nvs);
            ESP_LOGI(RT_CFG_TAG, "Peer: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                     s_active_peer_mac[0] ? s_active_peer_mac : "(none)",
                     next_s[0] ? next_s : "(none)",
                     from_nvs ? "nvs" : "kconfig",
                     s_kconfig_peer_mac[0] ? s_kconfig_peer_mac : "(none)");
            return;
        }

        case RT_CFG_CMD_PEER_SET: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'peer' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_save_peer_mac(cmd.mac);
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Saved peer=%s to NVS (type 'reboot' to apply; active=%s)",
                         cmd.mac_str, s_active_peer_mac[0] ? s_active_peer_mac : "(none)");
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to save peer to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_PEER_CLR: {
            if (!s_bench_cfg_enabled) {
                ESP_LOGW(RT_CFG_TAG, "Command 'peer' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_clear_peer_mac();
            if (err == ESP_OK) {
                ESP_LOGI(RT_CFG_TAG, "Cleared NVS peer override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                         s_kconfig_peer_mac[0] ? s_kconfig_peer_mac : "(none)");
            } else {
                ESP_LOGE(RT_CFG_TAG, "Failed to clear peer in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_STATUS:
            ota_mgr_log_partition_status(RT_CFG_TAG);
            return;

        case RT_CFG_CMD_OTA_SEND:
            if (s_ota_send_cb) {
                ESP_LOGI(RT_CFG_TAG, "Starting ESP-NOW OTA TX of running image...");
                s_ota_send_cb();
            } else {
                ESP_LOGW(RT_CFG_TAG, "OTA TX not registered on this role");
            }
            return;

        case RT_CFG_CMD_OTA_PUSH: {
            if (!s_ota_push_begin_cb) {
                printf("OTA_HOST_ERR NO_PUSH_HOOK\n");
                fflush(stdout);
                return;
            }
            uint16_t chunk_sz = ESPNOW_OTA_HOST_CHUNK;
            esp_err_t err = s_ota_push_begin_cb(cmd.ota_size, cmd.ota_chip_id, cmd.ota_sha256, &chunk_sz);
            if (err == ESP_OK) {
                s_ota_push_active = true;
                printf("OTA_HOST_READY %u\n", (unsigned)chunk_sz);
            } else {
                s_ota_push_active = false;
                printf("OTA_HOST_ERR BEGIN_0x%x\n", (unsigned)err);
            }
            fflush(stdout);
            return;
        }

        case RT_CFG_CMD_OTA_CHUNK: {
            if (!s_ota_push_chunk_cb || !cmd.ota_b64) {
                printf("OTA_HOST_ERR NO_CHUNK_HOOK\n");
                fflush(stdout);
                return;
            }
            /* Trim trailing whitespace on base64 token (static buffers avoid 2.4 KB stack spike) */
            static char b64_tmp[1408];
            size_t blen = 0U;
            while (cmd.ota_b64[blen] != '\0' && !isspace((unsigned char)cmd.ota_b64[blen]) && blen < sizeof(b64_tmp) - 1U) {
                b64_tmp[blen] = cmd.ota_b64[blen];
                blen++;
            }
            b64_tmp[blen] = '\0';
            static uint8_t raw[ESPNOW_OTA_HOST_CHUNK];
            int dec = espnow_ota_b64_decode(b64_tmp, raw, sizeof(raw));
            if (dec <= 0) {
                printf("OTA_HOST_ERR BAD_B64\n");
                fflush(stdout);
                return;
            }
            uint32_t next_off = 0U;
            esp_err_t err = s_ota_push_chunk_cb(cmd.ota_seq, raw, (uint16_t)dec, &next_off);
            if (err == ESP_OK) {
                printf("OTA_HOST_ACK %lu %lu\n", (unsigned long)cmd.ota_seq, (unsigned long)next_off);
            } else {
                s_ota_push_active = false;
                printf("OTA_HOST_ERR CHUNK_0x%x\n", (unsigned)err);
            }
            fflush(stdout);
            return;
        }

        case RT_CFG_CMD_OTA_COMMIT: {
            if (!s_ota_push_commit_cb) {
                printf("OTA_HOST_ERR NO_COMMIT_HOOK\n");
                fflush(stdout);
                return;
            }
            esp_err_t err = s_ota_push_commit_cb();
            s_ota_push_active = false;
            if (err == ESP_OK) {
                printf("OTA_HOST_DONE\n");
            } else {
                printf("OTA_HOST_ERR COMMIT_0x%x\n", (unsigned)err);
            }
            fflush(stdout);
            return;
        }

        case RT_CFG_CMD_OTA_ABORT:
            s_ota_push_active = false;
            if (s_ota_abort_cb) s_ota_abort_cb();
            ESP_LOGI(RT_CFG_TAG, "OTA abort requested");
            return;

        case RT_CFG_CMD_OTA_ROLLBACK:
            ESP_LOGW(RT_CFG_TAG, "Requesting OTA rollback to previous valid partition...");
            vTaskDelay(pdMS_TO_TICKS(100));
            (void)ota_mgr_rollback_now();
            return;

        case RT_CFG_CMD_HELP:
            if (s_bench_cfg_enabled) {
                ESP_LOGI(RT_CFG_TAG, "Commands: 'chan <1..13|auto|reset>' | 'role <tx|rx|reset>' | 'peer <AA:BB:CC:DD:EE:FF|reset>' | 'ota [status|send|rollback|abort]' | 'reboot'");
            } else {
                ESP_LOGI(RT_CFG_TAG, "Commands: 'chan' (show) | 'chan <1..13>' (fixed JP) | 'chan auto' (scan) | 'chan reset' (kconfig default) | 'ota [status|rollback|abort]' | 'reboot'");
            }
            return;

        case RT_CFG_CMD_INVALID:
        default:
            ESP_LOGW(RT_CFG_TAG, "Invalid command '%s' (type 'help' for usage; JP channels 1..13 or 'auto')", line);
            return;
    }
}

static void rt_cfg_console_task(void *arg) {
    (void)arg;
#if RT_CFG_POLL_STDIN_UART
    bool stdin_nonblock = false;
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0 && fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == 0) {
        stdin_nonblock = true;
    }
#endif

    static char line[1536];
    size_t pos = 0U;
    uint8_t tmp[64];
    unsigned empty_spins = 0U;

    while (1) {
        int got = 0;

#if RT_CFG_POLL_USB_JTAG_LL
        if (usb_serial_jtag_ll_rxfifo_data_available()) {
            got = usb_serial_jtag_ll_read_rxfifo(tmp, sizeof(tmp));
        }
#endif
#if RT_CFG_POLL_STDIN_UART
        if (got <= 0 && stdin_nonblock) {
            ssize_t r = read(STDIN_FILENO, tmp, 1);
            if (r > 0) {
                got = (int)r;
            }
        }
#endif

        if (got > 0) {
            empty_spins = 0U;
            for (int i = 0; i < got; i++) {
                char c = (char)tmp[i];
                if (c == '\r' || c == '\n') {
                    if (pos > 0U) {
                        line[pos] = '\0';
                        rt_cfg_handle_line(line);
                        pos = 0U;
                    }
                } else if (c == '\b' || c == 0x7F) {
                    if (pos > 0U) pos--;
                } else if (pos < sizeof(line) - 1U) {
                    line[pos++] = c;
                }
            }
        } else if (s_ota_push_active && pos > 0U && empty_spins < 16U) {
            /* Mid-line USB burst: yield briefly instead of sleeping a full 1 ms tick per 64B packet */
            empty_spins++;
            taskYIELD();
        } else {
            empty_spins = 0U;
            vTaskDelay(pdMS_TO_TICKS(s_ota_push_active ? 1 : 50));
        }
    }
}

void rt_cfg_console_start(uint8_t kconfig_default, uint8_t active_fixed_ch) {
    s_kconfig_default = kconfig_default;
    s_active_fixed_ch = active_fixed_ch;
    if (s_console_started) {
        return;
    }
    s_console_started = true;
    xTaskCreate(rt_cfg_console_task, "rt_cfg_cli", 6144, NULL, 3, NULL);
}

#endif /* ESP_PLATFORM */
