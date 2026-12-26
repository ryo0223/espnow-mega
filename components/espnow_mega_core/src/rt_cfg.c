// SPDX-License-Identifier: Apache-2.0
#include "rt_cfg.h"
#include "remote_cfg.h"
#include "idle_sleep.h"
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

const char *rt_cfg_vid_res_name(uint8_t res) {
    switch (res) {
        case RT_CFG_VID_RES_1080P: return "1080p";
        case RT_CFG_VID_RES_720P:  return "720p";
        case RT_CFG_VID_RES_VGA:   return "vga";
        default:                   return "unknown";
    }
}

bool rt_cfg_parse_vid_res(const char *str, uint8_t *out_res) {
    if (!str) return false;
    uint8_t v = 0U;
    if (ascii_strieq(str, "1080p") || ascii_strieq(str, "fhd")) {
        v = (uint8_t)RT_CFG_VID_RES_1080P;
    } else if (ascii_strieq(str, "720p") || ascii_strieq(str, "hd")) {
        v = (uint8_t)RT_CFG_VID_RES_720P;
    } else if (ascii_strieq(str, "vga") || ascii_strieq(str, "480p")) {
        v = (uint8_t)RT_CFG_VID_RES_VGA;
    } else {
        return false;
    }
    if (out_res) *out_res = v;
    return true;
}

bool rt_cfg_vid_q_valid(uint32_t q) {
    return q >= RT_CFG_VID_Q_MIN && q <= RT_CFG_VID_Q_MAX;
}

bool rt_cfg_vid_fb_valid(uint32_t fb) {
    return fb >= RT_CFG_VID_FB_MIN && fb <= RT_CFG_VID_FB_MAX;
}

uint8_t rt_cfg_resolve_vid_res(uint8_t default_res, bool has_nvs, uint8_t nvs_val) {
    if (has_nvs && nvs_val <= (uint8_t)RT_CFG_VID_RES_1080P) return nvs_val;
    if (default_res <= (uint8_t)RT_CFG_VID_RES_1080P) return default_res;
    return (uint8_t)RT_CFG_VID_RES_720P;
}

uint8_t rt_cfg_resolve_vid_q(uint8_t default_q, bool has_nvs, uint8_t nvs_val) {
    if (has_nvs && rt_cfg_vid_q_valid(nvs_val)) return nvs_val;
    if (rt_cfg_vid_q_valid(default_q)) return default_q;
    return 20U;
}

uint8_t rt_cfg_resolve_vid_fb(uint8_t default_fb, bool has_nvs, uint8_t nvs_val) {
    if (has_nvs && rt_cfg_vid_fb_valid(nvs_val)) return nvs_val;
    if (rt_cfg_vid_fb_valid(default_fb)) return default_fb;
    return 2U;
}

bool rt_cfg_vid_fps_valid(uint32_t fps) {
    return (fps == 0U) || (fps >= RT_CFG_VID_FPS_MIN && fps <= RT_CFG_VID_FPS_MAX);
}

uint8_t rt_cfg_resolve_vid_fps(uint8_t default_fps, bool has_nvs, uint8_t nvs_val) {
    if (has_nvs && rt_cfg_vid_fps_valid(nvs_val)) return nvs_val;
    if (rt_cfg_vid_fps_valid(default_fps)) return default_fps;
    return 0U;
}

const char *rt_cfg_format_vid_fps(uint8_t fps, char *buf, size_t buf_len) {
    if (!buf || buf_len == 0U) return "";
    if (fps == 0U) {
        snprintf(buf, buf_len, "auto");
    } else {
        snprintf(buf, buf_len, "%u", (unsigned)fps);
    }
    return buf;
}

const char *rt_cfg_app_mode_name(uint8_t mode) {
    switch (mode) {
        case RT_CFG_APP_MODE_BENCH: return "bench";
        case RT_CFG_APP_MODE_VIDEO: return "video";
        case RT_CFG_APP_MODE_STILL: return "still";
        default:                    return "unknown";
    }
}

bool rt_cfg_parse_app_mode(const char *str, uint8_t *out_mode) {
    if (!str || !out_mode) return false;
    if (ascii_strieq(str, "bench") || ascii_strieq(str, "p2p") || strcmp(str, "0") == 0) {
        *out_mode = (uint8_t)RT_CFG_APP_MODE_BENCH;
        return true;
    }
    if (ascii_strieq(str, "video") || ascii_strieq(str, "vid") || strcmp(str, "1") == 0) {
        *out_mode = (uint8_t)RT_CFG_APP_MODE_VIDEO;
        return true;
    }
    if (ascii_strieq(str, "still") || ascii_strieq(str, "photo") || strcmp(str, "2") == 0) {
        *out_mode = (uint8_t)RT_CFG_APP_MODE_STILL;
        return true;
    }
    return false;
}

uint8_t rt_cfg_resolve_app_mode(uint8_t default_mode, bool has_nvs, uint8_t nvs_val) {
    if (has_nvs && nvs_val <= (uint8_t)RT_CFG_APP_MODE_STILL) {
        return nvs_val;
    }
    if (default_mode <= (uint8_t)RT_CFG_APP_MODE_STILL) {
        return default_mode;
    }
    return (uint8_t)RT_CFG_APP_MODE_BENCH;
}

bool rt_cfg_app_mode_needs_reboot(uint8_t active_mode, uint8_t target_mode) {
    return (target_mode <= (uint8_t)RT_CFG_APP_MODE_STILL) && (target_mode != active_mode);
}

static bool ascii_contains_ci(const char *haystack, const char *needle) {
    if (!haystack || !needle || !needle[0]) return false;
    for (const char *h = haystack; *h; h++) {
        const char *a = h;
        const char *b = needle;
        while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) {
            a++;
            b++;
        }
        if (*b == '\0') return true;
    }
    return false;
}

bool rt_cfg_line_looks_like_ota_host(const char *line) {
    if (!line) return false;
    return ascii_contains_ci(line, "ota bpush") ||
           ascii_contains_ci(line, "ota push") ||
           ascii_contains_ci(line, "ota chunk") ||
           ascii_contains_ci(line, "ota commit") ||
           ascii_contains_ci(line, "ota ping");
}

static bool parse_u32_decimal(const char *s, uint32_t max_val, uint32_t *out_val) {
    if (!s || *s == '\0') return false;
    uint32_t v = 0U;
    for (; *s != '\0'; s++) {
        if (!isdigit((unsigned char)*s)) return false;
        v = v * 10U + (uint32_t)(*s - '0');
        if (v > max_val) return false;
    }
    if (out_val) *out_val = v;
    return true;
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

    char *tok[6] = { NULL, NULL, NULL, NULL, NULL, NULL };
    int ntok = 0;
    char *p = buf;
    while (*p != '\0' && ntok < 6) {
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
        if (ntok == 2 && ascii_strieq(tok[1], "ping")) {
            out.type = RT_CFG_CMD_OTA_PING;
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
        if ((ntok == 5 || ntok == 6) && ascii_strieq(tok[1], "bpush")) {
            /* ota bpush <size> <chip_id> <sha256_hex> [window] */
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
            uint32_t win = 0U;
            if (ntok == 6) {
                s = tok[5];
                if (*s == '\0') { out.type = RT_CFG_CMD_INVALID; return out; }
                for (; *s; s++) {
                    if (!isdigit((unsigned char)*s)) { out.type = RT_CFG_CMD_INVALID; return out; }
                    win = win * 10U + (uint32_t)(*s - '0');
                    if (win > 255U) { out.type = RT_CFG_CMD_INVALID; return out; }
                }
            }
            if (sz == 0U || !espnow_ota_parse_sha256_hex(tok[4], out.ota_sha256)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_OTA_BPUSH;
            out.ota_size = sz;
            out.ota_chip_id = (uint16_t)cid;
            out.ota_window = (uint8_t)win;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "mode")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_APP_MODE_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_APP_MODE_CLR;
            return out;
        }
        uint8_t m = 0U;
        if (ntok == 2 && rt_cfg_parse_app_mode(tok[1], &m)) {
            out.type = RT_CFG_CMD_APP_MODE_SET;
            out.app_mode = m;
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

    if (ascii_strieq(tok[0], "sleep")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_SLEEP_SHOW;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "now")) {
            out.type = RT_CFG_CMD_SLEEP_NOW;
            out.sleep_sec = 0U;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "now")) {
            const char *ns = tok[2];
            if (*ns == '\0') {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            uint32_t nval = 0U;
            for (; *ns != '\0'; ns++) {
                if (!isdigit((unsigned char)*ns)) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
                nval = nval * 10U + (uint32_t)(*ns - '0');
                if (nval > IDLE_SLEEP_TIMEOUT_MAX_S) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
            }
            if (nval < IDLE_SLEEP_TIMEOUT_MIN_S || !idle_sleep_timeout_valid(nval)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_SLEEP_NOW;
            out.sleep_sec = (uint16_t)nval;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "usb")) {
            if (ascii_strieq(tok[2], "on")) {
                out.type = RT_CFG_CMD_SLEEP_USB;
                out.sleep_usb_inhibit = true;
                return out;
            }
            if (ascii_strieq(tok[2], "off")) {
                out.type = RT_CFG_CMD_SLEEP_USB;
                out.sleep_usb_inhibit = false;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok != 2) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ascii_strieq(tok[1], "off")) {
            out.type = RT_CFG_CMD_SLEEP_SET;
            out.sleep_sec = 0U;
            return out;
        }
        if (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default")) {
            out.type = RT_CFG_CMD_SLEEP_CLR;
            return out;
        }
        const char *s = tok[1];
        if (*s == '\0') {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        uint32_t val = 0U;
        for (; *s != '\0'; s++) {
            if (!isdigit((unsigned char)*s)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            val = val * 10U + (uint32_t)(*s - '0');
            if (val > IDLE_SLEEP_TIMEOUT_MAX_S) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
        }
        if (!idle_sleep_timeout_valid(val)) {
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        out.type = RT_CFG_CMD_SLEEP_SET;
        out.sleep_sec = (uint16_t)val;
        return out;
    }

    if (ascii_strieq(tok[0], "remote")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_REMOTE_SHOW;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "reboot")) {
            out.type = RT_CFG_CMD_REMOTE_REBOOT;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "chan")) {
            if (ascii_strieq(tok[2], "auto")) {
                out.type = RT_CFG_CMD_REMOTE_CHAN;
                out.channel = 0U;
                return out;
            }
            const char *s = tok[2];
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
            out.type = RT_CFG_CMD_REMOTE_CHAN;
            out.channel = (uint8_t)val;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "role")) {
            if (ascii_strieq(tok[2], "tx")) {
                out.type = RT_CFG_CMD_REMOTE_ROLE;
                out.role = RT_CFG_ROLE_TX;
                return out;
            }
            if (ascii_strieq(tok[2], "rx")) {
                out.type = RT_CFG_CMD_REMOTE_ROLE;
                out.role = RT_CFG_ROLE_RX;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "mode")) {
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_APP_MODE;
                out.app_mode = RT_CFG_APP_MODE_RESET;
                return out;
            }
            uint8_t m = 0U;
            if (rt_cfg_parse_app_mode(tok[2], &m)) {
                out.type = RT_CFG_CMD_REMOTE_APP_MODE;
                out.app_mode = m;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "moq")) {
            if (ascii_strieq(tok[2], "on")) {
                out.type = RT_CFG_CMD_REMOTE_VID_MOQ;
                out.vid_moq = 1U;
                return out;
            }
            if (ascii_strieq(tok[2], "off")) {
                out.type = RT_CFG_CMD_REMOTE_VID_MOQ;
                out.vid_moq = 0U;
                return out;
            }
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_VID_MOQ;
                out.vid_moq = 0xFFU;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 4 && ascii_strieq(tok[1], "sleep") && ascii_strieq(tok[2], "now")) {
            const char *ns = tok[3];
            if (*ns == '\0') {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            uint32_t nval = 0U;
            for (; *ns != '\0'; ns++) {
                if (!isdigit((unsigned char)*ns)) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
                nval = nval * 10U + (uint32_t)(*ns - '0');
                if (nval > IDLE_SLEEP_TIMEOUT_MAX_S) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
            }
            if (nval < IDLE_SLEEP_TIMEOUT_MIN_S || !idle_sleep_timeout_valid(nval)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_REMOTE_SLEEP_NOW;
            out.sleep_sec = (uint16_t)nval;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "sleep")) {
            if (ascii_strieq(tok[2], "now")) {
                out.type = RT_CFG_CMD_REMOTE_SLEEP_NOW;
                out.sleep_sec = 0U;
                return out;
            }
            if (ascii_strieq(tok[2], "off")) {
                out.type = RT_CFG_CMD_REMOTE_SLEEP;
                out.sleep_sec = 0U;
                return out;
            }
            const char *s = tok[2];
            if (*s == '\0') {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            uint32_t val = 0U;
            for (; *s != '\0'; s++) {
                if (!isdigit((unsigned char)*s)) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
                val = val * 10U + (uint32_t)(*s - '0');
                if (val > IDLE_SLEEP_TIMEOUT_MAX_S) {
                    out.type = RT_CFG_CMD_INVALID;
                    return out;
                }
            }
            if (!idle_sleep_timeout_valid(val)) {
                out.type = RT_CFG_CMD_INVALID;
                return out;
            }
            out.type = RT_CFG_CMD_REMOTE_SLEEP;
            out.sleep_sec = (uint16_t)val;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "res")) {
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_VID_RES;
                out.vid_res = RT_CFG_VID_RES_RESET;
                return out;
            }
            uint8_t r = 0U;
            if (rt_cfg_parse_vid_res(tok[2], &r)) {
                out.type = RT_CFG_CMD_REMOTE_VID_RES;
                out.vid_res = r;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 3 && (ascii_strieq(tok[1], "q") || ascii_strieq(tok[1], "quality"))) {
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_VID_Q;
                out.vid_q = 0U;
                return out;
            }
            uint32_t v = 0U;
            if (parse_u32_decimal(tok[2], RT_CFG_VID_Q_MAX, &v) && rt_cfg_vid_q_valid(v)) {
                out.type = RT_CFG_CMD_REMOTE_VID_Q;
                out.vid_q = (uint8_t)v;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 3 && (ascii_strieq(tok[1], "fb") || ascii_strieq(tok[1], "fb_count"))) {
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_VID_FB;
                out.vid_fb = 0U;
                return out;
            }
            uint32_t v = 0U;
            if (parse_u32_decimal(tok[2], RT_CFG_VID_FB_MAX, &v) && rt_cfg_vid_fb_valid(v)) {
                out.type = RT_CFG_CMD_REMOTE_VID_FB;
                out.vid_fb = (uint8_t)v;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "stop") || ascii_strieq(tok[1], "pause"))) {
            out.type = RT_CFG_CMD_REMOTE_TX_STOP;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "start") || ascii_strieq(tok[1], "resume"))) {
            out.type = RT_CFG_CMD_REMOTE_TX_START;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "tx")) {
            if (ascii_strieq(tok[2], "stop") || ascii_strieq(tok[2], "pause") || ascii_strieq(tok[2], "off")) {
                out.type = RT_CFG_CMD_REMOTE_TX_STOP;
                return out;
            }
            if (ascii_strieq(tok[2], "start") || ascii_strieq(tok[2], "resume") || ascii_strieq(tok[2], "on")) {
                out.type = RT_CFG_CMD_REMOTE_TX_START;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        if (ntok == 3 && ascii_strieq(tok[1], "fps")) {
            if (ascii_strieq(tok[2], "reset") || ascii_strieq(tok[2], "default")) {
                out.type = RT_CFG_CMD_REMOTE_VID_FPS;
                out.vid_fps = RT_CFG_VID_FPS_RESET;
                return out;
            }
            if (ascii_strieq(tok[2], "auto")) {
                out.type = RT_CFG_CMD_REMOTE_VID_FPS;
                out.vid_fps = 0U;
                return out;
            }
            uint32_t v = 0U;
            if (parse_u32_decimal(tok[2], RT_CFG_VID_FPS_MAX, &v) && rt_cfg_vid_fps_valid(v)) {
                out.type = RT_CFG_CMD_REMOTE_VID_FPS;
                out.vid_fps = (uint8_t)v;
                return out;
            }
            out.type = RT_CFG_CMD_INVALID;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "vid")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_VID_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_VID_CLR_ALL;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "res")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_VID_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_VID_RES_CLR;
            return out;
        }
        uint8_t r = 0U;
        if (ntok == 2 && rt_cfg_parse_vid_res(tok[1], &r)) {
            out.type = RT_CFG_CMD_VID_RES_SET;
            out.vid_res = r;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "q") || ascii_strieq(tok[0], "quality")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_VID_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_VID_Q_CLR;
            return out;
        }
        uint32_t v = 0U;
        if (ntok == 2 && parse_u32_decimal(tok[1], RT_CFG_VID_Q_MAX, &v) && rt_cfg_vid_q_valid(v)) {
            out.type = RT_CFG_CMD_VID_Q_SET;
            out.vid_q = (uint8_t)v;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "fb") || ascii_strieq(tok[0], "fb_count")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_VID_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_VID_FB_CLR;
            return out;
        }
        uint32_t v = 0U;
        if (ntok == 2 && parse_u32_decimal(tok[1], RT_CFG_VID_FB_MAX, &v) && rt_cfg_vid_fb_valid(v)) {
            out.type = RT_CFG_CMD_VID_FB_SET;
            out.vid_fb = (uint8_t)v;
            return out;
        }
        out.type = RT_CFG_CMD_INVALID;
        return out;
    }

    if (ascii_strieq(tok[0], "fps")) {
        if (ntok == 1 || (ntok == 2 && (ascii_strieq(tok[1], "show") || strcmp(tok[1], "?") == 0))) {
            out.type = RT_CFG_CMD_VID_SHOW;
            return out;
        }
        if (ntok == 2 && (ascii_strieq(tok[1], "reset") || ascii_strieq(tok[1], "default"))) {
            out.type = RT_CFG_CMD_VID_FPS_CLR;
            return out;
        }
        if (ntok == 2 && ascii_strieq(tok[1], "auto")) {
            out.type = RT_CFG_CMD_VID_FPS_SET;
            out.vid_fps = 0U;
            return out;
        }
        uint32_t v = 0U;
        if (ntok == 2 && parse_u32_decimal(tok[1], RT_CFG_VID_FPS_MAX, &v) && rt_cfg_vid_fps_valid(v)) {
            out.type = RT_CFG_CMD_VID_FPS_SET;
            out.vid_fps = (uint8_t)v;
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
#include "esp_heap_caps.h"
#include "esp_timer.h"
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
#include <stdarg.h>
#if SOC_USB_SERIAL_JTAG_SUPPORTED && (defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG) || defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED) || defined(CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG))
#include "driver/usb_serial_jtag.h"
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
static volatile bool s_console_started = false;
static volatile bool s_ota_bpush_pending = false;
static portMUX_TYPE  s_ota_bpush_mux     = portMUX_INITIALIZER_UNLOCKED;
static bool          s_ota_bpush_done    = false;
static esp_err_t     s_ota_bpush_err     = ESP_OK;
static uint16_t      s_ota_bpush_chunk_sz = 0U;
static uint8_t       s_ota_bpush_eff_win  = 0U;
static uint8_t       s_kconfig_default = 0U;
static uint8_t       s_active_fixed_ch = 0U;
static bool          s_bench_cfg_enabled = false;
static rt_cfg_role_t s_active_role = RT_CFG_ROLE_RX;
static bool          s_kconfig_role_is_tx = false;
static char          s_kconfig_peer_mac[18] = "";
static char          s_active_peer_mac[18] = "";
static rt_cfg_ota_send_cb_t        s_ota_send_cb = NULL;
static void                      (*s_ota_abort_cb)(void) = NULL;
static rt_cfg_ota_push_begin_cb_t   s_ota_push_begin_cb = NULL;
static rt_cfg_ota_push_chunk_cb_t   s_ota_push_chunk_cb = NULL;
static rt_cfg_ota_push_commit_cb_t  s_ota_push_commit_cb = NULL;
static rt_cfg_ota_bpush_begin_cb_t  s_ota_bpush_begin_cb = NULL;
static rt_cfg_ota_bpush_chunk_cb_t  s_ota_bpush_chunk_cb = NULL;
static rt_cfg_ota_bpush_poll_cb_t   s_ota_bpush_poll_cb = NULL;
static rt_cfg_ota_bpush_commit_cb_t s_ota_bpush_commit_cb = NULL;
static rt_cfg_remote_cb_t           s_remote_cb = NULL;
static rt_cfg_sleep_cb_t            s_sleep_cb = NULL;
static rt_cfg_sleep_usb_cb_t        s_sleep_usb_cb = NULL;
static rt_cfg_sleep_now_cb_t        s_sleep_now_cb = NULL;
static rt_cfg_custom_cmd_cb_t       s_custom_cmd_cb = NULL;
static bool                         s_vid_cfg_enabled = false;
static bool                         s_vid_cfg_is_tx = false;
static uint8_t                      s_vid_default_res = RT_CFG_VID_RES_720P;
static uint8_t                      s_vid_default_q   = 20U;
static uint8_t                      s_vid_default_fb  = 2U;
static uint8_t                      s_vid_active_res  = RT_CFG_VID_RES_720P;
static uint8_t                      s_vid_active_q    = 20U;
static uint8_t                      s_vid_active_fb   = 2U;
static rt_cfg_vid_q_cb_t            s_vid_q_cb        = NULL;
static uint8_t                      s_vid_default_fps = 0U;
static uint8_t                      s_vid_active_fps  = 0U;
static rt_cfg_vid_fps_cb_t          s_vid_fps_cb      = NULL;
static bool                         s_app_mode_enabled = false;
static uint8_t                      s_app_mode_default = (uint8_t)RT_CFG_APP_MODE_BENCH;
static uint8_t                      s_app_mode_active  = (uint8_t)RT_CFG_APP_MODE_BENCH;
static volatile int64_t             s_last_console_us = -1;
static bool                         s_ota_push_active = false;
static bool                         s_ota_bin_mode = false;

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
    if (err == ESP_OK) {
        esp_err_t e2 = nvs_erase_key(h, RT_CFG_NVS_KEY_LAST_PEER);
        if (e2 != ESP_OK && e2 != ESP_ERR_NVS_NOT_FOUND) err = e2;
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

bool rt_cfg_load_last_peer_mac(uint8_t out_mac[6], char out_str[18]) {
    bool ok = false;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        char buf[24] = {0};
        size_t len = sizeof(buf);
        if (nvs_get_str(h, RT_CFG_NVS_KEY_LAST_PEER, buf, &len) == ESP_OK) {
            uint8_t tmp[6];
            if (rt_cfg_parse_mac(buf, tmp, out_str) &&
                !remote_cfg_is_placeholder_mac(tmp)) {
                static const uint8_t zero_mac[6]  = { 0, 0, 0, 0, 0, 0 };
                static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
                if (memcmp(tmp, zero_mac, 6) != 0 && memcmp(tmp, bcast_mac, 6) != 0) {
                    if (out_mac) memcpy(out_mac, tmp, 6);
                    ok = true;
                }
            }
        }
        nvs_close(h);
    }
    return ok;
}

esp_err_t rt_cfg_save_last_peer_mac(const uint8_t mac[6]) {
    if (!mac || remote_cfg_is_placeholder_mac(mac)) return ESP_ERR_INVALID_ARG;
    static const uint8_t zero_mac[6]  = { 0, 0, 0, 0, 0, 0 };
    static const uint8_t bcast_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    if (memcmp(mac, zero_mac, 6) == 0 || memcmp(mac, bcast_mac, 6) == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t cur[6];
    if (rt_cfg_load_last_peer_mac(cur, NULL) && memcmp(cur, mac, 6) == 0) {
        return ESP_OK; /* Already persisted: avoid unnecessary NVS flash wear */
    }
    char s[18];
    rt_cfg_format_mac(mac, s);
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, RT_CFG_NVS_KEY_LAST_PEER, s);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

uint16_t rt_cfg_load_idle_sleep(uint16_t kconfig_default, bool *from_nvs_out) {
    bool has_nvs = false;
    uint16_t nvs_val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u16(h, RT_CFG_NVS_KEY_SLEEP, &nvs_val) == ESP_OK &&
            idle_sleep_timeout_valid(nvs_val)) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return idle_sleep_resolve_timeout(kconfig_default, has_nvs, nvs_val);
}

esp_err_t rt_cfg_save_idle_sleep(uint16_t timeout_s) {
    if (!idle_sleep_timeout_valid(timeout_s)) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u16(h, RT_CFG_NVS_KEY_SLEEP, timeout_s);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_idle_sleep(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_SLEEP);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) {
        esp_err_t e2 = nvs_erase_key(h, RT_CFG_NVS_KEY_SLEEP_USB);
        if (e2 != ESP_OK && e2 != ESP_ERR_NVS_NOT_FOUND) err = e2;
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

bool rt_cfg_load_sleep_usb_inhibit(bool *from_nvs_out) {
    bool has_nvs = false;
    bool val = IDLE_SLEEP_USB_INHIBIT_DEFAULT;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        uint8_t raw = 0U;
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_SLEEP_USB, &raw) == ESP_OK && raw <= 1U) {
            has_nvs = true;
            val = (raw != 0U);
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return val;
}

esp_err_t rt_cfg_save_sleep_usb_inhibit(bool inhibit) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_SLEEP_USB, inhibit ? 1U : 0U);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_sleep_usb_inhibit(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_SLEEP_USB);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

uint8_t rt_cfg_load_vid_res(uint8_t default_res, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t raw = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_VID_RES, &raw) == ESP_OK && raw <= (uint8_t)RT_CFG_VID_RES_1080P) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_vid_res(default_res, has_nvs, raw);
}

esp_err_t rt_cfg_save_vid_res(uint8_t res) {
    if (res > (uint8_t)RT_CFG_VID_RES_1080P) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_VID_RES, res);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_vid_res(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_VID_RES);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

uint8_t rt_cfg_load_vid_q(uint8_t default_q, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t raw = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_VID_Q, &raw) == ESP_OK && rt_cfg_vid_q_valid(raw)) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_vid_q(default_q, has_nvs, raw);
}

esp_err_t rt_cfg_save_vid_q(uint8_t q) {
    if (!rt_cfg_vid_q_valid(q)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_VID_Q, q);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_vid_q(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_VID_Q);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

uint8_t rt_cfg_load_vid_fb(uint8_t default_fb, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t raw = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_VID_FB, &raw) == ESP_OK && rt_cfg_vid_fb_valid(raw)) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_vid_fb(default_fb, has_nvs, raw);
}

esp_err_t rt_cfg_save_vid_fb(uint8_t fb) {
    if (!rt_cfg_vid_fb_valid(fb)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_VID_FB, fb);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_vid_fb(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_VID_FB);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

uint8_t rt_cfg_load_vid_fps(uint8_t default_fps, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t raw = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_VID_FPS, &raw) == ESP_OK && rt_cfg_vid_fps_valid(raw)) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_vid_fps(default_fps, has_nvs, raw);
}

esp_err_t rt_cfg_save_vid_fps(uint8_t fps) {
    if (!rt_cfg_vid_fps_valid(fps)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_VID_FPS, fps);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_vid_fps(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_VID_FPS);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_vid_all(void) {
    esp_err_t e1 = rt_cfg_clear_vid_res();
    esp_err_t e2 = rt_cfg_clear_vid_q();
    esp_err_t e3 = rt_cfg_clear_vid_fb();
    esp_err_t e4 = rt_cfg_clear_vid_fps();
    if (e1 != ESP_OK) return e1;
    if (e2 != ESP_OK) return e2;
    if (e3 != ESP_OK) return e3;
    return e4;
}

int64_t rt_cfg_last_activity_us(void) {
    return s_last_console_us;
}

static int rt_cfg_write_host(const char *buf, size_t len) {
    if (!buf || len == 0U) {
        return 0;
    }
#if RT_CFG_POLL_USB_JTAG_LL
    if (usb_serial_jtag_is_driver_installed()) {
        int written = usb_serial_jtag_write_bytes(buf, len, pdMS_TO_TICKS(200));
        if (written < (int)len) {
            ESP_LOGW(RT_CFG_TAG, "USB-Serial/JTAG short write (%d/%u)", written, (unsigned)len);
        }
        return written;
    }
#endif
    size_t written = fwrite(buf, 1, len, stdout);
    fflush(stdout);
    return (int)written;
}

static void rt_cfg_host_reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void rt_cfg_host_reply(const char *fmt, ...) {
    char buf[384];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    size_t len = ((size_t)n < sizeof(buf)) ? (size_t)n : (sizeof(buf) - 1U);
    rt_cfg_write_host(buf, len);
}

/*
 * Emit a console command reply directly via rt_cfg_write_host() (bypassing ESP_LOG
 * global level filtering so replies remain visible even on Video/Still RX where
 * esp_log_level_set("*", ESP_LOG_NONE) silences background logs).
 */
static void rt_cfg_console_reply(char level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void rt_cfg_console_reply(char level, const char *fmt, ...) {
    char buf[384];
    int hdr = snprintf(buf, sizeof(buf), "%c (%lu) %s: ",
                       level, (unsigned long)esp_log_timestamp(), RT_CFG_TAG);
    if (hdr < 0 || (size_t)hdr >= sizeof(buf) - 2U) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    int body = vsnprintf(buf + hdr, sizeof(buf) - (size_t)hdr - 1U, fmt, ap);
    va_end(ap);
    if (body < 0) {
        return;
    }
    size_t pos = (size_t)hdr + (size_t)body;
    if (pos >= sizeof(buf) - 1U) {
        pos = sizeof(buf) - 2U;
    }
    if (pos == 0U || buf[pos - 1U] != '\n') {
        buf[pos++] = '\n';
    }
    buf[pos] = '\0';
    rt_cfg_write_host(buf, pos);
}

bool rt_cfg_console_has_pending_rx(void) {
#if RT_CFG_POLL_USB_JTAG_LL
    if (s_ota_push_active) return true;
    if (usb_serial_jtag_is_driver_installed()) {
        return false; /* ISR driver drains HW RX FIFO into ringbuffer */
    }
    return usb_serial_jtag_ll_rxfifo_data_available();
#else
    return false;
#endif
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

void rt_cfg_console_set_ota_bpush_hooks(rt_cfg_ota_bpush_begin_cb_t begin_cb,
                                        rt_cfg_ota_bpush_chunk_cb_t chunk_cb,
                                        rt_cfg_ota_bpush_poll_cb_t poll_cb,
                                        rt_cfg_ota_bpush_commit_cb_t commit_cb) {
    s_ota_bpush_begin_cb = begin_cb;
    s_ota_bpush_chunk_cb = chunk_cb;
    s_ota_bpush_poll_cb = poll_cb;
    s_ota_bpush_commit_cb = commit_cb;
}

void rt_cfg_console_set_remote_hook(rt_cfg_remote_cb_t cb) {
    s_remote_cb = cb;
}

void rt_cfg_console_set_sleep_hook(rt_cfg_sleep_cb_t cb) {
    s_sleep_cb = cb;
}

void rt_cfg_console_set_sleep_usb_hook(rt_cfg_sleep_usb_cb_t cb) {
    s_sleep_usb_cb = cb;
}

void rt_cfg_console_set_sleep_now_hook(rt_cfg_sleep_now_cb_t cb) {
    s_sleep_now_cb = cb;
}

void rt_cfg_console_reply_ext(char level, const char *fmt, ...) {
    char buf[384];
    int hdr = snprintf(buf, sizeof(buf), "%c (%lu) %s: ",
                       level, (unsigned long)esp_log_timestamp(), RT_CFG_TAG);
    if (hdr < 0 || (size_t)hdr >= sizeof(buf) - 2U) return;
    va_list ap;
    va_start(ap, fmt);
    int body = vsnprintf(buf + hdr, sizeof(buf) - (size_t)hdr - 1U, fmt, ap);
    va_end(ap);
    if (body < 0) return;
    size_t pos = (size_t)hdr + (size_t)body;
    if (pos >= sizeof(buf) - 1U) pos = sizeof(buf) - 2U;
    if (pos == 0U || buf[pos - 1U] != '\n') buf[pos++] = '\n';
    buf[pos] = '\0';
    rt_cfg_write_host(buf, pos);
}

void rt_cfg_console_configure_video(bool is_tx, uint8_t default_res, uint8_t default_q, uint8_t default_fb,
                                    uint8_t active_res, uint8_t active_q, uint8_t active_fb) {
    s_vid_cfg_enabled = true;
    s_vid_cfg_is_tx   = is_tx;
    s_vid_default_res = default_res;
    s_vid_default_q   = default_q;
    s_vid_default_fb  = default_fb;
    s_vid_active_res  = active_res;
    s_vid_active_q    = active_q;
    s_vid_active_fb   = active_fb;
}

void rt_cfg_console_set_vid_fps_state(uint8_t default_fps, uint8_t active_fps) {
    s_vid_default_fps = default_fps;
    s_vid_active_fps  = active_fps;
}

void rt_cfg_console_set_vid_q_hook(rt_cfg_vid_q_cb_t cb) {
    s_vid_q_cb = cb;
}

void rt_cfg_console_set_vid_fps_hook(rt_cfg_vid_fps_cb_t cb) {
    s_vid_fps_cb = cb;
}

void rt_cfg_console_set_custom_cmd_hook(rt_cfg_custom_cmd_cb_t cb) {
    s_custom_cmd_cb = cb;
}

uint8_t rt_cfg_load_app_mode(uint8_t default_mode, bool *from_nvs_out) {
    bool has_nvs = false;
    uint8_t nvs_val = 0U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, RT_CFG_NVS_KEY_APP_MODE, &nvs_val) == ESP_OK &&
            nvs_val <= (uint8_t)RT_CFG_APP_MODE_STILL) {
            has_nvs = true;
        }
        nvs_close(h);
    }
    if (from_nvs_out) *from_nvs_out = has_nvs;
    return rt_cfg_resolve_app_mode(default_mode, has_nvs, nvs_val);
}

esp_err_t rt_cfg_save_app_mode(uint8_t mode) {
    if (mode > (uint8_t)RT_CFG_APP_MODE_STILL) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(h, RT_CFG_NVS_KEY_APP_MODE, mode);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t rt_cfg_clear_app_mode(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, RT_CFG_NVS_KEY_APP_MODE);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

void rt_cfg_console_configure_app_mode(uint8_t default_mode, uint8_t active_mode) {
    s_app_mode_enabled = true;
    s_app_mode_default = (default_mode <= (uint8_t)RT_CFG_APP_MODE_STILL) ? default_mode : (uint8_t)RT_CFG_APP_MODE_BENCH;
    s_app_mode_active  = (active_mode <= (uint8_t)RT_CFG_APP_MODE_STILL) ? active_mode : (uint8_t)RT_CFG_APP_MODE_BENCH;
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
            rt_cfg_console_reply('I', "Channel: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                                 rt_cfg_format_ch(s_active_fixed_ch, act_s, sizeof(act_s)),
                                 rt_cfg_format_ch(next_ch, nvs_s, sizeof(nvs_s)),
                                 from_nvs ? "nvs" : "kconfig",
                                 rt_cfg_format_ch(s_kconfig_default, kc_s, sizeof(kc_s)));
            return;
        }

        case RT_CFG_CMD_SET: {
            esp_err_t err = rt_cfg_save_fixed_ch(cmd.channel);
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Saved chan=%s to NVS (type 'reboot' or reset to apply; active=%s)",
                                     rt_cfg_format_ch(cmd.channel, nvs_s, sizeof(nvs_s)),
                                     rt_cfg_format_ch(s_active_fixed_ch, act_s, sizeof(act_s)));
            } else {
                rt_cfg_console_reply('E', "Failed to save chan to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_CLEAR: {
            esp_err_t err = rt_cfg_clear_fixed_ch();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS channel override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                                     rt_cfg_format_ch(s_kconfig_default, kc_s, sizeof(kc_s)));
            } else {
                rt_cfg_console_reply('E', "Failed to clear NVS channel: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_REBOOT:
            rt_cfg_console_reply('I', "Rebooting to apply runtime config...");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
            return;

        case RT_CFG_CMD_ROLE_SHOW: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'role' is only supported on p2p_bench");
                return;
            }
            bool from_nvs = false;
            rt_cfg_role_t next_r = rt_cfg_load_bench_role(s_kconfig_role_is_tx, &from_nvs);
            rt_cfg_console_reply('I', "Role: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                                 rt_cfg_role_name(s_active_role), rt_cfg_role_name(next_r),
                                 from_nvs ? "nvs" : "kconfig",
                                 rt_cfg_role_name(s_kconfig_role_is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX));
            return;
        }

        case RT_CFG_CMD_ROLE_SET: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'role' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_save_bench_role(cmd.role);
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Saved role=%s to NVS (type 'reboot' to apply; active=%s)",
                                     rt_cfg_role_name(cmd.role), rt_cfg_role_name(s_active_role));
            } else {
                rt_cfg_console_reply('E', "Failed to save role to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_ROLE_CLR: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'role' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_clear_bench_role();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS role override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                                     rt_cfg_role_name(s_kconfig_role_is_tx ? RT_CFG_ROLE_TX : RT_CFG_ROLE_RX));
            } else {
                rt_cfg_console_reply('E', "Failed to clear role in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_PEER_SHOW: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'peer' is only supported on p2p_bench");
                return;
            }
            char next_s[18] = "";
            bool from_nvs = false;
            rt_cfg_load_peer_mac(s_kconfig_peer_mac, NULL, next_s, &from_nvs);
            rt_cfg_console_reply('I', "Peer: active=%s | next_boot=%s (src=%s, kconfig=%s)",
                                 s_active_peer_mac[0] ? s_active_peer_mac : "(none)",
                                 next_s[0] ? next_s : "(none)",
                                 from_nvs ? "nvs" : "kconfig",
                                 s_kconfig_peer_mac[0] ? s_kconfig_peer_mac : "(none)");
            return;
        }

        case RT_CFG_CMD_PEER_SET: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'peer' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_save_peer_mac(cmd.mac);
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Saved peer=%s to NVS (type 'reboot' to apply; active=%s)",
                                     cmd.mac_str, s_active_peer_mac[0] ? s_active_peer_mac : "(none)");
            } else {
                rt_cfg_console_reply('E', "Failed to save peer to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_PEER_CLR: {
            if (!s_bench_cfg_enabled) {
                rt_cfg_console_reply('W', "Command 'peer' is only supported on p2p_bench");
                return;
            }
            esp_err_t err = rt_cfg_clear_peer_mac();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS peer override -> next_boot=%s (kconfig default; type 'reboot' to apply)",
                                     s_kconfig_peer_mac[0] ? s_kconfig_peer_mac : "(none)");
            } else {
                rt_cfg_console_reply('E', "Failed to clear peer in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_STATUS: {
            char st_buf[160];
            ota_mgr_format_partition_status(st_buf, sizeof(st_buf));
            rt_cfg_console_reply('I', "%s", st_buf);
            return;
        }

        case RT_CFG_CMD_OTA_PING:
            rt_cfg_host_reply("\nOTA_HOST_PONG\n");
            return;

        case RT_CFG_CMD_OTA_SEND:
            if (s_ota_send_cb) {
                rt_cfg_console_reply('I', "Starting ESP-NOW OTA TX of running image...");
                s_ota_send_cb();
            } else {
                rt_cfg_console_reply('W', "OTA TX not registered on this role");
            }
            return;

        case RT_CFG_CMD_OTA_BPUSH: {
            if (!s_ota_bpush_begin_cb) {
                rt_cfg_host_reply("\nOTA_HOST_ERR NO_BPUSH_HOOK\n");
                return;
            }
            if (s_ota_bpush_pending || s_ota_bpush_done || s_ota_push_active || s_ota_bin_mode) {
                rt_cfg_host_reply("\nOTA_HOST_ERR BUSY\n");
                return;
            }
            uint16_t chunk_sz = ESPNOW_OTA_HOST_CHUNK;
            uint8_t eff_win = ESPNOW_OTA_WIN_DEFAULT;
            portENTER_CRITICAL(&s_ota_bpush_mux);
            s_ota_bpush_done = false;
            s_ota_bpush_pending = true;
            portEXIT_CRITICAL(&s_ota_bpush_mux);
            rt_cfg_host_reply("\nOTA_HOST_INFO BEGIN size=%lu chip=%u win=%u\n",
                              (unsigned long)cmd.ota_size, (unsigned)cmd.ota_chip_id,
                              (unsigned)cmd.ota_window);
            esp_err_t err = s_ota_bpush_begin_cb(cmd.ota_size, cmd.ota_chip_id, cmd.ota_sha256,
                                                 cmd.ota_window, &chunk_sz, &eff_win);
            if (err != ESP_OK) {
                portENTER_CRITICAL(&s_ota_bpush_mux);
                s_ota_bpush_pending = false;
                s_ota_bpush_done = false;
                portEXIT_CRITICAL(&s_ota_bpush_mux);
                s_ota_push_active = false;
                s_ota_bin_mode = false;
                rt_cfg_host_reply("\nOTA_HOST_ERR BEGIN_0x%x\n", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_PUSH: {
            if (!s_ota_push_begin_cb) {
                rt_cfg_host_reply("\nOTA_HOST_ERR NO_PUSH_HOOK\n");
                return;
            }
            uint16_t chunk_sz = ESPNOW_OTA_B64_CHUNK;
            esp_err_t err = s_ota_push_begin_cb(cmd.ota_size, cmd.ota_chip_id, cmd.ota_sha256, &chunk_sz);
            if (err == ESP_OK) {
                s_ota_push_active = true;
                rt_cfg_host_reply("\nOTA_HOST_READY %u\n", (unsigned)chunk_sz);
            } else {
                s_ota_push_active = false;
                rt_cfg_host_reply("\nOTA_HOST_ERR BEGIN_0x%x\n", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_CHUNK: {
            if (!s_ota_push_chunk_cb || !cmd.ota_b64) {
                rt_cfg_host_reply("OTA_HOST_ERR NO_CHUNK_HOOK\n");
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
            static uint8_t raw[ESPNOW_OTA_B64_CHUNK];
            int dec = espnow_ota_b64_decode(b64_tmp, raw, sizeof(raw));
            if (dec <= 0) {
                rt_cfg_host_reply("OTA_HOST_ERR BAD_B64\n");
                return;
            }
            uint32_t next_off = 0U;
            esp_err_t err = s_ota_push_chunk_cb(cmd.ota_seq, raw, (uint16_t)dec, &next_off);
            if (err == ESP_OK) {
                rt_cfg_host_reply("OTA_HOST_ACK %lu %lu\n", (unsigned long)cmd.ota_seq, (unsigned long)next_off);
            } else {
                s_ota_push_active = false;
                rt_cfg_host_reply("OTA_HOST_ERR CHUNK_0x%x\n", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_COMMIT: {
            if (!s_ota_push_commit_cb) {
                rt_cfg_host_reply("OTA_HOST_ERR NO_COMMIT_HOOK\n");
                return;
            }
            esp_err_t err = s_ota_push_commit_cb();
            s_ota_push_active = false;
            if (err == ESP_OK) {
                rt_cfg_host_reply("OTA_HOST_DONE\n");
            } else {
                rt_cfg_host_reply("OTA_HOST_ERR COMMIT_0x%x\n", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_OTA_ABORT:
            s_ota_push_active = false;
            s_ota_bin_mode = false;
            if (s_ota_abort_cb) s_ota_abort_cb();
            rt_cfg_console_reply('I', "OTA abort requested");
            return;

        case RT_CFG_CMD_OTA_ROLLBACK:
            rt_cfg_console_reply('W', "Requesting OTA rollback to previous valid partition...");
            vTaskDelay(pdMS_TO_TICKS(100));
            (void)ota_mgr_rollback_now();
            return;

        case RT_CFG_CMD_REMOTE_SHOW:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SHOW, 0U);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_CHAN:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_CHAN, cmd.channel);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_ROLE:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_ROLE, (uint8_t)cmd.role);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_REBOOT:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_REBOOT, 0U);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_SLEEP:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_SLEEP, cmd.sleep_sec);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_SLEEP_SHOW: {
            bool from_nvs = false;
            bool usb_from_nvs = false;
            uint16_t t_s = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, &from_nvs);
            bool usb_inh = rt_cfg_load_sleep_usb_inhibit(&usb_from_nvs);
            bool usb_conn = idle_sleep_is_usb_host_connected();
            rt_cfg_console_reply('I', "Idle sleep: timeout=%us (%s, src=%s) | listen=%us(usb=%us) sleep=%us grace=%us | usb_inhibit=%s(%s) usb_host=%s",
                                 (unsigned)t_s, t_s ? "enabled" : "off", from_nvs ? "nvs" : "default",
                                 (unsigned)IDLE_SLEEP_LISTEN_WINDOW_S, (unsigned)IDLE_SLEEP_USB_LISTEN_WINDOW_S,
                                 (unsigned)IDLE_SLEEP_WAKE_PERIOD_S,
                                 (unsigned)IDLE_SLEEP_CONSOLE_GRACE_S,
                                 usb_inh ? "on" : "off", usb_from_nvs ? "nvs" : "default",
                                 usb_conn ? "connected" : "none");
            return;
        }

        case RT_CFG_CMD_SLEEP_SET: {
            esp_err_t err = rt_cfg_save_idle_sleep(cmd.sleep_sec);
            if (err == ESP_OK) {
                if (s_sleep_cb) s_sleep_cb(cmd.sleep_sec);
                if (cmd.sleep_sec == 0U) {
                    rt_cfg_console_reply('I', "Idle deep sleep DISABLED (saved to NVS, applied now)");
                } else {
                    rt_cfg_console_reply('I', "Idle deep sleep ENABLED: timeout=%us (listen=%us / sleep=%us, saved to NVS, applied now)",
                                         (unsigned)cmd.sleep_sec, (unsigned)IDLE_SLEEP_LISTEN_WINDOW_S,
                                         (unsigned)IDLE_SLEEP_WAKE_PERIOD_S);
                    rt_cfg_console_reply('W', "Note: /dev/ttyACM* disconnects during deep sleep and reappears for %us every %us (console input extends awake by %us; 'sleep usb on' inhibits on USB, 'sleep off' or RST/BOOT to recover)",
                                         (unsigned)IDLE_SLEEP_USB_LISTEN_WINDOW_S, (unsigned)IDLE_SLEEP_WAKE_PERIOD_S,
                                         (unsigned)IDLE_SLEEP_CONSOLE_GRACE_S);
                }
            } else {
                rt_cfg_console_reply('E', "Failed to save idle sleep to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_SLEEP_USB: {
            esp_err_t err = rt_cfg_save_sleep_usb_inhibit(cmd.sleep_usb_inhibit);
            if (err == ESP_OK) {
                if (s_sleep_usb_cb) s_sleep_usb_cb(cmd.sleep_usb_inhibit);
                rt_cfg_console_reply('I', "Idle sleep usb_inhibit=%s (saved to NVS, applied now)",
                                     cmd.sleep_usb_inhibit ? "on" : "off");
            } else {
                rt_cfg_console_reply('E', "Failed to save sleep usb_inhibit to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_SLEEP_NOW: {
            uint16_t saved = rt_cfg_load_idle_sleep(IDLE_SLEEP_TIMEOUT_DEFAULT_S, NULL);
            uint32_t sec = idle_sleep_resolve_now_sec(cmd.sleep_sec, saved);
            rt_cfg_console_reply('I', "Entering immediate deep sleep for %lus (wake: timer + RST/BOOT)...",
                                 (unsigned long)sec);
            vTaskDelay(pdMS_TO_TICKS(50));
            if (s_sleep_now_cb) {
                s_sleep_now_cb(sec);
            } else {
                idle_sleep_enter_deep_sleep(sec, -1);
            }
            return;
        }

        case RT_CFG_CMD_REMOTE_SLEEP_NOW:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SLEEP_NOW, cmd.sleep_sec);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_SLEEP_CLR: {
            esp_err_t err = rt_cfg_clear_idle_sleep();
            if (err == ESP_OK) {
                if (s_sleep_cb) s_sleep_cb(IDLE_SLEEP_TIMEOUT_DEFAULT_S);
                if (s_sleep_usb_cb) s_sleep_usb_cb(IDLE_SLEEP_USB_INHIBIT_DEFAULT);
                rt_cfg_console_reply('I', "Cleared NVS idle sleep override -> off, usb_inhibit=off (default, applied now)");
            } else {
                rt_cfg_console_reply('E', "Failed to clear idle sleep in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_SHOW: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Local video config is TX-only (on RX, use 'remote show|res|q|fb|fps')");
                return;
            }
            bool rn = false, qn = false, fn = false, pn = false;
            uint8_t nr = rt_cfg_load_vid_res(s_vid_default_res, &rn);
            uint8_t nq = rt_cfg_load_vid_q(s_vid_default_q, &qn);
            uint8_t nf = rt_cfg_load_vid_fb(s_vid_default_fb, &fn);
            uint8_t np = rt_cfg_load_vid_fps(s_vid_default_fps, &pn);
            char afps_s[8], nfps_s[8];
            rt_cfg_console_reply('I', "Video TX cfg: active=(res=%s q=%u fb=%u fps=%s) | next=(res=%s[%s] q=%u[%s] fb=%u[%s] fps=%s[%s])",
                                 rt_cfg_vid_res_name(s_vid_active_res), (unsigned)s_vid_active_q, (unsigned)s_vid_active_fb,
                                 rt_cfg_format_vid_fps(s_vid_active_fps, afps_s, sizeof(afps_s)),
                                 rt_cfg_vid_res_name(nr), rn ? "nvs" : "default",
                                 (unsigned)nq, qn ? "nvs" : "default",
                                 (unsigned)nf, fn ? "nvs" : "default",
                                 rt_cfg_format_vid_fps(np, nfps_s, sizeof(nfps_s)), pn ? "nvs" : "default");
            return;
        }

        case RT_CFG_CMD_VID_RES_SET: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'res' is TX-only (on RX, use 'remote res <1080p|720p|vga|reset>')");
                return;
            }
            esp_err_t err = rt_cfg_save_vid_res(cmd.vid_res);
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Saved video res=%s to NVS (type 'reboot' to apply)", rt_cfg_vid_res_name(cmd.vid_res));
            } else {
                rt_cfg_console_reply('E', "Failed to save video res to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_RES_CLR: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'res' is TX-only (on RX, use 'remote res reset')");
                return;
            }
            esp_err_t err = rt_cfg_clear_vid_res();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS video res -> default=%s (type 'reboot' to apply)", rt_cfg_vid_res_name(s_vid_default_res));
            } else {
                rt_cfg_console_reply('E', "Failed to clear video res in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_Q_SET: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'q' is TX-only (on RX, use 'remote q <4..63|reset>')");
                return;
            }
            esp_err_t err = rt_cfg_save_vid_q(cmd.vid_q);
            if (err == ESP_OK) {
                s_vid_active_q = cmd.vid_q;
                if (s_vid_q_cb) s_vid_q_cb(cmd.vid_q);
                rt_cfg_console_reply('I', "Saved video jpeg_quality=%u to NVS (%s)",
                                     (unsigned)cmd.vid_q, s_vid_q_cb ? "applied now" : "type 'reboot' to apply");
            } else {
                rt_cfg_console_reply('E', "Failed to save video q to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_Q_CLR: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'q' is TX-only (on RX, use 'remote q reset')");
                return;
            }
            esp_err_t err = rt_cfg_clear_vid_q();
            if (err == ESP_OK) {
                s_vid_active_q = s_vid_default_q;
                if (s_vid_q_cb) s_vid_q_cb(s_vid_default_q);
                rt_cfg_console_reply('I', "Cleared NVS video q -> default=%u (%s)",
                                     (unsigned)s_vid_default_q, s_vid_q_cb ? "applied now" : "type 'reboot' to apply");
            } else {
                rt_cfg_console_reply('E', "Failed to clear video q in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_FB_SET: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'fb' is TX-only (on RX, use 'remote fb <1..6|reset>')");
                return;
            }
            esp_err_t err = rt_cfg_save_vid_fb(cmd.vid_fb);
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Saved video fb_count=%u to NVS (type 'reboot' to apply)", (unsigned)cmd.vid_fb);
            } else {
                rt_cfg_console_reply('E', "Failed to save video fb_count to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_FB_CLR: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'fb' is TX-only (on RX, use 'remote fb reset')");
                return;
            }
            esp_err_t err = rt_cfg_clear_vid_fb();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS video fb_count -> default=%u (type 'reboot' to apply)", (unsigned)s_vid_default_fb);
            } else {
                rt_cfg_console_reply('E', "Failed to clear video fb_count in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_CLR_ALL: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'vid reset' is TX-only");
                return;
            }
            esp_err_t err = rt_cfg_clear_vid_all();
            if (err == ESP_OK) {
                rt_cfg_console_reply('I', "Cleared NVS video overrides -> default=(res=%s q=%u fb=%u) (type 'reboot' to apply)",
                                     rt_cfg_vid_res_name(s_vid_default_res), (unsigned)s_vid_default_q, (unsigned)s_vid_default_fb);
            } else {
                rt_cfg_console_reply('E', "Failed to clear video overrides in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_REMOTE_VID_RES:
            if (s_remote_cb) {
                uint16_t arg = (cmd.vid_res == RT_CFG_VID_RES_RESET) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.vid_res;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_VID_RES, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_VID_Q:
            if (s_remote_cb) {
                uint16_t arg = (cmd.vid_q == 0U) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.vid_q;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_VID_Q, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_VID_FPS_SET: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'fps' is TX-only (on RX, use 'remote fps <5..60|auto|reset>')");
                return;
            }
            esp_err_t err = rt_cfg_save_vid_fps(cmd.vid_fps);
            if (err == ESP_OK) {
                s_vid_active_fps = cmd.vid_fps;
                if (s_vid_fps_cb) s_vid_fps_cb(cmd.vid_fps);
                char fps_s[8];
                rt_cfg_console_reply('I', "Saved video fps=%s to NVS (%s)",
                                     rt_cfg_format_vid_fps(cmd.vid_fps, fps_s, sizeof(fps_s)),
                                     s_vid_fps_cb ? "applied now" : "type 'reboot' to apply");
            } else {
                rt_cfg_console_reply('E', "Failed to save video fps to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_VID_FPS_CLR: {
            if (!s_vid_cfg_enabled || !s_vid_cfg_is_tx) {
                rt_cfg_console_reply('W', "Command 'fps' is TX-only (on RX, use 'remote fps reset')");
                return;
            }
            esp_err_t err = rt_cfg_clear_vid_fps();
            if (err == ESP_OK) {
                s_vid_active_fps = s_vid_default_fps;
                if (s_vid_fps_cb) s_vid_fps_cb(s_vid_default_fps);
                char fps_s[8];
                rt_cfg_console_reply('I', "Cleared NVS video fps -> default=%s (%s)",
                                     rt_cfg_format_vid_fps(s_vid_default_fps, fps_s, sizeof(fps_s)),
                                     s_vid_fps_cb ? "applied now" : "type 'reboot' to apply");
            } else {
                rt_cfg_console_reply('E', "Failed to clear video fps in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_REMOTE_VID_FB:
            if (s_remote_cb) {
                uint16_t arg = (cmd.vid_fb == 0U) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.vid_fb;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_VID_FB, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_VID_FPS:
            if (s_remote_cb) {
                uint16_t arg = (cmd.vid_fps == RT_CFG_VID_FPS_RESET) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.vid_fps;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_VID_FPS, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_TX_STOP:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_TX_RUN, 0U);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_TX_START:
            if (s_remote_cb) {
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_TX_RUN, 1U);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_APP_MODE_SHOW: {
            if (!s_app_mode_enabled) {
                rt_cfg_console_reply('W', "Runtime 'mode' switching requires espnow-mega-unified firmware");
                return;
            }
            bool from_nvs = false;
            uint8_t next_m = rt_cfg_load_app_mode(s_app_mode_default, &from_nvs);
            rt_cfg_console_reply('I', "App mode: active=%s | next_boot=%s (src=%s, default=%s)",
                                 rt_cfg_app_mode_name(s_app_mode_active),
                                 rt_cfg_app_mode_name(next_m),
                                 from_nvs ? "nvs" : "kconfig",
                                 rt_cfg_app_mode_name(s_app_mode_default));
            return;
        }

        case RT_CFG_CMD_APP_MODE_SET: {
            if (!s_app_mode_enabled) {
                rt_cfg_console_reply('W', "Runtime 'mode' switching requires espnow-mega-unified firmware");
                return;
            }
            esp_err_t err = rt_cfg_save_app_mode(cmd.app_mode);
            if (err == ESP_OK) {
                if (rt_cfg_app_mode_needs_reboot(s_app_mode_active, cmd.app_mode)) {
                    rt_cfg_console_reply('I', "Saved mode=%s to NVS -> rebooting to switch (was %s)...",
                                         rt_cfg_app_mode_name(cmd.app_mode),
                                         rt_cfg_app_mode_name(s_app_mode_active));
                    vTaskDelay(pdMS_TO_TICKS(150));
                    esp_restart();
                } else {
                    rt_cfg_console_reply('I', "Saved mode=%s to NVS (already active=%s; no reboot needed)",
                                         rt_cfg_app_mode_name(cmd.app_mode),
                                         rt_cfg_app_mode_name(s_app_mode_active));
                }
            } else {
                rt_cfg_console_reply('E', "Failed to save mode to NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_APP_MODE_CLR: {
            if (!s_app_mode_enabled) {
                rt_cfg_console_reply('W', "Runtime 'mode' switching requires espnow-mega-unified firmware");
                return;
            }
            esp_err_t err = rt_cfg_clear_app_mode();
            if (err == ESP_OK) {
                if (rt_cfg_app_mode_needs_reboot(s_app_mode_active, s_app_mode_default)) {
                    rt_cfg_console_reply('I', "Cleared NVS mode override -> rebooting to default=%s (was %s)...",
                                         rt_cfg_app_mode_name(s_app_mode_default),
                                         rt_cfg_app_mode_name(s_app_mode_active));
                    vTaskDelay(pdMS_TO_TICKS(150));
                    esp_restart();
                } else {
                    rt_cfg_console_reply('I', "Cleared NVS mode override -> default=%s (already active)",
                                         rt_cfg_app_mode_name(s_app_mode_default));
                }
            } else {
                rt_cfg_console_reply('E', "Failed to clear mode in NVS: 0x%x", (unsigned)err);
            }
            return;
        }

        case RT_CFG_CMD_REMOTE_APP_MODE:
            if (s_remote_cb) {
                uint16_t arg = (cmd.app_mode == RT_CFG_APP_MODE_RESET) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.app_mode;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_APP_MODE, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_REMOTE_VID_MOQ:
            if (s_remote_cb) {
                uint16_t arg = (cmd.vid_moq == 0xFFU) ? REMOTE_CFG_VID_RESET_ARG : (uint16_t)cmd.vid_moq;
                (void)s_remote_cb((uint8_t)REMOTE_CFG_OP_SET_VID_MOQ, arg);
            } else {
                rt_cfg_console_reply('W', "Command 'remote' is not registered on this build");
            }
            return;

        case RT_CFG_CMD_HELP:
            if (s_bench_cfg_enabled) {
                rt_cfg_console_reply('I', "Commands: 'chan <1..13|auto|reset>' | 'role <tx|rx|reset>' | 'peer <AA:BB:CC:DD:EE:FF|reset>' | 'sleep <now [sec]|10..3600|off|usb on|off|reset>' | 'remote <show|chan|role|mode|moq|sleep [now]|reboot>' | 'ota [status|send|rollback|abort]' | 'reboot'%s",
                                     s_app_mode_enabled ? " | 'mode <bench|video|still|reset>'" : "");
            } else if (s_vid_cfg_enabled && s_vid_cfg_is_tx) {
                rt_cfg_console_reply('I', "Commands: 'vid [show|reset]' | 'res <1080p|720p|vga|reset>' | 'q <4..63|reset>' | 'fb <1..6|reset>' | 'fps <5..60|auto|reset>' | 'moq [show|on|off|reset]' | 'sleep <now [sec]|10..3600|off|usb on|off|reset>' | 'chan <1..13|auto|reset>' | 'ota [status|send|rollback|abort]' | 'reboot'%s",
                                     s_app_mode_enabled ? " | 'mode <bench|video|still|reset>'" : "");
            } else if (s_vid_cfg_enabled) {
                rt_cfg_console_reply('I', "Commands: 'remote <show|mode|stop|start|res <1080p|720p|vga|reset>|q <4..63|reset>|fb <1..6|reset>|fps <5..60|auto|reset>|moq <on|off|reset>|sleep <now [sec]|10..3600|off>|chan <1..13|auto>|reboot>' | 'moq [show|on|off|reset]' | 'sleep now [sec]' | 'chan <1..13|auto|reset>' | 'ota [status|send|rollback|abort]' | 'reboot'%s",
                                     s_app_mode_enabled ? " | 'mode <bench|video|still|reset>'" : "");
            } else {
                rt_cfg_console_reply('I', "Commands: 'chan <1..13|auto|reset>' | 'sleep <now [sec]|10..3600|off|reset>' | 'remote <show|chan|mode|moq|sleep now|reboot>' | 'ota [status|send|rollback|abort]' | 'reboot'%s",
                                     s_app_mode_enabled ? " | 'mode <bench|video|still|reset>'" : "");
            }
            return;

        case RT_CFG_CMD_INVALID:
        default:
            if (s_custom_cmd_cb && s_custom_cmd_cb(line)) {
                return;
            }
            if (rt_cfg_line_looks_like_ota_host(line)) {
                /* Fail fast for host OTA uploader instead of letting it wait 20 s for an OTA_HOST_* marker */
                rt_cfg_host_reply("\nOTA_HOST_ERR BAD_CMD\n");
            }
            rt_cfg_console_reply('W', "Invalid command '%s' (type 'help' for usage; JP channels 1..13 or 'auto')", line);
            return;
    }
}

static int rt_cfg_read_serial_chunk(uint8_t *dst, size_t max_len, bool stdin_nonblock) {
    (void)stdin_nonblock;
    int got = 0;
#if RT_CFG_POLL_USB_JTAG_LL
    if (usb_serial_jtag_is_driver_installed()) {
        got = usb_serial_jtag_read_bytes(dst, max_len, 0);
    } else if (usb_serial_jtag_ll_rxfifo_data_available()) {
        got = usb_serial_jtag_ll_read_rxfifo(dst, max_len);
    }
#endif
#if RT_CFG_POLL_STDIN_UART
    if (got <= 0 && stdin_nonblock) {
        ssize_t r = read(STDIN_FILENO, dst, max_len);
        if (r > 0) {
            got = (int)r;
        }
    }
#endif
    return got;
}

static void rt_cfg_exit_bin_mode(const char *err_msg, bool do_abort) {
    s_ota_bin_mode = false;
    s_ota_push_active = false;
    if (do_abort && s_ota_abort_cb) {
        s_ota_abort_cb();
    }
    if (err_msg) {
        rt_cfg_host_reply("OTA_HOST_ERR %s\n", err_msg);
    }
}

static void rt_cfg_run_bin_loop(bool stdin_nonblock) {
    static uint8_t s_bin_hdr_buf[sizeof(espnow_ota_bin_hdr_t)];
    static uint8_t s_bin_payload[ESPNOW_OTA_CHUNK_MAX];
    enum { BIN_SYNC = 0, BIN_HDR = 1, BIN_PAYLOAD = 2 } state = BIN_SYNC;
    size_t hdr_pos = 0U;
    size_t pay_pos = 0U;
    espnow_ota_bin_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));

    int64_t last_rx_us = esp_timer_get_time();
    uint8_t tmp[512];
    unsigned empty_spins = 0U;

    while (s_ota_bin_mode) {
        int got = rt_cfg_read_serial_chunk(tmp, sizeof(tmp), stdin_nonblock);
        if (got > 0) {
            last_rx_us = esp_timer_get_time();
            s_last_console_us = last_rx_us;
            empty_spins = 0U;
            for (int i = 0; i < got && s_ota_bin_mode; i++) {
                uint8_t b = tmp[i];
                if (state == BIN_SYNC) {
                    static const uint8_t magic[4] = {
                        ESPNOW_OTA_BIN_MAGIC_0, ESPNOW_OTA_BIN_MAGIC_1,
                        ESPNOW_OTA_BIN_MAGIC_2, ESPNOW_OTA_BIN_MAGIC_3
                    };
                    if (b == magic[hdr_pos]) {
                        s_bin_hdr_buf[hdr_pos++] = b;
                        if (hdr_pos == 4U) {
                            state = BIN_HDR;
                        }
                    } else {
                        hdr_pos = (b == magic[0]) ? 1U : 0U;
                        if (hdr_pos == 1U) s_bin_hdr_buf[0] = b;
                    }
                } else if (state == BIN_HDR) {
                    s_bin_hdr_buf[hdr_pos++] = b;
                    if (hdr_pos == sizeof(espnow_ota_bin_hdr_t)) {
                        memcpy(&hdr, s_bin_hdr_buf, sizeof(hdr));
                        if (hdr.op == (uint8_t)ESPNOW_OTA_BIN_OP_DATA) {
                            if (hdr.payload_len == 0U || hdr.payload_len > ESPNOW_OTA_CHUNK_MAX) {
                                rt_cfg_exit_bin_mode("BAD_LEN", true);
                                break;
                            }
                            pay_pos = 0U;
                            state = BIN_PAYLOAD;
                        } else if (hdr.op == (uint8_t)ESPNOW_OTA_BIN_OP_COMMIT) {
                            esp_err_t cerr = s_ota_bpush_commit_cb ? s_ota_bpush_commit_cb() : ESP_ERR_NOT_SUPPORTED;
                            s_ota_bin_mode = false;
                            s_ota_push_active = false;
                            if (cerr == ESP_OK) {
                                rt_cfg_host_reply("OTA_HOST_DONE\n");
                            } else {
                                rt_cfg_host_reply("OTA_HOST_ERR COMMIT_0x%x\n", (unsigned)cerr);
                            }
                            break;
                        } else if (hdr.op == (uint8_t)ESPNOW_OTA_BIN_OP_ABORT) {
                            rt_cfg_exit_bin_mode("ABORTED", true);
                            break;
                        } else {
                            rt_cfg_exit_bin_mode("BAD_OP", true);
                            break;
                        }
                    }
                } else { /* BIN_PAYLOAD: bulk memcpy remaining chunk slice */
                    size_t avail = (size_t)(got - i);
                    size_t need = (size_t)hdr.payload_len - pay_pos;
                    size_t take = (avail < need) ? avail : need;
                    memcpy(s_bin_payload + pay_pos, tmp + i, take);
                    pay_pos += take;
                    i += (int)take - 1;
                    if (pay_pos == hdr.payload_len) {
                        uint32_t calc_crc = espnow_ota_crc32(s_bin_payload, hdr.payload_len);
                        if (calc_crc != hdr.crc32) {
                            rt_cfg_exit_bin_mode("BAD_CRC", true);
                            break;
                        }
                        uint32_t ack_seq = 0U, ack_off = 0U;
                        bool adv = false;
                        esp_err_t cerr = s_ota_bpush_chunk_cb
                            ? s_ota_bpush_chunk_cb(hdr.seq, s_bin_payload, hdr.payload_len, hdr.crc32,
                                                   &ack_seq, &ack_off, &adv)
                            : ESP_ERR_NOT_SUPPORTED;
                        if (cerr != ESP_OK) {
                            char emsg[24];
                            snprintf(emsg, sizeof(emsg), "CHUNK_0x%x", (unsigned)cerr);
                            rt_cfg_exit_bin_mode(emsg, true);
                            break;
                        }
                        if (adv) {
                            rt_cfg_host_reply("OTA_HOST_BACK %lu %lu\n", (unsigned long)ack_seq, (unsigned long)ack_off);
                        }
                        hdr_pos = 0U;
                        pay_pos = 0U;
                        state = BIN_SYNC;
                    }
                }
            }
        } else {
            /* Drain RF ACKs while waiting for next USB burst */
            if (s_ota_bpush_poll_cb) {
                uint32_t ack_seq = 0U, ack_off = 0U;
                bool adv = false;
                esp_err_t perr = s_ota_bpush_poll_cb(&ack_seq, &ack_off, &adv);
                if (perr != ESP_OK) {
                    char emsg[24];
                    snprintf(emsg, sizeof(emsg), "POLL_0x%x", (unsigned)perr);
                    rt_cfg_exit_bin_mode(emsg, true);
                    break;
                }
                if (adv) {
                    rt_cfg_host_reply("OTA_HOST_BACK %lu %lu\n", (unsigned long)ack_seq, (unsigned long)ack_off);
                }
            }
            if ((esp_timer_get_time() - last_rx_us) > 10000000LL) {
                rt_cfg_exit_bin_mode("USB_TIMEOUT", true);
                break;
            }
            if (empty_spins < 32U) {
                empty_spins++;
                taskYIELD();
            } else {
                empty_spins = 0U;
                vTaskDelay(pdMS_TO_TICKS(1));
            }
        }
    }
}

static void rt_cfg_console_task(void *arg) {
    (void)arg;
    bool stdin_nonblock = false;
#if RT_CFG_POLL_STDIN_UART
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0 && fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == 0) {
        stdin_nonblock = true;
    }
#endif

    static char line[1536];
    size_t pos = 0U;
    int64_t line_last_rx_us = 0;
    uint8_t tmp[64];
    unsigned empty_spins = 0U;

    while (1) {
        bool bpush_done = false;
        esp_err_t bpush_err = ESP_OK;
        uint16_t bpush_chunk_sz = 0U;
        uint8_t bpush_eff_win = 0U;
        portENTER_CRITICAL(&s_ota_bpush_mux);
        if (s_ota_bpush_done) {
            bpush_done = true;
            bpush_err = s_ota_bpush_err;
            bpush_chunk_sz = s_ota_bpush_chunk_sz;
            bpush_eff_win = s_ota_bpush_eff_win;
            s_ota_bpush_done = false;
        }
        portEXIT_CRITICAL(&s_ota_bpush_mux);
        if (bpush_done) {
            if (bpush_err == ESP_OK) {
                pos = 0U;
                s_ota_push_active = true;
                s_ota_bin_mode = true;
                rt_cfg_host_reply("\nOTA_HOST_BREADY %u %u\n", (unsigned)bpush_chunk_sz, (unsigned)bpush_eff_win);
                rt_cfg_run_bin_loop(stdin_nonblock);
                continue;
            } else {
                s_ota_push_active = false;
                s_ota_bin_mode = false;
                rt_cfg_host_reply("\nOTA_HOST_ERR BEGIN_0x%x\n", (unsigned)bpush_err);
                continue;
            }
        }

        if (s_ota_bin_mode) {
            pos = 0U;
            rt_cfg_run_bin_loop(stdin_nonblock);
            continue;
        }

        int got = rt_cfg_read_serial_chunk(tmp, sizeof(tmp), stdin_nonblock);
        if (got > 0) {
            int64_t now_us = esp_timer_get_time();
            if (pos > 0U && (now_us - line_last_rx_us) > 2000000LL) {
                /* Discard stale partial bytes left by earlier noise/disconnects before new command */
                pos = 0U;
            }
            s_last_console_us = now_us;
            line_last_rx_us = now_us;
            empty_spins = 0U;
            for (int i = 0; i < got; i++) {
                char c = (char)tmp[i];
                if (c == '\r' || c == '\n') {
                    if (pos > 0U) {
                        line[pos] = '\0';
                        rt_cfg_handle_line(line);
                        fflush(stdout);
                        /* Refresh timestamp after blocking commands (e.g. 'remote ...') so
                         * a follow-up command split across USB packets is not discarded. */
                        line_last_rx_us = esp_timer_get_time();
                        s_last_console_us = line_last_rx_us;
                        pos = 0U;
                        if (s_ota_bin_mode) {
                            /* Discard any remaining newline of CRLF right after 'ota bpush' */
                            if (i + 1 < got && (tmp[i + 1] == '\n' || tmp[i + 1] == '\r')) {
                                i++;
                            }
                            break;
                        }
                    }
                } else if (c == '\b' || c == 0x7F) {
                    if (pos > 0U) pos--;
                } else if (pos < sizeof(line) - 1U) {
                    line[pos++] = c;
                }
            }
        } else if (pos > 0U && empty_spins < 16U) {
            /* Mid-line USB burst (commands or OTA): yield briefly instead of sleeping between 64B packets */
            empty_spins++;
            taskYIELD();
        } else {
            empty_spins = 0U;
            if (pos > 0U && (esp_timer_get_time() - line_last_rx_us) > 2000000LL) {
                pos = 0U;
            }
            /* Poll at 1 ms while assembling a multi-packet command (e.g. 91B 'ota bpush'), awaiting async bpush begin, or during OTA */
            vTaskDelay(pdMS_TO_TICKS((s_ota_push_active || s_ota_bpush_pending || pos > 0U) ? 1 : 20));
        }
    }
}

bool rt_cfg_init_auth_from_kconfig(mega_auth_state_t *out) {
    if (!out) return false;
    mega_auth_init(out);
#ifdef CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX
    if (CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX[0] == '\0') {
        return false;
    }
#ifdef CONFIG_ESPNOW_MEGA_AUTH_REQUIRED
    bool req = (CONFIG_ESPNOW_MEGA_AUTH_REQUIRED != 0);
#else
    bool req = true;
#endif
    if (!mega_auth_set_psk_hex(out, CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX, req)) {
        ESP_LOGE(RT_CFG_TAG, "Invalid CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX (expected 64 hex chars)");
        return false;
    }
    /* Bump a 32-bit boot epoch once per boot for strictly monotonic cross-reboot nonces */
    uint32_t epoch = 1U;
    nvs_handle_t h;
    if (nvs_open(RT_CFG_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        uint32_t prev = 0U;
        if (nvs_get_u32(h, "auth_epoch", &prev) == ESP_OK) {
            epoch = prev + 1U;
            if (epoch == 0U) epoch = 1U;
        }
        (void)nvs_set_u32(h, "auth_epoch", epoch);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    out->tx_nonce = ((uint64_t)epoch) << 32;
    ESP_LOGI(RT_CFG_TAG, "remote_cfg HMAC-SHA256 auth ENABLED (required=%s, epoch=%lu)",
             req ? "yes" : "no", (unsigned long)epoch);
    return true;
#else
    return false;
#endif
}

void rt_cfg_console_start(uint8_t kconfig_default, uint8_t active_fixed_ch) {
    s_kconfig_default = kconfig_default;
    s_active_fixed_ch = active_fixed_ch;
    if (s_console_started) {
        return;
    }
    BaseType_t rc = xTaskCreate(rt_cfg_console_task, "rt_cfg_cli", 6144, NULL, 7, NULL);
    if (rc == pdPASS) {
        s_console_started = true;
    } else {
        ESP_LOGE(RT_CFG_TAG, "FATAL: rt_cfg_cli task create failed (rc=%d, free=%lu B, largest_8bit=%lu B)",
                 (int)rc, (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    }
}

bool rt_cfg_console_is_running(void) {
    return s_console_started;
}

void rt_cfg_console_notify_bpush_begin_done(esp_err_t err, uint16_t chunk_sz, uint8_t eff_win) {
    portENTER_CRITICAL(&s_ota_bpush_mux);
    s_ota_bpush_err = err;
    s_ota_bpush_chunk_sz = chunk_sz;
    s_ota_bpush_eff_win = eff_win;
    s_ota_bpush_pending = false;
    s_ota_bpush_done = true;
    portEXIT_CRITICAL(&s_ota_bpush_mux);
}

#endif /* ESP_PLATFORM */
