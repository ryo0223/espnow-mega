// SPDX-License-Identifier: Apache-2.0
#define _GNU_SOURCE
#include "espnow.h"

#include <arpa/inet.h>
#include <errno.h>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

const uint8_t ESPNOW_BROADCAST_MAC[ESPNOW_MAC_LEN] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

/* Espressif OUI: 18:FE:34 */
static const uint8_t ESPRESSIF_OUI[3] = { 0x18, 0xFE, 0x34 };

#define IEEE80211_FTYPE_MGMT      0x00
#define IEEE80211_STYPE_ACTION    0xD0
#define WLAN_CATEGORY_VENDOR_SPEC 0x7F
#define ESPNOW_ACTION_TYPE        0x04
#define ESPNOW_VERSION_V1         0x01
#define ESPNOW_VERSION_V2         0x02
#define ESPNOW_V2_MORE_DATA_BIT   0x10

/* Minimal TX Radiotap header (8 bytes: version=0, pad=0, len=8, present=0) */
static const uint8_t TX_RADIOTAP_HDR[8] = {
    0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00
};

int espnow_init(espnow_ctx_t *ctx, const char *iface) {
    if (!ctx || !iface) {
        errno = EINVAL;
        return -1;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->sock_fd = -1;

    int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) {
        return -1;
    }

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", iface);

    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        close(fd);
        return -1;
    }
    ctx->ifindex = ifr.ifr_ifindex;

    if (ioctl(fd, SIOCGIFHWADDR, &ifr) < 0) {
        close(fd);
        return -1;
    }
    memcpy(ctx->local_mac, ifr.ifr_hwaddr.sa_data, ESPNOW_MAC_LEN);

    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_ifindex = ctx->ifindex;
    sll.sll_protocol = htons(ETH_P_ALL);

    if (bind(fd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        close(fd);
        return -1;
    }

    ctx->sock_fd = fd;
    return 0;
}

void espnow_close(espnow_ctx_t *ctx) {
    if (ctx && ctx->sock_fd >= 0) {
        close(ctx->sock_fd);
        ctx->sock_fd = -1;
    }
}

int espnow_send(espnow_ctx_t *ctx, const uint8_t dst_mac[ESPNOW_MAC_LEN],
                const uint8_t *data, size_t len) {
    if (!ctx || ctx->sock_fd < 0 || !dst_mac || (!data && len > 0) ||
        len > ESPNOW_MAX_DATA_LEN_V2) {
        errno = EINVAL;
        return -1;
    }

    uint8_t frame[2048];
    size_t pos = 0;

    /* Radiotap header */
    memcpy(frame + pos, TX_RADIOTAP_HDR, sizeof(TX_RADIOTAP_HDR));
    pos += sizeof(TX_RADIOTAP_HDR);

    /* 802.11 MAC header */
    frame[pos++] = IEEE80211_STYPE_ACTION | IEEE80211_FTYPE_MGMT;
    frame[pos++] = 0x00;
    frame[pos++] = 0x00; /* Duration */
    frame[pos++] = 0x00;

    memcpy(frame + pos, dst_mac, ESPNOW_MAC_LEN); /* DA */
    pos += ESPNOW_MAC_LEN;
    memcpy(frame + pos, ctx->local_mac, ESPNOW_MAC_LEN); /* SA */
    pos += ESPNOW_MAC_LEN;
    memcpy(frame + pos, ESPNOW_BROADCAST_MAC, ESPNOW_MAC_LEN); /* BSSID */
    pos += ESPNOW_MAC_LEN;

    uint16_t seq = (ctx->seq_num++ & 0x0FFF) << 4;
    frame[pos++] = (uint8_t)(seq & 0xFF);
    frame[pos++] = (uint8_t)((seq >> 8) & 0xFF);

    /* Action frame header */
    frame[pos++] = WLAN_CATEGORY_VENDOR_SPEC;
    memcpy(frame + pos, ESPRESSIF_OUI, 3);
    pos += 3;

    /* Random/unused 4-byte field in ESP-NOW action frame */
    frame[pos++] = 0x00;
    frame[pos++] = 0x00;
    frame[pos++] = 0x00;
    frame[pos++] = 0x00;

    /* 1..6 Vendor-specific elements (v1.0 <=250B, v2.0 <=1470B) */
    uint8_t ver = (len > ESPNOW_MAX_DATA_LEN) ? ESPNOW_VERSION_V2 : ESPNOW_VERSION_V1;
    size_t offset = 0;
    do {
        size_t chunk = len - offset;
        if (chunk > ESPNOW_MAX_DATA_LEN) chunk = ESPNOW_MAX_DATA_LEN;
        uint8_t more = (offset + chunk < len) ? ESPNOW_V2_MORE_DATA_BIT : 0x00;

        frame[pos++] = 0xDD;
        frame[pos++] = (uint8_t)(5 + chunk);
        memcpy(frame + pos, ESPRESSIF_OUI, 3);
        pos += 3;
        frame[pos++] = ESPNOW_ACTION_TYPE;
        frame[pos++] = ver | more;

        if (chunk > 0) {
            memcpy(frame + pos, data + offset, chunk);
            pos += chunk;
        }
        offset += chunk;
    } while (offset < len);

    ssize_t sent = send(ctx->sock_fd, frame, pos, 0);
    if (sent < 0) {
        return -1;
    }
    return (int)len;
}

int espnow_recv(espnow_ctx_t *ctx, uint8_t src_mac[ESPNOW_MAC_LEN],
                uint8_t *buf, size_t buf_len, int timeout_ms) {
    if (!ctx || ctx->sock_fd < 0 || (!buf && buf_len > 0)) {
        errno = EINVAL;
        return -1;
    }

    struct pollfd pfd;
    pfd.fd = ctx->sock_fd;
    pfd.events = POLLIN;

    while (1) {
        int ret = poll(&pfd, 1, timeout_ms);
        if (ret < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (ret == 0) {
            return 0; /* Timeout */
        }

        uint8_t raw[2048];
        ssize_t n = recv(ctx->sock_fd, raw, sizeof(raw), 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                continue;
            }
            return -1;
        }

        /* Need at least Radiotap (4) + 802.11 MAC (24) + Action (8) + Vendor (7) */
        if (n < 4) continue;
        uint16_t rt_len = (uint16_t)(raw[2] | (raw[3] << 8));
        if (rt_len < 4 || (ssize_t)(rt_len + 24 + 8 + 7) > n) {
            continue;
        }

        const uint8_t *mac_hdr = raw + rt_len;
        /* Check Frame Control: Management (0x00) + Action (0xD0) */
        if ((mac_hdr[0] & 0xFC) != (IEEE80211_STYPE_ACTION | IEEE80211_FTYPE_MGMT)) {
            continue;
        }

        /* Ignore our own transmitted frames */
        const uint8_t *sa = mac_hdr + 10;
        if (memcmp(sa, ctx->local_mac, ESPNOW_MAC_LEN) == 0) {
            continue;
        }

        const uint8_t *body = mac_hdr + 24;
        size_t body_len = (size_t)(n - rt_len - 24);
        if (body_len < 15) continue;

        /* Category 0x7F + Espressif OUI */
        if (body[0] != WLAN_CATEGORY_VENDOR_SPEC ||
            memcmp(body + 1, ESPRESSIF_OUI, 3) != 0) {
            continue;
        }

        /* Reassemble 1..6 Vendor-Specific Elements (ESP-NOW v1.0 and v2.0) */
        size_t voff = 8;
        size_t total_payload = 0;
        bool valid = false;
        while (voff + 2 <= body_len) {
            const uint8_t *vse = body + voff;
            uint8_t vse_len = vse[1];
            if (vse[0] != 0xDD || vse_len < 5 || voff + 2 + vse_len > body_len) {
                break;
            }
            if (memcmp(vse + 2, ESPRESSIF_OUI, 3) != 0 ||
                vse[5] != ESPNOW_ACTION_TYPE) {
                break;
            }
            valid = true;
            size_t chunk = (size_t)(vse_len - 5);
            if (total_payload < buf_len && chunk > 0) {
                size_t copy_n = chunk;
                if (total_payload + copy_n > buf_len) {
                    copy_n = buf_len - total_payload;
                }
                memcpy(buf + total_payload, vse + 7, copy_n);
            }
            total_payload += chunk;
            voff += 2 + vse_len;
            if (!(vse[6] & ESPNOW_V2_MORE_DATA_BIT)) {
                break;
            }
        }
        if (!valid) continue;

        if (src_mac) {
            memcpy(src_mac, sa, ESPNOW_MAC_LEN);
        }
        return (int)(total_payload > buf_len ? buf_len : total_payload);
    }
}

void espnow_mac_to_str(const uint8_t mac[ESPNOW_MAC_LEN], char *out_str) {
    snprintf(out_str, 18, "%02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

int espnow_str_to_mac(const char *str, uint8_t mac[ESPNOW_MAC_LEN]) {
    if (!str || !mac) return -1;
    unsigned int b[6];
    if (sscanf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
               &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return -1;
    }
    for (int i = 0; i < 6; i++) {
        mac[i] = (uint8_t)b[i];
    }
    return 0;
}
