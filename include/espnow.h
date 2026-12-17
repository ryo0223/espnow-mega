// SPDX-License-Identifier: Apache-2.0
#ifndef ESPNOW_H
#define ESPNOW_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESPNOW_MAX_DATA_LEN    250
#define ESPNOW_MAX_DATA_LEN_V2 1470
#define ESPNOW_MAC_LEN         6

extern const uint8_t ESPNOW_BROADCAST_MAC[ESPNOW_MAC_LEN];

typedef struct {
    int sock_fd;
    int ifindex;
    uint8_t local_mac[ESPNOW_MAC_LEN];
    uint16_t seq_num;
} espnow_ctx_t;

/**
 * Initialize an ESP-NOW context on the given wireless interface (e.g., "wlan0").
 * Requires root or CAP_NET_RAW.
 * Returns 0 on success, -1 on error (errno is set).
 */
int espnow_init(espnow_ctx_t *ctx, const char *iface);

/**
 * Close the ESP-NOW context and release resources.
 */
void espnow_close(espnow_ctx_t *ctx);

/**
 * Send an ESP-NOW payload (up to ESPNOW_MAX_DATA_LEN bytes) to dst_mac.
 * Use ESPNOW_BROADCAST_MAC for broadcast.
 * Returns number of payload bytes sent on success, or -1 on error.
 */
int espnow_send(espnow_ctx_t *ctx, const uint8_t dst_mac[ESPNOW_MAC_LEN],
                const uint8_t *data, size_t len);

/**
 * Receive an ESP-NOW payload.
 * Blocks up to timeout_ms milliseconds (-1 for infinite, 0 for non-blocking).
 * Populates src_mac (if non-NULL) and copies up to buf_len bytes into buf.
 * Returns payload length on success, 0 on timeout, or -1 on error.
 */
int espnow_recv(espnow_ctx_t *ctx, uint8_t src_mac[ESPNOW_MAC_LEN],
                uint8_t *buf, size_t buf_len, int timeout_ms);

/**
 * Format a 6-byte MAC address into a "xx:xx:xx:xx:xx:xx" string.
 * out_str must be at least 18 bytes.
 */
void espnow_mac_to_str(const uint8_t mac[ESPNOW_MAC_LEN], char *out_str);

/**
 * Parse a "xx:xx:xx:xx:xx:xx" string into a 6-byte MAC address.
 * Returns 0 on success, -1 on invalid format.
 */
int espnow_str_to_mac(const char *str, uint8_t mac[ESPNOW_MAC_LEN]);

#ifdef __cplusplus
}
#endif

#endif /* ESPNOW_H */
