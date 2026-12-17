// SPDX-License-Identifier: Apache-2.0
#include "espnow.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage:\n"
            "  %s send <iface> <mac|broadcast> <message>\n"
            "  %s recv <iface>\n",
            prog, prog);
}

int main(int argc, char **argv) {
    if (argc < 3) {
        print_usage(argv[0]);
        return 1;
    }

    const char *cmd = argv[1];
    const char *iface = argv[2];

    espnow_ctx_t ctx;
    if (espnow_init(&ctx, iface) < 0) {
        perror("espnow_init");
        return 1;
    }

    char local_str[18];
    espnow_mac_to_str(ctx.local_mac, local_str);
    printf("Initialized %s (MAC: %s)\n", iface, local_str);

    int rc = 0;
    if (strcmp(cmd, "send") == 0) {
        if (argc < 5) {
            print_usage(argv[0]);
            rc = 1;
            goto out;
        }
        uint8_t dst[ESPNOW_MAC_LEN];
        if (strcmp(argv[3], "broadcast") == 0) {
            memcpy(dst, ESPNOW_BROADCAST_MAC, ESPNOW_MAC_LEN);
        } else if (espnow_str_to_mac(argv[3], dst) < 0) {
            fprintf(stderr, "Invalid MAC address: %s\n", argv[3]);
            rc = 1;
            goto out;
        }

        const char *msg = argv[4];
        int sent = espnow_send(&ctx, dst, (const uint8_t *)msg, strlen(msg));
        if (sent < 0) {
            perror("espnow_send");
            rc = 1;
        } else {
            printf("Sent %d bytes to %s\n", sent, argv[3]);
        }
    } else if (strcmp(cmd, "recv") == 0) {
        printf("Listening for ESP-NOW frames on %s...\n", iface);
        uint8_t buf[ESPNOW_MAX_DATA_LEN + 1];
        uint8_t src[ESPNOW_MAC_LEN];
        while (1) {
            int n = espnow_recv(&ctx, src, buf, ESPNOW_MAX_DATA_LEN, 1000);
            if (n < 0) {
                perror("espnow_recv");
                rc = 1;
                break;
            }
            if (n > 0) {
                buf[n] = '\0';
                char src_str[18];
                espnow_mac_to_str(src, src_str);
                printf("[%s] (%d bytes): %s\n", src_str, n, (char *)buf);
            }
        }
    } else {
        print_usage(argv[0]);
        rc = 1;
    }

out:
    espnow_close(&ctx);
    return rc;
}
