// SPDX-License-Identifier: Apache-2.0
#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
#include "pi_rx_core.h"
#include "pi_rx_elect.h"

#include <arpa/inet.h>
#include <errno.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netpacket/packet.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint32_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L));
}

static bool is_multicast_ipv4(const char *ip) {
    if (!ip) return false;
    struct in_addr addr;
    if (inet_pton(AF_INET, ip, &addr) != 1) return false;
    return (ntohl(addr.s_addr) & 0xF0000000U) == 0xE0000000U;
}

static bool set_udp_mcast_membership(int fd, const char *mcast_ip, bool join) {
    if (fd < 0 || !is_multicast_ipv4(mcast_ip)) return false;
    struct ip_mreq mreq;
    memset(&mreq, 0, sizeof(mreq));
    if (inet_pton(AF_INET, mcast_ip, &mreq.imr_multiaddr) != 1) return false;
    mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    int opt = join ? IP_ADD_MEMBERSHIP : IP_DROP_MEMBERSHIP;
    if (setsockopt(fd, IPPROTO_IP, opt, &mreq, sizeof(mreq)) < 0) {
        perror(join ? "setsockopt(IP_ADD_MEMBERSHIP)" : "setsockopt(IP_DROP_MEMBERSHIP)");
        return false;
    }
    return true;
}

static int open_raw_monitor_sock(const char *ifname) {
    int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) {
        perror("socket(AF_PACKET)");
        return -1;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        perror("ioctl(SIOCGIFINDEX)");
        close(fd);
        return -1;
    }
    struct sockaddr_ll sll;
    memset(&sll, 0, sizeof(sll));
    sll.sll_family = AF_PACKET;
    sll.sll_protocol = htons(ETH_P_ALL);
    sll.sll_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        perror("bind(AF_PACKET)");
        close(fd);
        return -1;
    }
    return fd;
}

static int open_udp_tx_sock(const char *host, int port) {
    if (!host || port <= 0) return -1;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket(AF_INET)");
        return -1;
    }
    if (is_multicast_ipv4(host)) {
        unsigned char ttl = 1U;
        unsigned char loop = 1U;
        (void)setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
        (void)setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
    }
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1) {
        close(fd);
        return -1;
    }
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("connect(UDP)");
        close(fd);
        return -1;
    }
    return fd;
}

static int open_udp_listen_sock(const char *bind_ip, int port,
                                const char *mcast_group, bool join_now) {
    if (port <= 0) return -1;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket(AF_INET)");
        return -1;
    }
    int reuse = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#ifdef SO_REUSEPORT
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &reuse, sizeof(reuse));
#endif
    int rcvbuf = 2 * 1024 * 1024;
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (!bind_ip || strcmp(bind_ip, "0.0.0.0") == 0 || is_multicast_ipv4(bind_ip)) {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (inet_pton(AF_INET, bind_ip, &addr.sin_addr) != 1) {
        close(fd);
        return -1;
    }
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind(UDP)");
        close(fd);
        return -1;
    }
    if (join_now && mcast_group && is_multicast_ipv4(mcast_group)) {
        if (!set_udp_mcast_membership(fd, mcast_group, true)) {
            close(fd);
            return -1;
        }
    }
    return fd;
}

static void print_elect_state(const pi_rx_elect_state_t *es) {
    fprintf(stderr,
            "PI_RX_ELECT node=%u role=%s epoch=%u prio=%u master=%u vice=%u rf_leader=%u sub=%d emit=%d (prom=%u dem=%u sb=%u ho=%u)\n",
            (unsigned)es->node_id,
            pi_rx_elect_role_name(es->role),
            es->epoch,
            (unsigned)es->agg_prio,
            (unsigned)es->master_id,
            (unsigned)es->vice_id,
            (unsigned)es->rf_leader_id,
            pi_rx_elect_should_subscribe_div1(es) ? 1 : 0,
            pi_rx_elect_should_emit_output(es) ? 1 : 0,
            es->promotions, es->demotions, es->split_brain_resolved, es->handoffs);
}

static void print_diversity_stats(const pi_rx_state_t *st, uint32_t frame_id,
                                  size_t flen, uint32_t dropped_stale_out) {
    fprintf(stderr,
            "PI_RX_AGG frame=%u len=%u ok=%u drop=%u div_saved=%u fec=%u c_ok=%u c_lost=%u dup=%u late=%u run=%u stale=%u\n",
            frame_id, (unsigned)flen, st->frames_ok, st->frames_drop,
            st->frames_diversity_saved, st->fec_recovered, st->chunks_ok,
            st->chunks_lost, st->chunks_dup, st->late_packets,
            (unsigned)st->max_loss_run, dropped_stale_out);
    for (uint8_t i = 0U; i < PI_RX_MAX_NODES; i++) {
        const pi_rx_node_stats_t *n = &st->nodes[i];
        if (!n->active) continue;
        fprintf(stderr,
                "  PI_RX_NODE[%u]: rssi=%ddBm pkts=%u d_uniq=%u d_dup=%u p_uniq=%u p_dup=%u excl=%u fin=%u solo=%u fec_trig=%u\n",
                (unsigned)n->node_id, (int)n->last_rssi_dbm,
                n->pkts_rx, n->data_unique, n->data_dup,
                n->parity_unique, n->parity_dup, n->exclusive_chunks,
                n->frames_completed, n->solo_decodable_frames, n->fec_triggered);
    }
}

static void handle_payload_for_agg(pi_rx_state_t *st, uint8_t rx_node_id, int8_t rssi_dbm,
                                   const uint8_t src_mac[6], const uint8_t *payload, size_t plen,
                                   const char *output_mode, int udp_out_fd,
                                   bool emit_output, bool latest_only, uint32_t log_every,
                                   uint32_t *pending_frame_id, uint32_t *dropped_stale_out) {
    pi_rx_beacon_t bcn;
    if (pi_rx_parse_beacon(payload, plen, &bcn)) {
        st->beacons_rx++;
        if (bcn.bw != PI_RX_BW_HT20 && st->bw == PI_RX_BW_HT20) {
            fprintf(stderr, "pi-rx: WARN TX beacon advertises bw=%u (HT40); BCM43430/2 stock RX is HT20-only\n",
                    (unsigned)bcn.bw);
        }
        st->channel = bcn.channel;
        st->bw = bcn.bw;
        st->pace_us = bcn.pace_us;
        return;
    }

    const pi_rx_frame_slot_t *done = NULL;
    if (pi_rx_feed_fvi2_from_node(st, rx_node_id, rssi_dbm, src_mac, payload, plen, &done) && done) {
        size_t flen = (done->frame_len <= PI_RX_MAX_FRAME_BYTES)
            ? (size_t)done->frame_len : PI_RX_MAX_FRAME_BYTES;
        if (emit_output) {
            if (latest_only && *pending_frame_id != 0U && done->frame_id > *pending_frame_id) {
                (*dropped_stale_out)++;
            }
            *pending_frame_id = done->frame_id;
            if (strcmp(output_mode, "stdout") == 0) {
                (void)fwrite(done->buf, 1U, flen, stdout);
                (void)fflush(stdout);
            } else if (udp_out_fd >= 0) {
                (void)send(udp_out_fd, done->buf, flen, MSG_NOSIGNAL);
            }
        }
        if (log_every > 0U && (st->frames_ok % log_every) == 0U) {
            print_diversity_stats(st, done->frame_id, flen, *dropped_stale_out);
        }
    }
}

static void sync_div1_subscription(int agg_fd, const char *mcast_group,
                                   const pi_rx_elect_state_t *es, bool *div1_joined,
                                   pi_rx_state_t *rx_st, uint16_t group_id, uint16_t stream_id) {
    if (agg_fd < 0 || !is_multicast_ipv4(mcast_group)) return;
    bool want = pi_rx_elect_should_subscribe_div1(es);
    if (want && !(*div1_joined)) {
        if (set_udp_mcast_membership(agg_fd, mcast_group, true)) {
            *div1_joined = true;
            pi_rx_init(rx_st, group_id, stream_id, group_id != 0U);
        }
    } else if (!want && (*div1_joined)) {
        (void)set_udp_mcast_membership(agg_fd, mcast_group, false);
        *div1_joined = false;
        pi_rx_flush(rx_st);
    }
}

static void print_usage(const char *argv0) {
    fprintf(stderr,
            "Usage: %s [options]\n"
            "  --mode <rx|forward|agg|elect>  rx=standalone, forward=DIV1 sender, agg=static hub, elect=VRRP+warm-VICE hub\n"
            "  --elect                        Enable DIV_HB multicast election on agg/forward modes\n"
            "  -i <ifname>                    Monitor interface (default wlan0mon in rx/forward; optional in agg/elect)\n"
            "  --node-id <0..7>               Local RX node ID (default 0)\n"
            "  --agg-prio <0..255>            Aggregator priority (0=forward-only, 50=Zero2W, 100=3A+, 150=Radxa, 200=X390)\n"
            "  --rf-tx-cap                    Mark node TX-capable for RF feedback leader election\n"
            "  --preemptive                   Allow higher-priority node to preempt active MASTER (default: sticky)\n"
            "  --mcast-group <ip>             LAN UDP multicast group for DIV_HB & DIV1 (default %s)\n"
            "  --hb-port <port>               DIV_HB multicast UDP port (default %d)\n"
            "  --channel <1..13>              Channel tag for forwarded DIV1 packets (default 13)\n"
            "  -g <group_id>                  Broadcast group ID filter (0=any, default 1)\n"
            "  -s <stream_id>                 Broadcast stream ID filter (0=any, default 1)\n"
            "  --agg-host <ip>                DIV1 target IP for forward/elect (default 127.0.0.1, or --mcast-group if --elect)\n"
            "  --agg-port <port>              DIV1 target UDP port (default %d)\n"
            "  --listen-ip <ip>               Bind IP for agg/elect DIV1 socket (default 0.0.0.0)\n"
            "  --listen-port <port>           DIV1 listen UDP port (default %d)\n"
            "  -o <stdout|udp|none>           Decoded MJPEG output sink (default stdout)\n"
            "  --udp-host <ip>                Output MJPEG UDP host (default 127.0.0.1)\n"
            "  --udp-port <port>              Output MJPEG UDP port (default 5600)\n"
            "  --latest-only                  Track drop-old frame pacing for 720p60 MJPEG\n"
            "  --log-every <N>                Print PI_RX_AGG + per-RX stats every N frames (default 30)\n"
            "  --leader-fb                    Log leader-feedback stub notice\n",
            argv0, PI_RX_MCAST_GROUP_DEF, PI_RX_HB_DEFAULT_PORT,
            PI_RX_DIV_DEFAULT_PORT, PI_RX_DIV_DEFAULT_PORT);
}

/* Keep large ~550 KB state off the thread stack */
static pi_rx_state_t       g_rx_state;
static pi_rx_elect_state_t g_elect_state;

int main(int argc, char **argv) {
    const char *mode = "rx"; /* rx | forward | agg | elect */
    const char *ifname = NULL;
    uint8_t node_id = 0U;
    int agg_prio_opt = -1;
    bool rf_tx_cap = false;
    bool non_preemptive = true;
    bool elect_flag = false;
    const char *mcast_group = PI_RX_MCAST_GROUP_DEF;
    int hb_port = PI_RX_HB_DEFAULT_PORT;
    uint8_t channel = 13U;
    uint16_t group_id = 1U;
    uint16_t stream_id = 1U;
    const char *output_mode = "stdout"; /* stdout | udp | none */
    const char *udp_host = "127.0.0.1";
    int udp_port = 5600;
    const char *agg_host = NULL;
    int agg_port = PI_RX_DIV_DEFAULT_PORT;
    const char *listen_ip = "0.0.0.0";
    int listen_port = PI_RX_DIV_DEFAULT_PORT;
    bool leader_fb = false;
    bool latest_only = false;
    uint32_t log_every = 30U;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) mode = argv[++i];
        else if (strcmp(argv[i], "--elect") == 0) elect_flag = true;
        else if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) ifname = argv[++i];
        else if (strcmp(argv[i], "--node-id") == 0 && i + 1 < argc) node_id = (uint8_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "--agg-prio") == 0 && i + 1 < argc) agg_prio_opt = atoi(argv[++i]);
        else if (strcmp(argv[i], "--rf-tx-cap") == 0) rf_tx_cap = true;
        else if (strcmp(argv[i], "--preemptive") == 0) non_preemptive = false;
        else if (strcmp(argv[i], "--mcast-group") == 0 && i + 1 < argc) mcast_group = argv[++i];
        else if (strcmp(argv[i], "--hb-port") == 0 && i + 1 < argc) hb_port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--channel") == 0 && i + 1 < argc) channel = (uint8_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "-g") == 0 && i + 1 < argc) group_id = (uint16_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "-s") == 0 && i + 1 < argc) stream_id = (uint16_t)atoi(argv[++i]);
        else if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) output_mode = argv[++i];
        else if (strcmp(argv[i], "--udp-host") == 0 && i + 1 < argc) udp_host = argv[++i];
        else if (strcmp(argv[i], "--udp-port") == 0 && i + 1 < argc) udp_port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--agg-host") == 0 && i + 1 < argc) agg_host = argv[++i];
        else if (strcmp(argv[i], "--agg-port") == 0 && i + 1 < argc) agg_port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--listen-ip") == 0 && i + 1 < argc) listen_ip = argv[++i];
        else if (strcmp(argv[i], "--listen-port") == 0 && i + 1 < argc) listen_port = atoi(argv[++i]);
        else if (strcmp(argv[i], "--leader-fb") == 0) leader_fb = true;
        else if (strcmp(argv[i], "--latest-only") == 0) latest_only = true;
        else if (strcmp(argv[i], "--log-every") == 0 && i + 1 < argc) log_every = (uint32_t)strtoul(argv[++i], NULL, 10);
        else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        }
    }

    if (node_id >= PI_RX_MAX_NODES) {
        fprintf(stderr, "pi-rx: --node-id must be 0..%u\n", (unsigned)(PI_RX_MAX_NODES - 1U));
        return 1;
    }

    bool mode_rx    = (strcmp(mode, "rx") == 0);
    bool mode_fwd   = (strcmp(mode, "forward") == 0);
    bool mode_agg   = (strcmp(mode, "agg") == 0);
    bool mode_elect = (strcmp(mode, "elect") == 0);
    if (!mode_rx && !mode_fwd && !mode_agg && !mode_elect) {
        fprintf(stderr, "pi-rx: unknown --mode '%s'\n", mode);
        print_usage(argv[0]);
        return 1;
    }
    if (mode_elect) {
        elect_flag = true;
        mode_agg = true;
    }

    uint8_t agg_prio = 0U;
    if (agg_prio_opt >= 0) {
        if (agg_prio_opt > 255) {
            fprintf(stderr, "pi-rx: --agg-prio must be 0..255\n");
            return 1;
        }
        agg_prio = (uint8_t)agg_prio_opt;
    } else {
        agg_prio = mode_fwd ? PI_RX_PRIO_FORWARD_ONLY : PI_RX_PRIO_PI_3APLUS;
    }

    if (!agg_host) {
        agg_host = elect_flag ? mcast_group : "127.0.0.1";
    }
    if ((mode_rx || mode_fwd) && !ifname) {
        ifname = "wlan0mon";
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    int raw_fd = -1;
    int fwd_fd = -1;
    int agg_fd = -1;
    int udp_out_fd = -1;
    int hb_rx_fd = -1;
    int hb_tx_fd = -1;
    bool div1_joined = false;

    if (ifname) {
        raw_fd = open_raw_monitor_sock(ifname);
        if (raw_fd < 0) return 1;
    }

    if (mode_fwd || (elect_flag && raw_fd >= 0)) {
        fwd_fd = open_udp_tx_sock(agg_host, agg_port);
        if (fwd_fd < 0) {
            fprintf(stderr, "pi-rx: forward UDP connect failed (%s:%d)\n", agg_host, agg_port);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
    }

    if (mode_fwd) {
        fprintf(stderr, "pi-rx: forwarder node=%u if=%s ch=%u -> %s:%d (DIV1, elect=%d)\n",
                (unsigned)node_id, ifname, (unsigned)channel, agg_host, agg_port,
                elect_flag ? 1 : 0);
    } else if (mode_agg) {
        bool join_initial = !elect_flag && is_multicast_ipv4(listen_ip);
        const char *mcast_for_div1 = elect_flag ? mcast_group : (join_initial ? listen_ip : NULL);
        agg_fd = open_udp_listen_sock(listen_ip, listen_port, mcast_for_div1, join_initial);
        if (agg_fd < 0) {
            fprintf(stderr, "pi-rx: aggregator UDP bind failed (%s:%d)\n", listen_ip, listen_port);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
        div1_joined = join_initial;
        fprintf(stderr, "pi-rx: aggregator listening on %s:%d (local_if=%s node=%u elect=%d prio=%u)\n",
                listen_ip, listen_port, ifname ? ifname : "none", (unsigned)node_id,
                elect_flag ? 1 : 0, (unsigned)agg_prio);
    }

    if (!mode_fwd && strcmp(output_mode, "udp") == 0) {
        udp_out_fd = open_udp_tx_sock(udp_host, udp_port);
        if (udp_out_fd < 0) {
            fprintf(stderr, "pi-rx: output UDP sink connect failed (%s:%d)\n", udp_host, udp_port);
            if (agg_fd >= 0) close(agg_fd);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
    }

    if (elect_flag) {
        hb_rx_fd = open_udp_listen_sock("0.0.0.0", hb_port, mcast_group, true);
        hb_tx_fd = open_udp_tx_sock(mcast_group, hb_port);
        if (hb_rx_fd < 0 || hb_tx_fd < 0) {
            fprintf(stderr, "pi-rx: DIV_HB multicast setup failed (%s:%d)\n", mcast_group, hb_port);
            if (hb_rx_fd >= 0) close(hb_rx_fd);
            if (hb_tx_fd >= 0) close(hb_tx_fd);
            if (udp_out_fd >= 0) close(udp_out_fd);
            if (agg_fd >= 0) close(agg_fd);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
        pi_rx_elect_init(&g_elect_state, node_id, agg_prio, rf_tx_cap, non_preemptive, monotonic_ms());
        fprintf(stderr, "pi-rx: VRRP+warm-VICE election active on %s:%d (sticky=%d rf_tx_cap=%d)\n",
                mcast_group, hb_port, non_preemptive ? 1 : 0, rf_tx_cap ? 1 : 0);
        print_elect_state(&g_elect_state);
    }

    pi_rx_init(&g_rx_state, group_id, stream_id, group_id != 0U);
    if (leader_fb) {
        fprintf(stderr, "pi-rx: --leader-fb requested (TX stub on stock brcmfmac monitor mode; no ACK sent)\n");
    }
    if (latest_only) {
        fprintf(stderr, "pi-rx: --latest-only enabled (drop-old frame pacing for 720p60 MJPEG)\n");
    }

    uint8_t pkt[2304];
    uint8_t espnow_buf[PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t div_wire[sizeof(pi_rx_div_hdr_t) + PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t hb_wire[sizeof(pi_rx_div_hb_t)];
    uint32_t pending_frame_id = 0U;
    uint32_t dropped_stale_out = 0U;
    uint32_t fwd_pkts = 0U;
    int8_t   last_local_rssi = 0;

    while (!g_stop) {
        struct pollfd pfds[3];
        nfds_t nfds = 0U;
        int raw_pidx = -1;
        int agg_pidx = -1;
        int hb_pidx  = -1;

        if (raw_fd >= 0) {
            raw_pidx = (int)nfds;
            pfds[nfds].fd = raw_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }
        if (agg_fd >= 0) {
            agg_pidx = (int)nfds;
            pfds[nfds].fd = agg_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }
        if (hb_rx_fd >= 0) {
            hb_pidx = (int)nfds;
            pfds[nfds].fd = hb_rx_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            nfds++;
        }

        int poll_ms = elect_flag ? 25 : 500;
        int pr = poll(pfds, nfds, poll_ms);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }

        uint32_t now_ms = monotonic_ms();

        /* 1. Process incoming DIV_HB election heartbeats first */
        if (hb_pidx >= 0 && (pfds[hb_pidx].revents & POLLIN)) {
            ssize_t n = recv(hb_rx_fd, pkt, sizeof(pkt), 0);
            if (n > 0) {
                pi_rx_div_hb_t hb;
                if (pi_rx_div_hb_decode(pkt, (size_t)n, &hb) &&
                    pi_rx_elect_on_hb(&g_elect_state, &hb, now_ms)) {
                    print_elect_state(&g_elect_state);
                    sync_div1_subscription(agg_fd, mcast_group, &g_elect_state, &div1_joined,
                                           &g_rx_state, group_id, stream_id);
                }
            }
        }

        /* 2. Advance VRRP + warm-VICE timers and send periodic/failover DIV_HB */
        if (elect_flag) {
            uint32_t tot_c = g_rx_state.chunks_ok + g_rx_state.chunks_lost;
            uint16_t loss_x10 = (tot_c > 0U)
                ? (uint16_t)(((uint64_t)g_rx_state.chunks_lost * 1000ULL) / tot_c) : 0U;
            pi_rx_elect_set_local_rf(&g_elect_state, last_local_rssi, loss_x10);

            pi_rx_elect_role_t before_role = g_elect_state.role;
            pi_rx_div_hb_t tx_hb;
            if (pi_rx_elect_tick(&g_elect_state, now_ms, &tx_hb)) {
                size_t hlen = pi_rx_div_hb_encode(hb_wire, sizeof(hb_wire), &tx_hb);
                if (hlen > 0U) {
                    (void)send(hb_tx_fd, hb_wire, hlen, MSG_NOSIGNAL);
                }
                if (g_elect_state.role != before_role) {
                    print_elect_state(&g_elect_state);
                    sync_div1_subscription(agg_fd, mcast_group, &g_elect_state, &div1_joined,
                                           &g_rx_state, group_id, stream_id);
                }
            }
        }

        if (pr == 0) {
            continue;
        }

        /* 3. Local monitor capture */
        if (raw_pidx >= 0 && (pfds[raw_pidx].revents & POLLIN)) {
            ssize_t n = recv(raw_fd, pkt, sizeof(pkt), 0);
            if (n > 0) {
                uint8_t src_mac[6] = {0};
                int8_t rssi = 0;
                size_t plen = 0U;
                if (pi_rx_extract_espnow_payload(pkt, (size_t)n, src_mac, &rssi,
                                                 espnow_buf, sizeof(espnow_buf), &plen)) {
                    if (rssi != 0) last_local_rssi = rssi;
                    if (fwd_fd >= 0) {
                        size_t dlen = pi_rx_div_encode(div_wire, sizeof(div_wire),
                                                       node_id, channel, rssi, src_mac,
                                                       now_ms, espnow_buf, plen);
                        if (dlen > 0U && send(fwd_fd, div_wire, dlen, MSG_NOSIGNAL) > 0) {
                            fwd_pkts++;
                            if (mode_fwd && log_every > 0U && (fwd_pkts % (log_every * 16U)) == 0U) {
                                fprintf(stderr, "PI_RX_FWD node=%u pkts=%u last_rssi=%ddBm\n",
                                        (unsigned)node_id, fwd_pkts, (int)rssi);
                            }
                        }
                    }
                    if (!mode_fwd && (!elect_flag || pi_rx_elect_should_subscribe_div1(&g_elect_state))) {
                        bool emit = !elect_flag || pi_rx_elect_should_emit_output(&g_elect_state);
                        handle_payload_for_agg(&g_rx_state, node_id, rssi, src_mac,
                                               espnow_buf, plen, output_mode, udp_out_fd,
                                               emit, latest_only, log_every,
                                               &pending_frame_id, &dropped_stale_out);
                    }
                }
            }
        }

        /* 4. Remote DIV1 UDP chunk arrival (active for static agg, MASTER, or warm VICE) */
        if (agg_pidx >= 0 && (pfds[agg_pidx].revents & POLLIN)) {
            ssize_t n = recv(agg_fd, pkt, sizeof(pkt), 0);
            if (n > 0) {
                pi_rx_div_hdr_t dh;
                const uint8_t *pl = NULL;
                size_t plen = 0U;
                if (pi_rx_div_decode(pkt, (size_t)n, &dh, &pl, &plen)) {
                    /* Avoid self-loop duplicate when local monitor already fed node_id directly */
                    if (raw_fd >= 0 && dh.rx_node_id == node_id) {
                        continue;
                    }
                    if (!elect_flag || pi_rx_elect_should_subscribe_div1(&g_elect_state)) {
                        bool emit = !elect_flag || pi_rx_elect_should_emit_output(&g_elect_state);
                        handle_payload_for_agg(&g_rx_state, dh.rx_node_id, dh.rssi_dbm, dh.src_mac,
                                               pl, plen, output_mode, udp_out_fd,
                                               emit, latest_only, log_every,
                                               &pending_frame_id, &dropped_stale_out);
                    }
                }
            }
        }
    }

    /* Graceful MASTER step-down handoff on SIGINT/SIGTERM */
    if (elect_flag && hb_tx_fd >= 0) {
        pi_rx_div_hb_t ho;
        if (pi_rx_elect_build_handoff(&g_elect_state, &ho)) {
            size_t hlen = pi_rx_div_hb_encode(hb_wire, sizeof(hb_wire), &ho);
            if (hlen > 0U) {
                (void)send(hb_tx_fd, hb_wire, hlen, MSG_NOSIGNAL);
            }
            fprintf(stderr, "pi-rx: sent graceful DIV_HB HANDOFF (epoch=%u vice=%u)\n",
                    ho.epoch, (unsigned)ho.vice_id);
        }
    }

    if (!mode_fwd) {
        pi_rx_flush(&g_rx_state);
        print_diversity_stats(&g_rx_state, pending_frame_id, 0U, dropped_stale_out);
    }

    if (hb_rx_fd >= 0) close(hb_rx_fd);
    if (hb_tx_fd >= 0) close(hb_tx_fd);
    if (udp_out_fd >= 0) close(udp_out_fd);
    if (agg_fd >= 0) close(agg_fd);
    if (fwd_fd >= 0) close(fwd_fd);
    if (raw_fd >= 0) close(raw_fd);
    return 0;
}
