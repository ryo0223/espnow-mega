// SPDX-License-Identifier: Apache-2.0
#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
#include "pi_rx_core.h"
#include "pi_rx_elect.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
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

#define PI_RX_UDP_MTU_DEFAULT   60000U
#define PI_RX_UDP_MTU_MIN       512U
#define PI_RX_UDP_MTU_MAX       65507U
#define PI_RX_MCAST_RETRY_MS    500U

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

static uint32_t generate_instance_id(uint8_t node_id) {
    uint32_t tok = 0U;
    int fd = open("/dev/urandom", O_RDONLY);
    if (fd >= 0) {
        ssize_t n = read(fd, &tok, sizeof(tok));
        close(fd);
        if (n == (ssize_t)sizeof(tok) && tok != 0U) {
            return tok;
        }
    }
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint32_t x = (uint32_t)getpid() ^ (uint32_t)ts.tv_nsec ^
                 ((uint32_t)ts.tv_sec * 0x9E3779B9U) ^ ((uint32_t)node_id * 0x85EBCA6BU);
    x ^= x >> 16;
    x *= 0x7FEB352DU;
    x ^= x >> 15;
    x *= 0x846CA68BU;
    x ^= x >> 16;
    return (x == 0U) ? 1U : x;
}

static bool parse_u32_range(const char *s, uint32_t min_v, uint32_t max_v, uint32_t *out) {
    if (!s || s[0] == '\0' || s[0] == '-' || s[0] == '+') return false;
    errno = 0;
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0') return false;
    if (v < (unsigned long)min_v || v > (unsigned long)max_v) return false;
    *out = (uint32_t)v;
    return true;
}

static bool is_valid_ipv4(const char *ip) {
    if (!ip) return false;
    struct in_addr addr;
    return inet_pton(AF_INET, ip, &addr) == 1;
}

static bool is_multicast_ipv4(const char *ip) {
    if (!ip) return false;
    struct in_addr addr;
    if (inet_pton(AF_INET, ip, &addr) != 1) return false;
    return (ntohl(addr.s_addr) & 0xF0000000U) == 0xE0000000U;
}

static bool parse_if_addr(const char *if_ip, struct in_addr *out) {
    if (!if_ip || strcmp(if_ip, "0.0.0.0") == 0) {
        out->s_addr = htonl(INADDR_ANY);
        return true;
    }
    return inet_pton(AF_INET, if_ip, out) == 1;
}

static bool set_udp_mcast_membership(int fd, const char *mcast_ip,
                                     const char *mcast_if, bool join) {
    if (fd < 0 || !is_multicast_ipv4(mcast_ip)) return false;
    struct ip_mreq mreq;
    memset(&mreq, 0, sizeof(mreq));
    if (inet_pton(AF_INET, mcast_ip, &mreq.imr_multiaddr) != 1) return false;
    if (!parse_if_addr(mcast_if, &mreq.imr_interface)) return false;
    int opt = join ? IP_ADD_MEMBERSHIP : IP_DROP_MEMBERSHIP;
    if (setsockopt(fd, IPPROTO_IP, opt, &mreq, sizeof(mreq)) < 0) {
        if (!join && errno == EADDRNOTAVAIL) {
            return true; /* Already not a member */
        }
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

static int open_udp_tx_sock(const char *host, int port, const char *mcast_if) {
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
        if (mcast_if && strcmp(mcast_if, "0.0.0.0") != 0) {
            struct in_addr ifa;
            if (!parse_if_addr(mcast_if, &ifa) ||
                setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &ifa, sizeof(ifa)) < 0) {
                perror("setsockopt(IP_MULTICAST_IF)");
                close(fd);
                return -1;
            }
        }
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
                                const char *mcast_group, const char *mcast_if,
                                bool is_mcast_listener, bool join_now) {
    if (port <= 0) return -1;
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket(AF_INET)");
        return -1;
    }
    int reuse = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    /* Only share ports via SO_REUSEPORT for multicast listeners, never unicast static hubs */
#ifdef SO_REUSEPORT
    if (is_mcast_listener) {
        (void)setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &reuse, sizeof(reuse));
    }
#endif
#ifdef IP_MULTICAST_ALL
    if (is_mcast_listener) {
        int mc_all = 0;
        (void)setsockopt(fd, IPPROTO_IP, IP_MULTICAST_ALL, &mc_all, sizeof(mc_all));
    }
#endif
    int rcvbuf = 2 * 1024 * 1024;
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (is_mcast_listener || !bind_ip || strcmp(bind_ip, "0.0.0.0") == 0 || is_multicast_ipv4(bind_ip)) {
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
        if (!set_udp_mcast_membership(fd, mcast_group, mcast_if, true)) {
            close(fd);
            return -1;
        }
    }
    return fd;
}

static bool handle_poll_error(int fd, short revents, const char *label, bool fatal_on_err) {
    if ((revents & (POLLERR | POLLHUP | POLLNVAL)) == 0) {
        return false;
    }
    int so_err = 0;
    socklen_t slen = sizeof(so_err);
    if ((revents & POLLNVAL) == 0) {
        (void)getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen);
    }
    fprintf(stderr, "pi-rx: WARN poll event 0x%x on %s (so_err=%d)\n",
            (unsigned)revents, label, so_err);
    if ((revents & POLLNVAL) != 0 || (fatal_on_err && (revents & (POLLERR | POLLHUP)) != 0)) {
        return true; /* Caller should exit loop cleanly rather than busy-spinning */
    }
    return false;
}

static bool send_udp_frame(int fd, const uint8_t *buf, size_t flen,
                           uint32_t udp_mtu, uint32_t *err_cnt) {
    if (fd < 0 || !buf || flen == 0U) return false;
    size_t chunk_cap = (size_t)udp_mtu;
    if (chunk_cap < PI_RX_UDP_MTU_MIN) chunk_cap = PI_RX_UDP_MTU_MIN;
    if (chunk_cap > PI_RX_UDP_MTU_MAX) chunk_cap = PI_RX_UDP_MTU_MAX;

    size_t off = 0U;
    while (off < flen) {
        size_t n = flen - off;
        if (n > chunk_cap) n = chunk_cap;
        ssize_t w = send(fd, buf + off, n, MSG_NOSIGNAL);
        if (w < 0 || (size_t)w != n) {
            if (err_cnt) {
                (*err_cnt)++;
                if (*err_cnt <= 5U || (*err_cnt % 100U) == 0U) {
                    fprintf(stderr, "pi-rx: WARN UDP output send failed (len=%u slice=%u err=%d total_err=%u)\n",
                            (unsigned)flen, (unsigned)n, errno, *err_cnt);
                }
            }
            return false;
        }
        off += n;
    }
    return true;
}

static void print_elect_state(const pi_rx_elect_state_t *es) {
    fprintf(stderr,
            "PI_RX_ELECT node=%u inst=0x%08x role=%s epoch=%u prio=%u master=%u vice=%u rf_leader=%u sub=%d emit=%d (prom=%u dem=%u sb=%u ho=%u stale_hb=%u dup_id=%u dup_peer=%u)\n",
            (unsigned)es->node_id,
            es->instance_id,
            pi_rx_elect_role_name(es->role),
            es->epoch,
            (unsigned)es->agg_prio,
            (unsigned)es->master_id,
            (unsigned)es->vice_id,
            (unsigned)es->rf_leader_id,
            pi_rx_elect_should_subscribe_div1(es) ? 1 : 0,
            pi_rx_elect_should_emit_output(es) ? 1 : 0,
            es->promotions, es->demotions, es->split_brain_resolved,
            es->handoffs, es->stale_hb_dropped, es->dup_node_id_detected,
            es->dup_peer_detected);
}

static void print_diversity_stats(const pi_rx_state_t *st, uint32_t frame_id,
                                  size_t flen, uint32_t out_err) {
    fprintf(stderr,
            "PI_RX_AGG frame=%u len=%u ok=%u drop=%u div_saved=%u fec=%u c_ok=%u c_lost=%u dup=%u late=%u run=%u stale=%u resync=%u mal=%u filt=%u out_err=%u\n",
            frame_id, (unsigned)flen, st->frames_ok, st->frames_drop,
            st->frames_diversity_saved, st->fec_recovered, st->chunks_ok,
            st->chunks_lost, st->chunks_dup, st->late_packets,
            (unsigned)st->max_loss_run, st->frames_stale_dropped,
            st->stream_resyncs, st->malformed_packets, st->filtered_out, out_err);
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
                                   const char *output_mode, int udp_out_fd, uint32_t udp_mtu,
                                   bool emit_output, uint32_t log_every,
                                   uint32_t *last_out_frame_id, uint32_t *out_err_cnt) {
    /* Intercept BCST beacons first so filtered beacons never fall through to FVI2 */
    if (plen >= sizeof(pi_rx_beacon_t)) {
        uint32_t magic = 0U;
        memcpy(&magic, payload, sizeof(magic));
        if (magic == PI_RX_BCAST_BEACON_MAGIC) {
            uint8_t prev_bw = st->bw;
            pi_rx_beacon_t bcn;
            if (pi_rx_feed_beacon(st, src_mac, payload, plen, &bcn)) {
                if (bcn.bw != PI_RX_BW_HT20 && prev_bw == PI_RX_BW_HT20) {
                    fprintf(stderr, "pi-rx: WARN TX beacon advertises bw=%u (HT40); BCM43430/2 stock RX is HT20-only\n",
                            (unsigned)bcn.bw);
                }
            }
            return;
        }
    }

    const pi_rx_frame_slot_t *done = NULL;
    if (pi_rx_feed_fvi2_from_node(st, rx_node_id, rssi_dbm, src_mac, payload, plen, &done) && done) {
        size_t flen = (done->frame_len <= PI_RX_MAX_FRAME_BYTES)
            ? (size_t)done->frame_len : PI_RX_MAX_FRAME_BYTES;
        if (emit_output) {
            if (pi_rx_accept_output_frame(st, done->frame_id)) {
                *last_out_frame_id = done->frame_id;
                if (strcmp(output_mode, "stdout") == 0) {
                    errno = 0;
                    if (fwrite(done->buf, 1U, flen, stdout) != flen || fflush(stdout) != 0) {
                        (*out_err_cnt)++;
                        if (errno == EPIPE) {
                            fprintf(stderr, "pi-rx: stdout pipe closed (EPIPE); initiating clean shutdown\n");
                            g_stop = 1;
                        }
                    }
                } else if (udp_out_fd >= 0) {
                    (void)send_udp_frame(udp_out_fd, done->buf, flen, udp_mtu, out_err_cnt);
                }
            }
        }
        if (log_every > 0U && (st->frames_ok % log_every) == 0U) {
            print_diversity_stats(st, done->frame_id, flen, *out_err_cnt);
        }
    }
}

static void sync_div1_subscription(int agg_fd, const char *mcast_group, const char *mcast_if,
                                   const pi_rx_elect_state_t *es, bool *div1_joined,
                                   uint32_t *last_sync_try_ms, uint32_t now_ms,
                                   pi_rx_state_t *rx_st, uint16_t group_id, uint16_t stream_id) {
    if (agg_fd < 0 || !is_multicast_ipv4(mcast_group)) return;
    bool want = pi_rx_elect_should_subscribe_div1(es);
    if (want == *div1_joined) return;

    *last_sync_try_ms = now_ms;
    bool filter_en = (group_id != 0U || stream_id != 0U);
    if (want) {
        if (set_udp_mcast_membership(agg_fd, mcast_group, mcast_if, true)) {
            *div1_joined = true;
            pi_rx_init(rx_st, group_id, stream_id, filter_en);
        }
    } else {
        if (set_udp_mcast_membership(agg_fd, mcast_group, mcast_if, false)) {
            *div1_joined = false;
            pi_rx_flush(rx_st);
        }
    }
}

static void print_usage(const char *argv0) {
    fprintf(stderr,
            "Usage: %s [options]\n"
            "  --mode <rx|forward|agg|elect>  rx=standalone, forward=DIV1 sender, agg=static hub, elect=VRRP+warm-VICE hub\n"
            "  --elect                        Enable DIV_HB multicast election (valid with agg/elect/forward; not rx)\n"
            "  -i <ifname>                    Monitor interface (default wlan0mon in rx/forward; optional in agg/elect)\n"
            "  --node-id <0..7>               Local RX node ID (required in forward/elect; default 0 in rx/agg)\n"
            "  --agg-prio <0..255>            Aggregator priority (default 100 in agg/elect, 0 in forward; no auto-detect;\n"
            "                                 recommended: 0=fwd-only, 50=Zero2W, 100=3A+, 150=Radxa, 200=X390)\n"
            "  --rf-tx-cap                    Mark node TX-capable for RF feedback leader election\n"
            "  --preemptive                   Allow higher-priority node to preempt active MASTER (default: sticky)\n"
            "  --mcast-group <ip>             LAN IPv4 multicast group for DIV_HB & DIV1 (default %s)\n"
            "  --mcast-if <ip>                Local LAN IPv4 address for multicast TX/RX interface selection (default 0.0.0.0)\n"
            "  --hb-port <1..65535>           DIV_HB multicast UDP port (default %d)\n"
            "  --channel <1..13>              Channel tag for forwarded DIV1 packets (default 13)\n"
            "  -g <0..65535>                  Broadcast group ID filter (0=any, default 1)\n"
            "  -s <0..65535>                  Broadcast stream ID filter (0=any, default 1)\n"
            "  --agg-host <ip>                DIV1 target IP for forward/elect (default 127.0.0.1, or --mcast-group if --elect)\n"
            "  --agg-port <1..65535>          DIV1 target UDP port (default %d)\n"
            "  --listen-ip <ip>               Bind IP for unicast static agg (use --mcast-if for multicast/elect)\n"
            "  --listen-port <1..65535>       DIV1 listen UDP port (default %d)\n"
            "  -o <stdout|udp|none>           Decoded MJPEG output sink (default stdout)\n"
            "  --udp-host <ip>                Output MJPEG UDP host (default 127.0.0.1)\n"
            "  --udp-port <1..65535>          Output MJPEG UDP port (default 5600)\n"
            "  --udp-mtu <512..65507>         Max UDP output datagram slice size (default %u)\n"
            "  --latest-only                  Monotonic drop-old frame gate (active by default)\n"
            "  --log-every <N>                Print PI_RX_AGG + per-RX stats every N frames (default 30)\n"
            "  --leader-fb                    Log leader-feedback stub notice\n",
            argv0, PI_RX_MCAST_GROUP_DEF, PI_RX_HB_DEFAULT_PORT,
            PI_RX_DIV_DEFAULT_PORT, PI_RX_DIV_DEFAULT_PORT,
            (unsigned)PI_RX_UDP_MTU_DEFAULT);
}

/* Keep large ~550 KB state off the thread stack */
static pi_rx_state_t           g_rx_state;
static pi_rx_elect_state_t     g_elect_state;
static pi_rx_rf_loss_tracker_t g_rf_loss;

int main(int argc, char **argv) {
    const char *mode = "rx"; /* rx | forward | agg | elect */
    const char *ifname = NULL;
    uint32_t node_id_u32 = 0U;
    bool node_id_explicit = false;
    uint32_t agg_prio_u32 = 0U;
    bool agg_prio_explicit = false;
    bool rf_tx_cap = false;
    bool non_preemptive = true;
    bool elect_flag = false;
    const char *mcast_group = PI_RX_MCAST_GROUP_DEF;
    bool mcast_group_explicit = false;
    const char *mcast_if = "0.0.0.0";
    bool mcast_if_explicit = false;
    uint32_t hb_port = PI_RX_HB_DEFAULT_PORT;
    uint32_t channel_u32 = 13U;
    uint32_t group_id_u32 = 1U;
    uint32_t stream_id_u32 = 1U;
    const char *output_mode = "stdout"; /* stdout | udp | none */
    bool output_mode_explicit = false;
    const char *udp_host = "127.0.0.1";
    uint32_t udp_port = 5600U;
    uint32_t udp_mtu = PI_RX_UDP_MTU_DEFAULT;
    const char *agg_host = NULL;
    bool agg_host_explicit = false;
    uint32_t agg_port = PI_RX_DIV_DEFAULT_PORT;
    bool agg_port_explicit = false;
    const char *listen_ip = "0.0.0.0";
    bool listen_ip_explicit = false;
    uint32_t listen_port = PI_RX_DIV_DEFAULT_PORT;
    bool listen_port_explicit = false;
    bool leader_fb = false;
    bool latest_only = false;
    uint32_t log_every = 30U;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode = argv[++i];
        } else if (strcmp(argv[i], "--elect") == 0) {
            elect_flag = true;
        } else if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
            ifname = argv[++i];
        } else if (strcmp(argv[i], "--node-id") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 0U, PI_RX_MAX_NODES - 1U, &node_id_u32)) {
                fprintf(stderr, "pi-rx: --node-id must be an integer 0..%u\n", (unsigned)(PI_RX_MAX_NODES - 1U));
                return 1;
            }
            node_id_explicit = true;
        } else if (strcmp(argv[i], "--agg-prio") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 0U, 255U, &agg_prio_u32)) {
                fprintf(stderr, "pi-rx: --agg-prio must be an integer 0..255\n");
                return 1;
            }
            agg_prio_explicit = true;
        } else if (strcmp(argv[i], "--rf-tx-cap") == 0) {
            rf_tx_cap = true;
        } else if (strcmp(argv[i], "--preemptive") == 0) {
            non_preemptive = false;
        } else if (strcmp(argv[i], "--mcast-group") == 0 && i + 1 < argc) {
            mcast_group = argv[++i];
            mcast_group_explicit = true;
        } else if (strcmp(argv[i], "--mcast-if") == 0 && i + 1 < argc) {
            mcast_if = argv[++i];
            mcast_if_explicit = true;
        } else if (strcmp(argv[i], "--hb-port") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 1U, 65535U, &hb_port)) {
                fprintf(stderr, "pi-rx: --hb-port must be 1..65535\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--channel") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 1U, 13U, &channel_u32)) {
                fprintf(stderr, "pi-rx: --channel must be 1..13\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-g") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 0U, 65535U, &group_id_u32)) {
                fprintf(stderr, "pi-rx: -g must be 0..65535\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-s") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 0U, 65535U, &stream_id_u32)) {
                fprintf(stderr, "pi-rx: -s must be 0..65535\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            output_mode = argv[++i];
            output_mode_explicit = true;
        } else if (strcmp(argv[i], "--udp-host") == 0 && i + 1 < argc) {
            udp_host = argv[++i];
        } else if (strcmp(argv[i], "--udp-port") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 1U, 65535U, &udp_port)) {
                fprintf(stderr, "pi-rx: --udp-port must be 1..65535\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--udp-mtu") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], PI_RX_UDP_MTU_MIN, PI_RX_UDP_MTU_MAX, &udp_mtu)) {
                fprintf(stderr, "pi-rx: --udp-mtu must be %u..%u\n",
                        (unsigned)PI_RX_UDP_MTU_MIN, (unsigned)PI_RX_UDP_MTU_MAX);
                return 1;
            }
        } else if (strcmp(argv[i], "--agg-host") == 0 && i + 1 < argc) {
            agg_host = argv[++i];
            agg_host_explicit = true;
        } else if (strcmp(argv[i], "--agg-port") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 1U, 65535U, &agg_port)) {
                fprintf(stderr, "pi-rx: --agg-port must be 1..65535\n");
                return 1;
            }
            agg_port_explicit = true;
        } else if (strcmp(argv[i], "--listen-ip") == 0 && i + 1 < argc) {
            listen_ip = argv[++i];
            listen_ip_explicit = true;
        } else if (strcmp(argv[i], "--listen-port") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 1U, 65535U, &listen_port)) {
                fprintf(stderr, "pi-rx: --listen-port must be 1..65535\n");
                return 1;
            }
            listen_port_explicit = true;
        } else if (strcmp(argv[i], "--leader-fb") == 0) {
            leader_fb = true;
        } else if (strcmp(argv[i], "--latest-only") == 0) {
            latest_only = true;
        } else if (strcmp(argv[i], "--log-every") == 0 && i + 1 < argc) {
            if (!parse_u32_range(argv[++i], 0U, 1000000U, &log_every)) {
                fprintf(stderr, "pi-rx: --log-every must be 0..1000000\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "pi-rx: unknown or incomplete option '%s'\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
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

    /* Validate output mode unconditionally (catch typos even in forward mode) */
    if (strcmp(output_mode, "stdout") != 0 &&
        strcmp(output_mode, "udp") != 0 &&
        strcmp(output_mode, "none") != 0) {
        fprintf(stderr, "pi-rx: unknown output mode '-o %s' (expected stdout|udp|none)\n", output_mode);
        return 1;
    }
    if (mode_fwd && output_mode_explicit && strcmp(output_mode, "none") != 0) {
        fprintf(stderr, "pi-rx: -o %s is not valid in --mode forward (forwarder does not emit decoded frames)\n",
                output_mode);
        return 1;
    }

    /* Enforce election eligibility <-> DIV1 listener coupling */
    if (mode_rx && elect_flag) {
        fprintf(stderr, "pi-rx: --elect is not valid with --mode rx (no DIV1 listener); use --mode elect -i <ifname> or --mode forward --elect\n");
        return 1;
    }
    if (mode_fwd && agg_prio_explicit && agg_prio_u32 > 0U) {
        fprintf(stderr, "pi-rx: --mode forward has no DIV1 listener; --agg-prio must be 0\n");
        return 1;
    }
    if ((mode_fwd || elect_flag) && !node_id_explicit) {
        fprintf(stderr, "pi-rx: --node-id <0..%u> is required in forward/elect modes to avoid duplicate node IDs\n",
                (unsigned)(PI_RX_MAX_NODES - 1U));
        return 1;
    }

    /* Validate multicast group and interface IP */
    if ((elect_flag || mcast_group_explicit) && !is_multicast_ipv4(mcast_group)) {
        fprintf(stderr, "pi-rx: --mcast-group '%s' must be a valid IPv4 multicast address (224.0.0.0/4)\n",
                mcast_group);
        return 1;
    }
    if (mcast_if_explicit && (!is_valid_ipv4(mcast_if) || is_multicast_ipv4(mcast_if))) {
        fprintf(stderr, "pi-rx: --mcast-if '%s' must be a local unicast IPv4 address (or 0.0.0.0)\n",
                mcast_if);
        return 1;
    }

    /* Validate & align election data-plane target and multicast bind settings */
    if (elect_flag && mode_agg) {
        if (listen_ip_explicit &&
            strcmp(listen_ip, "0.0.0.0") != 0 &&
            strcmp(listen_ip, mcast_group) != 0) {
            fprintf(stderr, "pi-rx: --listen-ip '%s' breaks multicast DIV1 reception in elect mode; use --mcast-if <lan_ip> to select NIC\n",
                    listen_ip);
            return 1;
        }
        if (agg_host_explicit && strcmp(agg_host, mcast_group) != 0) {
            fprintf(stderr, "pi-rx: --agg-host '%s' diverges from --mcast-group '%s' in elect mode\n",
                    agg_host, mcast_group);
            return 1;
        }
        if (agg_port_explicit && listen_port_explicit && agg_port != listen_port) {
            fprintf(stderr, "pi-rx: --agg-port %u diverges from --listen-port %u in elect mode\n",
                    agg_port, listen_port);
            return 1;
        }
        if (listen_port_explicit && !agg_port_explicit) {
            agg_port = listen_port;
        } else if (agg_port_explicit && !listen_port_explicit) {
            listen_port = agg_port;
        }
    } else if (!elect_flag && mode_agg && mcast_group_explicit) {
        if (listen_ip_explicit &&
            strcmp(listen_ip, "0.0.0.0") != 0 &&
            strcmp(listen_ip, mcast_group) != 0) {
            fprintf(stderr, "pi-rx: --listen-ip '%s' conflicts with multicast --mcast-group '%s' (use --mcast-if <lan_ip>)\n",
                    listen_ip, mcast_group);
            return 1;
        }
    }

    uint8_t  node_id   = (uint8_t)node_id_u32;
    uint8_t  channel   = (uint8_t)channel_u32;
    uint16_t group_id  = (uint16_t)group_id_u32;
    uint16_t stream_id = (uint16_t)stream_id_u32;
    bool     filter_en = (group_id != 0U || stream_id != 0U);
    uint8_t  agg_prio  = agg_prio_explicit
        ? (uint8_t)agg_prio_u32
        : (mode_fwd ? PI_RX_PRIO_FORWARD_ONLY : PI_RX_PRIO_PI_3APLUS);

    if (!agg_host) {
        agg_host = (elect_flag || mcast_group_explicit) ? mcast_group : "127.0.0.1";
    }
    if ((mode_rx || mode_fwd) && !ifname) {
        ifname = "wlan0mon";
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    int raw_fd = -1;
    int fwd_fd = -1;
    int agg_fd = -1;
    int udp_out_fd = -1;
    int hb_rx_fd = -1;
    int hb_tx_fd = -1;
    bool div1_joined = false;
    uint32_t last_mcast_try_ms = 0U;

    if (ifname) {
        raw_fd = open_raw_monitor_sock(ifname);
        if (raw_fd < 0) return 1;
    }

    if (mode_fwd || (elect_flag && raw_fd >= 0)) {
        fwd_fd = open_udp_tx_sock(agg_host, (int)agg_port, mcast_if);
        if (fwd_fd < 0) {
            fprintf(stderr, "pi-rx: forward UDP connect failed (%s:%u)\n", agg_host, agg_port);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
    }

    if (mode_fwd) {
        fprintf(stderr, "pi-rx: forwarder node=%u if=%s ch=%u -> %s:%u (DIV1, elect=%d mcast_if=%s)\n",
                (unsigned)node_id, ifname, (unsigned)channel, agg_host, agg_port,
                elect_flag ? 1 : 0, mcast_if);
    } else if (mode_agg) {
        bool static_mcast = !elect_flag && (mcast_group_explicit || is_multicast_ipv4(listen_ip));
        bool agg_is_mcast = elect_flag || static_mcast;
        const char *mcast_for_div1 = elect_flag ? mcast_group
            : (mcast_group_explicit ? mcast_group : (is_multicast_ipv4(listen_ip) ? listen_ip : NULL));
        agg_fd = open_udp_listen_sock(listen_ip, (int)listen_port,
                                      mcast_for_div1, mcast_if,
                                      agg_is_mcast, static_mcast);
        if (agg_fd < 0) {
            fprintf(stderr, "pi-rx: aggregator UDP bind failed (%s:%u)\n", listen_ip, listen_port);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
        div1_joined = static_mcast;
        fprintf(stderr, "pi-rx: aggregator listening on %s:%u (mcast=%s if=%s local_if=%s node=%u elect=%d prio=%u)\n",
                agg_is_mcast ? "0.0.0.0" : listen_ip, listen_port,
                mcast_for_div1 ? mcast_for_div1 : "none", mcast_if,
                ifname ? ifname : "none", (unsigned)node_id,
                elect_flag ? 1 : 0, (unsigned)agg_prio);
    }

    if (!mode_fwd && strcmp(output_mode, "udp") == 0) {
        udp_out_fd = open_udp_tx_sock(udp_host, (int)udp_port, mcast_if);
        if (udp_out_fd < 0) {
            fprintf(stderr, "pi-rx: output UDP sink connect failed (%s:%u)\n", udp_host, udp_port);
            if (agg_fd >= 0) close(agg_fd);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
    }

    uint32_t start_ms = monotonic_ms();
    if (elect_flag) {
        hb_rx_fd = open_udp_listen_sock("0.0.0.0", (int)hb_port, mcast_group, mcast_if, true, true);
        hb_tx_fd = open_udp_tx_sock(mcast_group, (int)hb_port, mcast_if);
        if (hb_rx_fd < 0 || hb_tx_fd < 0) {
            fprintf(stderr, "pi-rx: DIV_HB multicast setup failed (%s:%u if=%s)\n",
                    mcast_group, hb_port, mcast_if);
            if (hb_rx_fd >= 0) close(hb_rx_fd);
            if (hb_tx_fd >= 0) close(hb_tx_fd);
            if (udp_out_fd >= 0) close(udp_out_fd);
            if (agg_fd >= 0) close(agg_fd);
            if (fwd_fd >= 0) close(fwd_fd);
            if (raw_fd >= 0) close(raw_fd);
            return 1;
        }
        pi_rx_elect_init(&g_elect_state, node_id, agg_prio, rf_tx_cap, non_preemptive, start_ms);
        pi_rx_elect_set_instance_id(&g_elect_state, generate_instance_id(node_id));
        fprintf(stderr, "pi-rx: VRRP+warm-VICE election active on %s:%u (if=%s inst=0x%08x sticky=%d rf_tx_cap=%d)\n",
                mcast_group, hb_port, mcast_if, g_elect_state.instance_id,
                non_preemptive ? 1 : 0, rf_tx_cap ? 1 : 0);
        print_elect_state(&g_elect_state);
    }

    pi_rx_init(&g_rx_state, group_id, stream_id, filter_en);
    pi_rx_rf_loss_init(&g_rf_loss);
    if (leader_fb) {
        fprintf(stderr, "pi-rx: --leader-fb requested (TX stub on stock brcmfmac monitor mode; no ACK sent)\n");
    }
    if (latest_only) {
        fprintf(stderr, "pi-rx: --latest-only enabled (monotonic drop-old frame gate active)\n");
    }

    uint8_t pkt[2304];
    uint8_t espnow_buf[PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t div_wire[sizeof(pi_rx_div_hdr_t) + PI_RX_ESPNOW_MAX_PAYLOAD];
    uint8_t hb_wire[sizeof(pi_rx_div_hb_t)];
    uint32_t last_out_frame_id = 0U;
    uint32_t out_err_cnt = 0U;
    uint32_t hb_send_err = 0U;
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

        int poll_ms = elect_flag ? 10 : 500;
        int pr = poll(pfds, nfds, poll_ms);
        if (pr < 0) {
            if (errno == EINTR) continue;
            perror("poll");
            break;
        }

        uint32_t now_ms = monotonic_ms();

        /* 0. Handle socket error/hangup events so poll() never busy-loops */
        if (pr > 0) {
            if (raw_pidx >= 0 && handle_poll_error(raw_fd, pfds[raw_pidx].revents, "raw_fd", true)) {
                break;
            }
            if (agg_pidx >= 0 && handle_poll_error(agg_fd, pfds[agg_pidx].revents, "agg_fd", false)) {
                break;
            }
            if (hb_pidx >= 0 && handle_poll_error(hb_rx_fd, pfds[hb_pidx].revents, "hb_rx_fd", false)) {
                break;
            }
        }

        /* 1. Process incoming DIV_HB election heartbeats first */
        if (hb_pidx >= 0 && (pfds[hb_pidx].revents & POLLIN)) {
            ssize_t n = recv(hb_rx_fd, pkt, sizeof(pkt), 0);
            if (n > 0) {
                pi_rx_div_hb_t hb;
                if (pi_rx_div_hb_decode(pkt, (size_t)n, &hb)) {
                    uint32_t prev_dup = g_elect_state.dup_node_id_detected;
                    uint32_t prev_peer_dup = g_elect_state.dup_peer_detected;
                    bool changed = pi_rx_elect_on_hb(&g_elect_state, &hb, now_ms);
                    if (g_elect_state.dup_node_id_detected > prev_dup &&
                        (prev_dup == 0U || (g_elect_state.dup_node_id_detected % 20U) == 0U)) {
                        fprintf(stderr,
                                "pi-rx: WARN duplicate node_id=%u detected on LAN (local_inst=0x%08x peer_inst=0x%08x peer_role=%u count=%u)\n",
                                (unsigned)node_id, g_elect_state.instance_id,
                                hb.instance_id, (unsigned)hb.role,
                                g_elect_state.dup_node_id_detected);
                    }
                    if (g_elect_state.dup_peer_detected > prev_peer_dup &&
                        (prev_peer_dup == 0U || (g_elect_state.dup_peer_detected % 20U) == 0U)) {
                        fprintf(stderr,
                                "pi-rx: WARN peer node_id=%u instance oscillation detected (new_inst=0x%08x count=%u)\n",
                                (unsigned)hb.node_id, hb.instance_id,
                                g_elect_state.dup_peer_detected);
                    }
                    if (changed) {
                        print_elect_state(&g_elect_state);
                        sync_div1_subscription(agg_fd, mcast_group, mcast_if, &g_elect_state,
                                               &div1_joined, &last_mcast_try_ms, now_ms,
                                               &g_rx_state, group_id, stream_id);
                    }
                }
            }
        }

        /* 2. Advance VRRP + warm-VICE timers, retry failed mcast joins, and emit DIV_HB */
        if (elect_flag) {
            uint16_t loss_x10 = 0U;
            if (raw_fd >= 0) {
                loss_x10 = pi_rx_rf_loss_get_x10(&g_rf_loss);
            } else {
                uint32_t tot_c = g_rx_state.chunks_ok + g_rx_state.chunks_lost;
                loss_x10 = (tot_c > 0U)
                    ? (uint16_t)(((uint64_t)g_rx_state.chunks_lost * 1000ULL) / tot_c) : 0U;
            }
            pi_rx_elect_set_local_rf(&g_elect_state, last_local_rssi, loss_x10);

            pi_rx_elect_role_t before_role = g_elect_state.role;
            pi_rx_div_hb_t tx_hb;
            if (pi_rx_elect_tick(&g_elect_state, now_ms, &tx_hb)) {
                size_t hlen = pi_rx_div_hb_encode(hb_wire, sizeof(hb_wire), &tx_hb);
                if (hlen > 0U) {
                    ssize_t w = send(hb_tx_fd, hb_wire, hlen, MSG_NOSIGNAL);
                    if (w < 0 || (size_t)w != hlen) {
                        hb_send_err++;
                        if (hb_send_err <= 5U || (hb_send_err % 50U) == 0U) {
                            fprintf(stderr, "pi-rx: WARN DIV_HB send failed (err=%d count=%u)\n",
                                    errno, hb_send_err);
                        }
                    }
                }
                if (g_elect_state.role != before_role) {
                    print_elect_state(&g_elect_state);
                    sync_div1_subscription(agg_fd, mcast_group, mcast_if, &g_elect_state,
                                           &div1_joined, &last_mcast_try_ms, now_ms,
                                           &g_rx_state, group_id, stream_id);
                }
            }
            if (agg_fd >= 0 &&
                pi_rx_elect_should_subscribe_div1(&g_elect_state) != div1_joined &&
                (uint32_t)(now_ms - last_mcast_try_ms) >= PI_RX_MCAST_RETRY_MS) {
                sync_div1_subscription(agg_fd, mcast_group, mcast_if, &g_elect_state,
                                       &div1_joined, &last_mcast_try_ms, now_ms,
                                       &g_rx_state, group_id, stream_id);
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
                    pi_rx_rf_loss_observe(&g_rf_loss, espnow_buf, plen, group_id, filter_en);
                    if (fwd_fd >= 0) {
                        size_t dlen = pi_rx_div_encode(div_wire, sizeof(div_wire),
                                                       node_id, channel, rssi, src_mac,
                                                       now_ms, espnow_buf, plen);
                        if (dlen > 0U && send(fwd_fd, div_wire, dlen, MSG_NOSIGNAL) > 0) {
                            fwd_pkts++;
                            if (mode_fwd && log_every > 0U && (fwd_pkts % (log_every * 16U)) == 0U) {
                                fprintf(stderr, "PI_RX_FWD node=%u pkts=%u last_rssi=%ddBm rf_loss=%u.%u%%\n",
                                        (unsigned)node_id, fwd_pkts, (int)rssi,
                                        (unsigned)(pi_rx_rf_loss_get_x10(&g_rf_loss) / 10U),
                                        (unsigned)(pi_rx_rf_loss_get_x10(&g_rf_loss) % 10U));
                            }
                        }
                    }
                    if (!mode_fwd && (!elect_flag || pi_rx_elect_should_subscribe_div1(&g_elect_state))) {
                        bool emit = !elect_flag || pi_rx_elect_should_emit_output(&g_elect_state);
                        handle_payload_for_agg(&g_rx_state, node_id, rssi, src_mac,
                                               espnow_buf, plen, output_mode, udp_out_fd, udp_mtu,
                                               emit, log_every, &last_out_frame_id, &out_err_cnt);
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
                                               pl, plen, output_mode, udp_out_fd, udp_mtu,
                                               emit, log_every, &last_out_frame_id, &out_err_cnt);
                    }
                }
            }
        }
    }

    /* Graceful MASTER step-down handoff on SIGINT/SIGTERM/EPIPE */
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
        print_diversity_stats(&g_rx_state, last_out_frame_id, 0U, out_err_cnt);
    }

    if (hb_rx_fd >= 0) close(hb_rx_fd);
    if (hb_tx_fd >= 0) close(hb_tx_fd);
    if (udp_out_fd >= 0) close(udp_out_fd);
    if (agg_fd >= 0) close(agg_fd);
    if (fwd_fd >= 0) close(fwd_fd);
    if (raw_fd >= 0) close(raw_fd);
    return 0;
}
