# espnow-mega Wire Protocol & Link Adaptation Specification (v2)

This document defines the wire formats, intra-frame Forward Error Correction (FEC), adaptive MCS / bandwidth control, adaptive TX pacing, remote configuration, wireless OTA, MoQ-Now Lite broadcast object transport, and latency telemetry used by `espnow-mega` across `esp32-p2p-bench`, `espnow-live-video`, `examples/still-photo-test`, `espnow-mega-unified`, and host tooling.

All multi-byte integer fields are **little-endian** and packed without padding (`__attribute__((packed))`).

## 1. Transport Layer & Linux/Pi Interoperability

- **ESP32-to-ESP32 Transport**: ESP-NOW v2.0 over 802.11 Vendor-Specific Action Frames (OUI `18:FE:34`, type `0x04`), supporting up to `1470` bytes per frame (`ESP_NOW_MAX_DATA_LEN_V2`). Falls back to ESP-NOW v1.0 (`250` bytes) when a peer advertises `espnow_ver == 1`.
- **Linux / Raspberry Pi Reception Scope**: Linux receivers can decode `espnow-mega` wire frames by capturing 802.11 Vendor-Specific Action Frames on the negotiated primary channel (via monitor-mode `AF_PACKET` as in `src/espnow.c`, or via `nl80211` `REGISTER_FRAME` as in RPINOW). Note that RPINOW operates over `nl80211` P2P action frames without PHY rate forcing; Linux/Pi integration is strictly for **wire-protocol reception and decoding**, not for speeding up RPINOW's TX path.
- **Regulatory Baseline**: All default TX power ceilings stay within standard TELEC / FCC limits (`wifi_country_t` `JP` `1..13` with explicit `max_tx_power = 20 dBm`, plus `esp_wifi_set_max_tx_power(78)` = `19.5 dBm` on both TX and RX so 802.11 MAC ACKs are never power-clamped), external u.FL antenna switching (`CONFIG_XIAO_C6_RF_SWITCH`) defaults to disabled (`n`), and peer MAC addresses default to the locally-administered placeholder `02:00:00:00:00:01`.

## 2. Control Packet (`FNOW`)

Used for rendezvous handshake (`HELLO` / `HELLO_ACK` on Ch 11 at 6 Mbps 11g), periodic link feedback (`FEEDBACK` every 500 ms), and nonce-correlated Control RTT probing (`RTT_PING` / `RTT_PONG`).

- Magic: `0x464E4F57` (`"FNOW"`)
- Message types: `1 = HELLO`, `2 = HELLO_ACK`, `3 = FEEDBACK`, `4 = RTT_PING`, `5 = RTT_PONG`, `6 = CH_SWITCH` (bench); `4 = CH_SWITCH`, `5 = DIAG` (video)

### 2.1 Benchmark Control Packet (`fast_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK`, `6=CH_SWITCH` |
| 5 | 1 | `uint8` | `primary_ch` | `HELLO`: optional TX fixed channel (`0`=auto, `1..13`=JP fixed); `HELLO_ACK`: agreed primary channel (`1..13`) |
| 6 | 1 | `uint8` | `second_ch` | `wifi_second_chan_t` (`0=NONE`, `1=ABOVE`, `2=BELOW`) |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..12`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | Current/target TX power in `0.25 dBm` units (`40..78`) |
| 9 | 1 | `int8` | `measured_rssi` | RX measured RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 2 | `uint16` | `rx_mbps_x100` | RX goodput * 100 (`FEEDBACK`) |
| 14 | 2 | `uint16` | `rx_drops` | Sequence drops in last 500 ms window |
| 16 | 12 | `uint16[6]` | `ch_scores` | Airtime + BSS Load interference scores `[Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-]` (`0..10200`, lower=cleaner) |
| 28 | 8 | `struct` | `caps` | `chip_model`, `espnow_ver`, `max_mtu`, `cap_flags` (`bit0=HT40`, `bit1=11AX_HE`, `bit2=5GHZ`, `bit3=LR`, `bit4=RTT_PROBE`, `bit5=FEC`) |
| 36 | 1 | `uint8` | `max_burst_drop` | Max consecutive drop burst in window |
| 37 | 1 | `uint8` | `rec_fec_k` | Recommended FEC block data count `K` (`4..12`) |
| 38 | 2 | `uint16` | `rx_fec_recov` | Data packets recovered by FEC in last 500 ms window (`FEEDBACK`) |
| 40 | 2 | `uint16` | `rx_pkts` | Data packets delivered in this feedback interval (`FEEDBACK`; optional trailing field, `0` from legacy 40 B peers) |

### 2.2 Video Control Packet (`vid_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK`, `4=CH_SWITCH`, `5=DIAG` (test-only `vid_diag_pkt_t`) |
| 5 | 1 | `uint8` | `primary_ch` | `HELLO`: optional TX fixed channel (`0`=auto, `1..13`=JP fixed); `HELLO_ACK`: agreed primary channel (`1..13`) |
| 6 | 1 | `uint8` | `second_ch` | Secondary channel offset |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..12`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | TX power in `0.25 dBm` units |
| 9 | 1 | `int8` | `measured_rssi` | RX RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 12 | `uint16[6]` | `ch_scores` | Dual-end scores `[Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-]` |
| 24 | 2 | `uint16` | `rx_fps_x10` | Live RX FPS * 10 |
| 26 | 2 | `uint16` | `rx_fec_recovered` | FEC-recovered chunks in last 500 ms window |
| 28 | 2 | `uint16` | `rx_frames_dropped` | Incomplete frames dropped in last 500 ms window |
| 30 | 2 | `uint16` | `rx_reasm_p95_ms` | 95th percentile RX frame reassembly latency (ms) over a 2.0 s rolling window (`>= 8` frames; `0` if insufficient samples) |
| 32 | 2 | `uint16` | `rx_chunks_ok` | Data chunks received on-air in last 500 ms (for broadcast PER) |
| 34 | 2 | `uint16` | `rx_chunks_lost` | Missing data chunks detected by RX in last 500 ms |
| 36 | 1 | `uint8` | `fb_flags` | `VID_FB_FLAG_RECORDING` (`bit0`: RX flash recording active) |

### 2.2.0 Automatic Channel Selection (Promiscuous Airtime + 802.11e/k BSS Load IE)

When `CONFIG_FIXED_CHANNEL == 0`, both `esp32-p2p-bench` and `espnow-live-video` measure real channel occupancy on ESP32-S3 (802.11n) and ESP32-C6 (802.11ax) before exchanging `HELLO.ch_scores[6]`:

- **Measurement budget**: **`2` interleaved passes** × **`6` JP HT40 candidates** (`[Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-]`, zero Ch 12/13 band-edge penalty) × `120 ms` promiscuous dwell = **`1,440 ms` per node** (`240 ms/ch`, passes separated by `~720 ms` to catch bursty CCA congestion and multiple `102.4 ms` beacon intervals). Promiscuous mode is disabled cleanly before Rendezvous Ch 11.
- **Virtual-carrier-sense airtime (`chan_airtime_on_frame`)**: For each valid MGMT/CTRL/DATA frame (`rx_state == 0`), computes PPDU air time (`sig_len` + PHY rate) plus bounded 802.11 MAC `Duration/ID` NAV (`<= 6000 µs`, bit15=0), merged via an interval-union watermark (`busy_until_us`) so overlapping TXOP/ACK frames are never double-counted.
- **802.11e/k BSS Load IE fusion**: Parses Element ID `11` (`len=5`, `channel_utilization 0..255`) from Beacons/Probe Responses, weighted by AP RSSI (`100%` at `>= -70 dBm`, linear taper to `0%` at `<= -85 dBm`) to capture hidden-node / non-Wi-Fi CCA load.
- **Score encoding (`HELLO.ch_scores[6]`)**: `score = max(promisc_busy_pm, bss_load_pm) * 10 + min(200, rssi_tiebreak)` (`0..10200`, 100 pts per 1% busy, RSSI capped at 200 pts strictly as a clean-channel tie-breaker), blended across the 2 passes via `chan_airtime_combine_passes()`.

### 2.2.1 Manual Fixed Channel (`CONFIG_FIXED_CHANNEL`) & Deterministic HT40 Secondary

Both `esp32-p2p-bench` and `espnow-live-video` configure Wi-Fi country code `JP` (`schan=1, nchan=13, WIFI_COUNTRY_POLICY_MANUAL`) at startup and expose `CONFIG_FIXED_CHANNEL` (`0..13`, default `0` = auto scan):

- **Rendezvous preserved**: Both nodes always meet on Rendezvous Ch 11 (`HELLO` / `HELLO_ACK`) so mixed fixed/auto peers still discover each other. Nodes with `CONFIG_FIXED_CHANNEL > 0` skip the active channel scan.
- **Precedence (`chan_select_resolve`)**: (1) RX `CONFIG_FIXED_CHANNEL` (`1..13`) takes precedence as negotiation authority (if TX also requested a different fixed channel, RX wins and both sides log a mismatch warning rather than deadlocking); (2) if RX is `0` (auto) and TX `HELLO.primary_ch` is `1..13`, RX honors TX's fixed channel; (3) if both are `0`, joint scan scores (`tx_scores + rx_scores`) select from `[Ch1+, Ch6+, Ch6-, Ch11-, Ch12-, Ch13-]`. Legacy TX firmware sends `HELLO.primary_ch = 0` (backward-compatible).
- **Deterministic HT40 secondary channel**: When `use_ht40 == true`, `Ch 1..7` always use `WIFI_SECOND_CHAN_ABOVE` (`+4`, secondary `5..11`) and `Ch 8..13` always use `WIFI_SECOND_CHAN_BELOW` (`-4`, secondary `4..9`), keeping all 40 MHz channels strictly inside JP `1..13`. When `use_ht40 == false` (HT20), secondary is `WIFI_SECOND_CHAN_NONE`.

### 2.3 Benchmark Non-Draining Isolated Control RTT Probe (`fast_rtt_pkt_t`)

Sent out-of-band by `esp32-p2p-bench` TX every `100 ms` (`10 Hz`, gated on `inflight < high_wm`, `16` bytes, `~56 µs` at 6 Mbps = `~0.06%` airtime) when `CONFIG_BENCH_RTT_PROBE=y` (default) and the peer advertises `FAST_CAP_RTT_PROBE` (`1 << 4`) in `HELLO_ACK.caps.cap_flags`. Control RTT (`RTT_PING` -> `RTT_PONG`) is correlated 1:1 by `nonce` without relying on `esp_now_send_cb` arrival order.

- **Zero-drain callback isolation**: `RTT_PING` is transmitted to the dedicated broadcast peer (`FF:FF:FF:FF:FF:FF`) while data packets are transmitted unicast to `peer_mac`. `tx_send_cb(mac_addr, status)` distinguishes probe completions directly via `mac_addr == FF:FF:FF:FF:FF:FF`, so TX never drains `inflight` to `0` (preserving full 30–32 Mbps near-range throughput) and delayed or missing probe callbacks can never leak `inflight` or contaminate `data_ok`/`data_fail`/OLLA/goodput/watchdog.
- **Legacy RX graceful degradation**: Peers that do not advertise `FAST_CAP_RTT_PROBE` (legacy v1 RX) disable RTT probing and pass `ctrl_rtt_ref_us = 0` so PER/SNR-based fast-down and slow-up continue normally. As a defense-in-depth fallback, if data is flowing for `>= 2.0 s` with zero valid RTT samples, TX disables RTT gating and logs a warning.

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `4=RTT_PING` (TX -> RX), `5=RTT_PONG` (RX -> TX) |
| 5 | 3 | `uint8[3]` | `reserved` | `0` |
| 8 | 4 | `uint32` | `nonce` | Non-zero monotonic probe nonce echoed verbatim by RX |
| 12 | 4 | `uint32` | `tx_ts_us` | Low 32 bits of TX `esp_timer_get_time()` |

## 3. Benchmark Data Packet (`FDAT`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x46444154` (`"FDAT"`) |
| 4 | 4 | `uint32` | `seq` | Monotonic packet sequence number |
| 8 | 4 | `uint32` | `tx_ts_us` | Low 32 bits of TX `esp_timer_get_time()` |
| 12 | `<= 1458` | `uint8[]` | `payload` | Benchmark payload |

## 4. Video Chunk Packet (`FVI2`) with Intra-Frame FEC

Header size: **24 bytes** (`VID_CHUNK_PAYLOAD_MAX = 1470 - 24 = 1446` bytes).

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x46564932` (`"FVI2"`, v2 24B header; legacy v1 was `"FVID"` 16B) |
| 4 | 4 | `uint32` | `frame_id` | Monotonic video frame counter |
| 8 | 4 | `uint32` | `frame_len` | Total JPEG frame size in bytes |
| 12 | 4 | `uint32` | `tx_ts_ms` | TX capture timestamp in ms (for relative transport latency / jitter) |
| 16 | 2 | `uint16` | `chunk_idx` | Data chunk `0..total_chunks-1`, or `(block_id << 2) | parity_idx` |
| 18 | 2 | `uint16` | `total_chunks` | Total data chunks in this frame |
| 20 | 1 | `uint8` | `fec_k` | Data packets per FEC block (`4..12`, default `8`, `0` = FEC off; RX enforces `<= 16`) |
| 21 | 1 | `uint8` | `fec_m` | Parity packets per FEC block (`0..4`) |
| 22 | 1 | `uint8` | `flags` | `bit0`: `VID_FLAG_PARITY`, `bit1`: `VID_FLAG_PARITY_P1` (legacy `RS(K,2)`), `bit2`: `VID_FLAG_RS4` (Cauchy `RS(K,M)`, `pidx = chunk_idx & 0x3`) |
| 23 | 1 | `uint8` | `reserved` | Low 8-bit broadcast group tag (`BCAST group_id & 0xFF`; `0` = legacy/untagged) in open-loop multi-RX mode, else `0` |

### 4.1 Systematic GF(2^8) Cauchy RS(K, M) Block FEC (`M <= 4`, Interleave `D = 2`)

`fec_rs2.h` / `fec_rs2.c` implements both legacy `RS(K, 2)` (`FEC_RS2_MAX_M = 2`) and general systematic Cauchy `RS(K, M)` over `GF(2^8)` (`0x11D`) up to **`FEC_RS_MAX_K = 16`, `FEC_RS_MAX_M = 4`** (`VID_FLAG_RS4`, `pidx = chunk_idx & 0x3`), with inter-block interleaving depth **`D = 2`** (recovering up to `2*M` consecutive burst drops; adaptive `fec_adapt` scales between `RS(12, 1) D=1` / bypass and `RS(8, 4) D=2`). All vector XOR and `GF(2^8)` multiply-accumulate inner loops dispatch through `mega_vec` (`esp32s3_pie` 128-bit SIMD assembly on ESP32-S3 unless `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C=y`; portable 4-bit nibble-LUT `c_opt` on ESP32-C6 and host), preserving bit-exact wire compatibility.

For legacy `RS(K, 2)` (`VID_FLAG_RS4 = 0`), each video frame's `total_chunks` data chunks are partitioned into contiguous blocks of at most `K` chunks (`K` configurable `4..12`; RX supports up to `FEC_RS2_MAX_K = 16`). For a block containing $k \le K$ data packets $D_0, \dots, D_{k-1}$ (zero-padded to `VID_CHUNK_PAYLOAD_MAX` for parity calculation):

- **Parity 0 (`P0`, XOR)**:
  $$P_0 = \bigoplus_{i=0}^{k-1} D_i$$
- **Parity 1 (`P1`, GF(2^8) Vandermonde, primitive polynomial $x^8 + x^4 + x^3 + x^2 + 1 = \text{0x11D}$, generator $\alpha = 2$)**:
  $$P_1 = \bigoplus_{i=0}^{k-1} \alpha^i \cdot D_i$$

For parity packets, `chunk_idx` encodes `(block_id << 2) | parity_idx` and `flags` has `VID_FLAG_PARITY` set (`0x01`), plus `VID_FLAG_PARITY_P1` (`0x02`) for `P1`. Enabling `M=2` adds ~20% (`K=10`) to ~25% (`K=8`) parity airtime overhead.

**Recovery guarantees per block**:
- **1 missing data packet** $D_a$: recovered with `P0` alone ($D_a = P_0 \oplus \bigoplus_{i \neq a} D_i$), or with `P1` alone ($D_a = \alpha^{-a} \cdot (P_1 \oplus \bigoplus_{i \neq a} \alpha^i D_i)$).
- **2 missing data packets** $D_a, D_b$ ($a < b$): solved directly from the $2 \times 2$ Vandermonde system using both `P0` and `P1`:
  $$S_0 = P_0 \oplus \bigoplus_{i \notin \{a,b\}} D_i = D_a \oplus D_b$$
  $$S_1 = P_1 \oplus \bigoplus_{i \notin \{a,b\}} \alpha^i D_i = \alpha^a D_a \oplus \alpha^b D_b$$
  $$D_b = (\alpha^a \oplus \alpha^b)^{-1} \cdot (S_1 \oplus \alpha^a S_0), \quad D_a = S_0 \oplus D_b$$

## 5. USB-Serial/JTAG Video Bridge Header (`vid_usb_hdr_t`) & Host Latency Metric

Header size: **24 bytes** sent from the ESP32-C6 RX bridge to `viewer.py` (which serves MJPEG HTTP on `--http-host` default `127.0.0.1`, `--http-port` default `8080`).

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `sync` | `0xEDFE55AB` (wire bytes `AB 55 FE ED`, v2 24B header; `viewer.py` also accepts legacy v1 `0xEDFE55AA` / `AA 55 FE ED` 16B) |
| 4 | 4 | `uint32` | `frame_id` | Video frame counter |
| 8 | 4 | `uint32` | `frame_len` | JPEG byte length |
| 12 | 1 | `int8` | `rssi` | Last packet RSSI (dBm) |
| 13 | 1 | `uint8` | `channel` | Active Wi-Fi channel |
| 14 | 2 | `uint16` | `fps_x10` | RX FPS * 10 |
| 16 | 4 | `uint32` | `tx_ts_ms` | TX capture timestamp (ms) |
| 20 | 2 | `uint16` | `fec_recovered` | Chunks recovered by FEC for this frame |
| 22 | 2 | `uint16` | `rx_reasm_ms` | RX first-chunk to complete-frame time (ms) |

**Host Relative Transport Latency (`transport_rel_ms`)**: Because TX (`tx_ts_ms`) and the host (`time.monotonic() * 1000`) use unsynchronized clocks, `raw_delta = host_ms - tx_ts_ms` equals `clock_offset + end_to_end_transport_ms` (which already includes wireless air time, RX reassembly, and USB transfer). `viewer.py` tracks `min_raw_delta_ms` as the minimum-transit baseline and reports `transport_rel_ms = raw_delta - min_raw_delta_ms` separately from `rx_reasm_ms` (never adding `rx_reasm_ms` on top, which would double-count reassembly time).

## 6. Adaptive MCS & HT20/HT40 Control

### 6.1 Rate Ladder (13-Rung LGI-First, `RATE_CTRL_LADDER_LEN = 13`)

| Rung | Name | Mode | PHY Rate | Air Time (`pkt_us`) | TX Watermark (`hi/lo`) | Queue-Aware RTT Ref (`hi*pkt_us + 2000`) | Min SNR (dB) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 0 | `HT20 MCS0L` | HT20 | MCS0 LGI (6.5M) | 2300 | 4 / 2 | 11200 µs | 0 |
| 1 | `HT20 MCS1L` | HT20 | MCS1 LGI (13.0M) | 1350 | 8 / 4 | 12800 µs | 8 |
| 2 | `HT20 MCS2L` | HT20 | MCS2 LGI (19.5M) | 1050 | 8 / 4 | 10400 µs | 12 |
| 3 | `HT20 MCS3L` | HT20 | MCS3 LGI (26.0M) | 850 | 16 / 8 | 15600 µs | 16 |
| 4 | `HT20 MCS4L` | HT20 | MCS4 LGI (39.0M) | 700 | 16 / 8 | 13200 µs | 20 |
| 5 | `HT20 MCS5L` | HT20 | MCS5 LGI (52.0M) | 600 | 16 / 8 | 11600 µs | 24 |
| 6 | `HT20 MCS6L` | HT20 | MCS6 LGI (58.5M) | 550 | 16 / 8 | 10800 µs | 26 |
| 7 | `HT20 MCS7L` | HT20 | MCS7 LGI (65.0M) | 510 | 16 / 8 | 10160 µs | 28 |
| 8 | `HT40 MCS4L` | HT40 | MCS4 LGI (81.0M) | 460 | 20 / 12 | 11200 µs | 29 |
| 9 | `HT40 MCS5L` | HT40 | MCS5 LGI (108.0M) | 410 | 20 / 12 | 10200 µs | 33 |
| 10 | `HT40 MCS6L` | HT40 | MCS6 LGI (121.5M) | 380 | 20 / 12 | 9600 µs | 38 |
| 11 | `HT40 MCS7L` | HT40 | MCS7 LGI (135.0M) | 350 | 20 / 12 | 9000 µs | 42 |
| 12 | `HT40 MCS7S` | HT40 | MCS7 SGI (150.0M) | 320 | 20 / 12 | 8400 µs | 46 |

### 6.2 Fast-Down / Slow-Up Hysteresis Policy

Evaluated every **500 ms** epoch using a rolling time window for latency percentiles (**3.0 s** / up to `30` samples at `10 Hz` in `esp32-p2p-bench`, requiring `n >= 20` valid samples before RTT gating acts; **2.0 s** / `>= 8` frames in `espnow-live-video`). Initial handshake rate selection starts immediately at `HT40 MCS7S` (`>= 50 dB`) or `HT40 MCS5` (`44..49 dB`) at near-range, while mid-range links (`HELLO SNR < 44 dB`) cap startup at `HT20 MCS2` (`QPSK 3/4`, `19.5 Mbps`) to prevent multi-epoch startup collapse and re-handshake loops, and TX/RX link watchdogs allow **4.0 s** (`8` epochs) so transient rate step-downs never trigger premature re-handshakes:

- **Goodput-regression probe guard (Minstrel-HT, `esp32-p2p-bench`)**: Because 802.11 MAC HW retries can mask 70–80% per-attempt FER as `PER = 0%` while halving actual throughput (e.g., `MCS2 10.5 Mbps -> MCS3 5.5 Mbps`), `rate_ctrl_step` compares probe-epoch `goodput_mbps` against `pre_probe_mbps`. If probe goodput drops below `90%` of pre-probe goodput (even at `PER = 0%`), it immediately reverts 1 rung and applies exponential probe cooldown (`8 -> 16 -> 32` epochs = `4 -> 8 -> 16 s`). On non-saturated video links (`espnow-live-video`), `vid_adapt_rate_ctrl_goodput_mbps()` passes `goodput_mbps` to `rate_ctrl_step_ex()` only when congestion/loss occurs (`stale_drops > 0 || per_pct >= 2.0f`) and passes `0.0f` when clean so constant-bitrate 720p30 traffic (~5 Mbps) does not trigger false down-probes.
- **Fast-Down (PER-driven)**: Step down immediately (1 rung, or 2 rungs on severe loss) if:
  - Epoch data PER `>= 15%` (1-rung drop; `>= 35%` drops 2 rungs only from high 64-QAM rungs `prev >= 5` so `MCS2` never skips `MCS1` to land on `MCS0`), OR
  - **Corroborated Control RTT bloat** (`esp32-p2p-bench`, when RTT gating is active and `n >= 20`): `PER >= 10%` **AND** rolling 2.0 s `ctrl_rtt_p95_us > 5 * ctrl_rtt_ref_us` (queue-aware ref = `high_wm * pkt_us + 2000 µs`), OR
  - **Corroborated RX reassembly bloat** (`espnow-live-video`): `PER >= 10%` **AND** rolling 2.0 s `rx_reasm_p95_ms > 0.75 * CONFIG_VIDEO_FRAME_DEADLINE_MS`, OR
  - Effective SNR (`base_snr + olla_offset`) drops below the current rung's `min_snr_db`.
  - Resets `clean_epochs = 0` and sets a holdoff window (`2` epochs) before any step-up.
- **Slow-Up (Hysteresis — Never RTT-Gated)**: Step up by at most **1 rung** when:
  - At least `4` consecutive clean epochs (`2.0 s`) have elapsed with data PER `< 2%`, AND
  - Effective SNR exceeds `next_rung.min_snr_db + 3 dB` (hysteresis margin).
  - Control RTT (`ctrl_rtt_p95_us`) and video `rx_reasm_p95_ms` are **never** required to pass for `SLOW_UP`, because stepping up to a faster MCS directly shrinks per-packet air time and TX AC_BE FIFO queue latency (preventing low-MCS deadlocks such as `HT20 MCS0`).
- **HT40 <-> HT20 Switching & Video HT40 Alignment**:
  - Initial `agreed_bw` is always derived directly from `rate_ctrl_rung_is_ht40(agreed_rung)` so `agreed_bw` and `agreed_rung` never disagree.
  - **Probe-failure fast revert & exponential backoff**: If the single epoch immediately following `SLOW_UP` / `BW_UP` fails (`PER >= 15%`, corroborated `rtt_bloat`, or `snr_below`), TX reverts **only 1 rung** back to the known-good rung (never `-2` overshoot to `MCS0`), restores pre-probe OLLA (`olla_cdb`, clamped to `-10 dB` floor) so the failed probe does not poison the healthy rung, and applies per-rung exponential probe cooldown (`8 -> 16 -> 32` epochs = `4s -> 8s -> 16s`; cleared as soon as the target rung survives its first probe epoch). Mid-stream rung changes call `esp_now_set_peer_rate_config()` directly without `esp_now_mod_peer()`.
  - **Initial HT40 session** (`agreed_bw == WIFI_BW_HT40`, initial SNR `>= 35 dB`): because an 802.11n HT40 RX listens on both its primary 20 MHz channel and the combined 40 MHz channel, TX keeps its interface at `WIFI_BW_HT40` and switches per-peer `phymode` (`HT40 <-> HT20`) via `esp_now_set_peer_rate_config()` without mid-stream radio reconfiguration glitches, stepping down (`BW_HT20_DOWN`) on genuine loss and back up (`BW_HT40_UP`) once clean.
  - **Video HT40 promotion (`espnow-live-video`):** Video TX sets `allow_ht40 = true` and C6 Video RX configures `WIFI_BW_HT40` with `chan_select_ht40_secondary(s_agreed_ch, true)` on channel hop so links starting at HT20 (initial SNR `< 32 dB`) can promote cleanly to HT40 via `RATE_ACT_BW_UP` without RX bandwidth mismatch.
  - **Initial HT20 session (`esp32-p2p-bench`)** (`agreed_bw == WIFI_BW_HT20`, initial SNR `< 44 dB` (starting at `HT20 MCS0..MCS2`), e.g. 5 m ceramic-antenna links at `24–30 dB` HELLO SNR): both TX and RX configure narrow 20 MHz bandwidth (+3 dB RX noise-floor margin and adjacent-channel interference rejection). TX caps `max_rung = 7` (`RATE_CTRL_MAX_HT20_RUNG`, `HT20 MCS7L`) and `BW_HT40_UP` is intentionally unreachable for the lifetime of that session (promoting to HT40 requires a re-handshake).

## 7. Video Adaptive TX Pacing, Stale-Frame Drop & Dynamic Quality

- **Adaptive TX Pacing (`vid_pacing_compute_us`, `CONFIG_VIDEO_TX_PACING_ADAPTIVE=y` default)**:
  - **Clean high-rung link (`rung >= 7`, `PER < 2%`)**: `pace_us = 0 µs` (watermark-driven pipelining, preserving near-range throughput without artificial cap).
  - **Mild / moderate loss (`rung >= 7`, `PER 2%–8%` / `>= 8%`)**: `pace_us = 200 µs` / `350 µs` using token-bucket advancement (`next_pace_us += pace_us`).
  - **Lower rungs (`rung 0..5`)** or when adaptive pacing is disabled: uses the rate ladder's `pkt_us` (`550..2300 µs` for rungs `0..5`, `480 / 420 µs` for rungs `6 / 7`).
- **Immediate Stale-Frame Drop**: If sending a frame exceeds `CONFIG_VIDEO_FRAME_DEADLINE_MS` (default `120 ms`), TX re-checks the deadline before pacing, immediately after pacing sleep, during watermark wait, and right before `esp_now_send()`, aborting both data and parity loops cleanly and grabbing the latest camera frame (`CAMERA_GRAB_LATEST`).
- **Dynamic Resolution & Quality Tiers (`vid_adapt.c`, evaluated every 500 ms epoch)**:
  - **Tier 2 (`FHD 1920x1080`)**: Q `16..24`
  - **Tier 1 (`HD 1280x720`)**: Q `14..26`
  - **Tier 0 (`VGA 640x480`)**: Q `12..28`
  - **Congested condition**: `PER >= 8.0%` OR `stale_drops >= 2` OR `(rx_fps_x10 > 0 && rx_fps_x10 < 80)` (`< 8.0 FPS`) OR `tx_rung <= 3`.
  - **Clean condition**: `PER < 2.5%` AND `stale_drops == 0` AND `rx_fps_x10 >= 140` (`>= 14.0 FPS`) AND `tx_rung >= 6`.
  - **Adaptation order**: Q-factor adjusts first (`+3` per congested epoch up to `q_max`; `-2` after `3` clean epochs down to `q_min`). Resolution downgrades by 1 tier only when Q is saturated at `q_max` and `bad_epochs >= 3` (resetting Q to `18`). Resolution upgrades by 1 tier only when Q is at `q_min`, `clean_epochs >= 6`, and `tx_rung >= 7` (HT40, resetting Q to `20`).

### 7.1 Video TX Camera Init, OV3660 Tuning & Test Diagnostics

- **Boot-safe camera init (`espnow-live-video` TX):** `rt_cfg_console`, `idle_sleep`, and `ota_service` start on Ch 11 before `esp_camera_init()`, and `ota_mgr_confirm_boot_health()` runs only after camera initialization succeeds. Failures retry `primary` (`20 MHz`, NVS/default `res`/`q`/`fb`) -> `720p@20MHz fb=2` -> `VGA@10MHz fb=1`, then attempt `ota_mgr_rollback_now()` or stay in Ch 11 safe recovery mode.
- **OV3660 framerate & AE (`tune_ov3660_framerate`, `XCLK=20 MHz`, `60 MHz SYSCLK`):**
  - `720p` (`VID_TIER_HD`): centered `1600×900` crop + ISP `1.25×` scale -> `1280×720` (`HTS=1880`, `min VTS=960`, up to ~`33.2 FPS`).
  - `1080p` (`VID_TIER_FHD`): full `1920×1080` (`HTS=2172`, `min VTS=1322`, up to ~`20.9 FPS`).
  - `VGA` (`VID_TIER_VGA`): `2×2` binned `640×480` (`HTS=2300`, `min VTS=783`, up to ~`33.3 FPS`).
  - `target_fps` (`5..60`, or `0`=`auto` tier max) adjusts `VTS = clamp(round(sysclk / (HTS * fps)), min_vts, 16380)` and clamps 50/60 Hz max exposure (`0x3A02`/`0x3A14`) to `VTS - 4` with night-mode disabled (`set_aec2(0)`).
- **OV3660 colour & noise tuning (`tune_ov3660_color`):** Enables AWB (`wb_mode=3` Office), `saturation=4`, `contrast=1`, `sharpness=0`, `denoise=5`, `bpc`/`wpc`/`raw_gma`/`lenc`, applies direct SDE chroma boost (`0x5001 |= 0x80`, `0x5580 |= 0x06`, `0x5588 &= ~0x40`, `SATU=0x58`, `SATV=0x48`), and writes `0x3A18/0x3A19 = 0x0080` (`8.0×`) directly to work around `esp32-camera`'s `ov3660.c` `set_gainceiling()` enum-value bug (`GAINCEILING_8X=2` → `0.125×`).
- **Optional test-only diagnostics (default `n`):** `CONFIG_VIDEO_TX_TIMING_DIAG` emits `vid_diag_pkt_t` (`VID_MSG_DIAG = 5`, `24 B`, `cap_avg/max_x10`, `tx_avg/max_x10`, `frames_epoch`, `stale_epoch`, `avg_frame_bytes`, `rung`, `fec_m`) every 500 ms; `CONFIG_VIDEO_RX_NULL_SINK` bypasses USB JPEG output on C6 RX and prints 1 s ASCII stats (and enables `SIMD_AB` telemetry).

## 8. Remote Configuration Protocol (`RCFG` v1 / v2)

Used by `esp32-p2p-bench`, `espnow-live-video`, `examples/still-photo-test`, and `espnow-mega-unified` over 6 Mbps 11g unicast ESP-NOW. Magic: `0x52434647` (`"RCFG"`), IEEE 802.3 CRC-32 verified.

- **v1 (`version = 1`):** unauthenticated source-MAC match against the configured peer MAC (dev/bench mode when no PSK is set, or when `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=n`).
- **v2 (`version = 2`, `mega_auth`):** appends a **24-byte auth trailer** (8-byte monotonic 64-bit nonce + 16-byte truncated RFC 2104 HMAC-SHA256 tag over domain-separated `"RCFG-REQ"` / `"RCFG-ACK"`), verified in constant time against a 64-entry sliding anti-replay window. `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` configures the 256-bit PSK; when set with `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=y` (default), unauthenticated v1 frames are rejected. The same `mega_auth` trailer protects `ota_proto` control frames (`"OTA1-BEGIN"`, `"OTA1-COMMIT"`, `"OTA1-ABORT"`, `"OTA1-ACK"`).

### 8.1 Request Packet (`remote_cfg_req_t`, 20 bytes)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x52434647` (`"RCFG"`) |
| 4 | 1 | `uint8` | `version` | `1` (or `2` for `mega_auth`) |
| 5 | 1 | `uint8` | `msg_type` | `1 = REMOTE_CFG_MSG_REQ` |
| 6 | 1 | `uint8` | `op` | `1=SHOW`, `2=SET_CHAN`, `3=SET_ROLE`, `4=REBOOT`, `5=SET_SLEEP`, `6=SET_VID_RES`, `7=SET_VID_Q`, `8=SET_VID_FB`, `9=SET_VID_FPS`, `10=SET_TX_RUN`, `11=SET_APP_MODE`, `12=SLEEP_NOW` |
| 7 | 1 | `uint8` | `reserved` | `0` |
| 8 | 2 | `uint16` | `arg0` | `SET_CHAN`: `0..13`; `SET_ROLE`: `0=rx, 1=tx`; `SET_SLEEP`: `0` or `10..3600`; `SET_VID_RES`: `0=vga, 1=720p, 2=1080p, 0xFFFF=reset`; `SET_VID_Q`: `4..63` or `0/0xFFFF=reset`; `SET_VID_FB`: `1..6` or `0/0xFFFF=reset`; `SET_VID_FPS`: `0=auto, 5..60, 0xFFFF=reset`; `SET_TX_RUN`: `0=stop/pause, 1=start/resume`; `SET_APP_MODE`: `0=bench, 1=video, 2=still, 0xFFFF=reset`; `SLEEP_NOW`: `0` (use NVS `sleep` or default `15 s`) or `10..3600` (s) |
| 10 | 2 | `uint16` | `reserved2` | `0` |
| 12 | 4 | `uint32` | `seq` | Request sequence number echoed in ACK |
| 16 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over bytes `0..15` |

- `SET_APP_MODE` (op `11`) is implemented only in `espnow-mega-unified` builds (`ESPNOW_UNIFIED_BUILD`); standalone `bench` / `video` / `still` apps reply `ERR_UNSUP` (`4`). On success the responder saves the mode to NVS (`mega_cfg/app_mode`, `0=bench`, `1=video`, `2=still`, or clears the override for `0xFFFF=reset`) and sets `will_reboot=1` so the target app module boots on the next reset.
- `SLEEP_NOW` (op `12`) is supported across `bench`, `video`, and `still` (TX & RX). It resolves the wake duration via `idle_sleep_resolve_now_sec()` (explicit `arg0` `10..3600` → NVS `sleep` timeout → `IDLE_SLEEP_WAKE_PERIOD_S = 15 s`), does **not** overwrite NVS `sleep`, replies `OK` with the resolved duration in `sleep_timeout_s`, pauses TX (calling `esp_camera_deinit()` on Video TX), waits `150 ms` for ACK delivery, and enters deep sleep (`esp_now_deinit()` → `esp_wifi_stop()` → `esp_deep_sleep_start()`).

### 8.2 ACK Packet (`remote_cfg_ack_t`, 36 bytes)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x52434647` (`"RCFG"`) |
| 4 | 1 | `uint8` | `version` | `1` (or `2` for `mega_auth`) |
| 5 | 1 | `uint8` | `msg_type` | `2 = REMOTE_CFG_MSG_ACK` |
| 6 | 1 | `uint8` | `op` | Echoed `remote_cfg_op_t` |
| 7 | 1 | `uint8` | `status` | `0=OK`, `1=ERR_BAD_ARG`, `2=ERR_AUTH`, `3=ERR_NVS`, `4=ERR_UNSUP` |
| 8 | 4 | `uint32` | `seq` | Echoed request `seq` |
| 12 | 1 | `uint8` | `active_ch` | Active Wi-Fi channel (`1..13`) |
| 13 | 1 | `uint8` | `next_fixed_ch` | Next-boot fixed channel (`0=auto`, `1..13`) |
| 14 | 1 | `uint8` | `active_role` | Active role (`0=rx`, `1=tx`) |
| 15 | 1 | `uint8` | `next_role` | Next-boot role (`0=rx`, `1=tx`) |
| 16 | 6 | `uint8[6]` | `peer_mac` | Configured peer MAC on responder |
| 22 | 1 | `uint8` | `will_reboot` | `1` if responder will reboot after ACK (`SET_CHAN`, `SET_ROLE`, `REBOOT`, `SET_VID_RES`, `SET_VID_FB`, `SET_APP_MODE`) |
| 23 | 1 | `uint8` | `flags` | `bit0=CH_NVS`, `bit1=ROLE_NVS`, `bit2=PEER_SET`, `bit3=SLEEP_NVS` |
| 24 | 4 | `uint32` | `uptime_ms` | Responder uptime (ms) |
| 28 | 2 | `uint16` | `sleep_timeout_s` | Bench: idle sleep timeout (s), or resolved wake duration on `SLEEP_NOW`. Video TX: exact sleep timeout (s) on `SET_SLEEP`/`SLEEP_NOW` ACK, or target `fps` (`0=auto`, `5..60`) when `vid_cfg_packed` `bit14=1` |
| 30 | 2 | `uint16` | `vid_cfg_packed` | `0` on bench. Video TX: `bit15=valid`, `bit14=fps_in_sleep_field`, `bit13=tx_sleep_enabled`, `bit12=tx_stopped`, `[11:8]=fb(1..6)`, `[7:2]=q(4..63)`, `[1:0]=res(0..2)` |
| 32 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over bytes `0..31` |

### 8.3 Authenticated v2 Envelopes (`remote_cfg_auth_req_t` 44 B / `remote_cfg_auth_ack_t` 60 B)

When `mega_auth` is enabled (`CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` set), `version` is `2` (`REMOTE_CFG_VERSION_AUTH`) and a 24-byte trailer (`8 B` LE nonce + `16 B` truncated HMAC-SHA256) is appended:

- **Nonce construction (`rt_cfg_init_auth_from_kconfig`):** On each boot, a 32-bit `auth_epoch` counter in NVS (`mega_cfg/auth_epoch`) is incremented and placed in the upper 32 bits of `tx_nonce = ((uint64_t)epoch) << 32`. Each transmitted request increments the lower counter via `mega_auth_next_nonce()`, guaranteeing strictly monotonic nonces across reboots for the receiver's 64-entry sliding anti-replay window.
- **`remote_cfg_auth_req_t` (44 bytes):** `[0..19]` `remote_cfg_req_t` (`version = 2`) | `[20..27]` `uint64 nonce` (LE) | `[28..43]` `tag[16]` = `HMAC-SHA256(psk, "RCFG-REQ\0" || req[0..19] || nonce[0..7])[0..16]`.
- **`remote_cfg_auth_ack_t` (60 bytes):** `[0..35]` `remote_cfg_ack_t` (`version = 2`) | `[36..43]` `uint64 nonce` (echoed request nonce, LE) | `[44..59]` `tag[16]` = `HMAC-SHA256(psk, "RCFG-ACK\0" || ack[0..35] || nonce[0..7])[0..16]`.

### 8.4 RX Peer Resolution & Bonding (`last_peer`)

RX-side `remote_cfg` and OTA source validation resolves the allowed peer MAC via `remote_cfg_resolve_rx_peer_ex()` in priority order:

1. **Explicit** — `mega_cfg/peer_mac` from NVS, or a non-placeholder Kconfig `CONFIG_PEER_MAC`.
2. **Linked** — the peer MAC of the active ESP-NOW handshake.
3. **Bonded** — `mega_cfg/last_peer` from NVS, learned from a prior negotiated link or an accepted OTA `BEGIN`.

The Kconfig placeholder `02:00:00:00:00:01` is treated as unset unless it was explicitly stored in NVS; all-zero and broadcast (`FF:FF:FF:FF:FF:FF`) MACs are always rejected (`remote_cfg_peer_mac_allowed`). `last_peer` survives reboots (bonded on bench/video/still RX link negotiation and on OTA `BEGIN` acceptance), so remote config and OTA on Rendezvous Ch 11 are reachable immediately after a reboot, cross-mode switch, or post-OTA reset while RX is still unlinked. When operating-channel `remote_cfg` attempts bring no ACK, TX tries the Rendezvous channel (`remote_cfg_should_try_rendezvous`).

## 9. Wireless OTA Wire Protocol (`OTB1` Serial Framing & `OTA1` RF Packets)

Implemented in `ota_proto.h`, `ota_mgr.c`, `ota_service.c`, and `tools/ota_push.py`. All multi-byte fields are little-endian packed.

### 9.1 Host Binary Serial Framing (`OTB1`, `ota bpush`)

Entered via text console command `ota bpush <size> <chip_id> <sha256_hex> [win]` (reply: `OTA_HOST_BREADY <chunk_sz> <eff_win>`), then raw binary frames with a **16-byte header (`espnow_ota_bin_hdr_t`)**:

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x3142544F` (`"OTB1"` LE) |
| 4 | 1 | `uint8` | `op` | `1=DATA`, `2=COMMIT`, `3=ABORT` |
| 5 | 1 | `uint8` | `flags` | `0` |
| 6 | 2 | `uint16` | `payload_len` | `<= 1440` (`DATA`), `0` (`COMMIT`/`ABORT`) |
| 8 | 4 | `uint32` | `seq` | Chunk sequence number (`DATA`) |
| 12 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 of `payload[0..payload_len]` |

Raw `payload[0..payload_len]` immediately follows the 16-byte header. Console always returns to text mode on `COMMIT` (`OTA_HOST_DONE`), `ABORT`, error, or inactivity timeout.

### 9.2 Over-the-Air ESP-NOW OTA Packets (`OTA1`, magic `0x4F544131`)

| Message | `msg_type` | Base Size | Signed Size | Key Fields |
| :--- | :---: | :---: | :---: | :--- |
| `OTA_BEGIN` (`espnow_ota_begin_pkt_t`) | `1` | `84 B` | `108 B` | `window_size` (`1..16`), `reserved[0]` (`bit0=AUTH`), `chip_id`, `chunk_size` (`<=1440`), `image_size`, `total_chunks`, `sha256[32]`, `version[32]` |
| `OTA_DATA` (`espnow_ota_data_pkt_t`) | `2` | `20 + len` (`<=1460 B`) | *(no per-chunk HMAC)* | `payload_len` (`<=1440`), `seq`, `offset`, `crc32`, `payload[]` |
| `OTA_ACK` (`espnow_ota_ack_pkt_t`) | `3` | `20 B` | `44 B` | `status` (`0=OK`, `1=RETRY`, `2=REJECT`), `err_code` (`0..8`), `reserved` (`bit0=AUTH`), `seq`, `next_offset`, `sack_mask`, `rx_free` |
| `OTA_COMMIT` (`espnow_ota_commit_pkt_t`) | `4` | `44 B` | `68 B` | `reserved[0]` (`bit0=AUTH`), `image_size`, `sha256[32]` |
| `OTA_ABORT` (`espnow_ota_ack_pkt_t`) | `5` | `20 B` | `44 B` | `reserved` (`bit0=AUTH`) |

- **AIMD sliding window & flow control (`espnow_ota_tx_win_t`):** Window ceiling `ESPNOW_OTA_WIN_MAX = 16`, RX ring depth `16`, initial `cwnd = min(ESPNOW_OTA_WIN_DEFAULT=8, win_size)` (`tools/ota_push.py` requests `12` by default). Effective window is `min(cwnd, win_size, max(1, rx_free))`. Slow-start grows `cwnd += 1` per `cwnd` retired chunks below `ssthresh`, additive avoidance grows `+1` per `2*cwnd` at/above `ssthresh`; NACK/RTO (`250 ms` RTO, `15 ms` NACK gap, max `12` retries) halves `cwnd` at most once per loss recovery epoch.
- **Auth trailers (`mega_auth`):** Control frames (`BEGIN`, `COMMIT`, `ABORT`, `ACK`) set `ESPNOW_OTA_FLAG_AUTH` (`0x01`) in `reserved` and append `24 B` (`8 B` LE nonce + `16 B` truncated HMAC-SHA256) with domain separation `"OTA1-BEGIN"`, `"OTA1-COMMIT"`, `"OTA1-ABORT"`, and `"OTA1-ACK"`. Because `BEGIN` and `COMMIT` bind `image_size` + `sha256` + `nonce`, the entire firmware image is cryptographically authenticated with zero per-chunk HMAC overhead on `OTA_DATA`.
- **Flash staging & smart pre-erase (`ota_mgr.c`):** RX stages writes in `16 KB` DRAM (`ESPNOW_OTA_WRITE_BUF_SZ`) and skips already-`0xFF` `64 KB` blocks during `OTA_BEGIN` and post-confirm inactive-slot pre-erase (first `1 MB`, disabled if flash encryption is active or `ota_mgr_set_preerase_enabled(false)` is called).

### 9.3 Control Handshake Retry, Pre-Erase Progress & Lost-ACK Recovery (`v0.0.5`)

`OTA_BEGIN` and `OTA_COMMIT` use the wall-clock retry scheduler in `ota_proto.h` (`espnow_ota_ctrl_retry_t`): a fast retransmit cadence is decoupled from a longer total budget, late ACKs are never discarded across retry boundaries, and `ESP_ERR_ESPNOW_NO_MEM` sends are retried. `ota_service` waits briefly (`30 ms`) before `OTA_BEGIN` so high-priority data/video TX loops drain the Wi-Fi TX FIFO first.

- **`OTA_BEGIN`:** retransmitted every `600 ms` within a `15 s` wall-clock budget (`>= 6` attempts inside the 4 s RX link watchdog). After `5` unanswered attempts (~`3.0 s`) TX falls back to `6 Mbps` 11g control rate. RX sends an immediate progress ACK (`status = RETRY`, `err_code = NONE`, `seq = 0`) before running smart pre-erase; TX then defers retries for `4 s` and suppresses the `6 Mbps` fallback while the peer erases. An idempotent duplicate `BEGIN` for the same image re-ACKs `OK` without re-erasing. After a transfer that used the control-rate fallback, TX restores the negotiated peer rate (`restore_peer_rate` hook).
- **`OTA_COMMIT`:** retransmitted every `1 s` within a `12.5 s` wall-clock budget (covers RX SHA-256 verification and a lost `OK` ACK); `OK` completes the transfer, `REJECT` aborts it.

## 10. Distance-Sweep CSV Telemetry Format

`esp32-p2p-bench` emits a machine-parseable line every 500 ms (where `rtt_p50_us`, `rtt_p95_us`, `rtt_p99_us` are the 2.0 s rolling Control RTT percentiles, and `probe_ok`/`probe_fail` are per-epoch probe completions):

```text
CSV,<uptime_ms>,<ch>,<bw>,<mcs_name>,<goodput_mbps>,<ok>,<fail>,<per_pct>,<rtt_p50_us>,<rtt_p95_us>,<rtt_p99_us>,<rssi_dbm>,<snr_db>,<tx_pwr_dbm>,<action>,<probe_ok>,<probe_fail>
```

Captured and aggregated by `tools/distance_sweep.py` (which accepts both 16-column legacy and 18-column v2 CSV rows).

## 11. ESP32-C6 Hardware Debug Statistics (Debug Only)

Both `esp32-p2p-bench` (`CONFIG_BENCH_HW_STATS_DEBUG`) and `espnow-live-video` (`CONFIG_VIDEO_HW_STATS_DEBUG`) select `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG` in `espnow_mega_core` (**disabled by default**) using ESP-IDF v5.4's `esp_wifi_he_private.h`:

- `esp_wifi_get_tx_statistics()` (BE + VO): `tx_succ`, `retry_edca`, `collision`, `timeout`, `tx_no_mem`, `fail`
- `esp_wifi_get_rx_statistics(0)`: `ht`, `ht_retry`, `ht_noeb`, `legacy`
- `esp_test_get_rx_error_occurs()` & `esp_test_get_hw_rx_statistics()`: `rx_fcs_err` (CRC/FCS), `rx_abort`, `nrx_err_pwrdrop`, `nrx_htsig_err`, `rx_buf_fullcnt`, `rx_fifo_ovfcnt`

**Target restriction**: Available on **ESP32-C6 (`SOC_WIFI_HE_SUPPORT`) only**. These symbols do not exist in ESP32-S3 `esp32-wifi-lib`; on S3 the helper compiles to no-op stubs.

## 12. MoQ-Now Lite Broadcast Object Protocol (`MQ` / `MCAT`)

Implemented in `components/espnow_mega_core/include/moq_now.h` and `src/moq_now.c` (zero-heap pure C, host-tested in `tests/test_moq_now.c`). Brings Media-over-QUIC (Track / Group / Object / Priority / TTL / Catalog) abstractions to IP-less ESP-NOW v2.0 broadcast (`1,470 B` MTU) for multi-viewer FPV and mixed telemetry/video streams.

### 12.1 Wire Packet Header (`moq_now_hdr_t`, 28 bytes)

Max payload per packet: `MOQ_NOW_MAX_PAYLOAD = 1470 - 28 = 1442` bytes (`98.1%` wire efficiency). Max object size: `115,360` bytes (`80` fragments).

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 2 | `uint16` | `magic` | `0x4D51` (`"MQ"` LE) |
| 2 | 1 | `uint8` | `ver_flags` | `[7:6]=ver`, `[5]=PARITY`, `[4]=KEY_OBJ`, `[3]=END_OF_GROUP`, `[2:0]=fec_d` (`1` or `2`) |
| 3 | 1 | `uint8` | `track_id` | Track index (`0..7`; Track `0` reserved for Catalog) |
| 4 | 4 | `uint32` | `group_id` | Monotonic per-track Group (GoP / epoch) counter |
| 8 | 2 | `uint16` | `object_id` | Object index within Group (`0` = key / first object) |
| 10 | 1 | `uint8` | `priority` | `0` (highest) .. `255` (lowest); `<= MOQ_PRIO_TELEMETRY` receives 50% pacing boost |
| 11 | 1 | `uint8` | `ttl_10ms` | Delivery timeout in `10 ms` units (max `2,550 ms`; `0` = no expiry) |
| 12 | 4 | `uint32` | `tx_ts_ms` | Object creation timestamp in ms |
| 16 | 4 | `uint32` | `obj_len` | Total object payload size in bytes (`<= 115,360`) |
| 20 | 2 | `uint16` | `frag_idx` | Data: `0..total_frags-1`; Parity: `(block_id << 2) | pidx` |
| 22 | 2 | `uint16` | `total_frags` | Total data fragments in this object |
| 24 | 1 | `uint8` | `fec_k` | Data fragments per Cauchy RS block (`0` = FEC off, `1..16`) |
| 25 | 1 | `uint8` | `fec_m` | Parity fragments per Cauchy RS block (`0..4`) |
| 26 | 1 | `uint8` | `catalog_ver` | Active Catalog version |
| 27 | 1 | `uint8` | `rsv` | Reserved (`0`) |

### 12.2 Track 0 Catalog (`MCAT`) & 0-RTT Late Join

- **Catalog payload (`moq_now_catalog_t`, 166 bytes, magic `0x4D434154` `"MCAT"`):** Periodically broadcast on Track `0` (`MOQ_TRACK_CATALOG`) so late-joining receivers discover active tracks, codecs, priorities, and FEC parameters (`moq_now_track_desc_t`) without any upstream handshake (0-RTT).
- **Late-join synchronization:** Tracks configured with `require_key_sync = true` automatically drop orphan delta/P-frame objects until the first `KEY_OBJ` arrives.
- **TX scheduling & RX reassembly:** `moq_now_tx_t` (`13,760 B`, including an `11,536 B` shared parity cache) performs per-packet priority preemption (zero inter-track head-of-line blocking), TTL auto-purge, and `replace_older_on_track`, reusing `fec_rs2` (accelerated by `mega_vec`) and `vid_pacing`. `moq_now_rx_t` (`4,600 B`, caller-provided per-track buffers) performs metadata-only resets and Cauchy RS + `D=2` burst erasure recovery (recovering up to `2*M` consecutive burst drops, including short-tail zero-pad recovery).

## 13. Open-Loop Multi-Receiver Broadcast (`BCST` / `BSTS` + `FVI2` Group Tag)

Implemented in `components/espnow_mega_core/include/bcast_beacon.h` / `src/bcast_beacon.c` and `bcast_adapt.h` / `bcast_adapt.c` (pure C, host-tested in `tests/test_core.c`); used by `espnow-live-video` under `CONFIG_VIDEO_BCAST_MULTI_RX` (TX 1 → passive RX N). `CONFIG_VIDEO_BCAST_MULTI_RX` compiles both the open-loop broadcast and unicast 1:1 paths; the active mode is persisted in NVS `mega_cfg/vid_bcast` and selected with the console command `bcast <on|off|show|reset>` (reboot to apply). When switched off, RX uses the `HELLO`/`HELLO_ACK` handshake and TX sends unicast to the peer MAC (`FVI2.reserved = 0`). Data chunks are regular `FVI2` packets sent to `FF:FF:FF:FF:FF:FF` with `FVI2.reserved` carrying the low 8 bits of the 16-bit group ID (`0` = legacy/untagged). Passive receivers transmit no RF feedback; an optional single designated leader RX may send unicast `FEEDBACK` (now including `rx_max_loss_run`) to drive TX adaptation. Wireless OTA control/data frames and `RCFG` remote-config requests remain unicast ESP-NOW in both modes: RX resolves the TX peer from beacon/chunk learning (bonded to `last_peer`) or explicit config and resolves the channel from `s_agreed_ch` (broadcast) or linked/rendezvous (unicast); TX runs its remote-config worker unconditionally, validates/learns incoming RCFG peers (respecting a pinned peer), OTA TX validates the learned peer dynamically, and `mega_cfg/vid_bcast` persists across OTA/remote reboots.

### 13.1 Broadcast Beacon (`BCST`, 28 bytes / 52 bytes signed, 1 Hz)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x42435354` (`"BCST"`) |
| 4 | 1 | `uint8` | `version` | `1` (plain) or `2` (authenticated) |
| 5 | 1 | `uint8` | `flags` | `bit0` `LEADER_FB` (leader feedback active), `bit1` `HT40`, `bit2` `AUTH` |
| 6 | 2 | `uint16` | `group_id` | Broadcast group (`1..65535`; RX filter `0` = any) |
| 8 | 2 | `uint16` | `stream_id` | Stream hint (`0` any, `1` video, `2` still, `3` bench) |
| 10 | 1 | `uint8` | `channel` | Primary Wi-Fi channel (`1..13` JP) |
| 11 | 1 | `uint8` | `second_ch` | `chan_sec_t` (`0` none, `1` above, `2` below) |
| 12 | 1 | `uint8` | `bw` | `1` = HT20, `2` = HT40 |
| 13 | 1 | `uint8` | `rung` | Active rate ladder index (`0..12`) |
| 14 | 1 | `uint8` | `fec_k` | FEC data chunks per block (`0` off, `4..16`) |
| 15 | 1 | `uint8` | `fec_m` | FEC parity chunks per block (`0..4`) |
| 16 | 1 | `uint8` | `fec_d` | FEC interleave depth (`1..2`) |
| 17 | 1 | `uint8` | `reserved` | `0` |
| 18 | 2 | `uint16` | `pace_us` | Current broadcast inter-packet pacing (µs) |
| 20 | 4 | `uint32` | `seq` | Monotonic beacon sequence number |
| 24 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over preceding 24 bytes |

- **v2 authentication:** 24-byte `mega_auth` trailer appended (52 B total): 8-byte monotonic LE `nonce` + 16-byte truncated HMAC-SHA256 tag over domain `"BCST-BCN\0" || beacon || nonce`. Verified with `mega_auth` anti-replay; v1 plain beacons are rejected when `auth->required`.
- **Group filtering:** RX accepts `bcast_group_chunk_matches(chunk_tag, filter)`, where `chunk_tag == (group_id & 0xFF)` and filter `0` is wildcard. RX also caches up to 4 TX MACs whose beacons advertise a non-matching group/stream.
- **HT20 cap:** With `CONFIG_VIDEO_BCAST_FORCE_HT20=y`, TX caps at rung 7 (`HT20 MCS7L`) and advertises `bw = HT20` so HT20-only receivers (ESP32-C3) decode all frames.

### 13.2 RX Stats Packet (`BSTS`, 52 bytes / 76 bytes signed)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x42535453` (`"BSTS"`) |
| 4 | 1 | `uint8` | `version` | `1` plain or `2` signed |
| 5 | 1 | `uint8` | `flags` | `bit0` null-sink, `bit1` passive, `bit2` auth |
| 6 | 2 | `uint16` | `group_id` | Broadcast group |
| 8 | 2 | `uint16` | `stream_id` | Stream ID |
| 10 | 1 | `uint8` | `channel` | Active channel |
| 11 | 1 | `int8` | `rssi_dbm` | Latest RSSI (dBm) |
| 12 | 2 | `uint16` | `fps_x10` | Recent FPS × 10 |
| 14 | 2 | `uint16` | `reasm_avg_ms` | Mean reassembly latency (ms) |
| 16 | 2 | `uint16` | `reasm_p95_ms` | Rolling 2 s p95 reassembly latency (ms) |
| 18 | 2 | `uint16` | `reasm_max_ms` | Max reassembly latency (ms) |
| 20 | 4 | `uint32` | `join_ms` | Listen-start to first frame (`0xFFFFFFFF` if unjoined) |
| 24 | 4 | `uint32` | `frames_ok` | Cumulative complete frames decoded |
| 28 | 4 | `uint32` | `frames_drop` | Cumulative incomplete frames dropped |
| 32 | 4 | `uint32` | `chunks_ok` | Cumulative on-air data chunks received |
| 36 | 4 | `uint32` | `chunks_lost` | Cumulative missing data chunks |
| 40 | 4 | `uint32` | `fec_recovered` | Cumulative FEC-recovered chunks |
| 44 | 4 | `uint32` | `uptime_s` | Receiver uptime (s) |
| 48 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over preceding 48 bytes |

- **v2 authentication:** 24-byte trailer (`8`-byte nonce + `16`-byte HMAC-SHA256 tag over `"BCST-STS\0" || stats || nonce`), 76 B total.
- **Transmission policy:** Off by default (`CONFIG_VIDEO_BCAST_STATS_TX_SEC=0`) so passive RX stays strictly RF-silent; when enabled, TX at ≤1 Hz and TX logs `BCAST_PEER_STATS`. `CONFIG_VIDEO_BCAST_STATS_NVS` snapshots stats to NVS (`mega_cfg/bcast_st`) for post-test console dump `bstats`.

### 13.3 Adaptive Broadcast FEC / Pacing (`bcast_adapt`)

Leader-feedback driven, weakest-RX aware, ~1 s windows; actuation cheapest first:

1. **FEC M** (`2 -> 3 -> 4`): step up when expected losses/block `>= 70%` of `M` (or residual drops `> 0`); step down when `< 30%` of `M` sustained with `0` residual drops after hysteresis (`min_dwell = 3` windows).
2. **Pace** (`220 -> 400 -> 700 µs`): widen only on bursty loss (`max_loss_run >= 2`), capped so frame spread stays `<= 30,000 µs` (inside the `33.3 ms` 30 FPS budget).
3. **MCS downshift signal:** only when `M == 4`, pace is at max, and residual drops persist.
4. **Leaderless fallback:** after 4 windows without feedback, decay to `RS(8,2) D=2 / 220 µs`; while a leader is active TX holds max TX power (TPC does not follow a strong leader).

## 14. Macro-Diversity RX LAN Protocol (`DIV1` / `DVHB` v2)

Implemented in `tools/pi-rx/` (see [`tools/pi-rx/README.md`](../tools/pi-rx/README.md)); zero TX changes and zero extra RF airtime. Each RX node forwards raw ESP-NOW payloads over UDP multicast (`DIV1`) to an elected aggregator hub that merges chunks before Cauchy RS decode.

### 14.1 `DIV1` Chunk-Forward Envelope (20 bytes, UDP `239.255.57.1:5700` default)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x44495631` (`"DIV1"`) |
| 4 | 1 | `uint8` | `version` | `1` |
| 5 | 1 | `uint8` | `rx_node_id` | Source RX node index (`0..7`) |
| 6 | 1 | `uint8` | `channel` | Capture channel |
| 7 | 1 | `int8` | `rssi_dbm` | Measured RSSI (dBm; `0` unavailable) |
| 8 | 6 | `uint8[6]` | `src_mac` | TX source MAC |
| 14 | 2 | `uint16` | `payload_len` | Length of raw ESP-NOW payload immediately following |
| 16 | 4 | `uint32` | `rx_ts_ms` | RX node monotonic timestamp (ms) |

Aggregator uses a 2-frame sliding window (`PI_RX_FRAME_SLOTS = 2`) to absorb LAN/USB skew, deduplicates per-node chunks, merges unique data/parity from up to 8 nodes for `fec_rs2_decode`, gates output monotonically, and auto-resyncs after TX reboot. `rx_udp_forwarder.py` sends `DIV1` + `DIV_HB` v2 from a monitor-mode RX host.

### 14.2 `DVHB` v2 Election Heartbeat (28 bytes, UDP `239.255.57.1:5701` default)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x44564842` (`"DVHB"`) |
| 4 | 1 | `uint8` | `version` | `2` |
| 5 | 1 | `uint8` | `node_id` | Sender node ID (`0..7`) |
| 6 | 1 | `uint8` | `agg_prio` | `0` forward-only, `1..255` election priority (tie-break: lowest `node_id`) |
| 7 | 1 | `uint8` | `role` | `0` forward, `1` backup, `2` warm VICE, `3` MASTER |
| 8 | 1 | `uint8` | `flags` | `bit0` RF_TX_CAP, `bit1` NON_PREEMPT, `bit2` HANDOFF |
| 9 | 1 | `int8` | `rx_rssi_dbm` | Latest/EMA RF RSSI (dBm) |
| 10 | 2 | `uint16` | `rx_loss_x10` | Recent chunk loss % × 10 (`0..1000`) |
| 12 | 1 | `uint8` | `master_id` | Known MASTER (`0xFF` if none) |
| 13 | 1 | `uint8` | `vice_id` | MASTER-designated warm VICE (`0xFF` if none) |
| 14 | 1 | `uint8` | `rf_leader_id` | MASTER-designated RF feedback leader (`0xFF` if none) |
| 15 | 1 | `uint8` | `reserved` | `0` |
| 16 | 4 | `uint32` | `epoch` | Monotonic master election epoch |
| 20 | 4 | `uint32` | `seq` | Per-sender monotonic sequence number |
| 24 | 4 | `uint32` | `instance_id` | Non-zero 32-bit per-process boot token (duplicate-ID / reboot detection) |

- **Timing:** MASTER emits every `100 ms`; non-masters send presence/RF health at `1 Hz`; warm VICE promotes after `300 ms` (`3` missed heartbeats) or immediately on `HANDOFF`; backups use strictly monotonic skew (`350 ms + (255 - prio)*8 + node_id`) and are gated by a `50 ms` guard; peers expire after `3 s`.
- **Policy:** zero quorum (`N = 1..8`), sticky non-preemptive by default (`--preemptive` override), dynamic `DIV1` multicast subscription only on MASTER/VICE (`IP_MULTICAST_ALL=0`), and one `--rf-tx-cap` node elected as RF feedback leader with `+2.0%` loss hysteresis.
- **Security note:** `DVHB`/`DIV1` are unauthenticated and intended for a trusted local LAN segment.
