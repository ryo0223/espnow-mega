# espnow-mega Wire Protocol & Link Adaptation Specification (v2)

This document defines the wire formats, intra-frame Forward Error Correction (FEC), adaptive MCS / bandwidth control, adaptive TX pacing, and latency telemetry used by `espnow-mega` across `esp32-p2p-bench`, `espnow-live-video`, and host tooling.

All multi-byte integer fields are **little-endian** and packed without padding (`__attribute__((packed))`).

## 1. Transport Layer & Linux/Pi Interoperability

- **ESP32-to-ESP32 Transport**: ESP-NOW v2.0 over 802.11 Vendor-Specific Action Frames (OUI `18:FE:34`, type `0x04`), supporting up to `1470` bytes per frame (`ESP_NOW_MAX_DATA_LEN_V2`). Falls back to ESP-NOW v1.0 (`250` bytes) when a peer advertises `espnow_ver == 1`.
- **Linux / Raspberry Pi Reception Scope**: Linux receivers can decode `espnow-mega` wire frames by capturing 802.11 Vendor-Specific Action Frames on the negotiated primary channel (via monitor-mode `AF_PACKET` as in `src/espnow.c`, or via `nl80211` `REGISTER_FRAME` as in RPINOW). Note that RPINOW operates over `nl80211` P2P action frames without PHY rate forcing; Linux/Pi integration is strictly for **wire-protocol reception and decoding**, not for speeding up RPINOW's TX path.
- **Regulatory Baseline**: All default TX power ceilings stay within standard TELEC / FCC limits (`wifi_country_t` `JP` `1..13` with explicit `max_tx_power = 20 dBm`, plus `esp_wifi_set_max_tx_power(78)` = `19.5 dBm` on both TX and RX so 802.11 MAC ACKs are never power-clamped), external u.FL antenna switching (`CONFIG_XIAO_C6_RF_SWITCH`) defaults to disabled (`n`), and peer MAC addresses default to the locally-administered placeholder `02:00:00:00:00:01`.

## 2. Control Packet (`FNOW`)

Used for rendezvous handshake (`HELLO` / `HELLO_ACK` on Ch 11 at 6 Mbps 11g), periodic link feedback (`FEEDBACK` every 500 ms), and nonce-correlated Control RTT probing (`RTT_PING` / `RTT_PONG`).

- Magic: `0x464E4F57` (`"FNOW"`)
- Message types: `1 = HELLO`, `2 = HELLO_ACK`, `3 = FEEDBACK`, `4 = RTT_PING`, `5 = RTT_PONG`

### 2.1 Benchmark Control Packet (`fast_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK` |
| 5 | 1 | `uint8` | `primary_ch` | `HELLO`: optional TX fixed channel (`0`=auto, `1..13`=JP fixed); `HELLO_ACK`: agreed primary channel (`1..13`) |
| 6 | 1 | `uint8` | `second_ch` | `wifi_second_chan_t` (`0=NONE`, `1=ABOVE`, `2=BELOW`) |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..8`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | Current/target TX power in `0.25 dBm` units (`40..78`) |
| 9 | 1 | `int8` | `measured_rssi` | RX measured RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 2 | `uint16` | `rx_mbps_x100` | RX goodput * 100 (`FEEDBACK`) |
| 14 | 2 | `uint16` | `rx_drops` | Sequence drops in last 500 ms window |
| 16 | 8 | `uint16[4]` | `ch_scores` | Airtime + BSS Load interference scores `[Ch1+, Ch6+, Ch6-, Ch11-]` (`0..10200`, lower=cleaner) |
| 24 | 8 | `struct` | `caps` | `chip_model`, `espnow_ver`, `max_mtu`, `cap_flags` (`bit0=HT40`, `bit1=11AX_HE`, `bit2=5GHZ`, `bit3=LR`, `bit4=RTT_PROBE`) |
| 32 | 1 | `uint8` | `max_burst_drop` | Max consecutive drop burst in window |
| 33 | 1 | `uint8` | `rec_fec_k` | Recommended FEC block data count `K` (`4..12`, typically `8` or `10`) |

### 2.2 Video Control Packet (`vid_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK`, `4=CH_SWITCH`, `5=DIAG` (test-only `vid_diag_pkt_t`) |
| 5 | 1 | `uint8` | `primary_ch` | `HELLO`: optional TX fixed channel (`0`=auto, `1..13`=JP fixed); `HELLO_ACK`: agreed primary channel (`1..13`) |
| 6 | 1 | `uint8` | `second_ch` | Secondary channel offset |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..8`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | TX power in `0.25 dBm` units |
| 9 | 1 | `int8` | `measured_rssi` | RX RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 8 | `uint16[4]` | `ch_scores` | Dual-end channel scores |
| 20 | 2 | `uint16` | `rx_fps_x10` | Live RX FPS * 10 |
| 22 | 2 | `uint16` | `rx_fec_recovered` | FEC-recovered chunks in last 500 ms window |
| 24 | 2 | `uint16` | `rx_frames_dropped` | Incomplete frames dropped in last 500 ms window |
| 26 | 2 | `uint16` | `rx_reasm_p95_ms` | 95th percentile RX frame reassembly latency (ms) over a 2.0 s rolling window (`>= 8` frames; `0` if insufficient samples) |

### 2.2.0 Automatic Channel Selection (Promiscuous Airtime + 802.11e/k BSS Load IE)

When `CONFIG_FIXED_CHANNEL == 0`, both `esp32-p2p-bench` and `espnow-live-video` measure real channel occupancy on ESP32-S3 (802.11n) and ESP32-C6 (802.11ax) before exchanging `HELLO.ch_scores[4]`:

- **Measurement budget**: `4` HT40 candidates (`[Ch1+, Ch6+, Ch6-, Ch11-]`) × `150 ms` promiscuous dwell = **`600 ms` per node** (`> 1` beacon interval of `102.4 ms`, `~0.6–1.2 s` total wall-clock across TX+RX). Promiscuous mode is disabled cleanly before Rendezvous Ch 11.
- **Virtual-carrier-sense airtime (`chan_airtime_on_frame`)**: For each valid MGMT/CTRL/DATA frame (`rx_state == 0`), computes PPDU air time (`sig_len` + PHY rate) plus bounded 802.11 MAC `Duration/ID` NAV (`<= 6000 µs`, bit15=0), merged via an interval-union watermark (`busy_until_us`) so overlapping TXOP/ACK frames are never double-counted.
- **802.11e/k BSS Load IE fusion**: Parses Element ID `11` (`len=5`, `channel_utilization 0..255`) from Beacons/Probe Responses, weighted by AP RSSI (`100%` at `>= -70 dBm`, linear taper to `0%` at `<= -85 dBm`) to capture hidden-node / non-Wi-Fi CCA load.
- **Score encoding (`HELLO.ch_scores[4]`, wire-compatible)**: `score = max(promisc_busy_pm, bss_load_pm) * 10 + min(200, rssi_tiebreak)` (`0..10200`, 100 pts per 1% busy, RSSI capped at 200 pts strictly as a clean-channel tie-breaker). Reuses the existing `uint16_t ch_scores[4]` wire field with zero protocol breakage against legacy firmware.

### 2.2.1 Manual Fixed Channel (`CONFIG_FIXED_CHANNEL`) & Deterministic HT40 Secondary

Both `esp32-p2p-bench` and `espnow-live-video` configure Wi-Fi country code `JP` (`schan=1, nchan=13, WIFI_COUNTRY_POLICY_MANUAL`) at startup and expose `CONFIG_FIXED_CHANNEL` (`0..13`, default `0` = auto scan):

- **Rendezvous preserved**: Both nodes always meet on Rendezvous Ch 11 (`HELLO` / `HELLO_ACK`) so mixed fixed/auto peers still discover each other. Nodes with `CONFIG_FIXED_CHANNEL > 0` skip the active channel scan.
- **Precedence (`chan_select_resolve`)**: (1) RX `CONFIG_FIXED_CHANNEL` (`1..13`) takes precedence as negotiation authority (if TX also requested a different fixed channel, RX wins and both sides log a mismatch warning rather than deadlocking); (2) if RX is `0` (auto) and TX `HELLO.primary_ch` is `1..13`, RX honors TX's fixed channel; (3) if both are `0`, joint scan scores (`tx_scores + rx_scores`) select from `[Ch1+, Ch6+, Ch6-, Ch11-]`. Legacy TX firmware sends `HELLO.primary_ch = 0` (backward-compatible).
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
| 21 | 1 | `uint8` | `fec_m` | Parity packets per FEC block (`0..2`) |
| 22 | 1 | `uint8` | `flags` | `bit0`: parity packet, `bit1`: parity index (`0=P0`, `1=P1`) |
| 23 | 1 | `uint8` | `reserved` | Reserved for future `hop_count/ttl` or crypto flags (`0`) |

### 4.1 Systematic GF(2^8) RS(K, 2) Block FEC

Each video frame's `total_chunks` data chunks are partitioned into contiguous blocks of at most `K` chunks (`K` configurable `4..12`, default `8+2`; RX supports up to `FEC_RS2_MAX_K = 16`). For a block containing $k \le K$ data packets $D_0, \dots, D_{k-1}$ (zero-padded to `VID_CHUNK_PAYLOAD_MAX` for parity calculation):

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

### 6.1 Rate Ladder

| Rung | Name | Mode | PHY Rate | Air Time (`pkt_us`) | TX Watermark (`hi/lo`) | Queue-Aware RTT Ref (`hi*pkt_us + 2000`) | Min SNR (dB) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 0 | `HT20 MCS0` | HT20 | MCS0 LGI (6.5M) | 2300 | 4 / 2 | 11200 µs | 0 |
| 1 | `HT20 MCS1` | HT20 | MCS1 LGI (13.0M) | 1350 | 8 / 3 | 12800 µs | 8 |
| 2 | `HT20 MCS2` | HT20 | MCS2 LGI (19.5M) | 1050 | 8 / 3 | 10400 µs | 12 |
| 3 | `HT20 MCS3` | HT20 | MCS3 LGI (26.0M) | 850 | 16 / 6 | 15600 µs | 16 |
| 4 | `HT20 MCS4` | HT20 | MCS4 LGI (39.0M) | 700 | 16 / 6 | 13200 µs | 21 |
| 5 | `HT20 MCS5` | HT20 | MCS5 LGI (52.0M) | 600 | 16 / 6 | 11600 µs | 26 |
| 6 | `HT20 MCS7S` | HT20 | MCS7 SGI (72.2M) | 520 | 16 / 6 | 10320 µs | 31 |
| 7 | `HT40 MCS5` | HT40 | MCS5 LGI (108M) | 460 | 16 / 6 | 9360 µs | 35 |
| 8 | `HT40 MCS7S` | HT40 | MCS7 SGI (150M) | 420 | 16 / 6 | 8720 µs | 38 |

### 6.2 Fast-Down / Slow-Up Hysteresis Policy

Evaluated every **500 ms** epoch using a rolling time window for latency percentiles (**3.0 s** / up to `30` samples at `10 Hz` in `esp32-p2p-bench`, requiring `n >= 20` valid samples before RTT gating acts; **2.0 s** / `>= 8` frames in `espnow-live-video`). Initial handshake rate selection starts immediately at `HT40 MCS7S` (`>= 50 dB`) or `HT40 MCS5` (`44..49 dB`) at near-range, while mid-range links (`HELLO SNR < 44 dB`) cap startup at `HT20 MCS2` (`QPSK 3/4`, `19.5 Mbps`) to prevent multi-epoch startup collapse and re-handshake loops, and TX/RX link watchdogs allow **4.0 s** (`8` epochs) so transient rate step-downs never trigger premature re-handshakes:

- **Goodput-regression probe guard (Minstrel-HT, `esp32-p2p-bench`)**: Because 802.11 MAC HW retries can mask 70–80% per-attempt FER as `PER = 0%` while halving actual throughput (e.g., `MCS2 10.5 Mbps -> MCS3 5.5 Mbps`), `rate_ctrl_step` compares probe-epoch `goodput_mbps` against `pre_probe_mbps`. If probe goodput drops below `90%` of pre-probe goodput (even at `PER = 0%`), it immediately reverts 1 rung and applies exponential probe cooldown (`8 -> 16 -> 32` epochs = `4 -> 8 -> 16 s`).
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
- **HT40 <-> HT20 Switching & Initial HT20 Session Cap**:
  - Initial `agreed_bw` is always derived directly from `rate_ctrl_rung_is_ht40(agreed_rung)` so `agreed_bw` and `agreed_rung` never disagree.
  - **Probe-failure fast revert & exponential backoff**: If the single epoch immediately following `SLOW_UP` / `BW_UP` fails (`PER >= 15%`, corroborated `rtt_bloat`, or `snr_below`), TX reverts **only 1 rung** back to the known-good rung (never `-2` overshoot to `MCS0`), restores pre-probe OLLA (`olla_cdb`, clamped to `-10 dB` floor) so the failed probe does not poison the healthy rung, and applies per-rung exponential probe cooldown (`8 -> 16 -> 32` epochs = `4s -> 8s -> 16s`; cleared as soon as the target rung survives its first probe epoch). Mid-stream rung changes call `esp_now_set_peer_rate_config()` directly without `esp_now_mod_peer()`.
  - **Initial HT40 session** (`agreed_bw == WIFI_BW_HT40`, initial SNR `>= 35 dB`): because an 802.11n HT40 RX listens on both its primary 20 MHz channel and the combined 40 MHz channel, TX keeps its interface at `WIFI_BW_HT40` and switches per-peer `phymode` (`HT40 <-> HT20`) via `esp_now_set_peer_rate_config()` without mid-stream radio reconfiguration glitches, stepping down (`BW_HT20_DOWN`) on genuine loss and back up (`BW_HT40_UP`) once clean.
  - **Initial HT20 session** (`agreed_bw == WIFI_BW_HT20`, initial SNR `< 44 dB` (starting at `HT20 MCS0..MCS2`), e.g. 5 m ceramic-antenna links at `24–30 dB` HELLO SNR): both TX and RX configure narrow 20 MHz bandwidth (+3 dB RX noise-floor margin and adjacent-channel interference rejection). TX caps `max_rung = 6` (`HT20 MCS7S`) and `BW_HT40_UP` is intentionally unreachable for the lifetime of that session (promoting to HT40 requires a re-handshake).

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
- **Optional test-only diagnostics (default `n`):** `CONFIG_VIDEO_TX_TIMING_DIAG` emits `vid_diag_pkt_t` (`VID_MSG_DIAG = 5`, `24 B`, `cap_avg/max_x10`, `tx_avg/max_x10`, `frames_epoch`, `stale_epoch`, `avg_frame_bytes`, `rung`, `fec_m`) every 500 ms; `CONFIG_VIDEO_RX_NULL_SINK` bypasses USB JPEG output on C6 RX and prints 1 s ASCII stats.

## 8. Remote Configuration Protocol (`RCFG` v1 / v2)

Used by both `esp32-p2p-bench` (symmetric TX ↔ RX) and `espnow-live-video` (C6 RX → S3 TX) over 6 Mbps 11g unicast ESP-NOW. Magic: `0x52434647` (`"RCFG"`), IEEE 802.3 CRC-32 verified.

- **v1 (`version = 1`):** unauthenticated source-MAC match against the configured peer MAC (dev/bench mode when no PSK is set, or when `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=n`).
- **v2 (`version = 2`, `mega_auth`):** appends a **24-byte auth trailer** (8-byte monotonic 64-bit nonce + 16-byte truncated RFC 2104 HMAC-SHA256 tag over domain-separated `"RCFG-REQ"` / `"RCFG-ACK"`), verified in constant time against a 64-entry sliding anti-replay window. `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` configures the 256-bit PSK; when set with `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED=y` (default), unauthenticated v1 frames are rejected. The same `mega_auth` trailer protects `ota_proto` control frames (`"OTA1-BEGIN"`, `"OTA1-COMMIT"`, `"OTA1-ABORT"`, `"OTA1-ACK"`).

### 8.1 Request Packet (`remote_cfg_req_t`, 20 bytes)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x52434647` (`"RCFG"`) |
| 4 | 1 | `uint8` | `version` | `1` |
| 5 | 1 | `uint8` | `msg_type` | `1 = REMOTE_CFG_MSG_REQ` |
| 6 | 1 | `uint8` | `op` | `1=SHOW`, `2=SET_CHAN`, `3=SET_ROLE`, `4=REBOOT`, `5=SET_SLEEP`, `6=SET_VID_RES`, `7=SET_VID_Q`, `8=SET_VID_FB`, `9=SET_VID_FPS`, `10=SET_TX_RUN` |
| 7 | 1 | `uint8` | `reserved` | `0` |
| 8 | 2 | `uint16` | `arg0` | `SET_CHAN`: `0..13`; `SET_ROLE`: `0=rx, 1=tx`; `SET_SLEEP`: `0` or `10..3600`; `SET_VID_RES`: `0=vga, 1=720p, 2=1080p, 0xFFFF=reset`; `SET_VID_Q`: `4..63` or `0/0xFFFF=reset`; `SET_VID_FB`: `1..6` or `0/0xFFFF=reset`; `SET_VID_FPS`: `0=auto, 5..60, 0xFFFF=reset`; `SET_TX_RUN`: `0=stop/pause, 1=start/resume` |
| 10 | 2 | `uint16` | `reserved2` | `0` |
| 12 | 4 | `uint32` | `seq` | Request sequence number echoed in ACK |
| 16 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over bytes `0..15` |

### 8.2 ACK Packet (`remote_cfg_ack_t`, 36 bytes)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x52434647` (`"RCFG"`) |
| 4 | 1 | `uint8` | `version` | `1` |
| 5 | 1 | `uint8` | `msg_type` | `2 = REMOTE_CFG_MSG_ACK` |
| 6 | 1 | `uint8` | `op` | Echoed `remote_cfg_op_t` |
| 7 | 1 | `uint8` | `status` | `0=OK`, `1=ERR_BAD_ARG`, `2=ERR_AUTH`, `3=ERR_NVS`, `4=ERR_UNSUP` |
| 8 | 4 | `uint32` | `seq` | Echoed request `seq` |
| 12 | 1 | `uint8` | `active_ch` | Active Wi-Fi channel (`1..13`) |
| 13 | 1 | `uint8` | `next_fixed_ch` | Next-boot fixed channel (`0=auto`, `1..13`) |
| 14 | 1 | `uint8` | `active_role` | Active role (`0=rx`, `1=tx`) |
| 15 | 1 | `uint8` | `next_role` | Next-boot role (`0=rx`, `1=tx`) |
| 16 | 6 | `uint8[6]` | `peer_mac` | Configured peer MAC on responder |
| 22 | 1 | `uint8` | `will_reboot` | `1` if responder will reboot after ACK (`SET_CHAN`, `SET_ROLE`, `REBOOT`, `SET_VID_RES`, `SET_VID_FB`) |
| 23 | 1 | `uint8` | `flags` | `bit0=CH_NVS`, `bit1=ROLE_NVS`, `bit2=PEER_SET`, `bit3=SLEEP_NVS` |
| 24 | 4 | `uint32` | `uptime_ms` | Responder uptime (ms) |
| 28 | 2 | `uint16` | `sleep_timeout_s` | Bench: idle sleep timeout (s). Video TX: exact sleep timeout (s) on `SET_SLEEP` ACK, or target `fps` (`0=auto`, `5..60`) when `vid_cfg_packed` `bit14=1` |
| 30 | 2 | `uint16` | `vid_cfg_packed` | `0` on bench. Video TX: `bit15=valid`, `bit14=fps_in_sleep_field`, `bit13=tx_sleep_enabled`, `bit12=tx_stopped`, `[11:8]=fb(1..6)`, `[7:2]=q(4..63)`, `[1:0]=res(0..2)` |
| 32 | 4 | `uint32` | `crc32` | IEEE 802.3 CRC-32 over bytes `0..31` |

## 9. Distance-Sweep CSV Telemetry Format

`esp32-p2p-bench` emits a machine-parseable line every 500 ms (where `rtt_p50_us`, `rtt_p95_us`, `rtt_p99_us` are the 2.0 s rolling Control RTT percentiles, and `probe_ok`/`probe_fail` are per-epoch probe completions):

```text
CSV,<uptime_ms>,<ch>,<bw>,<mcs_name>,<goodput_mbps>,<ok>,<fail>,<per_pct>,<rtt_p50_us>,<rtt_p95_us>,<rtt_p99_us>,<rssi_dbm>,<snr_db>,<tx_pwr_dbm>,<action>,<probe_ok>,<probe_fail>
```

Captured and aggregated by `tools/distance_sweep.py` (which accepts both 16-column legacy and 18-column v2 CSV rows).

## 10. ESP32-C6 Hardware Debug Statistics (Debug Only)

Both `esp32-p2p-bench` (`CONFIG_BENCH_HW_STATS_DEBUG`) and `espnow-live-video` (`CONFIG_VIDEO_HW_STATS_DEBUG`) select `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG` in `espnow_mega_core` (**disabled by default**) using ESP-IDF v5.4's `esp_wifi_he_private.h`:

- `esp_wifi_get_tx_statistics()` (BE + VO): `tx_succ`, `retry_edca`, `collision`, `timeout`, `tx_no_mem`, `fail`
- `esp_wifi_get_rx_statistics(0)`: `ht`, `ht_retry`, `ht_noeb`, `legacy`
- `esp_test_get_rx_error_occurs()` & `esp_test_get_hw_rx_statistics()`: `rx_fcs_err` (CRC/FCS), `rx_abort`, `nrx_err_pwrdrop`, `nrx_htsig_err`, `rx_buf_fullcnt`, `rx_fifo_ovfcnt`

**Target restriction**: Available on **ESP32-C6 (`SOC_WIFI_HE_SUPPORT`) only**. These symbols do not exist in ESP32-S3 `esp32-wifi-lib`; on S3 the helper compiles to no-op stubs.
