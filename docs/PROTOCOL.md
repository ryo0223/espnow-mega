# espnow-mega Wire Protocol & Link Adaptation Specification (v2)

This document defines the wire formats, intra-frame Forward Error Correction (FEC), adaptive MCS / bandwidth control, adaptive TX pacing, and latency telemetry used by `espnow-mega` across `esp32-p2p-bench`, `espnow-live-video`, and host tooling.

All multi-byte integer fields are **little-endian** and packed without padding (`__attribute__((packed))`).

## 1. Transport Layer & Linux/Pi Interoperability

- **ESP32-to-ESP32 Transport**: ESP-NOW v2.0 over 802.11 Vendor-Specific Action Frames (OUI `18:FE:34`, type `0x04`), supporting up to `1470` bytes per frame (`ESP_NOW_MAX_DATA_LEN_V2`). Falls back to ESP-NOW v1.0 (`250` bytes) when a peer advertises `espnow_ver == 1`.
- **Linux / Raspberry Pi Reception Scope**: Linux receivers can decode `espnow-mega` wire frames by capturing 802.11 Vendor-Specific Action Frames on the negotiated primary channel (via monitor-mode `AF_PACKET` as in `src/espnow.c`, or via `nl80211` `REGISTER_FRAME` as in RPINOW). Note that RPINOW operates over `nl80211` P2P action frames without PHY rate forcing; Linux/Pi integration is strictly for **wire-protocol reception and decoding**, not for speeding up RPINOW's TX path.
- **Regulatory Baseline**: All default TX power ceilings stay within standard TELEC / FCC limits (`<= 19.5 dBm` / `78` in `0.25 dBm` units), external u.FL antenna switching (`CONFIG_XIAO_C6_RF_SWITCH`) defaults to disabled (`n`), and peer MAC addresses default to the locally-administered placeholder `02:00:00:00:00:01`.

## 2. Control Packet (`FNOW`)

Used for rendezvous handshake (`HELLO` / `HELLO_ACK` on Ch 11 at 6 Mbps 11g), periodic link feedback (`FEEDBACK` every 500 ms), and nonce-correlated Control RTT probing (`RTT_PING` / `RTT_PONG`).

- Magic: `0x464E4F57` (`"FNOW"`)
- Message types: `1 = HELLO`, `2 = HELLO_ACK`, `3 = FEEDBACK`, `4 = RTT_PING`, `5 = RTT_PONG`

### 2.1 Benchmark Control Packet (`fast_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK` |
| 5 | 1 | `uint8` | `primary_ch` | Agreed primary channel (1, 6, or 11) |
| 6 | 1 | `uint8` | `second_ch` | `wifi_second_chan_t` (`0=NONE`, `1=ABOVE`, `2=BELOW`) |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..7`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | Current/target TX power in `0.25 dBm` units (`40..78`) |
| 9 | 1 | `int8` | `measured_rssi` | RX measured RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 2 | `uint16` | `rx_mbps_x100` | RX goodput * 100 (`FEEDBACK`) |
| 14 | 2 | `uint16` | `rx_drops` | Sequence drops in last 500 ms window |
| 16 | 8 | `uint16[4]` | `ch_scores` | Interference scores `[Ch1+, Ch6+, Ch6-, Ch11-]` |
| 24 | 8 | `struct` | `caps` | `chip_model`, `espnow_ver`, `max_mtu`, `cap_flags` (`bit0=HT40`, `bit1=11AX_HE`, `bit2=5GHZ`, `bit3=LR`, `bit4=RTT_PROBE`) |
| 32 | 1 | `uint8` | `max_burst_drop` | Max consecutive drop burst in window |
| 33 | 1 | `uint8` | `rec_fec_k` | Recommended FEC block data count `K` (`4..12`, typically `8` or `10`) |

### 2.2 Video Control Packet (`vid_ctrl_pkt_t`)

| Offset | Size | Type | Field | Description |
| :--- | :--- | :--- | :--- | :--- |
| 0 | 4 | `uint32` | `magic` | `0x464E4F57` (`"FNOW"`) |
| 4 | 1 | `uint8` | `msg_type` | `1=HELLO`, `2=HELLO_ACK`, `3=FEEDBACK` |
| 5 | 1 | `uint8` | `primary_ch` | Agreed primary channel |
| 6 | 1 | `uint8` | `second_ch` | Secondary channel offset |
| 7 | 1 | `uint8` | `agreed_rung` | Initial rate ladder index (`0..7`) |
| 8 | 1 | `int8` | `tx_pwr_qdbm` | TX power in `0.25 dBm` units |
| 9 | 1 | `int8` | `measured_rssi` | RX RSSI (dBm) |
| 10 | 1 | `int8` | `noise_floor` | RX noise floor (dBm) |
| 11 | 1 | `uint8` | `agreed_bw` | `WIFI_BW_HT20` or `WIFI_BW_HT40` (derived from `agreed_rung`) |
| 12 | 8 | `uint16[4]` | `ch_scores` | Dual-end channel scores |
| 20 | 2 | `uint16` | `rx_fps_x10` | Live RX FPS * 10 |
| 22 | 2 | `uint16` | `rx_fec_recovered` | FEC-recovered chunks in last 500 ms window |
| 24 | 2 | `uint16` | `rx_frames_dropped` | Incomplete frames dropped in last 500 ms window |
| 26 | 2 | `uint16` | `rx_reasm_p95_ms` | 95th percentile RX frame reassembly latency (ms) over a 2.0 s rolling window (`>= 8` frames; `0` if insufficient samples) |

### 2.3 Benchmark Isolated Control RTT Probe (`fast_rtt_pkt_t`)

Sent out-of-band by `esp32-p2p-bench` TX every `50 ms` (`20 Hz`, `16` bytes, `< 2.5 kbps`) when the peer advertises `FAST_CAP_RTT_PROBE` (`1 << 4`) in `HELLO_ACK.caps.cap_flags`. Control RTT (`RTT_PING` -> `RTT_PONG`) is correlated 1:1 by `nonce` without relying on `esp_now_send_cb` arrival order.

- **Data-metric isolation & timeout recovery**: Before transmitting a `RTT_PING`, TX briefly drains data `inflight` to `0`, sets `probe_in_flight = true`, sends the single 16-byte probe, and awaits its `tx_send_cb` completion (`~0.3 ms` per `50 ms` interval, `~0.6%` air pause). If the probe callback does not arrive within `50 ms`, TX marks `probe_timed_out` (incrementing `probe_fail`) and **keeps data TX paused** until either the delayed probe callback arrives (resuming cleanly with `inflight == 0`) or the 2.0 s watchdog triggers a full re-handshake reset. Thus `inflight` never leaks and probe/data callbacks are never misattributed.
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

Header size: **24 bytes** sent from the ESP32-C6 RX bridge to `viewer.py`.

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

| Rung | Name | Mode | PHY Rate | Nominal Air Time (`pkt_us`) | Control RTT Ref (`2*pkt_us + 2000`) | Min SNR (dB) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 0 | `HT20 MCS0` | HT20 | MCS0 LGI | 2300 | 6600 µs | 0 |
| 1 | `HT20 MCS1` | HT20 | MCS1 LGI | 1350 | 4700 µs | 8 |
| 2 | `HT20 MCS3` | HT20 | MCS3 LGI | 850 | 3700 µs | 14 |
| 3 | `11G 36M` | 11G | 36 Mbps | 750 | 3500 µs | 17 |
| 4 | `HT20 MCS5` | HT20 | MCS5 LGI | 650 | 3300 µs | 20 |
| 5 | `HT20 MCS7S` | HT20 | MCS7 SGI | 550 | 3100 µs | 24 |
| 6 | `HT40 MCS5` | HT40 | MCS5 LGI | 480 | 2960 µs | 27 |
| 7 | `HT40 MCS7S` | HT40 | MCS7 SGI | 420 | 2840 µs | 30 |

### 6.2 Fast-Down / Slow-Up Hysteresis Policy

Evaluated every **500 ms** epoch using a **2.0 s rolling time window** for latency percentiles (`~40` samples at `20 Hz` in `esp32-p2p-bench`, requiring `n >= 20` valid samples before RTT gating acts; `>= 8` frames in `espnow-live-video`):

- **Fast-Down**: Step down immediately (1 rung, or 2 rungs on severe loss) if:
  - Epoch data PER `>= 15%` (or `>= 35%` -> 2-rung drop), OR
  - **Control RTT bloat** (`esp32-p2p-bench`, when RTT gating is active and `n >= 20`): rolling 2.0 s `ctrl_rtt_p95_us > 3 * ctrl_rtt_ref_us`, OR
  - **RX reassembly bloat** (`espnow-live-video`): rolling 2.0 s `rx_reasm_p95_ms > 0.75 * CONFIG_VIDEO_FRAME_DEADLINE_MS` (when `>= 8` frames in window), OR
  - Effective SNR (`base_snr + olla_offset`) drops below the current rung's `min_snr_db`.
  - Resets `clean_epochs = 0` and sets a holdoff window (`2` epochs) before any step-up.
- **Slow-Up (Hysteresis)**: Step up by at most **1 rung** only when:
  - At least `4` consecutive clean epochs (`2.0 s`) have elapsed with data PER `< 2%`, AND
  - Effective SNR exceeds `next_rung.min_snr_db + 3 dB` (hysteresis margin), AND
  - (`esp32-p2p-bench`) either RTT gating is disabled (legacy RX / `ctrl_rtt_ref_us == 0`), OR `n >= 20` and rolling 2.0 s `ctrl_rtt_p95_us <= 2 * ctrl_rtt_ref_us`; (`espnow-live-video`) `rx_reasm_p95_ms == 0 || rx_reasm_p95_ms <= 0.5 * CONFIG_VIDEO_FRAME_DEADLINE_MS`.
- **HT40 <-> HT20 Switching & Initial HT20 Session Cap**:
  - Initial `agreed_bw` is always derived directly from `rate_ctrl_rung_is_ht40(agreed_rung)` so `agreed_bw` and `agreed_rung` never disagree.
  - **Initial HT40 session** (`agreed_bw == WIFI_BW_HT40`, initial SNR `>= 27 dB`): because an 802.11n HT40 RX listens on both its primary 20 MHz channel and the combined 40 MHz channel, TX can step down from rung 6–7 (`HT40`) to rung 0–5 (`HT20`, `BW_HT20_DOWN`) and later step back up to `HT40` (`BW_HT40_UP`) without breaking reception.
  - **Initial HT20 session** (`agreed_bw == WIFI_BW_HT20`, e.g. initial SNR `< 27 dB`, including `25–26 dB`): RX configures its radio for 20 MHz and cannot decode 40 MHz frames, so TX caps `max_rung = 5` (`HT20 MCS7S`) and `BW_HT40_UP` is intentionally unreachable for the lifetime of that session (promoting to HT40 requires a re-handshake).

## 7. Video Adaptive TX Pacing, Stale-Frame Drop & Dynamic Quality

- **Adaptive TX Pacing (`vid_pacing_compute_us`, `CONFIG_VIDEO_TX_PACING_ADAPTIVE=y` default)**:
  - **Clean high-rung link (`rung >= 6`, `PER < 2%`)**: `pace_us = 0 µs` (watermark-driven pipelining, preserving near-range throughput without artificial cap).
  - **Mild / moderate loss (`rung >= 6`, `PER 2%–8%` / `>= 8%`)**: `pace_us = 200 µs` / `350 µs` using token-bucket advancement (`next_pace_us += pace_us`).
  - **Lower rungs (`rung 0..5`)** or when adaptive pacing is disabled: uses the rate ladder's `pkt_us` (`550..2300 µs` for rungs `0..5`, `480 / 420 µs` for rungs `6 / 7`).
- **Immediate Stale-Frame Drop**: If sending a frame exceeds `CONFIG_VIDEO_FRAME_DEADLINE_MS` (default `120 ms`), TX re-checks the deadline before pacing, immediately after pacing sleep, during watermark wait, and right before `esp_now_send()`, aborting both data and parity loops cleanly and grabbing the latest camera frame (`CAMERA_GRAB_LATEST`).
- **Dynamic Resolution & Quality Tiers (`vid_adapt.c`, evaluated every 500 ms epoch)**:
  - **Tier 2 (`FHD 1920x1080`)**: Q `16..24`
  - **Tier 1 (`HD 1280x720`)**: Q `14..26`
  - **Tier 0 (`VGA 640x480`)**: Q `12..28`
  - **Congested condition**: `PER >= 8.0%` OR `stale_drops >= 2` OR `(rx_fps_x10 > 0 && rx_fps_x10 < 80)` (`< 8.0 FPS`) OR `tx_rung <= 3`.
  - **Clean condition**: `PER < 2.5%` AND `stale_drops == 0` AND `rx_fps_x10 >= 140` (`>= 14.0 FPS`) AND `tx_rung >= 5`.
  - **Adaptation order**: Q-factor adjusts first (`+3` per congested epoch up to `q_max`; `-2` after `3` clean epochs down to `q_min`). Resolution downgrades by 1 tier only when Q is saturated at `q_max` and `bad_epochs >= 3` (resetting Q to `18`). Resolution upgrades by 1 tier only when Q is at `q_min`, `clean_epochs >= 6`, and `tx_rung >= 6` (HT40, resetting Q to `20`).

## 8. Distance-Sweep CSV Telemetry Format

`esp32-p2p-bench` emits a machine-parseable line every 500 ms (where `rtt_p50_us`, `rtt_p95_us`, `rtt_p99_us` are the 2.0 s rolling Control RTT percentiles, and `probe_ok`/`probe_fail` are per-epoch probe completions/timeouts):

```text
CSV,<uptime_ms>,<ch>,<bw>,<mcs_name>,<goodput_mbps>,<ok>,<fail>,<per_pct>,<rtt_p50_us>,<rtt_p95_us>,<rtt_p99_us>,<rssi_dbm>,<snr_db>,<tx_pwr_dbm>,<action>,<probe_ok>,<probe_fail>
```

Captured and aggregated by `tools/distance_sweep.py` (which accepts both 16-column legacy and 18-column v2 CSV rows).

## 9. ESP32-C6 Hardware Debug Statistics (Debug Only)

Both `esp32-p2p-bench` (`CONFIG_BENCH_HW_STATS_DEBUG`) and `espnow-live-video` (`CONFIG_VIDEO_HW_STATS_DEBUG`) provide an optional debug logger (**disabled by default**) using ESP-IDF v5.4's `esp_wifi_he_private.h`:

- `esp_wifi_get_tx_statistics()` (BE + VO): `tx_succ`, `retry_edca`, `collision`, `timeout`, `tx_no_mem`, `fail`
- `esp_wifi_get_rx_statistics(0)`: `ht`, `ht_retry`, `ht_noeb`, `legacy`
- `esp_test_get_rx_error_occurs()` & `esp_test_get_hw_rx_statistics()`: `rx_fcs_err` (CRC/FCS), `rx_abort`, `nrx_err_pwrdrop`, `nrx_htsig_err`, `rx_buf_fullcnt`, `rx_fifo_ovfcnt`

**Target restriction**: Available on **ESP32-C6 (`SOC_WIFI_HE_SUPPORT`) only**. These symbols do not exist in ESP32-S3 `esp32-wifi-lib`; on S3 the helper compiles to no-op stubs.
