# Zero-AP High-Throughput ESP-NOW v2.0 & Live Video (`fast_espnow`)

Connectionless, **100% stock-firmware** Wi-Fi P2P transport & zero-router live video streaming on **ESP32-C6 / ESP32-S3** (ESP-IDF v5.4.5).

## Key Highlights
- **No router, no SoftAP, no Wi-Fi firmware patches:** Runs on unmodified stock Espressif `esp_wifi` / `esp_now` v2.0 libraries.
- **Up to `32.19 Mbps` unicast / `42.64 Mbps` broadcast peak at desk range** (`~25.5 Mbps` unicast avg at desk; **`15.39–17.35 Mbps` peak / `~9.5–10.6 Mbps` avg at 5 m** in a congested 10-AP room — **15–26× faster** at 5 m, **46–65× peak** at desk vs default ESP-NOW v2.0's `0.65 Mbps`).
- **Self-negotiating PHY & MAC layer:**
  - **NAN-style Dual-End Channel Scan** (`HELLO` / `HELLO_ACK` joint channel scoring & chip-capability exchange)
  - **Watermark Batch-Refill Pipelining** (`q=6..16` unicast, `q=8..24` broadcast)
  - **OLLA + ContRA** adaptive rate control (`HT40 MCS7 SGI` ↔ `HT20 MCS7S` ↔ `11G` fallback)
  - **RSSI-feedback damped TPC (802.11k-inspired)** (scales TX power from `19.5 dBm` down to `10.0 dBm` at close range)
  - **Gilbert-Elliott** burst-loss telemetry
- **Zero-AP Live HD Video:** Demonstrated `1080p` MJPEG at **`23 FPS / 12.47 Mbps` over the air (`0` drops)** at desk range, and 5 m live streaming (`3.4 FPS` avg / `8.2 FPS` peak).

## Benchmark Summary

Full details, logs, and recorded artifacts are compiled in [`BENCHMARKS.md`](BENCHMARKS.md).

> **Note (pre-v2 baseline):** The throughput and video numbers below were measured on the pre-v2 (v0.0.1, FEC-off) firmware before re-benchmarking v2. Enabling v2 intra-frame `RS(K, 2)` FEC in `espnow-live-video` adds ~20% (`K=10`) to ~25% (`K=8`) parity airtime overhead in exchange for single/double-packet loss recovery.

| Test | Throughput | Speedup vs Default v2.0 |
| :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`) | `14.43 – 16.77 Mbps` | `22× – 26×` |
| **`fast_espnow` Unicast (Desk, `u.FL`, `-5 dBm`)** | **`30.21 – 32.19 Mbps` peak** (`~25.5 Mbps` avg, `4.36 ms` RTT) | **`46.5× – 49.5×` peak** |
| **`fast_espnow` Unicast (5 m, `10` APs, `-58 dBm`)** | **`15.39 – 17.35 Mbps` peak** (`~9.5–10.6 Mbps` avg) | **`~15× – 26×`** |
| **`fast_espnow` Broadcast (Desk, `HT40 MCS7 SGI`, `~5.7%` unpaced loss)** | **`39.06 – 42.64 Mbps`** *(41.85 Mbps S3 RX)* | **`60.1× – 65.6×` peak** |

### Live Video Tests (`espnow-live-video`)
- **VGA (`640×480` MJPEG, desk):** `28–30 FPS` S3 TX → `23.4 FPS` avg / `27.6 FPS` (`3.95 Mbps`) recorded ([`live_test.mp4`](espnow-live-video/live_test.mp4))
- **1080p (`1920×1080` MJPEG, desk):** **`23 FPS / 12.47 Mbps`** over the air (`0` drops) → `7.1 FPS` avg / `5.76 Mbps` recorded over C6 USB-Serial/JTAG ([`live_1080p.mp4`](espnow-live-video/live_1080p.mp4))
- **1080p (`1920×1080` MJPEG, 5 m):** `3.4 FPS` avg (`8.2 FPS / 4.84 Mbps` peak, `RSSI -41` to `-62 dBm`, wireless-link-bound) ([`live_5m.mp4`](espnow-live-video/live_5m.mp4), [`live_5m.jpg`](espnow-live-video/live_5m.jpg))

## Project Layout
- [`BENCHMARKS.md`](BENCHMARKS.md) — Complete compiled benchmark tables, 5 m tests, video recordings, and verification results.
- [`esp32-p2p-bench/`](esp32-p2p-bench/) — Benchmark firmware & [`fast_espnow.h`](esp32-p2p-bench/main/fast_espnow.h) / [`fast_espnow.c`](esp32-p2p-bench/main/fast_espnow.c) transport module.
- [`espnow-live-video/`](espnow-live-video/) — Zero-AP live camera TX (XIAO ESP32S3 Sense) + USB RX Bridge (XIAO ESP32C6) + [`viewer.py`](espnow-live-video/viewer.py) (web viewer & MP4 recorder).
- [`include/espnow.h`](include/espnow.h) & [`src/espnow.c`](src/espnow.c) — Linux raw `AF_PACKET` C library supporting ESP-NOW v1.0 (`250 B`) and v2.0 (`1,470 B` multi-IE) frames (built via `make` into `libespnow.a`).

## Quick Start

### 1. ESP32 Benchmark (`esp32-p2p-bench`)
```bash
source ~/esp/esp-idf-v5.4/export.sh
cd esp32-p2p-bench
idf.py set-target esp32c6   # or esp32s3
idf.py menuconfig
```
In `P2P Benchmark Configuration`:
- **Node Role:** `SoftAP (Receiver)` for RX, `STA (Transmitter)` for TX
- **Transport Mode:** `High-Rate ESP-NOW (No SoftAP)`
- **Peer RX MAC address (`CONFIG_PEER_MAC`):** Replace the placeholder (`02:00:00:00:00:01`) with your receiver board's Wi-Fi MAC address (printed on RX boot).
- **Seeed XIAO ESP32-C6 RF switch (`CONFIG_XIAO_C6_RF_SWITCH`):** Default is **disabled (`n`)** so non-XIAO ESP32-C6 boards do not drive `GPIO3`/`GPIO14`. Enable only on Seeed XIAO ESP32-C6 when using an approved external u.FL antenna.

Then flash & monitor:
```bash
idf.py -p /dev/ttyACM0 flash monitor
```

### 2. Live Video (`espnow-live-video`)
Install host prerequisites on Linux:
```bash
pip install pyserial
# Optional (required only for --record-seconds MP4 recording):
sudo apt install ffmpeg
```
Flash **RX Bridge** onto ESP32-C6 first and note its MAC address from serial monitor:
```bash
cd espnow-live-video
idf.py set-target esp32c6
idf.py menuconfig   # ESP-NOW Live Video Config -> Device Role: RX (enable CONFIG_XIAO_C6_RF_SWITCH only on XIAO C6 + u.FL)
idf.py -p /dev/ttyACM0 flash monitor
```
Flash **Camera TX** onto XIAO ESP32-S3 Sense:
```bash
idf.py set-target esp32s3
idf.py menuconfig   # ESP-NOW Live Video Config -> Device Role: TX, set CONFIG_PEER_MAC to C6 RX MAC
idf.py -p /dev/ttyACM1 flash monitor
```
Run the viewer on Linux:
```bash
python3 espnow-live-video/viewer.py --port /dev/ttyACM0
# Optional 10s MP4 recording (requires ffmpeg):
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --record-seconds 10 --output out.mp4
```

### 3. Linux Raw `AF_PACKET` Library
```bash
make clean && make
```
*(Note: raw `AF_PACKET` injection/capture on Linux requires root or `CAP_NET_RAW` and a Wi-Fi interface/driver supporting monitor mode.)*

### Hardware Debug Statistics (ESP32-C6 Only)

For diagnosing 5m drop causes (collisions, EDCA retries, ACK timeouts, FCS/CRC errors, PHY aborts, RX buffer overflows), enable `CONFIG_BENCH_HW_STATS_DEBUG` or `CONFIG_VIDEO_HW_STATS_DEBUG` in `idf.py menuconfig` (**disabled by default**, debug only). Uses `esp_wifi_he_private.h` (`esp_wifi_get_tx_statistics`, `esp_wifi_get_rx_statistics`, `esp_test_get_rx_error_occurs`, `esp_test_get_hw_rx_statistics`) and is supported on **ESP32-C6 only** (unavailable on ESP32-S3). See [docs/PROTOCOL.md](docs/PROTOCOL.md) for wire protocol, FEC, and adaptive pacing details.

## Regulatory Notice
This project uses only unmodified stock Espressif ESP-IDF Wi-Fi / ESP-NOW APIs and does not patch radio firmware. However, external u.FL antennas (`CONFIG_XIAO_C6_RF_SWITCH`), TX power (`esp_wifi_set_max_tx_power`), channel selection, and HT40 bandwidth must comply with your local RF regulations. In Japan (TELEC / 技適), use only certified module + antenna combinations and configure the appropriate country code via `esp_wifi_set_country()`.

## Design Notes & References
- **Wi-Fi NAN (Wi-Fi Aware):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`).
- **Rate Control & Telemetry Concepts:** Outer Loop Link Adaptation (OLLA), contextual-bandit rate selection (ContRA), RSSI-feedback damped TPC (802.11k-inspired), and Gilbert-Elliott two-state burst-loss telemetry.

## License
Licensed under the Apache License 2.0. See [LICENSE](LICENSE).
