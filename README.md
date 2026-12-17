# Zero-AP High-Throughput ESP-NOW v2.0 & Live Video (`fast_espnow`)

Connectionless, **100% stock-firmware** Wi-Fi P2P transport & zero-router live video streaming on **ESP32-C6 / ESP32-S3** (ESP-IDF v5.4.5).

## Key Highlights
- **No router, no SoftAP, no Wi-Fi firmware patches:** Runs on stock Espressif `esp_wifi` / `esp_now` v2.0.
- **Up to `32.19 Mbps` unicast / `42.64 Mbps` broadcast** (**46–65× faster** than default ESP-NOW v2.0's `0.65 Mbps`).
- **Self-negotiating PHY & MAC layer:**
  - **NAN-style Dual-End Channel Scan** (`HELLO` / `HELLO_ACK` joint channel scoring & chip-capability exchange)
  - **Watermark Batch-Refill Pipelining** (`q=6..16` unicast, `q=8..24` broadcast)
  - **OLLA + ContRA** adaptive rate control (`HT40 MCS7 SGI` ↔ `HT20 MCS7S` ↔ `11G` fallback)
  - **802.11k Damped TPC** (automatically scales TX power from `19.5 dBm` down to `10.0 dBm` at close range)
  - **Gilbert-Elliott** burst-loss telemetry
- **Zero-AP Live HD Video:** Demonstrated `1080p` MJPEG at **`23 FPS / 12.47 Mbps` over the air (`0` drops)** and 5 m live streaming.

## Benchmark Summary

Full details, logs, and recorded artifacts are compiled in [`BENCHMARKS.md`](BENCHMARKS.md).

| Test | Throughput | Speedup vs Default v2.0 |
| :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`) | `14.43 – 16.77 Mbps` | `22× – 26×` |
| **`fast_espnow` Unicast (Desk, `u.FL`, `-5 dBm`)** | **`30.21 – 32.19 Mbps`** (`~25.5 Mbps` avg, `4.36 ms` RTT) | **`46.5× – 49.5×`** |
| **`fast_espnow` Unicast (5 m, `10` APs, `-58 dBm`)** | **`15.39 – 17.35 Mbps` peak** (`~9.5–10.6 Mbps` avg) | **`~15× – 26×`** |
| **`fast_espnow` Broadcast (`HT40 MCS7 SGI`)** | **`39.06 – 42.64 Mbps`** | **`60.1× – 65.6×`** |

### Live Video Tests (`espnow-live-video`)
- **VGA (`640×480` MJPEG, desk):** `28–30 FPS` S3 TX → `23.4 FPS` avg / `27.6 FPS` (`3.95 Mbps`) recorded ([`live_test.mp4`](espnow-live-video/live_test.mp4))
- **1080p (`1920×1080` MJPEG, desk):** **`23 FPS / 12.47 Mbps`** over the air (`0` drops) → `7.1 FPS` avg / `5.76 Mbps` recorded over C6 USB-Serial/JTAG ([`live_1080p.mp4`](espnow-live-video/live_1080p.mp4))
- **1080p (`1920×1080` MJPEG, 5 m):** `3.4 FPS` avg (`8.2 FPS / 4.84 Mbps` peak, `RSSI -41` to `-62 dBm`) ([`live_5m.mp4`](espnow-live-video/live_5m.mp4), [`live_5m.jpg`](espnow-live-video/live_5m.jpg))

## Project Layout
- [`BENCHMARKS.md`](BENCHMARKS.md) — Complete compiled benchmark tables, 5 m tests, video recordings, and verification results.
- [`esp32-p2p-bench/`](esp32-p2p-bench/) — Benchmark firmware & [`fast_espnow.h`](esp32-p2p-bench/main/fast_espnow.h) / [`fast_espnow.c`](esp32-p2p-bench/main/fast_espnow.c) transport module.
- [`espnow-live-video/`](espnow-live-video/) — Zero-AP live camera TX (XIAO ESP32S3 Sense) + USB RX Bridge (XIAO ESP32C6) + [`viewer.py`](espnow-live-video/viewer.py) (web viewer & MP4 recorder).
- [`include/espnow.h`](include/espnow.h) & [`src/espnow.c`](src/espnow.c) — Linux raw `AF_PACKET` C library supporting ESP-NOW v1.0 (`250 B`) and v2.0 (`1,470 B` multi-IE) frames (`libespnow.a`).

## Quick Start

### 1. ESP32 Benchmark (`esp32-p2p-bench`)
```bash
source ~/esp/esp-idf-v5.4/export.sh
cd esp32-p2p-bench
idf.py set-target esp32c6   # or esp32s3
idf.py menuconfig           # P2P Benchmark Configuration -> Role (AP=RX / STA=TX), Mode (ESPNOW)
idf.py -p /dev/ttyACM0 flash monitor
```

### 2. Live Video (`espnow-live-video`)
Flash RX onto ESP32-C6 and TX onto ESP32-S3 Sense, then run the viewer on Linux:
```bash
python3 espnow-live-video/viewer.py --port /dev/ttyACM0
# Optional 10s MP4 recording:
python3 espnow-live-video/viewer.py --port /dev/ttyACM0 --record-seconds 10 --output out.mp4
```

### 3. Linux Raw `AF_PACKET` Library
```bash
make clean && make
```

## References
- **Wi-Fi NAN (Wi-Fi Aware):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`).
- **OLLA / ContRA / LDMP-FEC:** Outer Loop Link Adaptation for low-latency XR/video, Contextual Bandits for 802.11ax, and Gilbert-Elliott burst-loss adaptive FEC (*Electronics*, 2025).
