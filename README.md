# Zero-AP High-Throughput ESP-NOW v2.0 & Live Video

Connectionless, **100% stock-firmware** Wi-Fi P2P transport & live video streaming on **ESP32-C6 / ESP32-S3** (ESP-IDF v5.4.5) and **Linux / Raspberry Pi** (`RPINOW` v2.0 integration).

## Verified Benchmarks (Seeed XIAO ESP32-C6 TX → XIAO ESP32-S3 RX)

All measurements taken on stock ESP-IDF v5.4.5 with zero Wi-Fi firmware modifications and zero SoftAP:

| Stage / Transport | Throughput | Packets/s | Loss | Speedup vs Default v2.0 |
|---|---|---|---|---|
| Default ESP-NOW v1.0 (`1M`, `250B`, `q=1`) | `0.47 Mbps` | 236 | 0 | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470B`, `q=1`) | `0.65 Mbps` | 55 | 0 | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`, `1,440B`) | `14.43 – 16.77 Mbps` | 1,253–1,456 | 0% | `22–26×` |
| **`fast_espnow` Unicast** (`HT40 MCS7 SGI`, Watermark `q=6..16`) | **`30.21 – 31.65 Mbps`** *(37.17 Mbps @ 8 dBm)* | **2,581+** | **0%** | **`46.5× – 48.7×`** |
| **`fast_espnow` Broadcast** (`HT40 MCS7 SGI`, Watermark `q=8..24`) | **`39.06 – 42.64 Mbps`** *(41.85 Mbps S3 RX)* | **3,321–3,559** | ~5.7% unpaced | **`60.1× – 65.6×`** |

### Live Camera Streaming (Zero SoftAP)
- **VGA (`640×480` MJPEG):** `28–30 FPS` on S3 Sense TX (`27.6 FPS / 3.95 Mbps` recorded to X390) → [`espnow-live-video/live_test.mp4`](espnow-live-video/live_test.mp4)
- **1080p (`1920×1080` MJPEG):** `23 FPS / 12.47 Mbps` over the air with `0` failed packets (`7.1 FPS / 5.37 Mbps` over C6 USB-Serial/JTAG to X390) → [`espnow-live-video/live_1080p.mp4`](espnow-live-video/live_1080p.mp4)

## Project Layout
- [`esp32-p2p-bench/main/fast_espnow.h`](esp32-p2p-bench/main/fast_espnow.h) & [`fast_espnow.c`](esp32-p2p-bench/main/fast_espnow.c) — Self-negotiating ESP-NOW v2.0 transport (NAN dual-end channel scan, `HELLO/HELLO_ACK` chip-capability exchange, 802.11k damped TPC, Watermark Batch-Refill, OLLA + ContRA rate adaptation, Gilbert-Elliott burst telemetry)
- [`espnow-live-video/`](espnow-live-video/) — Zero-AP live camera TX (XIAO ESP32S3 Sense) + USB Video RX Bridge (XIAO ESP32C6) + [`viewer.py`](espnow-live-video/viewer.py) (live MJPEG web viewer & MP4 recorder)
- [`include/espnow.h`](include/espnow.h) & [`src/espnow.c`](src/espnow.c) — Linux C library supporting both ESP-NOW v1.0 (`250B`) and v2.0 (`1,470B` multi-IE) frames
- [`rpinow/rpinow_v2.py`](rpinow/rpinow_v2.py) — Linux / Raspberry Pi Zero 2 W ESP-NOW v1.0 & v2.0 codec & `RPINOW`-compatible control helper

## Credits & References
- **[`chrmlinux/RPINOW`](https://github.com/chrmlinux/RPINOW)** — Inspired the Linux/Raspberry Pi stock-firmware `nl80211` `P2P-Device` Action Frame approach for AP-less bidirectional ESP-NOW communication.
- **Wi-Fi NAN (Wi-Fi Aware):** Camps-Mur et al., *Enabling Always-On Service Discovery: Wi-Fi Neighbor Awareness Networking (NAN)*, IEEE Wireless Communications, 2015 (`DOI: 10.1109/MWC.2015.7096294`).
- **OLLA / ContRA / LDMP-FEC:** Outer Loop Link Adaptation for low-latency XR/video, Contextual Bandits for 802.11ax, and Gilbert-Elliott burst-loss adaptive FEC (*Electronics*, 2025).
