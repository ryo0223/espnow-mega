# `espnow-mega` Verified Test & Benchmark Results

> **Release Scope:** Includes verified **`2026-12-25` (Ch 13 Unicast ESP-IDF v5.4.5 vs v6.1.1 A/B, `C6 TX → S3 RX`)**, **`2026-12-24` (SIMD `mega_vec` FEC microbenchmarks)**, **`2026-12-23` (`v0.1.0` unified / `v0.0.5`)**, **`2026-12-21`**, **`v0.0.4` (2026-12-20)**, **`v0.0.3` (2026-12-19)**, and **`v0.0.2` (2026-12-18)** benchmark results alongside the historical `v0.0.1` (`c867d1c`, FEC-off) baseline. Most older video recordings in Section 3 are from `v0.0.1` (FEC-off); enabling intra-frame `RS(K, 2)` FEC in `espnow-live-video` adds ~20% (`K=10`) to ~25% (`K=8`) parity airtime overhead to recover 1–2 lost chunks per block. **Measurement Note:** Keep `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG=n` (default) during throughput benchmarks; enabling ESP32-C6 HW debug statistics adds per-frame Wi-Fi MAC ISR overhead that degrades 5 m throughput to `1.4 – 1.8 Mbps`. *(Naming note: historical sections below reference the app-level `CONFIG_BENCH_HW_STATS_DEBUG` / `CONFIG_VIDEO_HW_STATS_DEBUG` options, which now `select CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG` in `espnow_mega_core`.)* Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX`) and `tools/pi-rx` macro-diversity RX were merged on `2026-12-24`; they are covered by host unit tests, with no dedicated on-air throughput/latency benchmark table recorded yet.

All tests below were run on **100% stock ESP-IDF v5.4.5** firmware (no modified Wi-Fi binary blobs or kernel patches) unless noted otherwise — the `2026-12-25` Ch 13 Unicast A/B additionally runs **ESP-IDF v6.1.1** on the same `C6 TX → S3 RX` setup — using:
- **Seeed XIAO ESP32-C6** (`BASE MAC 10:bd:a3:xx:xx:xx`, `GPIO3=0` RF switch enable, `GPIO14=1` external u.FL antenna unless noted)
- **Seeed XIAO ESP32-S3 Sense** (`MAC 90:70:69:xx:xx:xx`, OV3660 camera, 8 MB Octal PSRAM, external u.FL antenna)
- **Host:** ThinkPad X390 (Debian Linux, `ffmpeg 7.1.5`)

---

## 1. Transport Throughput & Latency (Desk / Close Distance)

`esp32-p2p-bench` — C6 TX → S3 RX, 2.4 GHz Channel 11, `1,470 B` payload (ESP-NOW v2.0) unless noted:

| Stage / Transport | Throughput | Packets/s | Loss | RTT | Speedup vs Default v2.0 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Default ESP-NOW v1.0 (`1M`, `250 B`, `q=1`) | `0.47 Mbps` | 236 | 0% | — | `0.7×` |
| Default ESP-NOW v2.0 (`1M`, `1,470 B`, `q=1`) | `0.65 Mbps` | 55 | 0% | — | `1.0×` *(baseline)* |
| SoftAP + UDP (lwIP, `HT40`, `1,440 B`) | `14.43 – 16.77 Mbps` | 1,253–1,456 | 0% | — | `22× – 26×` |
| **`fast_espnow` Unicast** (Desk, `HT40 MCS7 SGI`, Watermark `q=6..16`) | **`30.21 – 31.65 Mbps`** | **2,581+** | **0%** | **`4.49 – 4.68 ms`** | **`46.5× – 48.7×`** |
| **`fast_espnow` Broadcast** (Desk, `HT40 MCS7 SGI`, Watermark `q=8..24`) | **`39.06 – 42.64 Mbps`** *(41.85 Mbps S3 RX)* | **3,321–3,559** | ~5.7% unpaced | — | **`60.1× – 65.6×`** |

### Close-Distance Retest with Full Self-Negotiation (`GPIO14=1` u.FL, `12` nearby APs)
- **Handshake:** `RX_RSSI = -5 dBm` → `Ch 11 (HT40)` | `HT40 MCS7S` | RSSI-feedback damped TPC (802.11k-inspired) lowered `TX_PWR = 10.0 dBm`
- **Peak:** **`32.19 Mbps`** (`ok=1379, fail=0`, `rtt=4.365 ms`, `effSNR=76 dB`)
- **Average (19 windows):** **~25.5 Mbps** (`16.60 – 32.19 Mbps`), locked 100% on `HT40 MCS7S` (`fail=0` on 16 of 19 windows)

---

## 2. 5-Meter Distance Test (Noisy 2.4 GHz Room, `10` Nearby APs)

`esp32-p2p-bench` — C6 TX → S3 RX at ~5 m (`Ch 11`, `RX_RSSI = -58 dBm`, RSSI-feedback damped TPC at `19.5 dBm`):

| Antenna Config | Peak | Average / Range | Rate Behavior |
| :--- | :--- | :--- | :--- |
| Ceramic (`GPIO14=0`) | **`17.35 Mbps`** (`ok=743, fail=0`, `rtt=5.16 ms`) | **~10.6 Mbps** (`10.3 – 17.35 Mbps` typical) | OLLA/ContRA stepped `HT40 MCS7S` ↔ `HT20 MCS7S` ↔ `11G 36M` on interference bursts |
| External u.FL (`GPIO14=1`) | **`15.39 Mbps`** (`ok=663, fail=0`, `rtt=10.5 ms`) | **~9.5 Mbps** (`5.03 – 15.39 Mbps`) | Stayed on `HT40 MCS7S` ↔ `HT20 MCS7S` |

**Takeaway:** Even at 5 m in a congested 10-AP 2.4 GHz room, `fast_espnow` stays **15–26× faster** than default ESP-NOW v2.0 (`0.65 Mbps`) and retains comfortable headroom for `4–6 Mbps` `1080p30` / `720p60` H.264.

---

### `v0.0.5` / `v0.1.0` Verified Results (2026-12-23, HW Debug Stats OFF)

Hardware-verified on the unified firmware (`espnow-mega-unified`, `v0.1.0`), one image per role: XIAO ESP32-C6 RX (Bench/Video/Still RX) and XIAO ESP32-S3 Sense TX (Bench/Video/Still TX). `v0.0.5` was a behavior/fix release (CCA-aware rate control + TPC decoupling, OTA BEGIN/COMMIT handshake, remote app-mode/bonding, robust console, still ACK race + post-OTA re-handshake); neither release adds a new desk/5 m throughput sweep — the latest throughput numbers remain the `v0.0.4` / `2026-12-21` tables above and below.

| Scenario | Firmware | Config / Conditions | Result | Label |
| :--- | :--- | :--- | :--- | :--- |
| **Unified image size (C6 RX / S3 TX)** | `v0.1.0` | `espnow-mega-unified` build outputs (`build-unified-c6`, `build-unified-s3`) | **`940,848 B` / `941,776 B`** (~`941 KB`, ~`48%` of the `1,966,080 B` `0x1E0000` OTA slot) | Measured binary size; slot size code-derived (`partitions_ota.csv`) |
| **Still Photo (QXGA JPEG)** | `v0.1.0` unified | Hardware-verified `2026-12-23`; `RSSI -61 dBm`, `HT40 MCS7L`, `PER 0%` | **`187.9 KB` in `81 ms`** (**`19.00 Mbps`**) | Measured |
| **Live 720p video** | `v0.1.0` unified | Hardware-verified `2026-12-23` | **~`30 FPS`** | Measured |
| **Runtime mode switching** | `v0.1.0` unified | Local `mode bench\|video\|still\|reset` and remote `remote mode ...` | **All switches verified** (NVS-persisted; auto-reboot on change) | Measured |
| **Wireless OTA** | `v0.1.0` unified | Unified images, hardware-verified `2026-12-23` | **Verified** | Measured |
| **Rate control CCA hint + TPC decoupling** | `v0.0.5` | `LINK_OBS_CCA` hint (inflated airtime + elevated RTT p50) suppresses goodput-reversal/soft-cap strikes at `PER < 2%`; `tx_tpc_is_probing` excludes experimental TX power-backoff from cap strikes | Behavior change (no new throughput sweep) | Code-derived (`rate_ctrl.c`, `link_obs.c`, `tx_tpc.h`) |
| **OTA BEGIN/COMMIT handshake** | `v0.0.5` | `600 ms` BEGIN retry / `15 s` budget, `6 Mbps` fallback after 5 attempts, pre-erase progress ACK + `4 s` retry defer, `1 s` COMMIT retry / `12.5 s` budget | Survives saturated TX queue | Code-derived (`ota_proto.h`, `ota_mgr.c`) |

`v0.0.5` also fixed the still-photo ACK timing race (cached/resent ACKs by `photo_id`), added post-OTA/dead-link re-handshake with rendezvous fallback, peer resolution/bonding (`explicit → linked → last_peer`), and robust console commands (`ota ping`/`PONG`, fast `BAD_CMD`).

---

### `2026-12-25` ESP-IDF v5.4.5 vs v6.1.1 Unicast A/B (Ch 13, C6 TX → S3 RX)

`esp32-p2p-bench` **Unicast** (`1:1`, ACK/retry enabled, `CONFIG_BENCH_TX_BROADCAST=n`), **XIAO ESP32-C6 TX → XIAO ESP32-S3 RX** (both external u.FL), `Ch 13` fixed (`HT40 MCS7S`, rung 12, SGI), `1,470 B` MTU (`1,458 B` net payload), `HT40` watermarks `high_wm=20 / low_wm=12`, `15.00 dBm` TPC settled, `RSSI -52..-51 dBm`, `NF -98..-99 dBm`, `SNR 50–52 dB`, `air=0.75–0.76x (CLEAN)`, `FEC RS(12,0)` M=0 bypass (`rec=0`), `120 × 0.5 s` windows (`60 s`), `120/120` windows `HOLD` at `HT40 MCS7S`.

| ESP-IDF | Direction / Channel | Average | Min | Max | Packets/s | PER | Loss |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **ESP-IDF v5.4.5** | C6 TX → S3 RX, `Ch 13` Unicast, `60 s` | **`48.23 Mbps`** (`48.233`) | `44.01 Mbps` | **`49.90 Mbps`** | `4,140` | `0.0004%` | `1` fail / `248,409` pkts |
| **ESP-IDF v6.1.1** | C6 TX → S3 RX, `Ch 13` Unicast, `60 s` | **`48.23 Mbps`** (`48.228`) | `46.24 Mbps` | **`49.47 Mbps`** | `4,140` | `0.0008%` | `2` fail / `248,424` pkts |

- **Result:** ESP-IDF v6.1.1 matches v5.4.5 within **`0.01%`** (`48.228` vs `48.233 Mbps` avg) on the same `C6 TX → S3 RX` unicast link.
- **Direction / ceiling note:** This `48.23 Mbps` result is **C6 TX → S3 RX** (dual-core S3 receiver path, `high_wm=20/12`, CCA-aware rate control, clean Ch 13, ~`90%` of the theoretical ~`50–55 Mbps` non-aggregated 802.11n HT40 MCS7S Action-frame ceiling), whereas the `33.24 Mbps` 5-min headline (`2026-12-21`) was **S3 TX → C6 RX** (single-core C6 RX ceiling ~`37 Mbps`).

---

### `v0.0.4` Verified Benchmarks (2026-12-20, HW Debug Stats OFF)

`esp32-p2p-bench` — C6 TX (USB, external u.FL `GPIO14=1`) → S3 RX (power-only, external u.FL), 2.4 GHz JP `Ch 13` fixed (`CONFIG_FIXED_CHANNEL=13`), uncapped adaptive rate control + TPC + adaptive FEC, `1,470 B` ESP-NOW v2.0, `CONFIG_BENCH_HW_STATS_DEBUG=n`, `60 s` runs (`build-wake2` = `9030598` + idle-sleep wake fix):

| Scenario | Firmware | Channel / Config | Average | After 15 s | Peak / Max | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **1 m Unicast (Adaptive)** | **`v0.0.4`** | `Ch 13` fixed, uncapped adaptive, `60 s` | **`33.16 Mbps`** | `31.75 Mbps` | **`45.48 Mbps`** | `HT40 MCS7S`, `fail=0`, `air=0.80x` |
| **5 m Unicast (Adaptive)** | **`v0.0.4`** | `Ch 13` fixed, uncapped adaptive, `60 s` | **`30.11 Mbps`** | `31.49 Mbps` | **`36.23 Mbps`** | Uncapped adaptive (no manual `MAX_RUNG` cap) |
| **ESP-NOW OTA (C6 USB → S3 RX)** | **`v0.0.4`** | Binary pipelined (`1440 B`, AIMD, 64 KB block pre-erase) | **`224.8 KB/s`** | — | — | `813,472 B` verified & committed in `3.53 s` |
| **1 m Unicast (Auto Channel)** | **`v0.0.4`** | Auto channel (selected Ch 13), uncapped adaptive, `5 min` | **`33.16 Mbps`** | `33.93 Mbps` | **`41.92 Mbps`** | Zero channel-retreat false-fires |
| **1 m Unicast (FEC Early Recovery)** | **`v0.0.4`** | Ch 13, bench-unicast FEC early recovery, `5 min` | **`33.00 Mbps`** | — | — | Boundary-environment insurance; no stable-link gain vs auto-channel run |
| **1 m Unicast (Pipeline Watermarks)** | **`v0.0.4`** | Ch 13, larger TX watermarks + async log + dynamic RTT probe, `5 min` | **`32.31 Mbps`** | `32.34 Mbps` | **`41.35 Mbps`** | Mid-run environmental collapse (min `0.80 Mbps`); same-condition `MCS7S` `35.06 → 36.39 Mbps` (`+1.33 Mbps`) |
| **1 m Unicast (Candidates 3+4 + Chan Fix)** | **`v0.0.4`** | Ch 13 fixed, C6 TX USB → S3 RX power-only, `60 s` | **`28.42 Mbps`** | `29.03 Mbps` | **`31.79 Mbps`** | `MCS5L` residence, `CLEAN` regime; candidate 3 RETRY down-probe not triggered in clean regime |

- **Same-day 1 m progression (`2026-12-20`, Ch 13 fixed, `60 s`, uncapped adaptive):** `26.23 Mbps` → `29.21 Mbps` (rung-scoped TPC Stage 1) → `31.22 Mbps` (ratio-based unicast FEC bypass return) → `33.16 Mbps` (`build-wake2`).

### `2026-12-21` Follow-Up Runs (`v0.0.4-8-g1fecda25-dirty`, S3 TX → C6 RX, `Ch 13 HT40`)

Cross-channel handshake TPC seed (`tx_tpc_seed_from_handshake` / `tx_tpc_apply_handshake`) + `mega_auth` HMAC-SHA256 control-plane auth (open compat mode) + OTA pipeline optimizations (`win=12`, `16 KB` write staging, 256-entry table CRC-32, 4-chunk ACK coalescing, batched `OTB1` writes):

| Scenario | Config | Average | After 15 s | Peak / Max | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1 m Unicast (`30 s`)** | `Ch 13` fixed, `19.50 dBm` sustained (`25` full windows) | **`30.91 Mbps`** (`31.55 Mbps` sustained) | `30.96 Mbps` | **`35.09 Mbps`** | `ewma=-127` at handshake (no Ch 11 pollution); `13/16` zero-drop sustained (`18/25` overall), `24` drops, `7` `fec_recov` |
| **1 m Unicast (`5 min`)** | `Ch 13` fixed, `303` full windows (`1.4–305.7 s`) | **`24.05 Mbps`** (`32.00–36.36 Mbps` clean!) | `24.87 Mbps` | **`40.07 Mbps`** | `0–90 s`: ambient interferer (`nf=-94..-96 dBm`, `7.35–8.42 Mbps`); `150–305 s` clean (`nf=-98 dBm`): **`32.00–36.36 Mbps`** at **`13.00 dBm`** TX power |
| **ESP-NOW OTA (`win=12`, both sides new)** | C6 USB → S3 RX, `831,984 B` (`812.5 KB`) | **`156.9 KB/s`** end-to-end (`5.18 s`) | — | **`338.5 KB/s`** pure data | `cwnd=8 → 12`, **`rtx=0`**; pure transfer **`2.40 s`**, SHA-256 + commit **`0.32 s`** (`298.7 KB/s`), `OTA_BEGIN` pre-erase **`~2.46 s`** (47% of wall time) |
| **ESP-NOW OTA (`win=16`, both sides new)** | C6 USB → S3 RX, `831,984 B` (`812.5 KB`) | **`158.2 KB/s`** end-to-end (`5.14 s`) | — | **`331.6 KB/s`** pure data | `cwnd=8 → 16`, **`rtx=0`**; pure transfer **`2.45 s`**, commit **`0.33 s`** (`win=12` already saturates the link) |
| **ESP-NOW OTA (smart 64 KB pre-erase, cold Push #1)** | C6 USB → S3 RX, `831,872 B` (`812.4 KB`) | **`161.4 KB/s`** end-to-end (`5.03 s`) | — | **`362.7 KB/s`** pure data | Installs post-OTA pre-erase firmware; `cwnd=8 → 12`, **`rtx=0`**, pure transfer **`2.24 s`** |
| **ESP-NOW OTA (smart 64 KB pre-erase, warm Push #2)** | C6 USB → S3 RX, `831,872 B` (`812.4 KB`) | **`306.2 KB/s`** end-to-end (**`2.65 s`**) | — | **`364.9 KB/s`** pure data | `OTA_BEGIN` **`~0.16 s`** (down from `~2.46 s`!), pure transfer **`2.23 s`**, flash read-back SHA-256 + commit **`0.24 s`**, **`rtx=0`** |
| **ESP-NOW OTA (`mega_auth` HMAC-SHA256, `required=yes`)** | C6 USB → S3 RX, `832,736–832,912 B` | **`285.4 – 298.8 KB/s`** (`2.72–2.85 s`) | — | — | Signed `OTA1-BEGIN/COMMIT/ACK`, **`rtx=0`**; within ~70 ms of unauthenticated (`2.65 s`), effectively zero overhead |
| **1 m Unicast (`5 min`, `mega_auth` `required=yes`)** | `Ch 13` fixed, `303` full windows (`1.0–305.2 s`) | **`32.72 Mbps`** (`33.42–36.29 Mbps` `0–240 s`) | `32.68 Mbps` | **`38.23 Mbps`** | `epoch=3`; `remote show` ACK OK; late burst (`271–287 s`) dropped rate ctrl to `18.1–18.8 Mbps` while TPC stayed at `15.00 dBm` (`2,520` drops, `127` `fec_recov`) |
| **1 m Unicast (`5 min`, post-settle TPC fix + `mega_auth`)** | `Ch 13` fixed, `302` full windows (`1.1–304.5 s`) | **`33.24 Mbps`** (`33.57–35.79 Mbps` `60–305 s`) | **`33.63 Mbps`** | **`37.24 Mbps`** | `epoch=5`; min `19.00 Mbps`, `2,021` drops (`~0.23%`), **`0` `fec_recov`**, `23/302` zero-drop; last min stayed **`33.57–34.72 Mbps`** |
| **5 m Unicast (`5 min`, `mega_auth` `required=yes`)** | `Ch 13` fixed, S3 TX → C6 RX | **`25.48 Mbps`** | **`25.39 Mbps`** | **`29.56 Mbps`** | `epoch=6`; min `18.24 Mbps`, `2,623` drops, `459` `fec_recov`, `RSSI -54..-46 dBm`, `NF -98..-97 dBm`; TPC stepped `19.50 → 15.00 dBm` at `122.2 s` |
| **5 m Cross-App Signed OTA (`bench` → `video`)** | C6 USB → S3 RX, `893,104–900,144 B` | **`170.9 KB/s`** (cold, `5.14 s`) / **`300.6 KB/s`** (warm, `2.90 s`) | — | — | `rtx=0`, signed `mega_auth` `required=yes` |

---

### `v0.0.3` Verified Benchmarks (2026-12-19, HW Debug Stats OFF)

`esp32-p2p-bench` — C6 TX → S3 RX, 2.4 GHz JP Ch 13 (`1,470 B` ESP-NOW v2.0, `CONFIG_BENCH_HW_STATS_DEBUG=n`, full RF cal, shared `espnow_mega_core`):

| Scenario | Firmware | Channel / Config | Average | Peak / Max | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **5 m Unicast (Capped `HT40 MCS5L`)** | **`v0.0.3`** | `Ch 13`, `CONFIG_BENCH_MAX_RUNG=9` | **`31.72 Mbps`** | **`35.68 Mbps`** | Highest 5 m throughput; avoids 64-QAM 3/4+ HW-retry stalls |
| **5 m Unicast (Learned Cap, 5 min)** | **`v0.0.3`** | `Ch 13`, uncapped adaptive (`soft_cap` + down-probe) | **`21.39 Mbps`** | — | Sustained 5-minute adaptive run without manual rung cap |
| **1 m Unicast (Coordinated TPC)** | **`v0.0.3`** | `Ch 13`, `CONFIG_ESPNOW_MEGA_TPC=y` (`13 dBm`) | **`17.07 – 17.56 Mbps`** | `25.74 Mbps` | Eliminates near-range overpower saturation on Ch 13 |
| *1:1 Broadcast A/B (Closed)* | *`v0.0.3` (A/B)* | *`CONFIG_BENCH_TX_BROADCAST=y` + Cauchy FEC* | *`~15.3 – 15.6 Mbps` RX-effective* | — | *Closed for 1:1 (unicast outperforms broadcast in 1:1 links)* |
| *MAC Retry-Zero A/B (Closed)* | *`v0.0.3` (A/B)* | *`CONFIG_BENCH_RETRY_COUNTER_ZERO=y` (`retry_counter(0,0)`)* | *`5.99 Mbps`* | — | *Closed (ACK wait remains while losing fast HW retry recovery)* |

---

### `v0.0.2` Verified A/B Benchmarks (2026-12-18, HW Debug Stats OFF)

`esp32-p2p-bench` — C6 TX → S3 RX, 2.4 GHz (`1,470 B` ESP-NOW v2.0, `CONFIG_BENCH_HW_STATS_DEBUG=n`):

| Scenario | Firmware | Channel / Rate | Average | Peak | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Desk / Near-Range (Fixed Ch 6)** | **`v0.0.2`** | `Ch 6 HT40 MCS7S` (`CONFIG_FIXED_CHANNEL=6`) | **`31.05 Mbps`** | `35.79 Mbps` | Reproducible fixed-channel A/B |
| **Desk / Near-Range (Auto Select)** | **`v0.0.2`** | Promiscuous airtime + BSS Load auto | **`30.91 Mbps`** | — | Matches fixed Ch 6 within `< 0.5%` |
| **5 m Ceramic (Fixed Placement, Same-Time A/B)** | **`v0.0.2`** | `Ch 6 HT20 MCS2` (`RSSI -66 dBm`) | **`8.27 Mbps`** | **`9.70 Mbps`** | **4.2× faster** than `v0.0.1` in identical RF conditions |
| **5 m Ceramic (Fixed Placement, Same-Time A/B)** | `v0.0.1` (`c867d1c`) | Same placement & time | `1.98 Mbps` | `3.03 Mbps` | Baseline comparator |
| **5 m External u.FL + Improved Placement** | **`v0.0.2`** | `HT20` adaptive (`MCS2..MCS5`) | **`11.22 – 17.13 Mbps`** | **`22.58 Mbps`** | Exceeds `v0.0.1` nighttime peak (`17.35 Mbps`) |
| *5 m Ceramic (Debug Only: `HW_STATS=y`)* | *`v0.0.2` (debug)* | *`CONFIG_BENCH_HW_STATS_DEBUG=y`* | *`1.4 – 1.8 Mbps`* | — | *Do NOT enable HW debug stats during throughput tests* |

---

## 3. Zero-AP Live Video Streaming (`espnow-live-video`)

S3 Sense Camera TX (`GPIO14=1` u.FL) → C6 USB-Serial/JTAG RX Bridge → ThinkPad X390 (`viewer.py`):

| Test | Air / TX Rate | Recorded to X390 (10s MP4) | Signal (`RSSI`) | Artifact |
| :--- | :--- | :--- | :--- | :--- |
| **VGA (`640×480` MJPEG, desk)** | `28–30 FPS` on S3 TX | `234 frames` in `10.01s` (**`23.4 FPS`** avg, **`27.6 FPS / 3.95 Mbps`** peak) | Desk | `v0.0.1` FEC-off (`801 KB` local capture; media not tracked in git) |
| **1080p (`1920×1080` MJPEG, desk)** | **`23 FPS / 12.47 Mbps`** (`ok=1087, fail=0`) | `72 frames` in `10.08s` (**`7.1 FPS`** avg, **`7.7 FPS / 5.76 Mbps`** peak)* | Desk | `v0.0.1` FEC-off (media not tracked in git) |
| **1080p (`1920×1080` MJPEG, 5 m)** | — | `36 frames` in `10.46s` (**`3.4 FPS / 2.53 Mbps`** avg, **`8.2 FPS / 4.84 Mbps`** peak)† | **`-41` to `-62 dBm`** (Ch 11) | `v0.0.1` FEC-off (media not tracked in git) |
| **Dynamic-Q retest (`640×480` MJPEG, ~1 m, Ch 13)** | — | `749 frames` in `30.2 s` (**`24.8 FPS`**, ~`3.3 Mbps`) | Desk | `v0.0.4`; frame-size feedback stabilised FPS by stepping down to VGA |
| **Live 720p30 (`1280×720` MJPEG, `private/main` `98c8406d`, Ch 13)** | — | `296 frames` in `10.03 s` (**`29.5 FPS`** avg, **`30.3 FPS` / `4.79 Mbps`** peak, `4.66 Mbps` avg) | **`-51` to `-53 dBm`** | Active FEC (`+0..+3`), reasm `p50/95/99 = 4/16/18 ms` (media not tracked in git) |
| **Live 720p30 OV3660 Tuned (`1280×720` MJPEG, Ch 13, `mega_auth`)** | — | **`29.9 FPS / 5.12 Mbps`** (`FEC +0`, `reasm p95 16 ms`, `rel_lat p50/95/99 18/28/33 ms`) | **`-43 dBm`** | Office WB (`wb_mode=3`), `sat=4`, `con=1`, `sharp=0`, `denoise=5`, SDE boost, `0x3A18/0x3A19=0x0080` (`8.0×`). Screenshot: [`assets/livestream-zero-ap.jpg`](assets/livestream-zero-ap.jpg) |
| **Video Wireless OTA (C6 RX → S3 TX, Option A)** | — | `893,104 B` in `5.95 s` (**`146.6 KB/s`**) / `900,816 B` in **`3.01 s`** (**`291.9 KB/s`** signed, smart pre-erase) | Desk / 5 m | `ota_service` `before_tx_alloc` releases `s_rx_buf[1]` (`104.5 KB`) during OTA TX |
| **Still photos (QXGA JPEG, ~1 m, Ch 13)** | — | 3 photos, ~`79.6 KB` each, `51–60 ms`/photo (**`10.9–12.8 Mbps`**) | Desk | `v0.0.4` |
| **Flash burst recording (`640×480`, ~1 m, Ch 13)** | — | `46 frames` in `3.04 s` (**`15.1 FPS` / `2.70 Mbps`**) recorded to C6 flash | Desk | `v0.0.4`, `CONFIG_VIDEO_FLASH_REC=y` (default off, removable); overwrites inactive OTA slot (rollback lost), erased after dump |
| **720p OV3660 Tuned Null-Sink (`1280×720`, Q45, ~1 m, Ch 13)** | **`36.7 FPS / 5.80 Mbps`** (`1,285` ok, `3` drop over `35 s`, `avg=19.3 KB`, `cap=22.7 ms`, `tx=4.3 ms`, `reasm_p95=13.5 ms`) | *(Null-Sink: USB JPEG bypassed)* | `-46` to `-49 dBm` | `2026-12-21`, `CONFIG_VIDEO_RX_NULL_SINK=y` + `CONFIG_VIDEO_TX_TIMING_DIAG=y` (720p crop `@50 MHz`) |
| **1080p OV3660 Tuned Null-Sink (`1920×1080`, Q45, ~1 m, Ch 13)** | **`20.8 FPS / 7.21 Mbps`** (`725` ok, `3` drop over `34 s`, `avg=42.3 KB`, `cap=37.9 ms`, `tx=9.8 ms`, `reasm_p95=23.0 ms`) | *(Null-Sink: USB JPEG bypassed)* | `-48 dBm` | `2026-12-21`, `CONFIG_VIDEO_RX_NULL_SINK=y` + `CONFIG_VIDEO_TX_TIMING_DIAG=y` (1080p `@60 MHz`) |
| **720p Crop+Scale Flash Record (`1280×720`, Q45, `fps=30`, ~1 m, Ch 13)** | `rx_fps=30.0` reported | `40 frames` in `1.97 s` (`19.8 FPS` effective / `3.16 Mbps`, `avg=19.0 KB`) to C6 flash | `-53 dBm` | `2026-12-21`, `1600×900` crop + ISP `1.25×` scale -> `1280×720` (`CONFIG_VIDEO_FLASH_REC=y`) |

*\*Desk 1080p host recording FPS is bounded by the ESP32-C6's ~5.7 Mbps USB-Serial/JTAG CDC ceiling; over-the-air `fast_espnow` carried 23 FPS / 12.47 Mbps with 0 drops.*
*†At 5 m (`2.53 Mbps` avg), host FPS is primarily bounded by wireless link rate variation and 2.4 GHz interference (`RSSI -41` to `-62 dBm`), rather than the ~5.7 Mbps USB-Serial/JTAG ceiling.*
*‡Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX` with `bcast_beacon`/`bcast_adapt`) and `tools/pi-rx` macro-diversity RX (see [`tools/pi-rx/README.md`](tools/pi-rx/README.md)) were merged on `2026-12-24`. They are verified by host unit tests (`make test`, `make -C tools/pi-rx test`), but no dedicated on-air throughput/latency benchmark table has been recorded yet.*

---

## 4. SIMD `GF(2^8)` FEC & Crypto Microbenchmarks (`2026-12-24`)

Measured with `examples/simd-step0-bench` (`OPT_PERF=1`, chunk size `1,446 B`, `warmup=10`, `iters=100`, SRAM buffers) before and after introducing `mega_vec` (`components/espnow_mega_core/src/arch/esp32s3/mega_vec_s3.S` + `mega_vec_c.c`).

- **ESP32-S3 (`esp32s3_pie`):** 128-bit PIE SIMD assembly (`ee.xorq` 2× unrolled, Anvin parallel `xtime` GF(256) bit-slice, 2-way simultaneous scan `mega_vec_s3_gf256_mul_acc2_{aligned,unaligned}`). Force portable C-opt via `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C=y` for runtime A/B tests.
- **ESP32-C6 / host (`c_opt`):** Portable 4-bit nibble LUT + word-wide XOR kernel.
- **Runtime A/B telemetry (`simd_ab_metrics`, `CONFIG_ESPNOW_MEGA_AB_METRICS=y`):** Emits non-breaking `SIMD_AB[<role> backend=<esp32s3_pie|c_opt>] tp=...Mbps | cpu=...% | temp=...C | fec_enc: ... | fec_dec: ...` every 2 s (suppressed during Video RX binary MJPEG output; active under `CONFIG_VIDEO_RX_NULL_SINK=y`).

### 4.1 ESP32-S3 (rev2, 240 MHz, 8 MB PSRAM) — Pre-SIMD vs. ESP32-S3 PIE SIMD

| Operation (`1,446 B` chunks, SRAM) | Pre-SIMD Baseline | ESP32-S3 PIE (Phase 2) | Speedup |
| :--- | :--- | :--- | :---: |
| `fec_rs_encode RS(12,1)` | `2,435.8 µs` (`57.0 Mbps`) | **`49.72 µs`** (**`2,791.9 Mbps`**)* | **`49.0×`** |
| `fec_rs_encode RS(10,2)` | `2,884.0 µs` (`40.0 Mbps`) | **`317.16 µs`** med (**`364.7 Mbps`**) | **`9.1×`** |
| `fec_rs_encode RS(8,4)` | `3,679.2 µs` (`25.1 Mbps`) | **`706.66 µs`** med (**`131.0 Mbps`**) | **`5.2×`** |
| `fec_rs_decode RS(12,1)` (1-loss) | `2,463.4 µs` (`56.3 Mbps`) | **`52.70 µs`** (**`2,634.3 Mbps`**) | **`46.7×`** |
| `fec_rs_decode RS(10,2)` (1-loss) | `2,017.5 µs` (`57.3 Mbps`) | **`45.35 µs`** (**`2,550.8 Mbps`**) | **`44.5×`** |
| `fec_rs_decode RS(10,2)` (2-loss) | `3,487.0 µs` (`33.2 Mbps`) | **`451.67 µs`** med (**`256.1 Mbps`**) | **`7.7×`** |
| `fec_rs_decode RS(8,4)` (1-loss) | `1,566.1 µs` (`58.9 Mbps`) | **`36.56 µs`** (**`2,531.4 Mbps`**) | **`42.8×`** |
| `fec_rs_decode RS(8,4)` (2-loss) | `2,901.4 µs` (`31.8 Mbps`) | **`389.14 µs`** med (**`237.8 Mbps`**) | **`7.5×`** |
| `fec_rs_decode RS(8,4)` (4-loss) | `5,208.0 µs` (`17.8 Mbps`) | **`3,395.09 µs`** med (**`27.3 Mbps`**) | **`1.5×`** |

*\*PSRAM buffer measurement for `RS(12,1)` encode on ESP32-S3 PIE: `49.46 µs` (`2,806.7 Mbps`). `main` additionally includes Phase 2C 2-way simultaneous scan + 2× unrolled XOR on top of the Phase 2 measurement above.*

### 4.2 ESP32-C6 (rev2, 160 MHz) — Pre-SIMD vs. Portable `c_opt`

| Operation (`1,446 B` chunks, SRAM) | Pre-SIMD Baseline | ESP32-C6 `c_opt` | Speedup |
| :--- | :--- | :--- | :---: |
| `fec_rs_encode RS(12,1)` | `907.61 µs` med (`152.9 Mbps`) | **`180.31 µs`** (**`769.9 Mbps`**) | **`5.0×`** |
| `fec_rs_encode RS(10,2)` | `1,803.85 µs` med (`64.1 Mbps`) | **`1,066.24 µs`** (**`108.5 Mbps`**) | **`1.7×`** |
| `fec_rs_encode RS(8,4)` | `3,117.17 µs` med (`29.7 Mbps`) | **`1,742.70 µs`** (**`53.1 Mbps`**) | **`1.8×`** |
| `fec_rs_decode RS(12,1)` (1-loss) | `859.33 µs` med (`161.5 Mbps`) | **`229.98 µs`** (**`603.6 Mbps`**) | **`3.7×`** |
| `fec_rs_decode RS(10,2)` (2-loss) | `2,819.06 µs` med (`41.0 Mbps`) | **`1,144.64 µs`** (**`101.1 Mbps`**) | **`2.5×`** |
| `fec_rs_decode RS(8,4)` (4-loss) | `5,697.60 µs` med (`16.2 Mbps`) | **`4,249.14 µs`** (**`21.8 Mbps`**) | **`1.3×`** |

### 4.3 Hardware vs. Software Crypto Reference (`1,446 B` payload, SRAM)

| Operation | ESP32-S3 (240 MHz) | ESP32-C6 (160 MHz) |
| :--- | :--- | :--- |
| `AES-128-CTR` (mbedTLS HW) | `53.68 µs` (`215.5 Mbps`) | `67.31 µs` (`171.9 Mbps`) |
| `HMAC-SHA256` (mbedTLS HW) | `110.30 µs` (`104.9 Mbps`) | `97.83 µs` (`118.2 Mbps`) |
| `AES-CTR + HMAC-SHA256` (HW) | `163.72 µs` (`70.7 Mbps`) | `164.60 µs` (`70.3 Mbps`) |
| `mega_hmac_sha256` (portable pure-C SW) | `559.48 µs` (`20.7 Mbps`) | `862.18 µs` (`13.4 Mbps`) |
