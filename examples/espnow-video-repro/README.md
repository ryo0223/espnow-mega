# ESP-NOW video TX completion stall reproducer (ESP-IDF 5.4.5 vs 6.1.1)

Minimal app to reproduce the **ESP-NOW v2.0 TX completion callback deadlock**
observed in `espnow-live-video` on **ESP-IDF v6.1.1** (ESP32-S3 with Octal
80 MHz PSRAM). No camera, OTA, or USB video stream is involved.

**Hardware / RF setup:** Seeed XIAO ESP32-S3 Sense (ESP32-S3 rev v0.2, 8 MB
Octal PSRAM, AP generation 3, 80 MHz, 240 MHz CPU) as TX, Seeed XIAO ESP32-C6
(ESP32-C6 rev v0.2) as RX; fixed channel 11, HT40 MCS7S, ~1 m desk range.
`phy_version 712,87e8c20e` on both IDF versions.

Peer MAC defaults: `10:bd:a3:a0:c4:48` (C6 RX) and `90:70:69:10:c9:d4` (S3 TX);
override in `main/Kconfig.projbuild` or via `idf.py menuconfig`.

## What it does

- **TX role**: sends 23-packet "video-like" frames at 30 fps with a 120 ms
  per-frame deadline and `high_wm = 20` in-flight packets, mirroring the video
  TX pacing/watermark and send-callback accounting. Logs
  `sent / ok / fail / nomem / serr / inflight / inflight_max / cb_gap_max /
  enq_avg / enq_max / frames / cam_frames / stale_frames / resets /
  last_cb_age / stall / freeze / free_heap / fec_n / fec_avg` once per second.
  `stall=1` when `inflight >= HIGH_WM` and the last send callback is ≥ 50 ms
  old; `freeze=1` when the last send callback is ≥ 500 ms old.
- **RX role**: registers an ESP-NOW receive callback. In `heavy` mode it copies
  each 1470-byte payload into a 16-slot ring like the video RX deferred-FEC
  path. `critical` mode does the copy inside `portENTER_CRITICAL()` and calls
  `xTaskNotifyGive()` for every packet (original video RX pattern); lock-free
  mode uses an atomic head/tail ring and polls the worker. Logs
  `cb (+/s) / ok / drop / processed / last_cb_age` once per second.
- With `CONFIG_REPRO_TX_FEC_2BLOCK=y`, TX runs two `RS(8,4)` encodes per frame
  (8 chunks + 4 parity each, 1446 B source chunks) using
  `components/espnow_mega_core` `fec_rs_encode` and the ESP32-S3 PIE
  `mega_vec` backend. The 16 source chunks (~23 KB) are allocated with
  `malloc()` and land in PSRAM when PSRAM is enabled
  (`external=1` is printed at boot).

## Verified findings (Stage A / Stage B / Stage C)

All results below are hardware runs on the S3 TX → C6 RX pair above. Freeze
runs were captured on the S3 serial console; `freeze=1` means `esp_now_send_cb`
stopped firing while `inflight` remained pinned at `HIGH_WM` and periodic
`ESP_ERR_ESPNOW_NO_MEM` / send stalls followed.

### Stage A — instrumentation on IDF 6.1.1 (S3 TX, no/with OV3660 camera)

| Config | TX setup (all IDF v6.1.1, fw `5bb751d`) | Result |
| :--- | :--- | :--- |
| `A1` | No PSRAM (internal RAM), PIE FEC 2-block, `HIGH_WM=20`, no camera | 2/2 pass, no freeze |
| `A2` | `A1` + TX task pinned Core 1 prio 10 | 1/1 pass, 30 fps, PER 0.09% |
| `A3` | `A2` + JP country, 19.5 dBm, `CONFIG_ESP_PHY_RF_CAL_FULL=y` | 2/2 pass, no freeze |
| `A4` | `A3` + OV3660 camera + Octal 80 MHz PSRAM + 240 MHz CPU | 2/2 heavy stall only (`freeze=0`), 3.0/2.1 TX frames/s, PER 8.5%/7.3% |
| `A4b` | Camera + Octal 80 MHz PSRAM + 240 MHz CPU (second build) | 2/2 stall only (`freeze=0`), 7.1/0.0 TX frames/s, PER 2.6%/9.7% |
| `A4a` | `A4` with camera removed (no camera, Octal 80 MHz PSRAM, PIE FEC 2-block, Core 1, JP/19.5 dBm) | **2/3 permanent freeze** (onset 4–15 s; max callback age 10.6 s / 15.8 s) |
| `spiram` | Octal 80 MHz PSRAM, PIE FEC 2-block, 160 MHz CPU, no camera | **2/2 permanent freeze** (max callback age 2.56 s / 10.45 s) |
| `spiram_fecint` | Same as `spiram`, FEC source/parity buffers forced to internal SRAM | **3/3 pass**, PER 0.03%/0.02%/0.00%, 30 fps |
| `spiram_nofec` | Octal 80 MHz PSRAM, FEC 2-block disabled | 1/1 pass, PER 0.02% |
| `cpu240` | 240 MHz CPU, no PSRAM | 1/1 pass, PER 0.02% |
| `a4_fecintcam` | Camera + Octal 80 MHz PSRAM + 240 MHz CPU, FEC buffers internal | 1/2 freeze (run 2 max callback age 10.6 s) |
| `a4_cam_nopsramrd` | Camera + Octal 80 MHz PSRAM + 240 MHz CPU, PSRAM FEC read removed | 1/1 stall only (max callback age 181 ms) |

Stage A conclusion: the permanent callback freeze occurs **without a camera**
when Octal 80 MHz PSRAM, 23 KB PSRAM FEC source reads per frame, and
`HIGH_WM=20` are combined. Removing PSRAM, disabling FEC, moving FEC buffers to
internal SRAM, or dropping PSRAM speed (Stage B `B4`) avoids it in the tested
windows.

### Stage B — variable isolation (20–25 s windows, no camera unless noted)

| Config | IDF | Change vs A4a workload | Result |
| :--- | :--- | :--- | :--- |
| `B1` | 5.4.5 (`f0e6f40`) | Identical no-camera 80 MHz PSRAM + PIE FEC + `HIGH_WM=20` | **3/3 pass**, `inflight(avg)=0.0 (min 0 max 0)`, PER 0.02–0.05% |
| `B1_cam` | 5.4.5 (`f0e6f40`) | `B1` + OV3660 camera | 2/2 stall only (PER 7.0%/45.6%, 8.1→0 frames/s); **0/2 permanent freeze** |
| `B2` | 6.1.1 (`5bb751d`) | FEC backend forced to portable C (`CONFIG_REPRO_FEC_FORCE_C=y`, PIE disabled) | 3/3 pass, PER 1.1–2.7%, `fec_avg ≈ 1.40 ms` (vs ≈ 0.64 ms PIE) |
| `B3` | 6.1.1 (`5bb751d`) | 23 KB PSRAM read stress ×8 per frame, FEC disabled (`CONFIG_REPRO_TX_PSRAM_STRESS=y`) | 2/2 pass, PER 4.8–8.0%, 15–17 TX frames/s |
| `B4` | 6.1.1 (`5bb751d`) | Octal PSRAM at 40 MHz (`CONFIG_SPIRAM_SPEED_40M=y`) | 3/3 pass, PER 0.49–1.08%, 24.8–29.7 TX frames/s |
| `B4_cam` | 6.1.1 (`5bb751d`) | 40 MHz PSRAM + OV3660 camera | 2/2 stall only (PER 4.2%/37.9%, 4.9→0 frames/s); **0/2 permanent freeze** |

The freeze is timing-sensitive rather than 100% deterministic in short runs:
Stage A `A4a` froze 2/3 and Stage C `C0_v6` froze 2/2 (4–15 s onset), while
re-runs of the pre-C0 baseline build also produced clean 20–25 s windows. Runs
that include the camera drop frames heavily on both IDF versions (slow TX
frames/PER), but only the IDF 6.1.1 + 80 MHz PSRAM + PIE FEC combination produced
a permanent `esp_now_send_cb` freeze at `PER=0.00%`.

### Stage C — zero-camera C0–C6 matrix (IDF 6.1.1 unless noted)

Baseline (`C0_v6` / `A4a`, IDF 6.1.1, `CONFIG_SPIRAM=y` Octal 80 MHz + 240 MHz
CPU + PIE FEC 2-block reading 23 KB PSRAM + HT40 MCS7S + `HIGH_WM=20` + dynamic
TX buffer 64): freezes in 4–15 s at `PER=0.00%` with `inflight` stuck at 20 and
`enq_max ≈ 120 ms`; IDF 5.4.5 `C0_v54` passes 2/2 with `inflight(avg)=3.5` and
30 fps. The same zero-camera workload passes **3/3 on IDF 5.4.5 with
`inflight(avg)=0.0`** (`B1`, PER 0.02–0.05%).

| Config | Change vs `C0_v6` baseline | Runs | Result |
| :--- | :--- | :--- | :--- |
| `C0_v54` | IDF **5.4.5** (`f0e6f40`), otherwise baseline | 2 × 21 s | **2/2 pass**, 690 pkt/s / 30 fps, `inflight(avg)=3.5`, PER 0.00–0.10% |
| `C0_v6` | IDF **6.1.1** (`5bb751d`), baseline | 2 | **2/2 permanent freeze**: run 1 onset ≈5.5 s, run 2 ≈2.5 s; `inflight=20`, PER 0.00% at freeze, `enq_max=120.7 ms` |
| `C1_txonly` | `CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=n` (TX AMPDU off only) | 2 | **2/2 freeze** (no fix) |
| `C1_bothoff` | AMPDU TX and RX off | 2 × 21 s | 2/2 pass, no freeze |
| `C1_rxonly` | `CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=n` (RX AMPDU off only) | 2 × 21 s + 60 s soak | **2/2 pass + 60 s soak pass** (no freeze; 647 pkt/s, PER 4.4% with 28.5 fail/s) |
| `C2` | HT20 (`CONFIG_REPRO_HT40=n`) | 2 | **2/2 freeze** (≈15 s, ≈10 s); HT40 not required |
| `C3` | HT40 MCS6L (`CONFIG_REPRO_MCS6L=y`) | 2 | 1/2 pass (21 s), **1/2 freeze at 13 s** |
| `C4a` | `CONFIG_REPRO_HIGH_WM=6` | 2 × 21 s + 60 s soak | **2/2 pass + 60 s soak pass**, 30 fps, 0 freeze, PER 0.01% |
| `C4b` | `CONFIG_REPRO_HIGH_WM=8` + `CONFIG_REPRO_TX_PACE_US=300` | 2 × 21 s | 2/2 pass, no freeze |
| `C5a` | `CONFIG_ESP_WIFI_STATIC_TX_BUFFER=y`, `STATIC_TX_BUFFER_NUM=16` | 2 × 21 s | 2/2 pass, no permanent freeze; **2377 / 2290 `ESP_ERR_ESPNOW_NO_MEM`** and `inflight_max=17` |
| `C5b` | `CONFIG_ESP_WIFI_IRAM_OPT=n` | 2 × 21 s | 2/2 pass, no freeze |
| `C5c` | JP country/19.5 dBm off + `CONFIG_ESP_PHY_RF_CAL_PARTIAL=y` | 2 | **1/2 freeze** (run 1); run 2 no freeze but 6.1% PER; calibration/TPC init not the cause |
| `C6` | 60 s soak re-run of `C4a` | 1 | Pass, byte-identical capture to `C4a_soak60`: 690.1 pkt/s / 30 fps / 0 freeze |

### Repro workarounds and real-app caveat

Partial repro-side mitigations (none is a complete fix):

- **`HIGH_WM=6`** (`C4a`, `C6`): 60 s soak at 690 pkt/s, 30 fps, zero freeze.
- **`STATIC_TX_BUFFER=16`** (`C5a`): no permanent freeze in 2 × 21 s, but hits
  `ESP_ERR_ESPNOW_NO_MEM` (`2377` / `2290` retries over `16238` accepted sends,
  ≈12–13% of send attempts) and caps `inflight_max=17`, which
  is below IDF 5.4.5's normal `high_wm=20`. This is why the `espnow-live-video`
  ESP32-S3 defaults use dynamic TX buffers (64) again.
- **AMPDU RX disabled** (`C1_rxonly`): no freeze over 2 × 21 s + 60 s soak, but
  changes MAC receive behavior and is not the production configuration.
- **`HIGH_WM=8` + 300 µs pacing** (`C4b`): passes 2 × 21 s.

**Full-app caveat (`espnow-live-video`, OV3660 + bidirectional feedback):** the
real app has more concurrent activity than this reproducer. With the app-side
`vid_clamp_tx_watermarks` clamp (`high_wm=6`) **plus**
`CONFIG_ESP_WIFI_STATIC_TX_BUFFER_NUM=16`, IDF 6.1.1 still froze **607 ms** after
TX watermarks were armed: first `CAM TX` report at 3478 ms already showed
`24.8 FPS (stale=1)`, then `0.0 FPS (stale=4)` at 3990 ms, and
`TX stalled (>4s, stale=4, ok=0, fail=0, inflight=9)` at 7728 ms. IDF 5.4.5
ran the full capture continuously (30.0 FPS at 480p) without a permanent wedge.
So the reproducer's `HIGH_WM=6` / static-buffer results **do not** prove the
full app is fixed on IDF 6.1.1.

### Root Cause & Workaround Confirmed

`objdump -dr` of `libnet80211.a`'s `ieee80211_post_hmac_tx()` in both ESP-IDF
v5.4.5 and v6.1.1 shows the `s_tx_cacheq` insert performed without holding
`g_wifi_global_lock` — the race reported in
[`espressif/esp-idf#19405`](https://github.com/espressif/esp-idf/issues/19405)
and [`#19783`](https://github.com/espressif/esp-idf/issues/19783). Wrapping
`esp_now_send()` in the recursive `g_wifi_global_lock` mutex
(`CONFIG_REPRO_TX_GLOBAL_LOCK_WA=y`, default `n` in this standalone example)
eliminates the freeze. Production firmware uses `espnow_mega_send()`
(`CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA`, default `y`) in
`components/espnow_mega_core`.

## Reproduction

Commands below are run from `examples/espnow-video-repro/`. Source the desired
IDF environment first (`source <esp-idf-v6.1.1>/export.sh` for v6.1.1,
`source <esp-idf-v5.4.5>/export.sh` for v5.4.5).

### Build and flash the zero-camera permanent-freeze config (`A4a` / `C0_v6`)

`CONFIG_SPIRAM=y` (Octal 80 MHz) + 23 KB PSRAM FEC reads + HT40 MCS7S +
`HIGH_WM=20`. `sdkconfig.defaults.tx_a4a` adds the A4a settings on top of
`sdkconfig.defaults` and `sdkconfig.defaults.tx`:

```sh
export SDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults;$PWD/sdkconfig.defaults.tx;$PWD/sdkconfig.defaults.tx_a4a"
idf.py -B build_c0_v6 -D SDKCONFIG=build_c0_v6/sdkconfig set-target esp32s3 build
python -m esptool --chip esp32s3 --port /dev/ttyACM0 --baud 460800 \
  --before default_reset --after hard_reset write_flash @build_c0_v6/flash_args
```

For the IDF 5.4.5 baseline (`C0_v54` / `B1`), use the same defaults with the
5.4.5 environment and a separate build directory (`-B build_c0_v54`).

### Build and flash the RX side (heavy critical deferred ring)

```sh
export SDKCONFIG_DEFAULTS="$PWD/sdkconfig.defaults;$PWD/sdkconfig.defaults.rx"
idf.py -B build_c6_rx_v6 -D SDKCONFIG=build_c6_rx_v6/sdkconfig set-target esp32c6 build
python -m esptool --chip esp32c6 --port /dev/ttyACM1 --baud 460800 \
  --before default_reset --after hard_reset write_flash @build_c6_rx_v6/flash_args
```

### Run

Open the S3 TX serial port at 115200 baud and reset both boards. The expected
IDF 6.1.1 failure signature (zero-camera run) is:

```text
wifi firmware version: f0e6f40  (IDF 5.4.5, healthy, inflight 0..20, ~30 fps)
wifi firmware version: 5bb751d  (IDF 6.1.1, broken)
```

```text
[...] REPRO TX: sent=3126 ok=3107 fail=0 nomem=0(+0) serr=0 inflight=19 hw=20 inflight_max=20 cb_gap_max=4ms enq_avg=4805us enq_max=11613us frames=135 cam_frames=0 stale_frames=0 resets=0 last_cb_age=0ms stall=0 freeze=0 free_heap=8581995 min_internal_heap=184296 fec_n=272 fec_avg=641us
[...] REPRO TX: sent=3378 ok=3358 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=3ms enq_avg=40347us enq_max=120713us frames=146 cam_frames=0 stale_frames=5 resets=0 last_cb_age=663ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=184296 fec_n=304 fec_avg=639us
[...] REPRO TX: sent=3378 ok=3358 fail=0 nomem=0(+0) serr=0 inflight=20 hw=20 inflight_max=20 cb_gap_max=0ms enq_avg=119821us enq_max=119838us frames=146 cam_frames=0 stale_frames=13 resets=0 last_cb_age=1664ms stall=1 freeze=1 free_heap=8580295 min_internal_heap=184296 fec_n=320 fec_avg=636us
```

`sent`/`ok`/`fail` stop increasing, `inflight` remains at `hw=20`,
`enq_max` rises to ≈120 ms (blocked on the watermark), and `last_cb_age`
climbs without bound while `freeze=1`. On IDF 5.4.5 the same config stays at
`inflight=0..20`, `last_cb_age=0..13ms`, `freeze=0` for the whole window.

## Files

- `main/main.c` — TX burst sender / RX ring-load receiver, IDF 5.4 and 6
  callback signatures handled automatically.
- `main/Kconfig.projbuild` — all reproducer knobs (`REPRO_*`).
- `sdkconfig.defaults` — shared IDF 5.4.x / 6.x Wi-Fi + repro defaults.
- `sdkconfig.defaults.tx` / `.rx` — role + peer MAC.
- `sdkconfig.defaults.tx_a4a` — zero-camera A4a / `C0_v6` overrides.
- `sdkconfig.defaults.tx_stage_a` — camera + Octal 80 MHz PSRAM Stage A config.
- `sdkconfig.defaults.rx-light` / `.rx-lockfree` — RX callback isolation modes.
- `logs/` — recorded serial captures used for the tables above (gitignored).
