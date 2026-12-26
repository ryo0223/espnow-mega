# Changelog

All notable changes to `espnow-mega` are documented in this file.

## Unreleased

### Added
- **Standalone Android USB viewer (`android/`)**: portrait MJPEG viewer app for the ESP32-C6 USB-Serial/JTAG video bridge (Android 8.0+, no Gradle; `build_apk.sh` produces `espnow-live-video.apk`). Parses the 24-byte USB video header + JPEG, decodes on a worker with newest-frame drop, shows RSSI/CH/FPS/FEC/REASM/LAT/DROP OSD, and sends `viewer on` / `viewer off` / 1 Hz `viewer on` heartbeat over USB bulk OUT (`0x01`). Release APK is independent of ESP32 unified firmware.
- **Viewer-aware C6 gating + camera-two-stage idle sleep**: C6 console supports `viewer on|off|ping|show`; when inactive (explicit off or 3 s heartbeat timeout) C6 suppresses HELLO_ACK/FEEDBACK and USB video output, releases the link, and only ACKs the selected TX MAC. S3 stops camera TX after 1.5 s without feedback, parks the camera, enters connectionless RF idle (100 ms wake / 600 ms interval) for up to `VIDEO_IDLE_SLEEP_TIMEOUT_S` (default 1800 s / 30 min), then periodic deep sleep (15 s deep, 2 s probe) and re-initializes the camera on ACK.
- **OV3660 high-rate camera timing (S3 Sense TX)**: `tune_ov3660_framerate()` now reprograms the OV3660 PLL to VCO `300 MHz` / SYSCLK `75 MHz` / PCLK `12.5 MHz` and uses the sensor raw-window API (`set_res_raw`) for:
  - **1080p30**: full `1920×1080` window (`HTS=2172`, `VTS=1151`) → `30.0 FPS`.
  - **720p60**: centered `1280×720` 1:1 crop, no ISP scaler (`HTS=1480`, `VTS=845`) → `60.0 FPS`.
  - **VGA fallback**: `60 MHz` SYSCLK / `12 MHz` PCLK at `10 MHz` XCLK.
  - High-resolution init profiles now use `10 MHz` XCLK, and dynamic-quality resolution tier downgrade requires 6 bad epochs (`3 s`) to avoid transient startup/link-outage degradation.
  - Hardware-verified on null-sink high-rate (Ch 12/13, RSSI `-60..-62 dBm`): `1080p30` `res=1920×1080` / `30.0 FPS` / `avg 46–54 KB` / `drop=0`; `720p60` `res=1280×720` / `59.8–60.0 FPS` / `avg 41–44 KB` / `drop=0` on both FVI2 and MoQ-Now Lite.

### Fixed
- **C6 FPS telemetry / Android OSD**: C6 `rx_fps_x10` is now updated only from the fixed 1 Hz stats window (no variable feedback-interval overwrite, removing 3.8→48 FPS spikes); Android OSD displays a 1-second decoded-frame FPS measured in the app instead of the raw header.
- **720p over Full-Speed USB**: 720p USB profile uses Q63 (max compression), HD USB budget 36 KB at auto 20 fps, `VID_TX_DEFAULT_Q=63`; hardware-verified stable 720p 20.0 fps, ~29 KB/frame, 4.7–4.9 Mbps, PER 0%, C6 RX 19–20 fps, app display ~19.5–20 fps.
- **C6 USB output wedging recovery**: Android app clears endpoint halt (`CLEAR_FEATURE(ENDPOINT_HALT)`) on both USB endpoints, the reconnect button restarts the reader even if a stale reader is marked running, and C6 USB viewer commands are handled without interfering with the binary JPEG stream.
- **Unified C6 video RX OOM**: Added the ESP32-C6 Wi-Fi TX buffer trim (`CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM=16`, `CONFIG_ESP_WIFI_TX_BA_WIN=16`) to `espnow-mega-unified/sdkconfig.defaults.esp32c6`, matching `espnow-live-video`. Hardware-verified on ESP32-C6: video-mode boot heap `free=238,712 B / largest_8bit=221,184 B` before allocating the two `62,178 B` RX frame buffers, `free=102,660 B / largest_8bit=86,016 B` after (no OOM). Pushed the unified S3 image (`1,015,152 B`) wirelessly via signed `tools/ota_push.py` (`3.16 s`, `313.6 KB/s`), switched to unified video mode, and verified live `1280×720` MJPEG: `293` frames in `10 s` (`~29.3 FPS`, reported `30.0 FPS`), `21.1 KB` avg frame, `rx_reasm_ms` p50 `6 ms` / max `14 ms`, Ch 13, RSSI `-60 dBm`.

## v0.2.0 (2026-12-26)

### Added
- **ESP-IDF v6.1.1 + v5.4.5 dual compatibility**: Added `psa_crypto_init()` in `ota_mgr.c` for MbedTLS 4 / PSA Crypto on IDF 6.x, guarded `esp_hal_usb` in `CMakeLists.txt` (`IDF_VERSION_MAJOR >= 6`), and guarded `tx_send_cb` signature across IDF 5.4/6.1 (`esp_now_send_info_t`).
- **ESP-NOW send serialization (`espnow_mega_send`)**: Added `espnow_mega_send()` (`CONFIG_ESPNOW_MEGA_WIFI_GLOBAL_LOCK_WA`, default `y`, `SOC_WIFI_SUPPORTED`-guarded) serializing all `esp_now_send()` calls with `g_wifi_global_lock` to resolve the ESP-IDF `#19405`/`#19783` dual-core S3 TX callback freeze (verified 787 s TX uptime / 125 s captured soak at 29.74 FPS / 5.90 Mbps, plus 65 s both-ends IDF 6.1.1 at 29.84 FPS / 5.40 Mbps).
- **SIMD-accelerated `GF(2^8)` FEC (`mega_vec`)**:
  - Added `mega_vec.h`, portable `c_opt` nibble-LUT + word-wide XOR backend (`mega_vec_c.c`), and ESP32-S3 128-bit PIE SIMD assembly backend (`arch/esp32s3/mega_vec_s3.c`, `mega_vec_s3.S`) featuring 2× unrolled `ee.xorq`, Anvin parallel `xtime` bit-slice GF(256) multiply-accumulate, and 2-way simultaneous scan (`mega_vec_s3_gf256_mul_acc2_{aligned,unaligned}`).
  - Wired `mega_vec` into `fec_rs2.c`, accelerating all Cauchy `RS(K, M)` encode/decode paths (measured up to `49.0×` on `RS(12,1)`, `9.1×` on `RS(10,2)`, and `5.2×` on `RS(8,4)` on ESP32-S3 PIE; up to `5.0×` on ESP32-C6 `c_opt`).
  - Added Kconfig `CONFIG_ESPNOW_MEGA_SIMD_FORCE_C` (default `n`) to force the portable `c_opt` backend on ESP32-S3 for A/B profiling.
  - Added standalone microbenchmark firmware [`examples/simd-step0-bench/`](examples/simd-step0-bench/).
- **Output-stationary GF(2^8) linear combination (`mega_vec_gf256_lincomb`)**:
  - Added `mega_vec_gf256_lincomb(dsts, srcs, coeffs, nsrcs, m, len)` (source-major `coeffs[j*m+r]`) and `mega_vec_gf256_lincomb_ref`, writing each non-NULL destination once from all sources instead of read-modify-writing destinations per source. Wired `fec_rs2.c` encode (`fec_rs2_encode`, Cauchy `fec_rs_encode`) and decode (1-loss XOR fast path, 2-loss legacy solve, Cauchy direct linear recovery) to call it once per recovery block.
  - ESP32-S3 PIE backend adds a 2-output output-stationary assembly kernel (`mega_vec_s3_gf256_lincomb2_aligned`) that holds both accumulators in `q4/q3` registers across all sources, shares one Anvin xtime chain per source, peels a 16 B head and unaligned tail through the C/PIE range helper, and handles unaligned source vectors per source. `m=2` and `m=4` (two pairs) use this path when destinations are 16-byte aligned; other cases fall back to the existing paired per-source PIE sequence.
  - TX/RX FEC parity scratch strides are now 16-byte aligned (`VID_CHUNK_PARITY_STRIDE = 1456`, wire payload stays 1446 B; RX `rx_fec_slot_t` parity-first aligned), removing the S3 PIE `gf256_mul_acc2_tiled` 256 B temporary-buffer path.
  - Host/C-opt benchmark showed the scalar stack-accumulator stationary loop is slower than the existing paired table-lookup kernel, so the portable C backend keeps the proven per-source `c_opt` sequence; added exhaustive `test_mega_vec_lincomb` coverage (alignments, NULL dst/src, `m=1..6`, `srcs=1..4`, lengths up to 1456 B, guard canaries; `make test`, `make test-san`, and `tools/pi-rx` tests pass).
  - ESP32-S3 PIE stationary assembly compiles cleanly (`idf.py build`) and is controlled by `CONFIG_ESPNOW_MEGA_SIMD_STATIONARY` (default `n` pending full hardware validation); the legacy paired PIE path is the safe default. On-hardware A/B on S3 (nostat vs stationary, C6 RX over Ch1) both streamed ~25-30 fps; the earlier "hang" was actually C6 RX dying after failed buffer restore, not the S3 kernel. Fixed C6 OTA RX-buffer restore: cap C6 RX frame at 60 KB, and if post-OTA `calloc` still fails due to heap fragmentation, log and defer `esp_restart()` by 500 ms (so the OTA completion reply reaches the host) to restore clean buffers automatically. Verified end-to-end on hardware: OTA `verified & committed` in 2.92 s (~311 KB/s), C6 auto-restarted (uptime reset), re-linked on Ch1 at join=4.5 s, and resumed ~30 fps MJPEG (89 JPEG/3 s, c_lost=4/fec=4).
- **Codec fixed-point SIMD helpers (`codec_vec`)**:
  - Added `components/codec_vec` with C reference + ESP32-S3 Xtensa PIE kernels for fixed-point codec building blocks:
    - `codec_vec_scale_shift_s16`: uniform s16 scale/shift with bias and min/max clamp (quantize/dequantize), 8 int16 lanes per PIE vector using `mov.s16.qacc` → `vsmulas.s16.qacc` → `srcmb.s16.qacc` → `vmin/vmax.s16`.
    - `codec_vec_matmul8_s16`: 8×8 s16 matrix multiply over row-major 8×8 blocks (e.g., DCT/IDCT 1-D pass), vectorizing 8 columns in parallel with scalar-from-lane matrix coefficients and 40-bit QACC accumulation.
    - C fallback handles arbitrary alignment, tails, non-S3 targets, and unaligned matmul blocks; host tests in `tests/test_codec_vec.c` (`make test-codec`, `make test-codec-san`), and the S3 PIE assembly was bit-exact validated against the C reference in the ELV1 PIE host simulator across extreme values, shifts, clamps, and multiple blocks. Xtensa `xtensa-esp32s3-elf-gcc` assembles the `.S` cleanly.
- **SIMD A/B runtime metrics (`simd_ab_metrics`)**:
  - Added `simd_ab_metrics.h` / `simd_ab_metrics.c` and Kconfig `CONFIG_ESPNOW_MEGA_AB_METRICS` (default `y`) emitting `SIMD_AB[...]` telemetry every 2 s (backend name, throughput, CPU %, die temperature via `esp_driver_tsens`, and FEC encode/decode timing). Suppressed during Video RX binary MJPEG streaming; active under `CONFIG_VIDEO_RX_NULL_SINK=y`.
- **MoQ-Now Lite (`moq_now`)**:
  - Added pure-C, zero-heap IP-less Media-over-QUIC-inspired broadcast transport core (`moq_now.h` / `moq_now.c`) and host unit test suite (`tests/test_moq_now.c`, passing `-Wall -Wextra -Werror -O2` and ASan/UBSan).
  - Supports 28 B `"MQ"` wire header (`1,442 B` max payload = `98.1%` of 1,470 B ESP-NOW v2.0 MTU), up to 8 tracks (`0..7`), Group/Object/Priority/TTL semantics, Track 0 `"MCAT"` catalog carousel (`166 B`), 0-RTT late join (`KEY_OBJ` sync), per-packet priority preemption (zero inter-track HoL), `replace_older_on_track`, and direct reuse of `fec_rs2` (Cauchy RS + `D=2` burst interleave) and `vid_pacing`.
- **Runtime unicast/broadcast data-mode toggle (`bcast` console command)**:
  - A firmware built with `CONFIG_VIDEO_BCAST_MULTI_RX=y` now compiles both the open-loop multi-receiver broadcast path and the standard 1:1 unicast handshake path, selected per boot from NVS (`mega_cfg/vid_bcast`).
  - Added console command `bcast [show|on|off|reset]` (TX and RX): `show` prints active/next-boot/default/source; `on`/`off`/`reset` persist the choice and auto-reboot when it differs from the active mode (no reboot if already active). Default is broadcast when the capability is compiled; `CONFIG_VIDEO_BCAST_MULTI_RX=n` still builds a unicast-only image (and `bcast on` reports unsupported).
  - Converted TX/RX startup (HELLO handshake vs open-loop beacon), send destination MAC, periodic pacing/watermarks, feedback TPC, epoch loss/PER computation, rate/FEC adaptation (unicast `fec_adapt` vs broadcast `bcast_adapt`/leader feedback), channel-retreat/dynamic-quality gating, beacon/group-filter/bstats paths, and RX handshake vs beacon tuning to runtime branches.
  - Wireless OTA remains unicast ESP-NOW and works in both modes: TX OTA hooks now start unconditionally with dynamic peer validation (`vid_tx_ota_get_peer()` rejects the placeholder until a peer is learned), broadcast TX peer learning and RX beacon/chunk learning bond `last_peer` to NVS, and unicast TX startup falls back to bonded `last_peer` when Kconfig/NVS peer is unset. `mega_cfg/vid_bcast` is preserved across OTA reboots (NVS is untouched), and RX OTA channel resolution returns the active broadcast channel (`s_agreed_ch`) or linked/rendezvous channel in unicast.
  - Remote control (`RCFG` from RX: `remote show|q|fps|stop|start|sleep|sleep now|res|fb|reboot`) works in both modes: the TX remote-config worker now starts unconditionally and validates/learns incoming RCFG peers (pinned peer whitelist preserved; broadcast auto-learns and bonds `last_peer`), while TX-side `remote` commands reject an unconfigured/placeholder peer before sending; RX resolves the peer from explicit → learned/bonded `last_peer` and the active/rendezvous channel.
- **Open-loop multi-receiver broadcast (`VIDEO_BCAST_MULTI_RX`, `bcast_beacon`, `bcast_adapt`)**:
  - Added 1 Hz `BCST` beacon v1 (28 B) / v2 (52 B, 24 B `mega_auth` trailer, domain `BCST-BCN`) carrying group/stream IDs, channel/BW, active rung, FEC `(K, M, D)`, and pacing; passive RX nodes join from the beacon (or fixed channel), filter by group/stream via the `FVI2.reserved` low-8 group tag, and decode with zero RF transmission. An optional designated leader RX may send unicast `FEEDBACK` while all other receivers remain silent.
  - Added `VIDEO_BCAST_FORCE_HT20` and `sdkconfig.defaults.esp32c3` (ESP32-C3 HT20-only receiver support, `VIDEO_RX_NULL_SINK` works on C3/C6/S3), plus `esp32c3` in the component targets.
  - Added low-rate `BSTS` RX stats packets (52 B plain / 76 B signed, domain `BCST-STS`, default off with `VIDEO_BCAST_STATS_TX_SEC=0`), optional NVS snapshot (`VIDEO_BCAST_STATS_NVS`), and video RX console command `bstats [show|hist|nvs|clear]` (RAM counters, 1 s history ring, NVS dump).
  - Added adaptive broadcast FEC/pace controller (`bcast_adapt`, leader-feedback driven): FEC `M` steps `2 -> 3 -> 4` at `>= 70%` of `M` expected losses/block and steps down at `< 30%` sustained with hysteresis/dwell; pace widens `220 -> 400 -> 700 us` only on bursty loss (`max_loss_run >= 2`), capped so frame spread stays inside the `33.3 ms` 30 FPS budget; MCS-down signal only at `M = 4` + max pace with residual drops; decays to `RS(8,2) D2 / 220 us` when leaderless and holds max TX power while a leader is active.
  - TX auto-learns a peer MAC (RAM-only) from feedback/remote-config/OTA frames when `CONFIG_PEER_MAC` is the placeholder; RX feedback adds `rx_max_loss_run` burstiness telemetry.
- **Linux macro-diversity RX (`tools/pi-rx/`)**:
  - Added fragment-level macro-diversity aggregator (`pi_rx_core.h` / `pi_rx_core.c`): Radiotap RSSI capture, ESP-NOW v1/v2 chained `0xDD` extraction, CRC-checked `BCST` parsing with group/stream filter, 20 B `DIV1` UDP envelope (default `239.255.57.1:5700`), 2-frame sliding window for inter-RX skew, dedup, merged Cauchy `RS(K, M)` / `RS(K, 2)` decode across nodes, monotonic output gate, TX-reboot auto-resync, and per-node/per-RX stats.
  - Added VRRP-style election + warm `VICE` (`pi_rx_elect.h` / `pi_rx_elect.c`): zero-quorum `N = 2..8` operation, configurable `--agg-prio` priority tiers, sticky non-preemptive default (`--preemptive` override), 100 ms `DVHB` v2 master heartbeats (`239.255.57.1:5701`), 300 ms `VICE` promotion or graceful `HANDOFF`, strictly monotonic backup skew, 32-bit `instance_id` boot token, dynamic `DIV1` multicast membership (`IP_MULTICAST_ALL=0`), and a `--rf-tx-cap` RF feedback leader with `+2.0%` loss hysteresis.
  - Added `rx_udp_forwarder.py` (DIV1 + DIV_HB v2), `pi_rx_main.c` CLI, [`tools/pi-rx/README.md`](tools/pi-rx/README.md), and C/Python host test suites (`make -C tools/pi-rx test && make -C tools/pi-rx test-san`).
- **Immediate deep sleep (`sleep now` / `remote sleep now`)**:
  - Added local `sleep now [<10..3600>]` console command and remote `remote sleep now [<10..3600>]` (`REMOTE_CFG_OP_SLEEP_NOW = 12`, v1 plaintext and `mega_auth` v2 HMAC-SHA256) across `bench`, `video`, and `still` modes (TX & RX).
  - Duration resolves via `idle_sleep_resolve_now_sec()` in priority order: explicit arg (`10..3600 s`) → NVS saved `sleep` timeout → default `IDLE_SLEEP_WAKE_PERIOD_S` (`15 s`), without modifying the NVS `sleep` setting. Pauses TX (and deinitializes the camera on Video TX), sends ACK + 150 ms grace wait on remote triggers, then enters deep sleep.

### Fixed
- **C6 RX USB backoff & lock-free RX ring wakeup**: Fixed the 250 ms USB TX backoff re-arm in `usb_video_tx_task` and restored `xTaskNotifyGive` wakeup for the lock-free RX ring.
- **Video TX FPS display**: Added `vid_adapt_compute_tx_fps()` to divide 500 ms epoch `frames_sent` by `dt_sec` and print `%.1f FPS`, fixing the halving bug where `30 FPS` displayed as `15–16 FPS`.
- **Non-saturated video down-probe suppression**: Added `vid_adapt_rate_ctrl_goodput_mbps()` so goodput is passed to `rate_ctrl_step_ex()` only on actual congestion/loss (`stale_drops > 0 || per_pct >= 2.0f`), returning `0.0f` when clean/unsaturated to prevent false `HT20 MCS7L -> MCS5L` down-probes at ~5 Mbps 720p30.
- **Video HT40 promotion alignment**: Enabled `allow_ht40 = true` on Video TX and aligned C6 RX channel hop with `WIFI_BW_HT40` + `chan_select_ht40_secondary(s_agreed_ch, true)` so links starting in HT20 (initial SNR < 32 dB) can promote to HT40 via `RATE_ACT_BW_UP` without RX bandwidth mismatch.
- **`bench_fec` reset overhead**: Switched `bench_fec` reset to metadata-only clearing, avoiding unnecessary large payload `memset` calls.
- **OTA host `ota bpush` begin**: `OTA_BEGIN` (including flash pre-erase) now runs in a dedicated `ota_bpush` task so long erases no longer block the USB-Serial/JTAG console; `OTA_HOST_BREADY` / `OTA_HOST_ERR` are emitted when begin completes (via `rt_cfg_console_notify_bpush_begin_done()`), and concurrent pushes are rejected with `OTA_HOST_ERR BUSY`.
- **Video dynamic quality**: 480p (`VGA`) fallback now recovers directly to 720p after 6 clean epochs (3 s) when TX rung `>= 7` and RX FPS `>= 18 FPS`.
- **`tools/pi-rx` build**: `Makefile` now links `mega_vec_c.c` alongside `fec_rs2.c`, fixing host test/binary link errors introduced by the SIMD `mega_vec` merge.
- **Video fixed-channel handshake & remote recovery (hardware-validated)**: TX unicast `HELLO` now retries on the configured `fixed_ch` when Ch11 gets no ACK, using a valid HT40 secondary channel (`chan_select_ht40_secondary`) so Ch1 fallback actually tunes; RX `HELLO_ACK` is sent on the channel the `HELLO` arrived on rather than hard-coded Ch11; RX remote-config requests retry on `fixed_ch` when unlinked; and the RX link watchdog stays extended while remote TX is stopped (`remote stop`) so a delayed `remote start` succeeds. Verified authenticated (`mega_auth` PSK) and unauthenticated remote commands (`show/q/fps/stop/start/sleep/fb/reboot`) and signed/unsigned wireless OTA (`~298–306 KB/s`) in unicast mode.
- **C6 Video RX heap / `viewer.py` (hardware-validated)**: Default C6 Wi-Fi TX buffer counts in `espnow-live-video/sdkconfig.defaults.esp32c6` reduced (`DYNAMIC_TX=16`, `TX_BA_WIN=16`) to leave room for the 2×62 KB RX frame buffers (`60 KB` cap) + deferred-FEC ring + USB-Serial/JTAG driver/TX ring. Verified `viewer.py` snapshot + 3s MP4 recording on C6 USB: `30 FPS`, `~2.2 Mbps`, `92 frames/3.03s` at `Ch 1`, `RSSI -45 dBm`, `FEC +0`.

---

## v0.1.0 (2026-12-23)

- **Unified firmware (`espnow-mega-unified/`)**: Combined `bench`, `live-video`, and `still-photo` into a single ~`941 KB` image (`940,848 B` ESP32-C6 / `941,776 B` ESP32-S3, ~`48%` of the `1.92 MB` OTA slot), switchable at runtime via `mode bench|video|still|reset` or `remote mode ...` (persisted in NVS `mega_cfg/app_mode`) without reflashing.
- Hardware-verified wireless OTA, all local/remote mode switches, 720p video at ~`30 FPS`, and QXGA still photo (`187.9 KB` in `81 ms`, `19.00 Mbps`, PER `0%`).

---

## v0.0.5 (2026-12-23)

- **Rate control**: Added CCA-regime-aware soft-cap handling (`LINK_OBS_CCA` / `rate_ctrl_note_cca_regime`) so external interference bursts no longer lock the link below MCS7 for tens of seconds; decoupled TPC probing (`tx_tpc_is_probing`) from rate-control cap strikes.
- **OTA**: Hardened `OTA_BEGIN`/`OTA_COMMIT` handshake to survive saturated TX queues (`600 ms` BEGIN retry / `15 s` wall-clock budget, pre-erase progress ACK with `4 s` retry defer, `6 Mbps` fallback after 5 unanswered attempts, `1 s` COMMIT retry / `12.5 s` budget, lost-ACK recovery, peer-rate restore).
- **Remote/console**: Added `SET_APP_MODE` (`11`), unified RX peer resolution (`explicit → linked → last_peer`, treating `02:00:00:00:00:01` as unset), `last_peer` NVS bonding across reboots, and robust console handling (`ota ping` → `OTA_HOST_PONG`, fast `BAD_CMD`).
- **Still photo**: Fixed ACK timing race (cached/resent ACKs by `photo_id`) and added post-OTA/dead-link re-handshake with rendezvous fallback.

---

## v0.0.4 (2026-12-20) & Follow-Up (`2026-12-21`)

- Reached `33.16 Mbps` avg / `45.48 Mbps` max at 1 m (`60 s`) and `30.11 Mbps` avg / `36.23 Mbps` max at 5 m (`60 s`) with uncapped adaptive rate control, TPC, and Cauchy `RS(K, M)` FEC.
- Added `mega_auth` (HMAC-SHA256 + 64-entry anti-replay window) for `remote_cfg` v2 and `ota_proto` control frames, cross-channel handshake TPC seeding, smart 64 KB block-skip OTA pre-erase (`285–306 KB/s` warm e2e), and `33.24 Mbps` 5-minute 1 m average (`0` `fec_recov`).

---

## v0.0.3 (2026-12-19)

- Extracted shared `espnow_mega_core` ESP-IDF component, coordinated near-range TPC (`CONFIG_ESPNOW_MEGA_TPC`), learned soft-cap + down-probe rate adaptation, and `31.72 Mbps` avg / `35.68 Mbps` max at 5 m (`HT40 MCS5L` capped).

---

## v0.0.2 (2026-12-18)

- Added promiscuous airtime + 802.11e/k BSS Load IE automatic channel selection, 13-rung LGI-first rate ladder, and `4.2×` 5 m throughput improvement over `v0.0.1` in identical RF conditions.
