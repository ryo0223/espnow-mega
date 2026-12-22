# espnow_mega_core

Core link-control, reliability, authentication, and wireless OTA modules for high-throughput ESP-NOW v2.0 point-to-point links on ESP-IDF.

Most modules are pure C with no ESP-IDF dependency and can be compiled and unit-tested directly on a host toolchain.

## Tested Targets & Requirements

- **ESP-IDF:** `>= 5.4`
- **Hardware-verified targets:** `esp32s3`, `esp32c6`
- **License:** Apache-2.0

## Layout

```text
components/espnow_mega_core/
├── CMakeLists.txt
├── Kconfig
├── idf_component.yml
├── LICENSE
├── include/          # Public headers
└── src/              # Implementations
```

## Modules

| Header | Scope | Role |
| --- | --- | --- |
| `rate_ctrl.h` | Pure C | MCS/legacy rate ladder adaptation with probe/cap hysteresis |
| `chan_select.h` | Pure C | Promiscuous airtime + BSS Load IE scoring and runtime channel retreat |
| `fec_rs2.h` | Pure C | Cauchy Reed-Solomon `RS(K, M)` over `GF(2^8)` |
| `bench_fec.h` | Pure C | Streaming interleaved `RS(K, M)` TX/RX framing helper |
| `vid_pacing.h` | Pure C | Adaptive TX inter-packet pacing |
| `link_obs.h` | Pure C | Epoch airtime-inflation classifier and dynamic RTT probe cadence |
| `rx_fb_trig.h` | Pure C | Periodic + burst-triggered rate-limited RX feedback helper |
| `mega_auth.h` | Pure C | FIPS 180-4 SHA-256, RFC 2104 HMAC-SHA256, 64-entry anti-replay window |
| `ota_proto.h` | Pure C | Pipelined ESP-NOW OTA framing, AIMD window, table CRC-32, auth trailers |
| `remote_cfg.h` | Pure C | Versioned remote-config wire protocol (optional HMAC-SHA256 auth) |
| `tx_tpc.h` | Pure C + IDF | Near-range transmit power control with hysteresis and collapse revert |
| `ota_mgr.h` | IDF | Dual-partition OTA RX/TX manager, 64 KB block-skip pre-erase, rollback |
| `ota_service.h` | Pure C + IDF | Shared OTA RX worker task and `rt_cfg` console TX hook registration |
| `rt_cfg.h` | Pure C + IDF | NVS-backed runtime config, auth Kconfig init, serial console parser |
| `idle_sleep.h` | Pure C + IDF | Wake-window idle deep-sleep state machine and deep-sleep entry helper |
| `async_log.h` | Pure C + IDF | Non-blocking SPSC telemetry log ring for TX hot loops |
| `hw_debug_stats.h` | IDF (`SOC_WIFI_HE_SUPPORT`) | Optional Wi-Fi HE MAC/PHY TX/RX counter dumps (default off) |

## Kconfig Options

All options live under **Component config → ESP-NOW Mega Core**:

- `CONFIG_ESPNOW_MEGA_TPC` (default `y`): Enable near-range adaptive TPC.
- `CONFIG_ESPNOW_MEGA_AUTH_PSK_HEX` (default `""`): Optional 256-bit pre-shared key (64 hex chars) for HMAC-SHA256 authentication on `remote_cfg` and `ota_proto` control frames.
- `CONFIG_ESPNOW_MEGA_AUTH_REQUIRED` (default `y`): Reject unauthenticated legacy `remote_cfg` v1 and unsigned OTA control frames when a PSK is configured.
- `CONFIG_ESPNOW_MEGA_HW_STATS_DEBUG` (default `n`, depends on `SOC_WIFI_HE_SUPPORT`): Enable Wi-Fi HE MAC/PHY debug statistics. Leave disabled during throughput measurements because per-frame hooks add ISR overhead.

## Integration Notes

- **OTA pre-erase:** By default, `ota_mgr_confirm_boot_health()` performs a one-time 64 KB block-skip pre-erase of the inactive OTA slot after marking the running slot valid (skipped automatically when flash encryption is enabled). If your application repurposes the inactive OTA slot (for example flash recording), call `ota_mgr_set_preerase_enabled(false)` before `ota_mgr_confirm_boot_health()`.
- **Console task on binary USB-Serial/JTAG roles:** Roles that own USB-Serial/JTAG for binary host framing (such as `espnow-live-video` RX and `examples/still-photo-test` RX) **can** call `rt_cfg_console_start()`, provided they (1) install the driver first via `usb_serial_jtag_driver_install()` before calling `rt_cfg_console_start()`, (2) silence background `ESP_LOG` (`esp_log_level_set("*", ESP_LOG_NONE)`) so unsolicited logs do not corrupt binary framing (`rt_cfg` replies bypass `ESP_LOG` and write directly to USB-Serial/JTAG only in response to host commands), and (3) pause binary USB frame output while `ota_service_tx_active()` or a remote-config request is in flight.
- **Public vs. private dependencies:** Only `ota_mgr.h` and `rt_cfg.h` include ESP-IDF headers (`esp_wifi`, `app_update`, `esp_partition`). All other dependencies are declared in `PRIV_REQUIRES`.

## Host Unit Tests

From the repository root:

```sh
make test && make test-san && make clean
```

## Publishing Check

Before uploading to the ESP-IDF Component Registry:

```sh
compote component pack --project-dir components/espnow_mega_core --name espnow_mega_core
```
