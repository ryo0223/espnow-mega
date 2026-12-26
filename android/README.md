# ESP-NOW Video — Android USB Viewer

Standalone Android app that displays the live MJPEG stream from an ESP32-C6
USB-Serial/JTAG video receiver over USB OTG. It is **separate from the ESP32
Unified firmware**: the APK runs on the Android phone only and does not flash
or replace the ESP32-C6/S3 firmware.

Use it with the C6 running `espnow-mega-unified` in **video** mode (USB video
output + viewer gate) and the S3 camera TX paired to that receiver.

## Install from GitHub Release

- Release: [`android-v0.1.0`](https://github.com/ryo0223/espnow-mega/releases/tag/android-v0.1.0)
- Asset: `espnow-live-video-android-v0.1.0.apk`
- Package: `com.espnow.livevideo`, `versionName 0.1.0` / `versionCode 1`
- SHA-256: `452e383b24c94b53d2284ba952e624b24816c6bc456ed0ef2f3a55e11b040325`
- Signed with the debug keystore (v2/v3 verified; updates require the same key)

```sh
adb install -r espnow-live-video-android-v0.1.0.apk
# or, from source:
cd android && ./build_apk.sh
adb install -r build/espnow-live-video.apk
```

## Usage

1. Flash the C6 with `espnow-mega-unified` and switch it to video mode (`mode video` or `remote mode video`); pair the S3 camera TX to that C6 receiver.
2. Connect the C6 receiver to the Android phone with a USB OTG cable. The phone is the USB host and supplies power to the C6.
3. Launch **ESP-NOW Video** and allow USB access if prompted. The app claims the C6 USB interface (`303a:1001`), clears endpoint halt, sends `viewer on`, and waits for JPEG frames.
4. Video displays in portrait: a 16:9 frame center-cropped in a full-screen SurfaceView.
5. Tap the video to show/hide the OSD. The OSD shows RSSI, channel, **measured 1 s decoded-frame FPS**, FEC recovered count, reasm ms, latency ms, and drop count.
6. If the stream stalls or the cable is reconnected, tap **再接続** (the button restarts the USB reader and resends `viewer on`).
7. While the app is in the foreground it sends `viewer on` every 1 s as a heartbeat. On `onStop` (home/background/screen off/app closed) it sends `viewer off`.

When the app is closed, video/ESP-NOW traffic stops (C6 suppresses ACK/FEEDBACK and USB output; S3 stops TX after 1.5 s and enters RF idle up to 30 min → deep sleep). The C6 itself stays USB enumerated and powered by the phone until the cable is removed or C6-side idle sleep is added.

## Features

- USB bulk-IN JPEG frame parser (`VID_USB_SYNC_MAGIC` / `VID_USB_VIDEO_HDR_LEN_V1`)
- Full-screen portrait viewer (16:9 frame, center-crop), newest-frame decoder queue
- OSD: RSSI, channel, measured FPS (1-second decoded-frame window), FEC, reasm latency, latency, drop count
- `viewer on` / `viewer off` / `viewer on` heartbeat over USB bulk OUT so C6 only ACKs/feeds the selected camera while the app is foreground
- Endpoint halt clear (`CLEAR_FEATURE(ENDPOINT_HALT)`), reconnect retry, keeps screen on
- Android 8.0+ (`minSdk 26`), USB host required
- Stable 720p 20 fps Full-Speed USB profile (C6/S3 firmware default: `Q63`, ~29 KB/frame, 4.8 Mbps)

## Build (optional)

No Gradle is required; the build script uses Android SDK build-tools
(`aapt2`, `d8`, `zipalign`, `apksigner`) and `javac`.

```sh
cd android
./build_apk.sh
# APK: android/build/espnow-live-video.apk
```

Environment overrides: `ANDROID_SDK_ROOT`, `BUILD_TOOLS_VERSION` (default
`35.0.0`), `PLATFORM_VERSION` (default `35`), `JAVAC`, `DEBUG_KEYSTORE`
(default `~/.android/debug.keystore`). The default build is signed with the
debug keystore (`versionName 0.1.0`, `versionCode 1`).

## USB protocol notes

- IN endpoint `0x81`, OUT endpoint `0x01` on interface 1 (USB-Serial/JTAG CDC)
- IN: 24-byte `VID_USB_SYNC_MAGIC` header + JPEG payload
- OUT (ASCII lines): `viewer on`, `viewer off`, `viewer ping`, `viewer show`
  - App sends `viewer on` immediately, repeats `viewer on` every 1 s as a heartbeat, and sends `viewer off` on `onStop`
  - C6 starts viewer-active; a missing heartbeat for 3 s or explicit `viewer off` makes it inactive, releases the ESP-NOW link, clears the selected TX MAC, and stops ACK/FEEDBACK/USB output
  - Active C6 only ACKs/accepts the selected TX MAC; non-selected cameras are ignored and keep waiting for an ACK
- Linux `viewer.py` does not send viewer heartbeats. If it follows an Android session that ended with `viewer off`, reset/reboot the C6 (which restores viewer-active default) before using `viewer.py`, or use the Android app for viewer-aware gating.
- The app clears both USB endpoint halts on each open; this also recovers a wedged C6 USB IN output after a reconnect in most cases. If the C6 USB output remains stuck, power-cycle/re-OTA the C6.
