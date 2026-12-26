# ESP-NOW Video — Android USB Viewer

Standalone Android app that displays the live MJPEG stream from an ESP32-C6
USB-Serial/JTAG video receiver over USB OTG. It is **separate from the ESP32
Unified firmware**: the APK runs on the Android phone only and does not flash
or replace the ESP32-C6/S3 firmware.

Use it with the C6 running `espnow-mega-unified` in **video** mode (USB video
output + viewer gate) and the S3 camera TX paired to that receiver.

## Features

- USB bulk-IN JPEG frame parser (`VID_USB_SYNC_MAGIC` / `VID_USB_VIDEO_HDR_LEN_V1`)
- Full-screen portrait viewer (16:9 frame, center-crop)
- OSD: RSSI, channel, measured FPS (1-second decoded-frame window), FEC,
  reasm latency, latency, drop count
- `viewer on` / `viewer off` / `viewer on` heartbeat over USB bulk OUT so the
  C6 only ACKs/feeds the selected camera while the app is foreground
- Tap video to show/hide OSD; reconnect button; keeps screen on
- Android 8.0+ (`minSdk 26`), USB host required

## Build

No Gradle is required; the build script uses Android SDK build-tools
(`aapt2`, `d8`, `zipalign`, `apksigner`) and `javac`.

```sh
cd android
./build_apk.sh
# APK: android/build/espnow-live-video.apk
adb install -r build/espnow-live-video.apk
```

Environment overrides: `ANDROID_SDK_ROOT`, `BUILD_TOOLS_VERSION` (default
`35.0.0`), `PLATFORM_VERSION` (default `35`), `JAVAC`, `DEBUG_KEYSTORE`
(default `~/.android/debug.keystore`). The default build is signed with the
debug keystore (`versionName 0.1.0`, `versionCode 1`).

## USB protocol notes

- IN endpoint `0x81`, OUT endpoint `0x01` on interface 1 (USB-Serial/JTAG CDC)
- IN: 24-byte `VID_USB_SYNC_MAGIC` header + JPEG payload
- OUT (ASCII lines): `viewer on`, `viewer off`, `viewer ping`, `viewer show`
  - App sends `viewer on` immediately and repeats `viewer on` every 1 s as a
    heartbeat; sends `viewer off` on `onStop`
  - C6 treats missing heartbeat for 3 s as inactive and stops ACK/FEEDBACK/USB
    output; S3 then stops TX and enters RF idle (30 min) → deep sleep
- When the app is closed, video/ESP-NOW traffic stops, but the C6 remains USB
  enumerated and powered by the phone until the cable is removed or C6-side
  idle sleep is added.
