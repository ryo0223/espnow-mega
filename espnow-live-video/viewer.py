#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
ESP-NOW v2.0 Zero-AP Live Video Viewer
Reads binary JPEG frames from ESP32-C6 USB-Serial/JTAG (/dev/ttyACM0),
tracks p50/p95/p99 RX reassembly & relative end-to-end transport latency + FEC recovery stats,
and serves a live low-latency MJPEG web stream on http://127.0.0.1:8080
"""
import argparse
import collections
import csv
import http.server
import json
from pathlib import Path
import socketserver
import struct
import subprocess
import sys
import threading
import time
try:
    import serial
except ImportError:  # Allow offline unit tests without pyserial installed
    serial = None

SYNC_V2 = b"\xab\x55\xfe\xed"
SYNC_V1 = b"\xaa\x55\xfe\xed"
# v2 vid_usb_hdr_t after 4-byte sync (20 bytes):
# frame_id(I), frame_len(I), rssi(b), ch(B), fps_x10(H), tx_ts_ms(I), fec_recovered(H), rx_reasm_ms(H)
HDR_V2_FMT = "<IIbBHIHH"
HDR_V2_SIZE = struct.calcsize(HDR_V2_FMT)
# legacy v1 header after 4-byte sync (12 bytes):
# frame_id(I), frame_len(I), rssi(b), ch(B), fps_x10(H)
HDR_V1_FMT = "<IIbBH"
HDR_V1_SIZE = struct.calcsize(HDR_V1_FMT)


class RelativeLatencyTracker:
    """Tracks relative end-to-end transport latency above minimum-transit baseline.

    TX (`tx_ts_ms`) and host (`host_ms`) clocks are unsynchronized, so
    `raw_delta = host_ms - tx_ts_ms = clock_offset + transport_ms` (which already
    includes air time, RX reassembly, and USB transfer). Subtracting the running
    minimum `min_raw_delta_ms` yields `transport_rel_ms` without double-counting
    `rx_reasm_ms`.
    """

    def __init__(self) -> None:
        self.min_raw_delta_ms: float | None = None

    def update(self, host_ms: float, tx_ts_ms: float) -> float:
        raw_delta = host_ms - tx_ts_ms
        if self.min_raw_delta_ms is None or raw_delta < self.min_raw_delta_ms:
            self.min_raw_delta_ms = raw_delta
        return raw_delta - self.min_raw_delta_ms


def parse_frames_from_buffer(buf: bytearray) -> list[dict]:
    """Parse complete V2 (24B) and legacy V1 (16B) framed JPEGs from a byte buffer."""
    frames: list[dict] = []
    while True:
        idx2 = buf.find(SYNC_V2)
        idx1 = buf.find(SYNC_V1)
        if idx2 < 0 and idx1 < 0:
            if len(buf) > 4:
                del buf[:-3]
            break
        if idx2 >= 0 and (idx1 < 0 or idx2 <= idx1):
            idx, is_v2, hdr_size = idx2, True, HDR_V2_SIZE
        else:
            idx, is_v2, hdr_size = idx1, False, HDR_V1_SIZE
        if idx > 0:
            del buf[:idx]
        if len(buf) < 4 + hdr_size:
            break
        if is_v2:
            (
                frame_id,
                frame_len,
                rssi,
                ch,
                fps_x10,
                tx_ts_ms,
                fec_rec,
                rx_reasm_ms,
            ) = struct.unpack_from(HDR_V2_FMT, buf, 4)
        else:
            frame_id, frame_len, rssi, ch, fps_x10 = struct.unpack_from(HDR_V1_FMT, buf, 4)
            tx_ts_ms, fec_rec, rx_reasm_ms = 0, 0, 0
        if frame_len == 0 or frame_len > 131072:
            del buf[:4]
            continue
        total = 4 + hdr_size + frame_len
        if len(buf) < total:
            break
        jpeg = bytes(buf[4 + hdr_size : total])
        del buf[:total]
        frames.append(
            {
                "is_v2": is_v2,
                "frame_id": frame_id,
                "frame_len": frame_len,
                "rssi": rssi,
                "ch": ch,
                "fps_x10": fps_x10,
                "tx_ts_ms": tx_ts_ms,
                "fec_rec": fec_rec,
                "rx_reasm_ms": rx_reasm_ms,
                "jpeg": jpeg,
            }
        )
    return frames


state = {
    "jpeg": None,
    "frame_id": 0,
    "frame_len": 0,
    "rssi": 0,
    "ch": 0,
    "rx_fps": 0.0,
    "host_fps": 0.0,
    "mbps": 0.0,
    "fec_recovered": 0,
    "reasm_p50_ms": 0.0,
    "reasm_p95_ms": 0.0,
    "reasm_p99_ms": 0.0,
    "transport_rel_p50_ms": 0.0,
    "transport_rel_p95_ms": 0.0,
    "transport_rel_p99_ms": 0.0,
    "cond": threading.Condition(),
}


def percentile(values: collections.deque, pct: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    idx = int(round((pct / 100.0) * (len(s) - 1)))
    idx = max(0, min(len(s) - 1, idx))
    return float(s[idx])


def serial_reader(
    port: str,
    save_snapshot: str | None,
    record_seconds: float,
    output_mp4: str | None,
    csv_path: str | None,
):
    tools_dir = str(Path(__file__).resolve().parent.parent / "tools")
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    from serial_safe import open_serial_safe

    ser = open_serial_safe(port, baudrate=115200, timeout=0.05, serial_mod=serial)
    buf = bytearray()
    frames = 0
    bytes_in = 0
    fec_window = 0
    t0 = time.time()
    saved = False

    rec_frames: list[bytes] = []
    rec_start: float | None = None
    rec_bytes = 0

    reasm_hist: collections.deque[float] = collections.deque(maxlen=128)
    transport_rel_hist: collections.deque[float] = collections.deque(maxlen=128)
    rel_tracker = RelativeLatencyTracker()

    csv_file = None
    csv_writer = None
    if csv_path:
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            "host_ts_s", "frame_id", "frame_len", "rssi_dbm", "ch",
            "rx_fps", "tx_ts_ms", "fec_recovered", "rx_reasm_ms", "transport_rel_ms",
        ])

    print(f"[viewer] Listening on {port} for ESP-NOW v2.0 live JPEG frames...", flush=True)
    try:
        while True:
            chunk = ser.read(max(1, ser.in_waiting))
            if not chunk:
                continue
            buf.extend(chunk)
            for fr in parse_frames_from_buffer(buf):
                frame_id = fr["frame_id"]
                frame_len = fr["frame_len"]
                rssi = fr["rssi"]
                ch = fr["ch"]
                fps_x10 = fr["fps_x10"]
                tx_ts_ms = fr["tx_ts_ms"]
                fec_rec = fr["fec_rec"]
                rx_reasm_ms = fr["rx_reasm_ms"]
                jpeg = fr["jpeg"]

                if len(jpeg) >= 4 and jpeg[0] == 0xFF and jpeg[1] == 0xD8:
                    now = time.time()
                    host_ms = time.monotonic() * 1000.0
                    transport_rel_ms = (
                        rel_tracker.update(host_ms, float(tx_ts_ms))
                        if fr["is_v2"]
                        else 0.0
                    )

                    reasm_hist.append(float(rx_reasm_ms))
                    transport_rel_hist.append(transport_rel_ms)
                    frames += 1
                    bytes_in += len(jpeg)
                    fec_window += fec_rec

                    if csv_writer:
                        csv_writer.writerow([
                            f"{now:.3f}", frame_id, len(jpeg), rssi, ch,
                            f"{fps_x10 / 10.0:.1f}", tx_ts_ms, fec_rec,
                            rx_reasm_ms, f"{transport_rel_ms:.1f}",
                        ])
                        csv_file.flush()

                    if now - t0 >= 1.0:
                        host_fps = frames / (now - t0)
                        mbps = (bytes_in * 8.0) / ((now - t0) * 1e6)
                        r_p50 = percentile(reasm_hist, 50)
                        r_p95 = percentile(reasm_hist, 95)
                        r_p99 = percentile(reasm_hist, 99)
                        t_p50 = percentile(transport_rel_hist, 50)
                        t_p95 = percentile(transport_rel_hist, 95)
                        t_p99 = percentile(transport_rel_hist, 99)
                        print(
                            f"[LIVE] {host_fps:.1f} FPS | {mbps:.2f} Mbps | frame #{frame_id} ({len(jpeg)} B) | "
                            f"Ch {ch} | RSSI {rssi} dBm | FEC +{fec_window} | "
                            f"reasm p50/95/99={r_p50:.0f}/{r_p95:.0f}/{r_p99:.0f}ms | "
                            f"rel_lat p50/95/99={t_p50:.0f}/{t_p95:.0f}/{t_p99:.0f}ms",
                            flush=True,
                        )
                        state["host_fps"] = host_fps
                        state["mbps"] = mbps
                        state["fec_recovered"] = fec_window
                        state["reasm_p50_ms"] = r_p50
                        state["reasm_p95_ms"] = r_p95
                        state["reasm_p99_ms"] = r_p99
                        state["transport_rel_p50_ms"] = t_p50
                        state["transport_rel_p95_ms"] = t_p95
                        state["transport_rel_p99_ms"] = t_p99
                        frames = 0
                        bytes_in = 0
                        fec_window = 0
                        t0 = now

                    if save_snapshot and not saved:
                        with open(save_snapshot, "wb") as f:
                            f.write(jpeg)
                        print(f"[viewer] Saved live snapshot to {save_snapshot}", flush=True)
                        saved = True

                    if record_seconds > 0 and output_mp4:
                        if rec_start is None:
                            rec_start = now
                            print(f"[record] Started recording {record_seconds:.1f}s to {output_mp4}...", flush=True)
                        rec_frames.append(jpeg)
                        rec_bytes += len(jpeg)
                        elapsed = now - rec_start
                        if elapsed >= record_seconds:
                            avg_fps = len(rec_frames) / elapsed
                            avg_mbps = (rec_bytes * 8.0) / (elapsed * 1e6)
                            print(
                                f"[record] Captured {len(rec_frames)} frames in {elapsed:.2f}s "
                                f"({avg_fps:.1f} FPS, {avg_mbps:.2f} Mbps) -> encoding MP4...",
                                flush=True,
                            )
                            cmd = [
                                "ffmpeg", "-y", "-loglevel", "error",
                                "-f", "image2pipe", "-vcodec", "mjpeg",
                                "-r", f"{max(avg_fps, 1.0):.2f}", "-i", "-",
                                "-c:v", "libx264", "-pix_fmt", "yuv420p",
                                "-movflags", "+faststart", output_mp4,
                            ]
                            proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
                            assert proc.stdin is not None
                            for rec_fr in rec_frames:
                                proc.stdin.write(rec_fr)
                            proc.stdin.close()
                            proc.wait()
                            print(f"[record] DONE! Saved {output_mp4} (rc={proc.returncode})", flush=True)
                            ser.close()
                            sys.exit(proc.returncode)

                    with state["cond"]:
                        state["jpeg"] = jpeg
                        state["frame_id"] = frame_id
                        state["frame_len"] = len(jpeg)
                        state["rssi"] = rssi
                        state["ch"] = ch
                        state["rx_fps"] = fps_x10 / 10.0
                        state["cond"].notify_all()
    finally:
        if csv_file:
            csv_file.close()


HTML_PAGE = b"""<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>ESP-NOW v2.0 Zero-AP Live Video</title>
<style>
  body { margin:0; background:#0d1117; color:#e6edf3; font-family:system-ui,sans-serif; display:flex; flex-direction:column; align-items:center; justify-content:center; min-height:100vh; }
  .wrap { position:relative; width:min(92vw, calc(78vh * 16 / 9), 1280px); aspect-ratio:16/9; background:#000; border:1px solid #30363d; border-radius:12px; overflow:hidden; box-shadow:0 12px 40px rgba(0,0,0,0.5); }
  img { display:block; width:100%; height:100%; object-fit:contain; background:#000; }
  .hud { position:absolute; top:10px; left:10px; background:rgba(13,17,23,0.78); padding:6px 12px; border-radius:8px; font-family:monospace; font-size:13px; border:1px solid rgba(255,255,255,0.12); }
  h2 { margin:0 0 12px 0; font-size:16px; color:#58a6ff; }
</style>
</head>
<body>
  <h2>ESP-NOW v2.0 Zero-AP Live Video (XIAO S3 Sense &rarr; XIAO C6)</h2>
  <div class="wrap">
    <img src="/stream.mjpg" alt="Live Video Stream">
    <div class="hud" id="hud">Connecting...</div>
  </div>
  <script>
    setInterval(async () => {
      try {
        const r = await fetch('/stats');
        const s = await r.json();
        document.getElementById('hud').textContent =
          `${s.host_fps.toFixed(1)} FPS | ${s.mbps.toFixed(2)} Mbps | Ch ${s.ch} | RSSI ${s.rssi} dBm | FEC +${s.fec_recovered} | reasm p95 ${s.reasm_p95_ms.toFixed(0)}ms | rel_lat p50/95/99 ${s.transport_rel_p50_ms.toFixed(0)}/${s.transport_rel_p95_ms.toFixed(0)}/${s.transport_rel_p99_ms.toFixed(0)}ms`;
      } catch(e) {}
    }, 500);
  </script>
</body>
</html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(HTML_PAGE)
        elif self.path == "/stats":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps({
                "host_fps": state["host_fps"],
                "mbps": state["mbps"],
                "rssi": state["rssi"],
                "ch": state["ch"],
                "frame_len": state["frame_len"],
                "frame_id": state["frame_id"],
                "fec_recovered": state["fec_recovered"],
                "reasm_p50_ms": state["reasm_p50_ms"],
                "reasm_p95_ms": state["reasm_p95_ms"],
                "reasm_p99_ms": state["reasm_p99_ms"],
                "transport_rel_p50_ms": state["transport_rel_p50_ms"],
                "transport_rel_p95_ms": state["transport_rel_p95_ms"],
                "transport_rel_p99_ms": state["transport_rel_p99_ms"],
            }).encode())
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            last_id = -1
            while True:
                with state["cond"]:
                    while state["frame_id"] == last_id or state["jpeg"] is None:
                        state["cond"].wait(timeout=1.0)
                    jpeg = state["jpeg"]
                    last_id = state["frame_id"]
                try:
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpeg)).encode()
                        + b"\r\n\r\n"
                        + jpeg
                        + b"\r\n"
                    )
                except BrokenPipeError:
                    break
        else:
            self.send_response(404)
            self.end_headers()


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="/dev/ttyACM0")
    ap.add_argument(
        "--http-host",
        default="127.0.0.1",
        help="HTTP bind address (default: 127.0.0.1; use 0.0.0.0 to allow LAN access)",
    )
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--snapshot", default=None)
    ap.add_argument("--record-seconds", type=float, default=0.0)
    ap.add_argument("--output", default="espnow-live-video/live_test.mp4")
    ap.add_argument("--csv", default=None, help="Optional CSV path for per-frame latency and FEC log")
    return ap.parse_args(argv)


if __name__ == "__main__":
    args = parse_args()

    if args.record_seconds > 0:
        serial_reader(args.port, args.snapshot, args.record_seconds, args.output, args.csv)
    else:
        t = threading.Thread(
            target=serial_reader,
            args=(args.port, args.snapshot, 0.0, None, args.csv),
            daemon=True,
        )
        t.start()
        print(f"[viewer] Open http://{args.http_host}:{args.http_port} to watch live video!")
        ThreadedHTTPServer((args.http_host, args.http_port), Handler).serve_forever()
