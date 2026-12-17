#!/usr/bin/env python3
"""
ESP-NOW v2.0 Zero-AP Live Video Viewer
Reads binary JPEG frames from ESP32-C6 USB-Serial/JTAG (/dev/ttyACM0)
and serves a live low-latency MJPEG web stream on http://127.0.0.1:8080
"""
import argparse
import http.server
import socketserver
import struct
import subprocess
import sys
import threading
import time
import serial

SYNC = b"\xaa\x55\xfe\xed"
HDR_FMT = "<IIbBH"  # frame_id, frame_len, rssi, ch, fps_x10
HDR_SIZE = struct.calcsize(HDR_FMT)

state = {
    "jpeg": None,
    "frame_id": 0,
    "frame_len": 0,
    "rssi": 0,
    "ch": 0,
    "rx_fps": 0.0,
    "host_fps": 0.0,
    "mbps": 0.0,
    "cond": threading.Condition(),
}

def serial_reader(port: str, save_snapshot: str | None, record_seconds: float, output_mp4: str | None):
    ser = serial.Serial(port, 115200, timeout=0.05)
    ser.dtr = False
    ser.rts = False
    buf = bytearray()
    frames = 0
    bytes_in = 0
    t0 = time.time()
    saved = False

    rec_frames: list[bytes] = []
    rec_start: float | None = None
    rec_bytes = 0

    print(f"[viewer] Listening on {port} for ESP-NOW v2.0 live JPEG frames...", flush=True)
    while True:
        chunk = ser.read(max(1, ser.in_waiting))
        if not chunk:
            continue
        buf.extend(chunk)
        while True:
            idx = buf.find(SYNC)
            if idx < 0:
                if len(buf) > 4:
                    del buf[:-3]
                break
            if idx > 0:
                del buf[:idx]
            if len(buf) < 4 + HDR_SIZE:
                break
            frame_id, frame_len, rssi, ch, fps_x10 = struct.unpack_from(HDR_FMT, buf, 4)
            if frame_len == 0 or frame_len > 131072:
                del buf[:4]
                continue
            total = 4 + HDR_SIZE + frame_len
            if len(buf) < total:
                break
            jpeg = bytes(buf[4 + HDR_SIZE : total])
            del buf[:total]

            if len(jpeg) >= 4 and jpeg[0] == 0xFF and jpeg[1] == 0xD8:
                frames += 1
                bytes_in += len(jpeg)
                now = time.time()
                if now - t0 >= 1.0:
                    host_fps = frames / (now - t0)
                    mbps = (bytes_in * 8.0) / ((now - t0) * 1e6)
                    print(f"[LIVE] {host_fps:.1f} FPS | {mbps:.2f} Mbps | frame #{frame_id} ({len(jpeg)} B) | Ch {ch} | RSSI {rssi} dBm", flush=True)
                    state["host_fps"] = host_fps
                    state["mbps"] = mbps
                    frames = 0
                    bytes_in = 0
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
                        print(f"[record] Captured {len(rec_frames)} frames in {elapsed:.2f}s ({avg_fps:.1f} FPS, {avg_mbps:.2f} Mbps) -> encoding MP4...", flush=True)
                        cmd = [
                            "ffmpeg", "-y", "-loglevel", "error",
                            "-f", "image2pipe", "-vcodec", "mjpeg",
                            "-r", f"{max(avg_fps, 1.0):.2f}", "-i", "-",
                            "-c:v", "libx264", "-pix_fmt", "yuv420p",
                            "-movflags", "+faststart", output_mp4,
                        ]
                        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
                        assert proc.stdin is not None
                        for fr in rec_frames:
                            proc.stdin.write(fr)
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


HTML_PAGE = b"""<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>ESP-NOW v2.0 Zero-AP Live Video</title>
<style>
  body { margin:0; background:#0d1117; color:#e6edf3; font-family:system-ui,sans-serif; display:flex; flex-direction:column; align-items:center; justify-content:center; min-height:100vh; }
  .wrap { position:relative; border:1px solid #30363d; border-radius:12px; overflow:hidden; box-shadow:0 12px 40px rgba(0,0,0,0.5); }
  img { display:block; max-width:92vw; max-height:80vh; background:#000; }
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
          `${s.host_fps.toFixed(1)} FPS | ${s.mbps.toFixed(2)} Mbps | Ch ${s.ch} | RSSI ${s.rssi} dBm | ${(s.frame_len/1024).toFixed(1)} KB`;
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
            import json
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

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port", default="/dev/ttyACM0")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--snapshot", default=None)
    ap.add_argument("--record-seconds", type=float, default=0.0)
    ap.add_argument("--output", default="/home/ryo/.t3/projects/project-like-rpinow/espnow-live-video/live_test.mp4")
    args = ap.parse_args()

    if args.record_seconds > 0:
        serial_reader(args.port, args.snapshot, args.record_seconds, args.output)
    else:
        t = threading.Thread(target=serial_reader, args=(args.port, args.snapshot, 0.0, None), daemon=True)
        t.start()
        print(f"[viewer] Open http://127.0.0.1:{args.http_port} to watch live video!")
        ThreadedHTTPServer(("127.0.0.1", args.http_port), Handler).serve_forever()
