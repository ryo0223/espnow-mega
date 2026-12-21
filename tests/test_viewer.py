#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Synthetic binary stream & relative latency unit tests for espnow-live-video/viewer.py."""

import math
import pathlib
import struct
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "espnow-live-video"))

import viewer  # noqa: E402


def make_jpeg(tag: bytes) -> bytes:
    return b"\xff\xd8\xff\xe0" + tag + b"\xff\xd9"


def pack_v2(frame_id: int, jpeg: bytes, rssi: int, ch: int, fps_x10: int,
            tx_ts_ms: int, fec_rec: int, rx_reasm_ms: int) -> bytes:
    return (
        viewer.SYNC_V2
        + struct.pack(
            viewer.HDR_V2_FMT,
            frame_id,
            len(jpeg),
            rssi,
            ch,
            fps_x10,
            tx_ts_ms,
            fec_rec,
            rx_reasm_ms,
        )
        + jpeg
    )


def pack_v1(frame_id: int, jpeg: bytes, rssi: int, ch: int, fps_x10: int) -> bytes:
    return (
        viewer.SYNC_V1
        + struct.pack(viewer.HDR_V1_FMT, frame_id, len(jpeg), rssi, ch, fps_x10)
        + jpeg
    )


def test_relative_latency_no_double_count() -> None:
    """P2-5: transport_rel_ms = raw_delta - min_raw_delta without adding rx_reasm_ms."""
    tracker = viewer.RelativeLatencyTracker()
    # Fixed fixture: clock_offset = 49000 ms, varying transit (includes rx_reasm_ms)
    # Frame 0: tx_ts=1000, transit=50ms (rx_reasm=10ms) -> host=50050 -> raw_delta=49050 (min) -> rel=0.0
    assert math.isclose(tracker.update(50050.0, 1000.0), 0.0, abs_tol=1e-6)
    # Frame 1: tx_ts=1040, transit=75ms (rx_reasm=35ms) -> host=50115 -> raw_delta=49075 -> rel=25.0 (NOT 25+35=60)
    assert math.isclose(tracker.update(50115.0, 1040.0), 25.0, abs_tol=1e-6)
    # Frame 2: faster transit=40ms (rx_reasm=5ms) -> host=50120 -> raw_delta=49040 (new min) -> rel=0.0
    assert math.isclose(tracker.update(50120.0, 1080.0), 0.0, abs_tol=1e-6)
    # Frame 3: transit=70ms (rx_reasm=40ms) -> host=50190 -> raw_delta=49070 -> rel=30.0 (NOT 30+40=70)
    assert math.isclose(tracker.update(50190.0, 1120.0), 30.0, abs_tol=1e-6)


def main() -> None:
    jpg1 = make_jpeg(b"V1_LEGACY_FRAME")
    jpg2 = make_jpeg(b"V2_FEC_FRAME_OK")
    jpg3 = make_jpeg(b"V2_SPLIT_CHUNK_")

    # 1. Mixed stream: leading noise + V1 + noise + bogus V2 (frame_len=0) + V2 + truncated V2
    bogus_v2 = viewer.SYNC_V2 + struct.pack(viewer.HDR_V2_FMT, 99, 0, -50, 11, 100, 0, 0, 0)
    pkt_v1 = pack_v1(10, jpg1, -48, 11, 185)
    pkt_v2 = pack_v2(11, jpg2, -41, 6, 230, 123456, 3, 28)
    pkt_v2_split = pack_v2(12, jpg3, -55, 1, 142, 123500, 1, 45)

    stream = b"\x00\x11\x22noise" + pkt_v1 + b"junk" + bogus_v2 + pkt_v2 + pkt_v2_split[:15]
    buf = bytearray(stream)

    frames = viewer.parse_frames_from_buffer(buf)
    assert len(frames) == 2, f"Expected 2 complete frames, got {len(frames)}"

    # Verify V1 frame
    f1 = frames[0]
    assert f1["is_v2"] is False
    assert f1["frame_id"] == 10
    assert f1["rssi"] == -48
    assert f1["ch"] == 11
    assert f1["fps_x10"] == 185
    assert f1["tx_ts_ms"] == 0 and f1["fec_rec"] == 0 and f1["rx_reasm_ms"] == 0
    assert f1["jpeg"] == jpg1

    # Verify V2 frame
    f2 = frames[1]
    assert f2["is_v2"] is True
    assert f2["frame_id"] == 11
    assert f2["rssi"] == -41
    assert f2["ch"] == 6
    assert f2["fps_x10"] == 230
    assert f2["tx_ts_ms"] == 123456
    assert f2["fec_rec"] == 3
    assert f2["rx_reasm_ms"] == 28
    assert f2["jpeg"] == jpg2

    # 2. Feed remaining bytes of split V2 frame
    buf.extend(pkt_v2_split[15:])
    frames2 = viewer.parse_frames_from_buffer(buf)
    assert len(frames2) == 1, f"Expected 1 completed split frame, got {len(frames2)}"
    assert frames2[0]["frame_id"] == 12
    assert frames2[0]["jpeg"] == jpg3
    assert len(buf) == 0

    # 2b. Unlinked VID_RX [WAIT] ASCII heartbeat lines before a V2 frame are ignored cleanly
    hb_buf = bytearray(
        b"VID_RX [WAIT]: listening Ch 11 (fixed=13, fec=ON, ok=0, drop=0)\n"
        b"VID_RX [WAIT]: listening Ch 11 (fixed=13, fec=ON, ok=0, drop=0)\n"
    )
    hb_buf.extend(pkt_v2)
    hb_frames = viewer.parse_frames_from_buffer(hb_buf)
    assert len(hb_frames) == 1 and hb_frames[0]["frame_id"] == 11 and hb_frames[0]["jpeg"] == jpg2
    assert len(hb_buf) == 0

    # 3. Relative transport latency fixture (P2-5)
    test_relative_latency_no_double_count()

    # 4. HTTP bind host: loopback by default, explicit LAN bind opt-in
    assert viewer.parse_args([]).http_host == "127.0.0.1"
    assert viewer.parse_args(["--http-host", "0.0.0.0"]).http_host == "0.0.0.0"

    print("ALL VIEWER V1/V2 STREAM PARSER & RELATIVE LATENCY TESTS PASSED")


if __name__ == "__main__":
    main()
