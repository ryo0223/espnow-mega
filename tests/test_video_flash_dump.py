#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host unit tests for tools/video_flash_dump.py."""

from __future__ import annotations

import pathlib
import struct
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import video_flash_dump as vfd


def make_v2_frame(frame_id: int, jpeg: bytes, rssi: int = -42, ch: int = 13) -> bytes:
    hdr = struct.pack(
        vfd.HDR_V2_FMT,
        frame_id,
        len(jpeg),
        rssi,
        ch,
        250,
        1000 + frame_id * 40,
        1,
        12,
    )
    return vfd.SYNC_V2 + hdr + jpeg


def main() -> None:
    j0 = b"\xff\xd8" + b"FRAME0_PAYLOAD" * 100 + b"\xff\xd9"
    j1 = b"\xff\xd8" + b"FRAME1_PAYLOAD" * 150 + b"\xff\xd9"
    raw = make_v2_frame(10, j0) + make_v2_frame(11, j1)

    stream = (
        b"VID_RX [WAIT]: noise\n"
        + f"VID_DUMP_BEGIN {len(raw)} 2 3000\n".encode("ascii")
        + raw
        + b"\nVID_DUMP_END\n"
    )
    meta, payload = vfd.extract_dump_stream(stream)
    assert meta is not None and payload is not None
    assert meta["data_bytes"] == len(raw)
    assert meta["frame_count"] == 2
    assert meta["duration_ms"] == 3000
    assert payload == raw

    frames = vfd.parse_v2_frames(payload)
    assert len(frames) == 2
    assert frames[0]["frame_id"] == 10 and frames[0]["jpeg"] == j0
    assert frames[1]["frame_id"] == 11 and frames[1]["jpeg"] == j1

    with tempfile.TemporaryDirectory() as td:
        out_dir = pathlib.Path(td) / "frames"
        csv_path = pathlib.Path(td) / "frames.csv"
        saved = vfd.save_frames(frames, out_dir, csv_path)
        assert saved == 2
        assert (out_dir / "frame_0000_id10.jpg").read_bytes() == j0
        assert (out_dir / "frame_0001_id11.jpg").read_bytes() == j1
        assert csv_path.exists() and len(csv_path.read_text().splitlines()) == 3

    summary = vfd.summarize_frames(frames, 3000)
    assert "frames=2" in summary and "eff_fps=" in summary
    print("ALL VIDEO FLASH DUMP UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
