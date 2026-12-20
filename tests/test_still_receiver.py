#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Synthetic binary stream & logger unit tests for examples/still-photo-test/receiver.py."""

import csv
import pathlib
import struct
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "examples" / "still-photo-test"))

import receiver  # noqa: E402


def make_jpeg(tag: bytes) -> bytes:
    return b"\xff\xd8\xff\xe0" + tag + b"\xff\xd9"


def pack_record(
    rec_type: int,
    status: int,
    channel: int,
    rssi: int,
    photo_id: int,
    expected_len: int,
    transfer_ms: int,
    fec_recovered: int,
    chunks_rx: int,
    total_chunks: int,
    payload: bytes = b"",
    reserved: int = 0,
) -> bytes:
    return (
        receiver.SYNC_MAGIC
        + struct.pack(
            receiver.HDR_BODY_FMT,
            rec_type,
            status,
            channel,
            rssi,
            photo_id,
            len(payload),
            expected_len,
            transfer_ms,
            fec_recovered,
            chunks_rx,
            total_chunks,
            reserved,
        )
        + payload
    )


def main() -> None:
    assert receiver.HDR_TOTAL_SIZE == 32, f"Expected 32-byte header, got {receiver.HDR_TOTAL_SIZE}"

    jpg0 = make_jpeg(b"QXGA_PHOTO_000_PAYLOAD")
    jpg1 = make_jpeg(b"QXGA_PHOTO_001_SPLIT_STREAM")

    pkt_ok0 = pack_record(
        receiver.TYPE_PHOTO, 0, 6, -58, 0, len(jpg0), 145, 2, 95, 95, payload=jpg0
    )
    pkt_fail1 = pack_record(
        receiver.TYPE_FAIL, 1, 6, -71, 1, 130000, 920, 0, 80, 90, payload=b""
    )
    pkt_ok2 = pack_record(
        receiver.TYPE_PHOTO, 0, 6, -60, 2, len(jpg1), 160, 1, 96, 96, payload=jpg1
    )
    pkt_done = pack_record(
        receiver.TYPE_DONE, 0, 6, -60, 0x12345678, 2, 300120, 1, 0, 0, payload=b""
    )
    bogus = pack_record(
        receiver.TYPE_PHOTO, 0, 6, -50, 99, 100, 10, 0, 1, 1, payload=b"", reserved=1
    )

    stream = b"ESP-IDF boot log...\r\n" + bogus + pkt_ok0 + b"\x00junk" + pkt_fail1 + pkt_ok2[:19]
    buf = bytearray(stream)

    recs = receiver.parse_records_from_buffer(buf)
    assert len(recs) == 2, f"Expected 2 complete records, got {len(recs)}"
    assert recs[0]["type"] == receiver.TYPE_PHOTO
    assert recs[0]["photo_id"] == 0
    assert recs[0]["rssi"] == -58
    assert recs[0]["transfer_ms"] == 145
    assert recs[0]["fec_recovered"] == 2
    assert recs[0]["payload"] == jpg0

    assert recs[1]["type"] == receiver.TYPE_FAIL
    assert recs[1]["photo_id"] == 1
    assert recs[1]["status_name"] == "INCOMPLETE"
    assert recs[1]["chunks_rx"] == 80 and recs[1]["total_chunks"] == 90

    # Feed remainder of split photo + DONE packet
    buf.extend(pkt_ok2[19:] + pkt_done)
    recs2 = receiver.parse_records_from_buffer(buf)
    assert len(recs2) == 2, f"Expected 2 remaining records, got {len(recs2)}"
    assert recs2[0]["type"] == receiver.TYPE_PHOTO and recs2[0]["photo_id"] == 2
    assert recs2[0]["payload"] == jpg1
    assert recs2[1]["type"] == receiver.TYPE_DONE and recs2[1]["photo_id"] == 0x12345678
    assert len(buf) == 0

    # Verify disk save, CSV logging, and summary calculation
    with tempfile.TemporaryDirectory() as tmp:
        out_dir = pathlib.Path(tmp) / "photos"
        csv_path = pathlib.Path(tmp) / "log.csv"
        rec_logger = receiver.StillSessionRecorder(out_dir, csv_path)
        try:
            for r in recs + recs2:
                line = rec_logger.handle_record(r)
                assert len(line) > 0
            summary = rec_logger.summary_line()
        finally:
            rec_logger.close()

        assert rec_logger.ok_count == 2
        assert rec_logger.fail_count == 1
        assert rec_logger.total_fec == 3
        assert (out_dir / "photo_000.jpg").read_bytes() == jpg0
        assert (out_dir / "photo_002.jpg").read_bytes() == jpg1
        assert not (out_dir / "photo_001.jpg").exists()
        assert "total=3 ok=2 fail=1" in summary

        with csv_path.open("r", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 3
        assert rows[0]["result"] == "OK" and rows[0]["transfer_ms"] == "145"
        assert rows[1]["result"] == "FAIL" and rows[1]["status"] == "INCOMPLETE"
        assert rows[2]["result"] == "OK" and rows[2]["fec_recovered"] == "1"

    # Unlinked STILL_RX [WAIT] ASCII heartbeat lines before a STIL record are ignored cleanly
    hb_buf = bytearray(
        b"STILL_RX [WAIT]: listening Ch 11 (fixed=13, peer=02:00:00:00:00:01)\n"
        b"STILL_RX [WAIT]: listening Ch 11 (fixed=13, peer=02:00:00:00:00:01)\n"
    )
    hb_buf.extend(pkt_ok0)
    hb_recs = receiver.parse_records_from_buffer(hb_buf)
    assert len(hb_recs) == 1 and hb_recs[0]["type"] == receiver.TYPE_PHOTO and hb_recs[0]["payload"] == jpg0
    assert len(hb_buf) == 0

    print("ALL STILL PHOTO RECEIVER UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
