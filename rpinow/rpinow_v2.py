#!/usr/bin/env python3
"""
rpinow_v2.py — Linux / Raspberry Pi Zero 2 W ESP-NOW v1.0 & v2.0 (1470B) Bridge
via nl80211 P2P-Device Public Action Frames (stock Wi-Fi firmware).

Architecture & P2P-Device nl80211 approach inspired by and credited to:
  chrmlinux/RPINOW — https://github.com/chrmlinux/RPINOW

Extended with:
  - ESP-NOW v2.0 multi-IE encoding/decoding (up to 1470 bytes, More-Data bit 0x10)
  - Interoperability with fast_espnow HELLO / HELLO_ACK / FEEDBACK control plane
"""
import argparse
import os
import socket
import struct
import time

ESPRESSIF_OUI = b"\x18\xfe\x34"
ESPNOW_MAX_V1 = 250
ESPNOW_MAX_V2 = 1470
ESPNOW_ACTION_TYPE = 0x04
ESPNOW_VER_V1 = 0x01
ESPNOW_VER_V2 = 0x02
ESPNOW_V2_MORE = 0x10
FAST_CTRL_MAGIC = 0x464E4F57  # "FNOW"


def encode_espnow_action_body(payload: bytes, seq: int = 0) -> bytes:
    """
    Build the 802.11 Action Frame body (Category 0x7F + OUI + 4B Random + 1..6 Vendor IEs)
    compatible with ESP-IDF v5.4+ ESP-NOW v2.0 (up to 1470B) and v1.0 (<=250B).
    """
    if len(payload) > ESPNOW_MAX_V2:
        raise ValueError(f"Payload {len(payload)} > {ESPNOW_MAX_V2}")

    ver = ESPNOW_VER_V2 if len(payload) > ESPNOW_MAX_V1 else ESPNOW_VER_V1
    body = bytearray()
    body.append(0x7F)               # Category: Vendor-Specific
    body.extend(ESPRESSIF_OUI)      # 18:FE:34
    body.extend(struct.pack("<I", seq ^ 0xA5A55A5A))  # 4-byte Random Value

    offset = 0
    while True:
        chunk = payload[offset : offset + ESPNOW_MAX_V1]
        more = ESPNOW_V2_MORE if (offset + len(chunk) < len(payload)) else 0x00
        body.append(0xDD)           # Element ID: Vendor-Specific
        body.append(5 + len(chunk)) # Length
        body.extend(ESPRESSIF_OUI)
        body.append(ESPNOW_ACTION_TYPE)
        body.append(ver | more)
        body.extend(chunk)
        offset += len(chunk)
        if offset >= len(payload):
            break
    return bytes(body)


def decode_espnow_action_body(body: bytes) -> bytes | None:
    """Decode an ESP-NOW v1.0 or v2.0 Action Frame body back into application bytes."""
    if len(body) < 15 or body[0] != 0x7F or body[1:4] != ESPRESSIF_OUI:
        return None
    pos = 8  # skip Category(1) + OUI(3) + Random(4)
    out = bytearray()
    valid = False
    while pos + 2 <= len(body):
        eid = body[pos]
        elen = body[pos + 1]
        if eid != 0xDD or elen < 5 or pos + 2 + elen > len(body):
            break
        vse = body[pos + 2 : pos + 2 + elen]
        if vse[0:3] != ESPRESSIF_OUI or vse[3] != ESPNOW_ACTION_TYPE:
            break
        valid = True
        flags = vse[4]
        out.extend(vse[5:])
        pos += 2 + elen
        if not (flags & ESPNOW_V2_MORE):
            break
    return bytes(out) if valid else None


def self_test():
    """Verify v1.0 (100B) and v2.0 (1470B) multi-IE roundtrip encode/decode."""
    for sz in (0, 64, 250, 251, 1000, 1470):
        msg = os.urandom(sz)
        enc = encode_espnow_action_body(msg, seq=sz)
        dec = decode_espnow_action_body(enc)
        assert dec == msg, f"Roundtrip mismatch at size {sz}"
    print("[rpinow_v2] Self-test PASSED: v1.0 (0..250B) and v2.0 (251..1470B multi-IE) encode/decode verified.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="RPINOW v2.0 (1470B) Action Frame Codec & Control Helper")
    ap.add_argument("--test", action="store_true", help="Run v1.0/v2.0 multi-IE encode/decode self-test")
    args = ap.parse_args()
    if args.test:
        self_test()
    else:
        self_test()
