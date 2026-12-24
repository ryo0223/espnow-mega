#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
UDP chunk-forwarding ("DIV1") + VRRP election heartbeat ("DVHB" v2) helper & self-test
for espnow-mega macro-diversity RX nodes.

Use this on RX nodes where ESP-NOW payloads arrive in Python (e.g. Pi Zero 2 W / Pi 3A+
running RPINOW nl80211 CMD_REGISTER_FRAME) to forward raw FVI2/BCST payloads to the
multicast diversity group (239.255.57.1:5700) and announce 1 Hz RF presence on DIV_HB
(239.255.57.1:5701) so the elected MASTER can track RF feedback leadership.
"""

import argparse
import ipaddress
import os
import socket
import struct
import time

DIV1_MAGIC = 0x44495631  # "DIV1"
DIV1_VERSION = 1
DIV1_HDR_FMT = "<IBBBb6sHI"  # 20 bytes matching pi_rx_div_hdr_t
DIV1_HDR_SIZE = struct.calcsize(DIV1_HDR_FMT)

DIV_HB_MAGIC = 0x44564842  # "DVHB"
DIV_HB_VERSION = 2
DIV_HB_FMT = "<IBBBBBbHBBBBIII"  # 28 bytes matching pi_rx_div_hb_t (epoch, seq, 32-bit instance_id)
DIV_HB_SIZE = struct.calcsize(DIV_HB_FMT)

DEFAULT_MCAST_GROUP = "239.255.57.1"
DEFAULT_DIV1_PORT = 5700
DEFAULT_HB_PORT = 5701

NODE_NONE = 0xFF
ROLE_FORWARD = 0
ROLE_BACKUP = 1
ROLE_VICE = 2
ROLE_MASTER = 3

HB_FLAG_RF_TX_CAP = 1 << 0
HB_FLAG_NON_PREEMPT = 1 << 1
HB_FLAG_HANDOFF = 1 << 2

MAX_NODES = 8
MAX_PAYLOAD = 1470


def _is_multicast(host: str) -> bool:
    try:
        return ipaddress.ip_address(host).is_multicast
    except ValueError:
        return False


def _default_instance_id() -> int:
    tok = struct.unpack("<I", os.urandom(4))[0]
    return tok if tok != 0 else 1


def encode_div1(
    node_id: int,
    channel: int,
    rssi_dbm: int,
    src_mac: bytes,
    payload: bytes,
    rx_ts_ms: int | None = None,
) -> bytes:
    if not (0 <= node_id < MAX_NODES):
        raise ValueError(f"node_id out of range: {node_id}")
    if len(src_mac) != 6:
        raise ValueError(f"src_mac must be 6 bytes, got {len(src_mac)}")
    if not (1 <= len(payload) <= MAX_PAYLOAD):
        raise ValueError(f"payload len out of range: {len(payload)}")
    if rx_ts_ms is None:
        rx_ts_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
    rssi_clamped = max(-128, min(127, int(rssi_dbm)))
    hdr = struct.pack(
        DIV1_HDR_FMT,
        DIV1_MAGIC,
        DIV1_VERSION,
        node_id,
        channel & 0xFF,
        rssi_clamped,
        src_mac,
        len(payload),
        rx_ts_ms & 0xFFFFFFFF,
    )
    return hdr + payload


def decode_div1(pkt: bytes):
    if len(pkt) < DIV1_HDR_SIZE:
        raise ValueError("packet shorter than DIV1 header")
    magic, ver, node_id, ch, rssi, src_mac, plen, rx_ts_ms = struct.unpack_from(DIV1_HDR_FMT, pkt, 0)
    if magic != DIV1_MAGIC or ver != DIV1_VERSION:
        raise ValueError(f"bad DIV1 magic/ver: 0x{magic:08x} v{ver}")
    if node_id >= MAX_NODES or plen == 0 or plen > MAX_PAYLOAD or DIV1_HDR_SIZE + plen > len(pkt):
        raise ValueError("invalid DIV1 header fields")
    return {
        "node_id": node_id,
        "channel": ch,
        "rssi_dbm": rssi,
        "src_mac": src_mac,
        "rx_ts_ms": rx_ts_ms,
        "payload": pkt[DIV1_HDR_SIZE : DIV1_HDR_SIZE + plen],
    }


def encode_div_hb(
    node_id: int,
    agg_prio: int = 0,
    role: int = ROLE_FORWARD,
    flags: int = HB_FLAG_NON_PREEMPT,
    rx_rssi_dbm: int = 0,
    rx_loss_x10: int = 0,
    master_id: int = NODE_NONE,
    vice_id: int = NODE_NONE,
    rf_leader_id: int = NODE_NONE,
    instance_id: int = 1,
    epoch: int = 0,
    seq: int = 0,
) -> bytes:
    if not (0 <= node_id < MAX_NODES):
        raise ValueError(f"node_id out of range: {node_id}")
    if not (0 <= role <= ROLE_MASTER):
        raise ValueError(f"role out of range: {role}")
    if not (1 <= instance_id <= 0xFFFFFFFF):
        raise ValueError(f"instance_id must be 1..0xFFFFFFFF, got {instance_id}")
    rssi_clamped = max(-128, min(127, int(rx_rssi_dbm)))
    loss_clamped = max(0, min(1000, int(rx_loss_x10)))
    return struct.pack(
        DIV_HB_FMT,
        DIV_HB_MAGIC,
        DIV_HB_VERSION,
        node_id,
        agg_prio & 0xFF,
        role & 0xFF,
        flags & 0xFF,
        rssi_clamped,
        loss_clamped,
        master_id & 0xFF,
        vice_id & 0xFF,
        rf_leader_id & 0xFF,
        0,
        epoch & 0xFFFFFFFF,
        seq & 0xFFFFFFFF,
        instance_id & 0xFFFFFFFF,
    )


def decode_div_hb(pkt: bytes):
    if len(pkt) < DIV_HB_SIZE:
        raise ValueError("packet shorter than DIV_HB header")
    (
        magic,
        ver,
        node_id,
        agg_prio,
        role,
        flags,
        rx_rssi_dbm,
        rx_loss_x10,
        master_id,
        vice_id,
        rf_leader_id,
        reserved,
        epoch,
        seq,
        instance_id,
    ) = struct.unpack_from(DIV_HB_FMT, pkt, 0)
    if magic != DIV_HB_MAGIC or ver != DIV_HB_VERSION:
        raise ValueError(f"bad DIV_HB magic/ver: 0x{magic:08x} v{ver}")
    if node_id >= MAX_NODES or role > ROLE_MASTER or rx_loss_x10 > 1000 or reserved != 0 or instance_id == 0:
        raise ValueError("invalid DIV_HB header fields")
    for ref in (master_id, vice_id, rf_leader_id):
        if ref != NODE_NONE and ref >= MAX_NODES:
            raise ValueError(f"invalid node ref: {ref}")
    # Mirror C semantic role/priority invariants
    if role == ROLE_FORWARD and agg_prio != 0:
        raise ValueError("ROLE_FORWARD must have agg_prio == 0")
    if role == ROLE_MASTER and (agg_prio == 0 or master_id != node_id or vice_id == node_id):
        raise ValueError("invalid ROLE_MASTER invariants")
    if role in (ROLE_BACKUP, ROLE_VICE) and agg_prio == 0:
        raise ValueError("BACKUP/VICE must have agg_prio > 0")
    return {
        "node_id": node_id,
        "agg_prio": agg_prio,
        "role": role,
        "flags": flags,
        "rx_rssi_dbm": rx_rssi_dbm,
        "rx_loss_x10": rx_loss_x10,
        "master_id": master_id,
        "vice_id": vice_id,
        "rf_leader_id": rf_leader_id,
        "instance_id": instance_id,
        "epoch": epoch,
        "seq": seq,
    }


class Div1UdpForwarder:
    """UDP forwarder wrapping raw ESP-NOW payloads into DIV1 datagrams (unicast or multicast TTL=1)."""

    def __init__(
        self,
        agg_host: str = DEFAULT_MCAST_GROUP,
        agg_port: int = DEFAULT_DIV1_PORT,
        node_id: int = 0,
        channel: int = 13,
        mcast_if: str | None = None,
    ):
        self.node_id = node_id
        self.channel = channel
        self.addr = (agg_host, agg_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if _is_multicast(agg_host):
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("b", 1))
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, struct.pack("b", 1))
            if mcast_if and mcast_if != "0.0.0.0":
                self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(mcast_if))
        self.sent_pkts = 0

    def forward(self, src_mac: bytes, payload: bytes, rssi_dbm: int = 0) -> int:
        pkt = encode_div1(self.node_id, self.channel, rssi_dbm, src_mac, payload)
        n = self.sock.sendto(pkt, self.addr)
        self.sent_pkts += 1
        return n

    def close(self):
        self.sock.close()


class DivHbAnnouncer:
    """1 Hz DIV_HB v2 presence + RF-health announcer for forward-only Python RX nodes."""

    def __init__(
        self,
        node_id: int,
        rf_tx_cap: bool = False,
        mcast_group: str = DEFAULT_MCAST_GROUP,
        hb_port: int = DEFAULT_HB_PORT,
        instance_id: int | None = None,
        mcast_if: str | None = None,
    ):
        self.node_id = node_id
        self.rf_tx_cap = rf_tx_cap
        self.instance_id = _default_instance_id() if instance_id is None else (instance_id or 1)
        self.addr = (mcast_group, hb_port)
        self.seq = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if _is_multicast(mcast_group):
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("b", 1))
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, struct.pack("b", 1))
            if mcast_if and mcast_if != "0.0.0.0":
                self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(mcast_if))

    def send_presence(self, rssi_dbm: int = 0, loss_x10: int = 0) -> int:
        self.seq += 1
        flags = HB_FLAG_NON_PREEMPT | (HB_FLAG_RF_TX_CAP if self.rf_tx_cap else 0)
        pkt = encode_div_hb(
            node_id=self.node_id,
            agg_prio=0,
            role=ROLE_FORWARD,
            flags=flags,
            rx_rssi_dbm=rssi_dbm,
            rx_loss_x10=loss_x10,
            instance_id=self.instance_id,
            seq=self.seq,
        )
        return self.sock.sendto(pkt, self.addr)

    def close(self):
        self.sock.close()


def _selftest() -> None:
    assert DIV1_HDR_SIZE == 20, f"expected 20B DIV1 header, got {DIV1_HDR_SIZE}"
    assert DIV_HB_SIZE == 28, f"expected 28B DIV_HB v2 header, got {DIV_HB_SIZE}"

    mac = bytes.fromhex("246f28aabbcc")
    payload = b"FVI2" + bytes(range(32))
    wire = encode_div1(2, 13, -58, mac, payload, rx_ts_ms=123456)
    assert len(wire) == 20 + len(payload)
    dec = decode_div1(wire)
    assert dec["node_id"] == 2
    assert dec["channel"] == 13
    assert dec["rssi_dbm"] == -58
    assert dec["src_mac"] == mac
    assert dec["rx_ts_ms"] == 123456
    assert dec["payload"] == payload

    hb_wire = encode_div_hb(
        node_id=3,
        agg_prio=150,
        role=ROLE_VICE,
        flags=HB_FLAG_RF_TX_CAP | HB_FLAG_NON_PREEMPT,
        rx_rssi_dbm=-62,
        rx_loss_x10=45,
        master_id=0,
        vice_id=3,
        rf_leader_id=2,
        instance_id=0xCAFEBABE,
        epoch=5,
        seq=12,
    )
    assert len(hb_wire) == 28
    hb = decode_div_hb(hb_wire)
    assert hb["node_id"] == 3 and hb["agg_prio"] == 150 and hb["role"] == ROLE_VICE
    assert hb["rx_rssi_dbm"] == -62 and hb["rx_loss_x10"] == 45
    assert hb["master_id"] == 0 and hb["vice_id"] == 3 and hb["rf_leader_id"] == 2
    assert hb["instance_id"] == 0xCAFEBABE and hb["epoch"] == 5 and hb["seq"] == 12

    # Semantic validation rejects inconsistent MASTER with agg_prio=0
    bad_hb = encode_div_hb(node_id=1, agg_prio=0, role=ROLE_MASTER, master_id=1, instance_id=9)
    try:
        decode_div_hb(bad_hb)
        raise AssertionError("expected ValueError for MASTER with agg_prio=0")
    except ValueError:
        pass

    # Loopback UDP smoke tests (DIV1 + DIV_HB v2)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    port = rx.getsockname()[1]

    fwd = Div1UdpForwarder("127.0.0.1", port, node_id=1, channel=13)
    fwd.forward(mac, payload, rssi_dbm=-61)
    data, _ = rx.recvfrom(2048)
    dec2 = decode_div1(data)
    assert dec2["node_id"] == 1 and dec2["rssi_dbm"] == -61 and dec2["payload"] == payload
    fwd.close()

    ann = DivHbAnnouncer(node_id=4, rf_tx_cap=True, mcast_group="127.0.0.1", hb_port=port, instance_id=0x12345678)
    ann.send_presence(rssi_dbm=-67, loss_x10=33)
    hb_data, _ = rx.recvfrom(256)
    hb2 = decode_div_hb(hb_data)
    assert hb2["node_id"] == 4 and hb2["role"] == ROLE_FORWARD and hb2["rx_loss_x10"] == 33
    assert hb2["instance_id"] == 0x12345678
    assert (hb2["flags"] & HB_FLAG_RF_TX_CAP) != 0 and hb2["seq"] == 1
    ann.close()
    rx.close()
    print("ALL DIV1 + DIV_HB v2 UDP FORWARDER PYTHON TESTS PASSED")


def main() -> None:
    ap = argparse.ArgumentParser(description="DIV1/DIV_HB UDP forwarder helper / selftest")
    ap.add_argument("--selftest", action="store_true", help="Run DIV1 + DIV_HB wire & loopback self-test")
    args = ap.parse_args()
    if args.selftest:
        _selftest()
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
