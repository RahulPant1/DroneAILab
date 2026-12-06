"""MAVLink 2 by hand: what a ground station and a drone actually send each other.

A MAVLink 2 packet (https://mavlink.io/en/guide/serialization.html):

    0xFD  len  incompat  compat  seq  sysid  compid  msgid(3 bytes)  payload(len)  checksum(2)  [signature(13)]

- payload: the message's fields packed little-endian, BIGGEST types first (so nothing needs padding), with
  trailing zero bytes cut off (MAVLink 2 saves air time that way; the receiver puts them back).
- seq counts 0..255 per sender: a gap tells the receiver packets were lost.
- checksum: CRC-16/MCRF4XX (the "X.25" CRC) over everything after 0xFD, plus one extra byte per message type
  (CRC_EXTRA) that changes if the message's definition changes, so two sides with different definitions don't
  misread each other.
- signature (only if incompat bit 0 is set): link id, a 48-bit timestamp (10 µs since 2015-01-01) and the first
  6 bytes of SHA-256(secret key + header + payload + checksum + link id + timestamp). Without the 32-byte key
  nobody can make a packet the drone will accept; the timestamp stops someone replaying an old one.

Only a handful of messages, enough to show how it works; tests check every byte against pymavlink.
"""

from __future__ import annotations

import hashlib
import struct
from dataclasses import dataclass

STX = 0xFD
HEADER_LEN = 10
SIGNATURE_LEN = 13
SIGNED = 0x01

# id: (name, struct format with the biggest fields first, field names in that order, CRC_EXTRA)
MESSAGES = {
    1: ("SYS_STATUS", "<IIIHHhHHHHHHb",
        ("onboard_control_sensors_present", "onboard_control_sensors_enabled", "onboard_control_sensors_health",
         "load", "voltage_battery", "current_battery", "drop_rate_comm", "errors_comm", "errors_count1",
         "errors_count2", "errors_count3", "errors_count4", "battery_remaining"), 124),
    0: ("HEARTBEAT", "<IBBBBB", ("custom_mode", "type", "autopilot", "base_mode", "system_status", "mavlink_version"), 50),
    30: ("ATTITUDE", "<Iffffff", ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"), 39),
    33: ("GLOBAL_POSITION_INT", "<IiiiihhhH",
         ("time_boot_ms", "lat", "lon", "alt", "relative_alt", "vx", "vy", "vz", "hdg"), 104),
    74: ("VFR_HUD", "<ffffhH", ("airspeed", "groundspeed", "alt", "climb", "heading", "throttle"), 20),
    76: ("COMMAND_LONG", "<fffffffHBBB", ("param1", "param2", "param3", "param4", "param5", "param6", "param7",
                                          "command", "target_system", "target_component", "confirmation"), 152),
    77: ("COMMAND_ACK", "<HBBiBB", ("command", "result", "progress", "result_param2", "target_system",
                                    "target_component"), 143),
    109: ("RADIO_STATUS", "<HHBBBBB", ("rxerrors", "fixed", "rssi", "remrssi", "txbuf", "noise", "remnoise"), 185),
}
IDS = {v[0]: k for k, v in MESSAGES.items()}


def crc_x25(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX, byte by byte, as in every MAVLink library."""
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def _timestamp_now() -> int:
    import time
    return int((time.time() - 1420070400) * 100_000)  # 10 µs units since 2015-01-01


def signature(key: bytes, header_payload_crc: bytes, link_id: int, timestamp: int) -> bytes:
    """The 6-byte signature: SHA-256 of key + packet so far + link id + timestamp, first 6 bytes."""
    h = hashlib.sha256()
    h.update(key)
    h.update(header_payload_crc)
    h.update(bytes([link_id]) + timestamp.to_bytes(6, "little"))
    return h.digest()[:6]


def encode(name: str, fields: dict, seq: int, sysid: int = 1, compid: int = 1, key: bytes | None = None,
           link_id: int = 0, timestamp: int | None = None) -> bytes:
    """Fields -> the bytes on the wire."""
    msgid = IDS[name]
    _, fmt, order, extra = MESSAGES[msgid]
    payload = struct.pack(fmt, *(fields.get(f, 0) for f in order))
    payload = payload.rstrip(b"\x00") or b"\x00"  # MAVLink 2: trailing zeros aren't sent (at least one byte is)
    incompat = SIGNED if key is not None else 0
    header = bytes([STX, len(payload), incompat, 0, seq & 0xFF, sysid, compid]) + msgid.to_bytes(3, "little")
    crc = crc_x25(header[1:] + payload)
    crc = crc_x25(bytes([extra]), crc)
    out = header + payload + crc.to_bytes(2, "little")
    if key is not None:
        ts = _timestamp_now() if timestamp is None else timestamp
        out += bytes([link_id]) + ts.to_bytes(6, "little") + signature(key, out, link_id, ts)
    return out


@dataclass
class Packet:
    name: str
    fields: dict
    seq: int
    sysid: int
    compid: int
    signed: bool
    sig_ok: bool | None  # None = not signed (or no key to check with)
    timestamp: int | None
    size: int


class Parser:
    """Bytes in (any chunks, any amount of junk between packets) -> Packets out. Counts what it threw away."""

    def __init__(self, key: bytes | None = None):
        self.buf = bytearray()
        self.key = key
        self.bad_crc = 0
        self.unknown = 0
        self.junk_bytes = 0

    def feed(self, data: bytes) -> list[Packet]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(bytes([STX]))
            if i < 0:
                self.junk_bytes += len(self.buf)
                self.buf.clear()
                return out
            if i:
                self.junk_bytes += i
                del self.buf[:i]
            if len(self.buf) < HEADER_LEN:
                return out
            if self.buf[2] & ~SIGNED:
                # an unknown incompat flag: not a real packet start (a stray 0xFD in the noise), as MAVLink's C
                # parser decides. Without this, a stray 0xFD followed by a big "length" waits for 280 bytes.
                self.junk_bytes += 1
                del self.buf[:1]
                continue
            n = self.buf[1]
            signed = bool(self.buf[2] & SIGNED)
            total = HEADER_LEN + n + 2 + (SIGNATURE_LEN if signed else 0)
            if len(self.buf) < total:
                return out
            pkt = bytes(self.buf[:total])
            msgid = int.from_bytes(pkt[7:10], "little")
            if msgid not in MESSAGES:
                self.unknown += 1
                del self.buf[:total]
                continue
            name, fmt, order, extra = MESSAGES[msgid]
            crc = crc_x25(bytes([extra]), crc_x25(pkt[1:HEADER_LEN + n]))
            if crc != int.from_bytes(pkt[HEADER_LEN + n:HEADER_LEN + n + 2], "little"):
                self.bad_crc += 1
                del self.buf[:1]  # not a real packet start (or damaged): look for the next 0xFD
                continue
            del self.buf[:total]
            size = struct.calcsize(fmt)
            payload = pkt[HEADER_LEN:HEADER_LEN + n] + b"\x00" * (size - n)  # put the cut zeros back
            fields = dict(zip(order, struct.unpack(fmt, payload[:size])))
            sig_ok, ts = None, None
            if signed:
                link_id = pkt[-13]
                ts = int.from_bytes(pkt[-12:-6], "little")
                if self.key is not None:
                    sig_ok = signature(self.key, pkt[:-13], link_id, ts) == pkt[-6:]
            out.append(Packet(name, fields, pkt[4], pkt[5], pkt[6], signed, sig_ok, ts, total))


def hexdump(data: bytes) -> str:
    """'FD 1C 00 ...' with the parts labelled (for the Lab)."""
    n = data[1]
    parts = [("start", data[:1]), ("len", data[1:2]), ("flags", data[2:4]), ("seq", data[4:5]), ("sys/comp", data[5:7]),
             ("msg id", data[7:10]), ("payload", data[10:10 + n]), ("crc", data[10 + n:12 + n])]
    if len(data) > 12 + n:
        parts.append(("signature", data[12 + n:]))
    return "  ".join(f"[{k}] " + " ".join(f"{b:02X}" for b in v) for k, v in parts)
