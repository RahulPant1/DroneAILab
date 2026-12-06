"""🆔 Remote ID: the "electronic number plate" a drone broadcasts (ASTM F3411 / ASD-STAN EN 4709-002 broadcast
messages, as used by the US FAA rule and the EU's direct remote identification). Simulation only: nothing here
transmits anything.

Every message is 25 bytes. The first byte is (message type << 4) | protocol version (2 = F3411-22a). DroneLab
encodes and decodes five of them by hand, byte by byte, like the MAVLink lesson:

  0x0 Basic ID      who: the ID type (serial number, registration...), the aircraft type, a 20-character ID
  0x1 Location      where, now: latitude/longitude (1e-7 degree), three altitudes, track, speeds, accuracies, time
  0x3 Self-ID       a short free-text description ("survey flight")
  0x4 System        the operator's (pilot's) position, the operation area, the time
  0x5 Operator ID   the operator's registration number
  0xF Message pack  several of the above in one packet (Bluetooth 5 long range and Wi-Fi beacons)

Encodings (from the standard): altitudes = (alt_m + 1000) / 0.5 as uint16; vertical speed = int8 of 0.5 m/s;
horizontal speed = uint8 of 0.25 m/s, or (with the multiplier flag) 0.75 m/s steps above 63.75 m/s; track =
0-179 degrees with an "add 180" flag; timestamp = tenths of a second since the start of the hour.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

PROTOCOL_VERSION = 2
MSG_SIZE = 25
BASIC_ID, LOCATION, AUTH, SELF_ID, SYSTEM, OPERATOR_ID, PACK = 0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0xF
ID_TYPES = {0: "none", 1: "serial number (ANSI/CTA-2063-A)", 2: "CAA registration", 3: "UTM-assigned UUID",
            4: "specific session ID"}
UA_TYPES = {0: "none", 1: "aeroplane", 2: "helicopter or multirotor", 3: "gyroplane", 4: "hybrid lift (VTOL)",
            5: "ornithopter", 6: "glider", 7: "kite", 8: "free balloon", 9: "captive balloon", 10: "airship",
            11: "free fall / parachute", 12: "rocket", 13: "tethered powered aircraft", 14: "ground obstacle",
            15: "other"}
STATUS = {0: "undeclared", 1: "ground", 2: "airborne", 3: "emergency", 4: "remote ID system failure"}
HORIZONTAL_ACCURACY_M = {12: 10.0, 11: 30.0, 10: 92.6}  # code -> 95 % bound (the three best codes; 0 = unknown)
VERTICAL_ACCURACY_M = {6: 1.0, 5: 3.0, 4: 10.0, 3: 25.0}
SPEED_ACCURACY_M_S = {4: 0.3, 3: 1.0, 2: 3.0, 1: 10.0}
INVALID_ALT = -1000.0
INVALID_SPEED = 255  # encoded value meaning "unknown"


def _header(msg_type: int) -> int:
    return (msg_type << 4) | PROTOCOL_VERSION


def _text(s: str, n: int) -> bytes:
    b = s.encode("ascii")[:n]
    return b + bytes(n - len(b))


def _untext(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode("ascii", "replace")


def enc_alt(alt_m: float | None) -> int:
    """Altitude -> uint16 in 0.5 m steps from -1000 m (None = unknown = 0)."""
    if alt_m is None:
        return 0
    return int(round((min(max(alt_m, -1000.0), 31767.5) + 1000.0) / 0.5))


def dec_alt(v: int) -> float | None:
    return None if v == 0 else v * 0.5 - 1000.0


def enc_speed(v_m_s: float | None) -> tuple[int, int]:
    """Horizontal speed -> (value, multiplier flag)."""
    if v_m_s is None:
        return INVALID_SPEED, 0
    v = max(0.0, v_m_s)
    if v <= 254 * 0.25:
        return int(round(v / 0.25)), 0
    return min(254, int(round((v - 255 * 0.25) / 0.75))), 1


def dec_speed(value: int, mult: int) -> float | None:
    if value == INVALID_SPEED:
        return None
    return value * 0.25 if mult == 0 else value * 0.75 + 255 * 0.25


def acc_code(table: dict[int, float], value: float) -> int:
    """The best (highest) code whose bound still covers the value; 0 = unknown / worse than all."""
    for code in sorted(table, reverse=True):
        if value <= table[code]:
            return code
    return 0


@dataclass
class BasicID:
    uas_id: str
    id_type: int = 1
    ua_type: int = 2

    def encode(self) -> bytes:
        return bytes([_header(BASIC_ID), (self.id_type << 4) | self.ua_type]) + _text(self.uas_id, 20) + bytes(3)

    @classmethod
    def decode(cls, b: bytes) -> "BasicID":
        return cls(_untext(b[2:22]), b[1] >> 4, b[1] & 0x0F)


@dataclass
class Location:
    lat_deg: float
    lon_deg: float
    alt_geo_m: float | None = None
    alt_baro_m: float | None = None
    height_m: float | None = None  # above the take-off point
    track_deg: float = 0.0  # direction of travel, clockwise from true north
    speed_m_s: float | None = 0.0
    vspeed_m_s: float = 0.0
    status: int = 2
    h_acc_code: int = 11
    v_acc_code: int = 4
    baro_acc_code: int = 4
    speed_acc_code: int = 3
    time_s_of_hour: float = 0.0
    time_acc_code: int = 1  # x 0.1 s

    def encode(self) -> bytes:
        track = int(round(self.track_deg)) % 360
        ew = 1 if track >= 180 else 0
        spd, mult = enc_speed(self.speed_m_s)
        flags = (self.status << 4) | (0 << 2) | (ew << 1) | mult  # height type 0 = above the take-off point
        vs = max(-126, min(126, int(round(self.vspeed_m_s / 0.5))))
        b = struct.pack("<BBBBbiiHHHBBHBB", _header(LOCATION), flags, track - 180 * ew, spd, vs,
                        int(round(self.lat_deg * 1e7)), int(round(self.lon_deg * 1e7)),
                        enc_alt(self.alt_baro_m), enc_alt(self.alt_geo_m), enc_alt(self.height_m),
                        (self.v_acc_code << 4) | self.h_acc_code, (self.baro_acc_code << 4) | self.speed_acc_code,
                        int(round(self.time_s_of_hour * 10)) % 36000, self.time_acc_code & 0x0F, 0)
        assert len(b) == MSG_SIZE
        return b

    @classmethod
    def decode(cls, b: bytes) -> "Location":
        (_, flags, track, spd, vs, lat, lon, baro, geo, height, vh, bs, ts, tacc, _) = struct.unpack(
            "<BBBBbiiHHHBBHBB", b)
        return cls(lat / 1e7, lon / 1e7, dec_alt(geo), dec_alt(baro), dec_alt(height),
                   track + 180 * ((flags >> 1) & 1), dec_speed(spd, flags & 1), vs * 0.5, flags >> 4,
                   vh & 0x0F, vh >> 4, bs >> 4, bs & 0x0F, ts / 10.0, tacc & 0x0F)


@dataclass
class SelfID:
    text: str
    desc_type: int = 0

    def encode(self) -> bytes:
        return bytes([_header(SELF_ID), self.desc_type]) + _text(self.text, 23)

    @classmethod
    def decode(cls, b: bytes) -> "SelfID":
        return cls(_untext(b[2:25]), b[1])


@dataclass
class System:
    operator_lat_deg: float
    operator_lon_deg: float
    operator_alt_geo_m: float | None = None
    area_count: int = 1
    area_radius_m: float = 0.0
    area_ceiling_m: float | None = None
    area_floor_m: float | None = None
    timestamp_s: int = 0  # seconds since 2019-01-01 00:00:00 UTC
    operator_location_type: int = 1  # 0 = take-off point, 1 = live GNSS, 2 = fixed
    classification_type: int = 0
    category: int = 0
    ua_class: int = 0

    def encode(self) -> bytes:
        b = struct.pack("<BBiiHBHHBHIB", _header(SYSTEM),
                        ((self.classification_type & 7) << 2) | (self.operator_location_type & 3),
                        int(round(self.operator_lat_deg * 1e7)), int(round(self.operator_lon_deg * 1e7)),
                        self.area_count, min(255, int(round(self.area_radius_m / 10.0))),
                        enc_alt(self.area_ceiling_m), enc_alt(self.area_floor_m),
                        (self.category << 4) | self.ua_class, enc_alt(self.operator_alt_geo_m), self.timestamp_s, 0)
        assert len(b) == MSG_SIZE
        return b

    @classmethod
    def decode(cls, b: bytes) -> "System":
        (_, f, lat, lon, cnt, rad, ceil_, floor_, cc, oalt, ts, _) = struct.unpack("<BBiiHBHHBHIB", b)
        return cls(lat / 1e7, lon / 1e7, dec_alt(oalt), cnt, rad * 10.0, dec_alt(ceil_), dec_alt(floor_), ts,
                   f & 3, (f >> 2) & 7, cc >> 4, cc & 0x0F)


@dataclass
class OperatorID:
    operator_id: str
    id_type: int = 0

    def encode(self) -> bytes:
        return bytes([_header(OPERATOR_ID), self.id_type]) + _text(self.operator_id, 20) + bytes(3)

    @classmethod
    def decode(cls, b: bytes) -> "OperatorID":
        return cls(_untext(b[2:22]), b[1])


DECODERS = {BASIC_ID: BasicID, LOCATION: Location, SELF_ID: SelfID, SYSTEM: System, OPERATOR_ID: OperatorID}


def pack(messages: list[bytes]) -> bytes:
    """A message pack: header, message size (25), count, then the messages (up to 9)."""
    if not 1 <= len(messages) <= 9 or any(len(m) != MSG_SIZE for m in messages):
        raise ValueError("a pack holds 1-9 messages of 25 bytes")
    return bytes([_header(PACK), MSG_SIZE, len(messages)]) + b"".join(messages)


def decode(b: bytes) -> list:
    """Bytes -> decoded messages (a pack gives several). Unknown types are skipped."""
    t = b[0] >> 4
    if t == PACK:
        n = b[2]
        return [m for k in range(n) for m in decode(b[3 + k * MSG_SIZE:3 + (k + 1) * MSG_SIZE])]
    if t in DECODERS and len(b) >= MSG_SIZE:
        return [DECODERS[t].decode(b[:MSG_SIZE])]
    return []


# ---- local metres <-> latitude / longitude (small areas: a flat-Earth approximation is good to centimetres) ----
EARTH_R_M = 6_378_137.0
ORIGIN = (-35.363262, 149.165237)  # ArduPilot SITL's test field (public); DroneLab's airspace is around it


def to_latlon(x_m: float, y_m: float, origin: tuple[float, float] = ORIGIN) -> tuple[float, float]:
    """East/north metres from the origin -> (lat, lon) degrees."""
    lat0, lon0 = origin
    lat = lat0 + math.degrees(y_m / EARTH_R_M)
    lon = lon0 + math.degrees(x_m / (EARTH_R_M * math.cos(math.radians(lat0))))
    return lat, lon


def to_xy(lat: float, lon: float, origin: tuple[float, float] = ORIGIN) -> tuple[float, float]:
    lat0, lon0 = origin
    return (math.radians(lon - lon0) * EARTH_R_M * math.cos(math.radians(lat0)), math.radians(lat - lat0) * EARTH_R_M)


def track_deg(vx: float, vy: float) -> float:
    """ENU velocity -> track clockwise from north."""
    return math.degrees(math.atan2(vx, vy)) % 360.0
