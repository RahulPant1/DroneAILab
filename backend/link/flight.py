"""A drone flies a mission out and back while it talks to its ground station over a radio, byte by byte.

Down the link (drone -> ground station): the telemetry stream (HEARTBEAT, ATTITUDE, GLOBAL_POSITION_INT, VFR_HUD,
SYS_STATUS), real MAVLink 2 bytes from mavlink_raw.encode, through radio.Link (queue, air time, loss, damaged
bytes). The ground station parses them, spots lost packets from gaps in `seq`, and shows the drone where the last
GLOBAL_POSITION_INT said it was.
Up the link: the ground station's HEARTBEAT once a second. If the drone hears none for FS_GCS_TIMEOUT (5 s) and
the GCS failsafe is on (FS_GCS_ENABLE), it flies home (RTL), as ArduPilot does.
A stranger: optionally someone near the drone sends COMMAND_LONG "land now" (MAV_CMD_NAV_LAND). Without signing
the drone obeys anyone. With signing (a shared 32-byte key) it accepts only packets signed with that key and
with a timestamp newer than the last one it saw.

The flight itself is simple kinematics (12 m/s, 30 m up, east and back): this is about the link, not the flying.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import mavlink_raw as M
from . import radio as R

CRUISE_M_S = 12.0
ACCEL_M_S2 = 2.0
ALT_M = 30.0
FS_GCS_TIMEOUT_S = 5.0
GCS_LOST_S = 2.0  # a ground station shows "communication lost" after this long with nothing
DT_S = 0.02
DOWN_SHARE, UP_SHARE = 0.85, 0.15
STRANGER_AT_S = 25.0
STRANGER_FROM_DRONE_M = 80.0
LAT0, LON0 = -35.363261, 149.16523  # ArduPilot's SITL home
M_PER_DEG_LAT = 111_320.0
MAV_CMD_NAV_LAND = 21
MODES = {"AUTO": 3, "RTL": 6, "LAND": 9}  # ArduCopter custom_mode numbers
SIGNING_KEY = bytes(range(32))  # a demo key: a real one comes from a passphrase via SHA-256


@dataclass
class LinkRun:
    """What happened, sampled every 0.1 s for the plots, plus the totals."""
    rows: list = field(default_factory=list)  # t, dist, rssi, loss_pct (last 1 s), latency_ms, pos_age_s, gcs_age_s, mode, map_err
    events: list = field(default_factory=list)
    first_heartbeat: bytes = b""
    outcome: str = ""
    max_dist_m: float = 0.0
    failsafe_at_m: float | None = None
    stranger: str = ""  # "" | "obeyed" | "rejected" | "never arrived"
    down: dict = field(default_factory=dict)
    gcs: dict = field(default_factory=dict)


def _pos_to_latlon(x_m: float, y_m: float) -> tuple[int, int]:
    lat = LAT0 + y_m / M_PER_DEG_LAT
    lon = LON0 + x_m / (M_PER_DEG_LAT * math.cos(math.radians(LAT0)))
    return int(round(lat * 1e7)), int(round(lon * 1e7))


def _latlon_to_x(lon_e7: int) -> float:
    return (lon_e7 / 1e7 - LON0) * M_PER_DEG_LAT * math.cos(math.radians(LAT0))


class Drone:
    """The flying side: mission state, the stream scheduler and its MAVLink reader for the uplink."""

    def __init__(self, distance_m: float, stream: str, failsafe: bool, key: bytes | None):
        self.goal_m, self.failsafe, self.key = distance_m, failsafe, key
        self.x = self.v = 0.0
        self.z = ALT_M
        self.mode = "AUTO"
        self.leg = "out"  # out | back | landing | landed | home
        self.rates = R.STREAMS[stream]
        self.next_due = {name: 0.0 for name in self.rates}
        self.seq = 0
        self.reader = M.Parser(key)
        self.last_gcs_s = 0.0
        self.last_ts = 0
        self.rejected = self.obeyed = 0

    def fly(self, dt: float) -> None:
        if self.leg in ("landing", "landed", "home"):
            self.v = 0.0
            if self.leg == "landing":
                self.z = max(0.0, self.z - 1.0 * dt)
                if self.z == 0.0:
                    self.leg = "landed" if self.x > 2.0 else "home"
            return
        target = self.goal_m if self.leg == "out" else 0.0
        left = target - self.x
        want = math.copysign(min(CRUISE_M_S, math.sqrt(2 * ACCEL_M_S2 * abs(left))), left)
        self.v += float(np.clip(want - self.v, -ACCEL_M_S2 * dt, ACCEL_M_S2 * dt))
        self.x += self.v * dt
        if self.leg == "out" and abs(left) < 0.5:
            self.leg = "back"
        elif self.leg == "back" and abs(self.x) < 0.5:
            self.leg = "landing"

    def stream(self, t: float, sign_ts: int) -> list[bytes]:
        """The packets due now, encoded."""
        out = []
        for name, hz in self.rates.items():
            if t + 1e-9 < self.next_due[name]:
                continue
            self.next_due[name] += 1.0 / hz
            out.append(M.encode(name, self._fields(name, t), self.seq, 1, 1, self.key, 0, sign_ts if self.key else None))
            self.seq = (self.seq + 1) & 0xFF
        return out

    def _fields(self, name: str, t: float) -> dict:
        ms = int(t * 1000)
        if name == "HEARTBEAT":
            return {"custom_mode": MODES[self.mode], "type": 2, "autopilot": 3, "base_mode": 0x59 if self.z > 0 else 0x51,
                    "system_status": 4, "mavlink_version": 3}
        if name == "ATTITUDE":
            return {"time_boot_ms": ms, "pitch": -0.15 * self.v / CRUISE_M_S, "yaw": math.pi / 2 if self.v >= 0 else -math.pi / 2}
        if name == "GLOBAL_POSITION_INT":
            lat, lon = _pos_to_latlon(self.x, 0.0)
            return {"time_boot_ms": ms, "lat": lat, "lon": lon, "alt": int((584 + self.z) * 1000),
                    "relative_alt": int(self.z * 1000), "vy": int(self.v * 100), "hdg": 9000 if self.v >= 0 else 27000}
        if name == "VFR_HUD":
            return {"groundspeed": abs(self.v), "alt": self.z, "heading": 90 if self.v >= 0 else 270, "throttle": 45}
        return {"onboard_control_sensors_present": 0x3FFFFF, "load": 300, "voltage_battery": 15800,
                "current_battery": 1500, "battery_remaining": 70}

    def hear(self, data: bytes, t: float, events: list) -> None:
        for p in self.reader.feed(data):
            if self.key is not None:
                fresh = p.signed and p.sig_ok and p.timestamp is not None and p.timestamp > self.last_ts
                if not fresh:
                    self.rejected += 1
                    events.append((t, f"🔒 Drone ignored an {'unsigned' if not p.signed else 'badly signed'} {p.name} "
                                      f"from system {p.sysid}"))
                    continue
                self.last_ts = p.timestamp
            if p.name == "HEARTBEAT" and p.sysid == 255:
                self.last_gcs_s = t
            elif p.name == "COMMAND_LONG" and p.fields["command"] == MAV_CMD_NAV_LAND:
                self.obeyed += 1
                if self.leg not in ("landing", "landed", "home"):
                    self.mode, self.leg = "LAND", "landing"
                    events.append((t, f"⬇ Drone obeyed LAND from system {p.sysid}, {self.x:.0f} m from home"))

    def check_failsafe(self, t: float, events: list) -> bool:
        if (self.failsafe and self.mode == "AUTO" and self.leg == "out"
                and t - self.last_gcs_s > FS_GCS_TIMEOUT_S):
            self.mode, self.leg = "RTL", "back"
            events.append((t, f"📡 No ground station for {FS_GCS_TIMEOUT_S:.0f} s: GCS failsafe, RTL from {self.x:.0f} m"))
            return True
        return False


class GroundStation:
    """Parses the downlink, counts lost packets from seq gaps, keeps the last position it was told."""

    def __init__(self, key: bytes | None):
        self.parser = M.Parser(key)
        self.last_seq: int | None = None
        self.got = self.gaps = 0
        self.last_rx_s = 0.0
        self.last_pos_s = 0.0
        self.shown_x = 0.0
        self.latencies: list[float] = []
        self.seq = 0

    def hear(self, data: bytes, latency: float, t: float) -> None:
        for p in self.parser.feed(data):
            self.got += 1
            if self.last_seq is not None:
                self.gaps += (p.seq - self.last_seq - 1) % 256
            self.last_seq = p.seq
            self.last_rx_s = t
            self.latencies.append(latency)
            if p.name == "GLOBAL_POSITION_INT":
                self.last_pos_s = t
                self.shown_x = _latlon_to_x(p.fields["lon"])

    def heartbeat(self, key: bytes | None, sign_ts: int) -> bytes:
        out = M.encode("HEARTBEAT", {"type": 6, "autopilot": 8, "mavlink_version": 3}, self.seq, 255, 190, key, 0,
                       sign_ts if key else None)
        self.seq = (self.seq + 1) & 0xFF
        return out


def fly(radio: str, stream: str, distance_m: float, failsafe: bool, signing: bool, stranger: bool,
        seed: int = 0) -> LinkRun:
    """Fly the mission with the link. Returns the samples and the totals."""
    rng = np.random.default_rng(seed)
    rad = R.RADIOS[radio]
    key = SIGNING_KEY if signing else None
    down = R.Link(rad, np.random.default_rng(rng.integers(2**32)), DOWN_SHARE)
    up = R.Link(rad, np.random.default_rng(rng.integers(2**32)), UP_SHARE)
    side = R.Link(rad, np.random.default_rng(rng.integers(2**32)), UP_SHARE)  # the stranger's own transmitter
    drone, gcs = Drone(distance_m, stream, failsafe, key), GroundStation(key)
    run = LinkRun()
    t_end = 2 * distance_m / CRUISE_M_S + 60.0
    t, k, next_hb, sent_stranger = 0.0, 0, 0.0, False
    window: list[tuple[float, int, int]] = []  # (t, got, gaps) for the 1 s loss figure
    sign_ts0 = 29_000_000_000_000  # about 2024, in 10 µs units since 2015-01-01 (48 bits)
    while t < t_end:
        t = round(t + DT_S, 6)
        k += 1
        drone.fly(DT_S)
        dist = math.hypot(drone.x, drone.z)
        sign_ts = sign_ts0 + int(t * 100_000)
        for pkt in drone.stream(t, sign_ts):
            if not run.first_heartbeat and pkt[7] == 0:
                run.first_heartbeat = pkt
            down.send(pkt, t)
        if t >= next_hb:
            next_hb += 1.0
            up.send(gcs.heartbeat(key, sign_ts), t)
        if stranger and not sent_stranger and t >= STRANGER_AT_S:
            sent_stranger = True
            cmd = M.encode("COMMAND_LONG", {"command": MAV_CMD_NAV_LAND, "target_system": 1, "target_component": 1},
                           0, 66, 1)  # unsigned: they don't have the key
            side.send(cmd, t)
            run.events.append((t, f"😈 A stranger {STRANGER_FROM_DRONE_M:.0f} m from the drone sent 'LAND' (unsigned)"))
        for data, lat in down.step(t, dist):
            gcs.hear(data, lat, t)
        for data, _ in up.step(t, dist):
            drone.hear(data, t, run.events)
        for data, _ in side.step(t, STRANGER_FROM_DRONE_M):
            drone.hear(data, t, run.events)
        if drone.check_failsafe(t, run.events):
            run.failsafe_at_m = drone.x
        run.max_dist_m = max(run.max_dist_m, drone.x)
        if k % 5 == 0:
            window.append((t, gcs.got, gcs.gaps))
            while window and window[0][0] < t - 1.0:
                window.pop(0)
            g = window[-1][1] - window[0][1]
            lost = window[-1][2] - window[0][2]
            loss_pct = 100.0 * lost / (g + lost) if g + lost else (100.0 if t - gcs.last_rx_s > 1.0 else 0.0)
            recent = gcs.latencies[-20:]
            run.rows.append((t, dist, R.rssi_dbm(rad, dist), loss_pct, 1000 * float(np.mean(recent)) if recent else 0.0,
                             t - gcs.last_pos_s, t - drone.last_gcs_s, list(MODES).index(drone.mode),
                             abs(drone.x - gcs.shown_x)))
        if drone.leg in ("landed", "home") and t > 3.0:
            break
    if stranger:
        run.stranger = ("obeyed" if drone.obeyed else "rejected" if drone.rejected and drone.key else "never arrived")
    run.outcome = drone.leg if drone.leg in ("landed", "home") else "still flying"
    lat = np.array(gcs.latencies) if gcs.latencies else np.zeros(1)
    run.down = {"sent": down.sent, "radio_lost": down.lost, "buffer_dropped": down.dropped, "bytes": down.bytes_sent,
                "offered_Bps": sum(_full_size(n, key) * hz for n, hz in R.STREAMS[stream].items()),
                "capacity_Bps": down.rate_Bps}
    run.gcs = {"got": gcs.got, "seq_gaps": gcs.gaps, "bad_crc": gcs.parser.bad_crc, "junk_bytes": gcs.parser.junk_bytes,
               "latency_mean_ms": 1000 * float(lat.mean()), "latency_p95_ms": 1000 * float(np.percentile(lat, 95))}
    return run


def _full_size(name: str, key: bytes | None) -> int:
    """Bytes of one packet with typical (non-zero) fields: header 10 + payload + CRC 2 (+ signature 13)."""
    import struct
    return M.HEADER_LEN + struct.calcsize(M.MESSAGES[M.IDS[name]][1]) + 2 + (M.SIGNATURE_LEN if key else 0)
