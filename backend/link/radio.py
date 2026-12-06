"""A telemetry radio link between the drone and the ground station: why it gets worse with distance, why it can't
carry everything, and how late the news arrives.

  received power (dBm) = transmit power + antenna gains - free-space loss - extra loss (ground, trees, the body)
      free-space loss    = 20 log10(distance km) + 20 log10(frequency MHz) + 32.44 dB  (double the distance: -6 dB)
  margin = received power - the radio's sensitivity (the weakest signal it can still decode at its data rate)
  bit error rate falls 10x for every 2.5 dB of margin (1 % at 0 dB); a packet is lost if ANY of its bits is wrong:
      packet loss = 1 - (1 - BER)^(8 x bytes)     (long packets are lost more often)
  air time = bytes x 8 / data rate; the radio shares that rate between both directions and its own overheads,
  so only about 60 % carries telemetry. Send more than that and its buffer fills: packets wait (latency), then
  get dropped.

The numbers are typical, not one product's datasheet.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Radio:
    name: str
    freq_mhz: float
    tx_dbm: float
    gain_dbi: float  # each end
    sensitivity_dbm: float
    rate_bps: float
    extra_loss_db: float  # ground reflections, Fresnel zone, trees: low drones lose a lot
    buffer_bytes: int


RADIOS = {
    "sik433": Radio("📻 433 MHz telemetry radio, 100 mW (SiK-style)", 433.0, 20.0, 2.0, -105.0, 64_000, 33.0, 2048),
    "wifi": Radio("📶 2.4 GHz Wi-Fi, 100 mW", 2400.0, 20.0, 2.0, -82.0, 2_000_000, 15.0, 16384),
    "lora": Radio("📡 900 MHz long range (LoRa-style), 100 mW", 900.0, 20.0, 2.0, -125.0, 6_000, 36.0, 1024),
}
USABLE = 0.6
PROCESS_S = 0.005
CORRUPT_SHARE = 0.3  # of the packets the radio loses, this many arrive with a wrong bit (its own check missed it)

# how often the drone sends each message (Hz), like ArduPilot's SRx_ stream rates. A real stream has many more
# (GPS_RAW_INT, RC_CHANNELS, SERVO_OUTPUT_RAW, ...): SYS_STATUS's rate stands in for all of those bytes.
STREAMS = {
    "minimal": {"HEARTBEAT": 1, "ATTITUDE": 1, "GLOBAL_POSITION_INT": 1, "VFR_HUD": 1, "SYS_STATUS": 1},
    "low": {"HEARTBEAT": 1, "ATTITUDE": 4, "GLOBAL_POSITION_INT": 2, "VFR_HUD": 2, "SYS_STATUS": 10},
    "normal": {"HEARTBEAT": 1, "ATTITUDE": 10, "GLOBAL_POSITION_INT": 5, "VFR_HUD": 4, "SYS_STATUS": 35},
    "high": {"HEARTBEAT": 1, "ATTITUDE": 50, "GLOBAL_POSITION_INT": 10, "VFR_HUD": 10, "SYS_STATUS": 90},
}


def path_loss_db(distance_m: float, freq_mhz: float) -> float:
    d_km = max(distance_m, 1.0) / 1000.0
    return 20 * math.log10(d_km) + 20 * math.log10(freq_mhz) + 32.44


def rssi_dbm(radio: Radio, distance_m: float) -> float:
    return radio.tx_dbm + 2 * radio.gain_dbi - path_loss_db(distance_m, radio.freq_mhz) - radio.extra_loss_db


def bit_error_rate(margin_db: float) -> float:
    return float(min(0.5, max(1e-9, 10 ** (-2.0 - margin_db / 2.5))))


def packet_loss(radio: Radio, distance_m: float, nbytes: int) -> float:
    ber = bit_error_rate(rssi_dbm(radio, distance_m) - radio.sensitivity_dbm)
    return 1.0 - (1.0 - ber) ** (8 * nbytes)


def range_m(radio: Radio, nbytes: int = 40, max_loss: float = 0.5) -> float:
    """How far until half the packets are lost (bisection)."""
    lo, hi = 1.0, 1e6
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        if packet_loss(radio, mid, nbytes) < max_loss:
            lo = mid
        else:
            hi = mid
    return lo


class Link:
    """One direction of the radio: packets go in a queue, out at the usable data rate, each one lost (or not)
    by chance from the distance at the moment it's sent. `send` returns False if the buffer was full."""

    def __init__(self, radio: Radio, rng: np.random.Generator, share: float = 1.0):
        self.radio, self.rng = radio, rng
        self.rate_Bps = radio.rate_bps * USABLE * share / 8.0
        self.queue: deque = deque()  # (bytes, enqueue time)
        self.queued = 0
        self.busy_until = 0.0
        self.in_air: list = []  # (arrive time, bytes, enqueue time)
        self.sent = self.lost = self.dropped = 0
        self.bytes_sent = 0

    def send(self, data: bytes, t: float) -> bool:
        if self.queued + len(data) > self.radio.buffer_bytes:
            self.dropped += 1
            return False
        self.queue.append((data, t))
        self.queued += len(data)
        return True

    def step(self, t: float, distance_m: float) -> list[tuple[bytes, float]]:
        """Move time on to t. Returns the packets that arrived [(bytes, latency s)]."""
        while self.queue and self.busy_until <= t:
            data, t0 = self.queue.popleft()
            self.queued -= len(data)
            start = max(self.busy_until, t0)
            done = start + len(data) / self.rate_Bps
            self.busy_until = done
            self.sent += 1
            self.bytes_sent += len(data)
            if self.rng.random() < packet_loss(self.radio, distance_m, len(data)):
                self.lost += 1
                if self.rng.random() >= CORRUPT_SHARE:
                    continue
                bit = int(self.rng.integers(8 * len(data)))  # one wrong bit: MAVLink's checksum should catch it
                data = bytearray(data)
                data[bit // 8] ^= 1 << (bit % 8)
                data = bytes(data)
            self.in_air.append((done + PROCESS_S, data, t0))
        arrived = [(d, at - t0) for at, d, t0 in self.in_air if at <= t]
        self.in_air = [x for x in self.in_air if x[0] > t]
        return arrived

    def load(self, bytes_per_s: float) -> float:
        """How full the link is with that much to send (1 = all its usable capacity)."""
        return bytes_per_s / self.rate_Bps
