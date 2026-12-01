"""📦 Delivery missions in the open world: pick up a parcel, deliver it, come home. A game with real drone limits.

What real delivery drones have to think about, and what this game makes you think about:
  - PAYLOAD: a parcel is extra weight. It takes more power to lift (hover power grows like mass^1.5), so the battery
    drains faster, and the drone is slower to speed up and stop. Each drone has a payload limit. The controller
    isn't told the parcel's weight: its integral term has to learn it (it can make up about 40 % of its own mass).
  - ENERGY: is there enough battery for the whole trip (to the parcel, to the customer, back home) with a reserve
    left? The pre-flight check estimates it; you decide whether to accept the job.
  - RULES: village centres are no-fly zones (go round them; the autopilot does), and don't fly low over houses.
  - WIND: every job has its own wind. A headwind costs energy (and time).

Pick-up / drop-off: come down to below PAD_HEIGHT_M over the pad (within PAD_RADIUS_M) and hold steady for HOLD_S,
like a winch delivery. Landing on the depot pad swaps the battery for a full one.
Everything is judged on the TRUE state (where the drone really is), like the coins and collisions.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from backend.autonomy import openworld as W
from backend.autonomy import travel as T
from backend.sim.config import GRAVITY_M_S2

DEPOT = ("depot", "the Depot (home)", 0.0, 0.0)
PAD_RADIUS_M = 2.5
PAD_HEIGHT_M = 2.0
HOLD_S = 2.0
HOUSE_MARGIN_M = 3.0  # flying within this of a house's walls...
HOUSE_LOW_M = 15.0  # ...lower than this above its roof = "low over a house"
RESERVE = 0.25  # the battery share to keep for safety (real operators keep 20-30 %)
PAYLOAD_LIMIT_SHARE = 0.35  # of the drone's own mass (the altitude integral can make up ~40 %)
JOB_RANGE_M = 420.0  # places within this distance of the depot
BEST_FILE = Path(__file__).resolve().parents[2] / "data" / "delivery_best.json"
BATTERY = {"cells": 3, "capacity_mah": 2200.0}  # a small battery: planning matters
POINTS_PER_100_M = 20
ZONE_PENALTY = 40  # per entry into a no-fly zone
HOUSE_PENALTY = 5  # per pass low over a house


@dataclass(frozen=True)
class Place:
    id: str
    name: str
    x_m: float
    y_m: float
    kind: str  # depot | landmark | village

    def to_dict(self) -> dict:
        return {"id": self.id, "name": self.name, "x_m": round(self.x_m, 2), "y_m": round(self.y_m, 2), "kind": self.kind}


def _clear(x: float, y: float) -> bool:
    """A pad needs open, dry ground: no tree or house within 4 m, not in the water, not in a village centre."""
    if any(b.distance_2d(x, y) < 4.0 for b, _ in W.boxes_near(x, y, 5.0)):
        return False
    if W.surface_at(np.array([x]), np.array([y]))[0] in (W.WATER, W.ROAD):
        return False
    return all(math.hypot(x - v["x_m"], y - v["y_m"]) > v["radius_m"] + 3 for v in W.villages_near(x, y, 80.0))


def _pad_near(x: float, y: float, start_r: float) -> tuple[float, float] | None:
    """The nearest clear pad spot around (x, y), at least start_r away, preferring the side facing the depot."""
    home = math.atan2(-y, -x)
    for r in (start_r, start_r + 4, start_r + 8, start_r + 14):
        for k in range(16):
            a = home + (k // 2 + 1) * (math.pi / 8) * (1 if k % 2 else -1) if k else home
            px, py = x + r * math.cos(a), y + r * math.sin(a)
            if _clear(px, py):
                return px, py
    return None


def places() -> list[Place]:
    """The depot, a pad beside each landmark in range, and a drop point at the edge of each village in range."""
    out = [Place(*DEPOT, "depot")]
    for lm in W.LANDMARKS:
        if math.hypot(lm.x_m, lm.y_m) > JOB_RANGE_M:
            continue
        start = 6.0 if lm.id == "lighthouse" else lm.clear_m * 0.6
        p = _pad_near(lm.x_m, lm.y_m, start)
        if lm.id == "lighthouse":  # the island is small: right beside the tower
            a = math.atan2(-lm.y_m, -lm.x_m)
            p = (lm.x_m + 6.0 * math.cos(a), lm.y_m + 6.0 * math.sin(a))
        if p:
            out.append(Place(lm.id, lm.name, p[0], p[1], "landmark"))
    for v in W.villages_near(0.0, 0.0, JOB_RANGE_M):
        p = _pad_near(v["x_m"], v["y_m"], v["radius_m"] + 6.0)
        if p:
            out.append(Place(v["id"], f"{v['name']} drop point", p[0], p[1], "village"))
    return out


def zones() -> list[tuple[str, float, float, float]]:
    return [(v["name"], v["x_m"], v["y_m"], v["radius_m"]) for v in W.villages_near(0.0, 0.0, JOB_RANGE_M + 200)]


@dataclass
class Job:
    number: int
    pickup: Place
    dropoff: Place
    weight_kg: float
    wind_m_s: float
    wind_from_deg: float  # compass: where the wind comes FROM (0 = north)
    route_m: float  # depot -> pickup -> dropoff -> depot, the way the autopilot would fly it
    legs: tuple  # ((metres, payload kg), ...) for the energy estimate
    reward: int
    heavy: bool

    def to_dict(self) -> dict:
        return {"number": self.number, "pickup": self.pickup.to_dict(), "dropoff": self.dropoff.to_dict(),
                "weight_kg": self.weight_kg, "wind_m_s": self.wind_m_s, "wind_from_deg": self.wind_from_deg,
                "route_m": round(self.route_m), "reward": self.reward,
                "heavy": self.heavy}


def hover_power_w(mass_kg: float, base_mass_kg: float, base_hover_w: float) -> float:
    """Momentum theory: hover power grows with mass^1.5 (more weight -> faster air -> more power per newton)."""
    return base_hover_w * (mass_kg / base_mass_kg) ** 1.5


def estimate_energy_wh(legs: list[tuple[float, float]], base_mass_kg: float, base_hover_w: float, speed_m_s: float,
                       wind_m_s: float, cruise_alt_m: float = 15.0) -> float:
    """Rough energy for legs [(metres, payload kg)]: time at cruise (slower into a headwind: assume the wind is
    against you on average) x hover power for that mass x 1.15 for flying fast, plus a climb and descent per leg."""
    wh = 0.0
    # out-and-back in a steady wind: the headwind leg costs more than the tailwind leg saves (~w²/v on average);
    # take a third of the wind off the speed to stay on the safe side
    ground_speed = max(1.0, speed_m_s - wind_m_s / 3.0)
    for metres, payload in legs:
        m = base_mass_kg + payload
        p = hover_power_w(m, base_mass_kg, base_hover_w)
        t = metres / ground_speed + 2 * cruise_alt_m / 2.0 + HOLD_S + 4.0  # cruise + climb/descend at ~2 m/s + pad
        wh += p * 1.15 * t / 3600.0 + m * GRAVITY_M_S2 * cruise_alt_m / 0.6 / 3600.0
    return wh


@dataclass
class Delivery:
    """The game: offers jobs, watches pick-ups and drop-offs, keeps the score."""

    seed: int = 0
    base_mass_kg: float = 1.0
    base_hover_w: float = 150.0
    battery_wh: float = 24.4
    payload_limit_kg: float = 0.35
    speed_m_s: float = 8.0  # how fast the trips will be flown (for the energy estimate)
    places: list[Place] = field(default_factory=places)
    zones: list[tuple[str, float, float, float]] = field(default_factory=zones)
    job: Job | None = None
    offer: Job | None = None
    phase: str = "offer"  # offer | to_pickup | to_dropoff | to_depot (after the last delivery) | ...
    score: int = 0
    delivered: int = 0
    log: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.rng = np.random.default_rng([self.seed, 5150])
        self._hold_s = 0.0
        self._in_zone: str | None = None
        self._over_house = False
        self.zone_entries = 0
        self.house_passes = 0
        self.started_s: float | None = None
        self.best = _load_best()
        self.job_count = 0
        self.new_offer()

    # -- jobs --
    def new_offer(self) -> Job:
        """A new job: usually from the depot, sometimes picked up somewhere else; every fifth one is too heavy."""
        self.job_count += 1
        others = [p for p in self.places if p.kind != "depot"]
        dropoff = others[int(self.rng.integers(len(others)))]
        pickup = self.places[0]
        if self.job_count % 3 == 0:  # a collection: pick up at one place, deliver to another
            cands = [p for p in others if p.id != dropoff.id]
            pickup = cands[int(self.rng.integers(len(cands)))]
        heavy = self.job_count % 5 == 0
        weight = round(float(self.rng.uniform(0.5, 0.7) if heavy else self.rng.uniform(0.1, self.payload_limit_kg)), 2)
        wind = round(float(self.rng.choice([0.0, 2.0, 3.5, 5.0, 6.5])), 1)
        wind_from = float(self.rng.choice([0, 45, 90, 135, 180, 225, 270, 315]))
        route = [self.places[0], pickup, dropoff, self.places[0]]
        legs, total = [], 0.0
        for k, (a, b) in enumerate(zip(route, route[1:])):
            p = T.plan((a.x_m, a.y_m), (b.x_m, b.y_m), W.boxes_near, self.zones)
            total += p.length_m
            legs.append((p.length_m, weight if k == 1 else 0.0))
        reward = int(round(total / 100 * POINTS_PER_100_M + 30 * weight / 0.1 / 3 + 3 * wind))
        self.offer = Job(self.job_count, pickup, dropoff, weight, wind, wind_from, total, tuple(legs), reward, heavy)
        self.phase = "offer"
        return self.offer

    def energy_pct(self, j: Job) -> float:
        """Estimated battery share for the whole job at the current speed (on the safe side)."""
        wh = estimate_energy_wh(list(j.legs), self.base_mass_kg, self.base_hover_w, self.speed_m_s, j.wind_m_s)
        return 100.0 * wh / self.battery_wh

    def precheck(self, battery_pct: float) -> list[dict]:
        """The pre-flight check for the offered job: pass / warn / fail, with a reason a kid can read."""
        j = self.offer
        if j is None:
            return []
        need = self.energy_pct(j)
        left = battery_pct - need
        checks = [
            {"id": "payload", "status": "fail" if j.weight_kg > self.payload_limit_kg else "pass",
             "label": f"Parcel {j.weight_kg:.2f} kg (this drone can carry {self.payload_limit_kg:.2f} kg)",
             "detail": "Too heavy: it would struggle to climb and might sink. Real pilots decline." if j.heavy else "OK."},
            {"id": "battery", "status": "fail" if left < 0 else "warn" if left < RESERVE * 100 else "pass",
             "label": f"Battery: the trip needs about {need:.0f} % at {self.speed_m_s:g} m/s, you have {battery_pct:.0f} %",
             "detail": (f"About {left:.0f} % left at the end." + ("" if left >= RESERVE * 100 else
                        f" Under the {RESERVE * 100:.0f} % safety reserve: land on the depot pad for a fresh battery."))},
            {"id": "wind", "status": "warn" if j.wind_m_s >= 6 else "pass",
             "label": f"Wind {j.wind_m_s:g} m/s from {_compass(j.wind_from_deg)}",
             "detail": "Strong: slower into it, and it drains the battery." if j.wind_m_s >= 6 else "OK."},
        ]
        return checks

    def accept(self) -> Job:
        if self.offer is None:
            raise ValueError("No job on offer.")
        self.job, self.offer = self.offer, None
        self.phase = "to_pickup" if self.job.pickup.id != "depot" else "loading_at_depot"
        self.started_s = None
        self._hold_s = 0.0
        self.zone_entries = self.house_passes = 0
        return self.job

    def decline(self) -> str:
        j = self.offer
        bonus = ""
        if j is not None and j.heavy:
            self.score += 10
            bonus = " +10 for a safe decision (it was too heavy)."
        self.new_offer()
        return f"Declined.{bonus} Here's another job."

    def target(self) -> Place | None:
        """Where to fly now."""
        if self.job is None:
            return None
        if self.phase in ("to_pickup", "loading_at_depot"):
            return self.job.pickup
        if self.phase == "to_dropoff":
            return self.job.dropoff
        return None

    # -- every step (50 Hz is plenty) --
    def update(self, truth, dt_s: float) -> list[str]:
        """Watch the drone. Returns messages (pick-up, delivered, rule broken...)."""
        said: list[str] = []
        x, y, z = (float(v) for v in truth.pos_m)
        if self.job is not None and self.started_s is None and not truth.on_ground:
            self.started_s = truth.time_s
        # rules: village centres, low over houses
        zone = next((n for n, zx, zy, zr in self.zones if math.hypot(x - zx, y - zy) < zr), None)
        if zone and zone != self._in_zone and not truth.on_ground:
            self.zone_entries += 1
            self.score -= ZONE_PENALTY
            said.append(f"⛔ No-fly zone: the centre of {zone}! -{ZONE_PENALTY} points. Real delivery drones keep away from where people are.")
        self._in_zone = zone
        low_house = any(b.distance_2d(x, y) < HOUSE_MARGIN_M and z < b.height_m + HOUSE_LOW_M
                        for b, what in W.boxes_near(x, y, HOUSE_MARGIN_M + 1) if what == "a house") and not truth.on_ground
        if low_house and not self._over_house:
            self.house_passes += 1
            self.score -= HOUSE_PENALTY
            said.append(f"🏠 Low over a house: -{HOUSE_PENALTY}. Go higher (15 m over the roof) or round it.")
        self._over_house = low_house
        tgt = self.target()
        if tgt is not None:
            near = math.hypot(x - tgt.x_m, y - tgt.y_m) < PAD_RADIUS_M
            low = z < PAD_HEIGHT_M  # the open world's ground is flat (z = 0)
            steady = math.hypot(*truth.vel_m_s[:2]) < 0.6
            self._hold_s = self._hold_s + dt_s if (near and low and steady) else 0.0
            if self._hold_s >= HOLD_S:
                self._hold_s = 0.0
                if self.phase in ("to_pickup", "loading_at_depot"):
                    self.phase = "to_dropoff"
                    said.append(f"📦 Parcel picked up at {self.job.pickup.name} ({self.job.weight_kg:.2f} kg). "
                                f"Now to {self.job.dropoff.name}!")
                else:
                    secs = truth.time_s - (self.started_s or truth.time_s)
                    self.score += self.job.reward
                    self.delivered += 1
                    self.phase = "delivered"
                    said.append(f"✅ Delivered to {self.job.dropoff.name} in {secs:.0f} s! +{self.job.reward} points "
                                f"(score {self.score}).")
                    if self.score > self.best.get("score", 0):
                        self.best = {"score": self.score, "delivered": self.delivered}
                        _save_best(self.best)
                        said.append("🏆 New best score!")
                    self.job = None
                    self.new_offer()
        return said

    def hold_progress(self) -> float:
        return min(1.0, self._hold_s / HOLD_S)

    def carrying(self) -> float:
        """Parcel weight hanging under the drone right now (0 = none)."""
        return self.job.weight_kg if self.job is not None and self.phase == "to_dropoff" else 0.0

    def snapshot(self, battery_pct: float | None) -> dict:
        t = self.target()
        return {"phase": self.phase, "score": self.score, "delivered": self.delivered, "best": self.best.get("score", 0),
                "offer": {**self.offer.to_dict(), "energy_pct": round(self.energy_pct(self.offer), 1)} if self.offer else None,
                "checks": self.precheck(battery_pct if battery_pct is not None else 100.0) if self.offer else [],
                "job": self.job.to_dict() if self.job else None, "target": t.to_dict() if t else None,
                "carrying_kg": self.carrying(), "hold": round(self.hold_progress(), 2),
                "zone": self._in_zone, "zone_entries": self.zone_entries, "house_passes": self.house_passes}

    def static_info(self) -> dict:
        """Sent once: the pads and the no-fly zones, for drawing."""
        return {"places": [p.to_dict() for p in self.places],
                "zones": [{"name": n, "x_m": x, "y_m": y, "radius_m": r} for n, x, y, r in self.zones],
                "pad_radius_m": PAD_RADIUS_M, "pad_height_m": PAD_HEIGHT_M}


def _compass(deg: float) -> str:
    return ["north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"][int(round(deg / 45)) % 8]


def _load_best() -> dict:
    try:
        return json.loads(BEST_FILE.read_text())
    except (OSError, ValueError):
        return {}


def _save_best(best: dict) -> None:
    try:
        BEST_FILE.parent.mkdir(parents=True, exist_ok=True)
        BEST_FILE.write_text(json.dumps(best))
    except OSError:
        pass
