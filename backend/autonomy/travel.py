"""🚁 Travel: "fly me there" over the open world, like a real drone's Fly-to / Go-to mode.

A real autopilot going somewhere far doesn't weave between trees: it picks a SAFE HEIGHT (above everything on the
way, plus a margin), climbs, flies straight, and comes down at the target. That's what ArduPilot's RTL does
(RTL_ALT_M) and what DJI's "fly to" does. Here the drone knows the map (the open world's obstacle list), like a
drone with map data:

  1. PLAN: the straight line to the target. Find the tallest thing within CORRIDOR_M of it; cruise height = that
     plus CLEARANCE_M (at least MIN_CRUISE_M). Anything too tall to fly over (the 60 m radio mast) gets a detour
     point beside it.
  2. CLIMB on the spot to the cruise height.
  3. CRUISE along the route at the chosen speed, the speed ramping up and down gently (a lurch makes a camera-
     navigating drone's tilt estimate wrong), aiming a little ahead of the drone along the line (a "carrot").
  4. DESCEND at the target to ARRIVE_AGL_M above whatever is there, and hover: arrived.

It flies on the ESTIMATE (like every autopilot here); collisions are checked on the truth by the live view.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from backend.sim.control import Setpoint

from .world import Box

CORRIDOR_M = 6.0  # obstacles this close to the line count
CLEARANCE_M = 5.0  # cruise this far above the tallest of them
MIN_CRUISE_M = 8.0
MAX_CRUISE_M = 40.0  # anything taller than (this - clearance) is flown around, not over
DETOUR_M = 12.0  # pass that far from a too-tall obstacle
ARRIVE_AGL_M = 3.0
ACCEL_M_S2 = 1.5
LOOKAHEAD_S = 1.0
REACHED_M = 0.6
ZONE_MARGIN_M = 6.0  # pass a no-fly zone this far outside its edge
MIN_TRAVEL_SPEED_M_S = 4.0  # a long trip at 1.5 m/s takes forever: travel is at least 'Normal' speed


def _seg_dist(px: float, py: float, a: np.ndarray, b: np.ndarray) -> float:
    d = b - a
    L2 = float(d @ d)
    t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, float((np.array([px, py]) - a) @ d) / L2))
    q = a + t * d
    return math.hypot(px - q[0], py - q[1])


def _box_dist_to_seg(b: Box, a: np.ndarray, c: np.ndarray) -> float:
    """Roughly how close the segment a-c passes to the box (sampled every metre)."""
    n = max(2, int(np.hypot(*(c - a))) + 1)
    return min(b.distance_2d(float(p[0]), float(p[1])) for p in np.linspace(a, c, n))


@dataclass
class Plan:
    route: list[np.ndarray]  # waypoints (x, y), first = where it starts
    cruise_alt_m: float
    arrive_alt_m: float
    tallest: str | None  # what sets the cruise height
    tallest_m: float
    detours: list[str] = field(default_factory=list)  # too tall: flown round
    zone_detours: list[str] = field(default_factory=list)  # no-fly zones flown round

    @property
    def length_m(self) -> float:
        return float(sum(np.hypot(*(b - a)) for a, b in zip(self.route, self.route[1:])))


def _around_zones(route: list[np.ndarray], zones, detours: list[str]) -> list[np.ndarray]:
    """No-fly zones (name, x, y, radius): wherever a leg cuts through one, add a point beside it (on the side the
    leg already leans to) and check the new legs again."""
    for _ in range(12):
        changed = False
        for k in range(len(route) - 1):
            p, q = route[k], route[k + 1]
            for name, zx, zy, zr in zones:
                c = np.array([zx, zy])
                if np.hypot(*(p - c)) <= zr or np.hypot(*(q - c)) <= zr:
                    continue  # starting or ending inside: nothing to go round
                if _seg_dist(zx, zy, p, q) >= zr:
                    continue
                d = (q - p) / max(float(np.hypot(*(q - p))), 1e-9)
                side = np.array([-d[1], d[0]])
                if float((c - p) @ side) > 0:
                    side = -side
                route.insert(k + 1, c + side * (zr + ZONE_MARGIN_M))
                if name not in detours:
                    detours.append(name)
                changed = True
                break
            if changed:
                break
        if not changed:
            break
    return route


def plan(start_xy, goal_xy, boxes_near, zones=(), house_clearance_m: float | None = None) -> Plan:
    """boxes_near(x, y, r) -> [(Box, what)]: the map. zones: no-fly circles (name, x, y, radius) to go round.
    house_clearance_m: a rule for flying over houses (e.g. 15 m over the roof) instead of the usual margin.
    Returns the route and the heights."""
    a, g = np.asarray(start_xy, float), np.asarray(goal_xy, float)
    for b, _ in boxes_near(float(g[0]), float(g[1]), 1.5):
        if b.height_m > MAX_CRUISE_M - CLEARANCE_M:  # too tall to hover over (the mast): stop beside it instead
            c = np.array([(b.x_min + b.x_max) / 2, (b.y_min + b.y_max) / 2])
            away = (a - c) / max(float(np.hypot(*(a - c))), 1e-9)
            g = c + away * (DETOUR_M + max(b.x_max - b.x_min, b.y_max - b.y_min) / 2)
    detours: list[str] = []
    zone_detours: list[str] = []
    route = _around_zones([a, g], zones, zone_detours)
    for _ in range(3):  # add detours around anything too tall, then check the new legs again
        changed = False
        for k in range(len(route) - 1):
            p, q = route[k], route[k + 1]
            mid, half = (p + q) / 2, float(np.hypot(*(q - p))) / 2
            for b, what in boxes_near(float(mid[0]), float(mid[1]), half + CORRIDOR_M):
                if b.height_m <= MAX_CRUISE_M - CLEARANCE_M or _box_dist_to_seg(b, p, q) > DETOUR_M - 1:
                    continue
                c = np.array([(b.x_min + b.x_max) / 2, (b.y_min + b.y_max) / 2])
                d = (q - p) / max(float(np.hypot(*(q - p))), 1e-9)
                side = np.array([-d[1], d[0]])
                if float((c - p) @ side) > 0:
                    side = -side  # go round on the side the line already leans to
                half_w = max(b.x_max - b.x_min, b.y_max - b.y_min) / 2
                route.insert(k + 1, c + side * (DETOUR_M + half_w))
                detours.append(what)
                changed = True
                break
            if changed:
                break
        if not changed:
            break
    tallest, tallest_m, need = None, 0.0, MIN_CRUISE_M
    for p, q in zip(route, route[1:]):
        mid, half = (p + q) / 2, float(np.hypot(*(q - p))) / 2
        for b, what in boxes_near(float(mid[0]), float(mid[1]), half + CORRIDOR_M):
            if _box_dist_to_seg(b, p, q) > CORRIDOR_M:
                continue
            margin = house_clearance_m if (house_clearance_m is not None and what == "a house") else CLEARANCE_M
            if b.height_m + margin > need:
                need = b.height_m + margin
                tallest, tallest_m = what, b.height_m
    cruise = min(MAX_CRUISE_M, need)
    under_goal = max((b.height_m for b, _ in boxes_near(float(g[0]), float(g[1]), 1.5)), default=0.0)
    return Plan(route, cruise, under_goal + ARRIVE_AGL_M, tallest, tallest_m, detours, zone_detours)


class Traveller:
    """Flies a Plan: climb -> cruise -> descend -> arrived. setpoint() is called every physics step."""

    def __init__(self, p: Plan, start_alt_m: float, speed_m_s: float, label: str):
        self.p = p
        self.label = label
        self.speed = max(MIN_TRAVEL_SPEED_M_S, float(speed_m_s))
        self.phase = "climb"
        self.leg = 0
        self.v = 0.0  # the commanded speed (ramps)
        self.alt = max(start_alt_m, 0.0)
        self.started_s: float | None = None
        self.arrived_s: float | None = None

    def remaining_m(self, x: float, y: float) -> float:
        pts = self.p.route
        here = np.array([x, y])
        rest = sum(float(np.hypot(*(b - a))) for a, b in zip(pts[self.leg + 1:], pts[self.leg + 2:]))
        return float(np.hypot(*(pts[self.leg + 1] - here))) + rest if self.leg < len(pts) - 1 else 0.0

    def setpoint(self, est, t_s: float, dt_s: float, yaw_rad: float) -> Setpoint:
        if self.started_s is None:
            self.started_s = t_s
        x, y, z = (float(v) for v in est.pos_m)
        pts = self.p.route
        if self.phase == "climb":
            hold = pts[0]
            if z >= self.p.cruise_alt_m - 0.5:
                self.phase = "cruise"
            return Setpoint(armed=True, alt_m=self.p.cruise_alt_m, position_control=True, x_m=float(hold[0]),
                            y_m=float(hold[1]), yaw_rad=yaw_rad)
        if self.phase == "cruise":
            a, b = pts[self.leg], pts[self.leg + 1]
            d = b - a
            L = float(np.hypot(*d))
            u = d / max(L, 1e-9)
            along = float((np.array([x, y]) - a) @ u)  # how far along this leg (past the end = more than L)
            later = sum(float(np.hypot(*(q - p))) for p, q in zip(pts[self.leg + 1:], pts[self.leg + 2:]))
            left = L - along + later  # still to go, measured ALONG the route (negative = overshot the end)
            # speed: ramp up gently, and brake in time for the end (v² = 2 a d)
            v_brake = math.sqrt(2 * ACCEL_M_S2 * max(left - 0.3, 0.0))
            self.v = min(self.speed, v_brake, self.v + ACCEL_M_S2 * dt_s)
            last = self.leg == len(pts) - 2
            if not last and L - along < max(1.0, self.v * 0.6):
                self.leg += 1  # round the corner onto the next leg
            elif last and L - along < 1.0:
                self.phase = "descend"
                self.v = 0.0
            carrot = a + u * max(0.0, min(L, along + self.v * LOOKAHEAD_S))
            heading = math.atan2(u[1], u[0])  # nose along the route, like a real fly-to
            return Setpoint(armed=True, alt_m=self.p.cruise_alt_m, position_control=True, x_m=float(carrot[0]),
                            y_m=float(carrot[1]), yaw_rad=heading,
                            vel_ff_m_s=(float(u[0] * self.v), float(u[1] * self.v), 0.0) if self.v > 0.2 else None)
        goal = pts[-1]
        if (self.phase == "descend" and abs(z - self.p.arrive_alt_m) < 0.3
                and math.hypot(x - goal[0], y - goal[1]) < 0.5 and math.hypot(*est.vel_m_s[:2]) < 0.3):
            self.phase = "arrived"
            self.arrived_s = t_s
        return Setpoint(armed=True, alt_m=self.p.arrive_alt_m, position_control=True, x_m=float(goal[0]),
                        y_m=float(goal[1]), yaw_rad=yaw_rad)

    def snapshot(self, x: float, y: float, t_s: float) -> dict:
        left = self.remaining_m(x, y) if self.phase in ("climb", "cruise") else 0.0
        return {"label": self.label, "phase": self.phase, "goal": [round(float(v), 2) for v in self.p.route[-1]],
                "route": [[round(float(p[0]), 2), round(float(p[1]), 2)] for p in self.p.route],
                "cruise_alt_m": round(self.p.cruise_alt_m, 1), "tallest": self.p.tallest,
                "remaining_m": round(left, 1), "eta_s": round(left / self.speed, 0) if left else 0,
                "speed_m_s": self.speed, "detours": self.p.detours,
                "seconds": round((t_s if self.arrived_s is None else self.arrived_s)
                                 - (t_s if self.started_s is None else self.started_s), 1)}
