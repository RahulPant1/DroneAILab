"""🆔 Sharing the sky: several pilots' flight plans checked against each other (strategic deconfliction, as in the
FAA's UTM and the EU's U-space), and drones that keep apart in flight using only what they hear over Remote ID
(tactical). Simulation only.

The airspace: a delivery hub at the origin. Half the pilots fly out from it, half fly in, so routes meet there.
Each flight: climb straight up at 3 m/s, cruise in a straight line at its altitude, descend, land.

  Strategic  Pilots file plans in turn (first come, first served). A plan conflicts with an accepted one if, at
             times within PLAN_TIME_BUFFER_S of each other, the two would be closer than PLAN_SEP_H_M sideways AND
             PLAN_SEP_V_M in height. A conflicting plan is moved: first to another altitude level, then later.
  Tactical   Every drone broadcasts Remote ID (Location, 1 per second; the real bytes of remoteid.py). Each drone
             listens, predicts where every drone it hears will be over the next DAA_LOOKAHEAD_S (constant velocity
             from the last message), and if it sees a conflict it changes height by DAA_STEP_M (the one that
             filed later gives way; anything unknown is always given way to). Back to its plan when clear.
  The rogue  'no_plan': flies without filing a plan, but broadcasts Remote ID and doesn't listen. 'dark': no plan
             and no Remote ID: invisible to everyone.

Judged on the true positions: a loss of separation (LoS) = two airborne drones closer than LOS_H_M sideways and
LOS_V_M in height; a near mid-air collision (NMAC) = closer than NMAC_M in 3D.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from backend.link import remoteid as RID

CLIMB_M_S = 3.0
LEVELS_M = (40.0, 60.0, 80.0, 100.0, 120.0)  # altitude levels a plan may be moved to (120 m: the usual ceiling)
PREFERRED_ALT_M = 60.0
PLAN_SEP_H_M, PLAN_SEP_V_M, PLAN_TIME_BUFFER_S = 50.0, 15.0, 10.0
DELAY_STEP_S, MAX_DELAY_S = 15.0, 600.0
LOS_H_M, LOS_V_M, NMAC_M = 30.0, 10.0, 5.0
DAA_LOOKAHEAD_S, DAA_SEP_H_M, DAA_SEP_V_M, DAA_STEP_M = 25.0, 40.0, 12.0, 20.0
DAA_EVERY_S, DAA_CLEAR_S, DAA_STALE_S = 0.5, 8.0, 4.0
NAV_ERR_M, NAV_TAU_S = 2.0, 20.0  # each drone wanders from its plan a little (GPS + wind)
DT_S = 0.1
BROADCASTS = {"bt4": ("Bluetooth 4 legacy (about 300 m)", 300.0), "wifi": ("Wi-Fi beacon (about 1 km)", 1000.0)}
OBSERVER_XY = (150.0, -100.0)  # a person with a phone app, near the hub
MAX_TIME_S = 400.0
START_WINDOW_S = 60.0
ROGUE_FROM_M, ROGUE_SPEED_M_S = 700.0, 12.0


@dataclass
class Plan:
    """One pilot's flight: from A to B at an altitude and speed, starting at start_s."""

    pilot: int
    a: tuple[float, float]
    b: tuple[float, float]
    alt_m: float
    speed_m_s: float
    start_s: float
    wanted_alt_m: float = 0.0
    wanted_start_s: float = 0.0
    filed: bool = True

    @property
    def length_m(self) -> float:
        return math.dist(self.a, self.b)

    @property
    def climb_s(self) -> float:
        return self.alt_m / CLIMB_M_S

    @property
    def end_s(self) -> float:
        return self.start_s + 2 * self.climb_s + self.length_m / self.speed_m_s

    def at(self, t: np.ndarray | float) -> np.ndarray:
        """Planned position(s) (x, y, z) at time(s) t: on the ground before and after."""
        t = np.atleast_1d(np.asarray(t, dtype=float)) - self.start_s
        a, b = np.array(self.a), np.array(self.b)
        cruise_s = self.length_m / self.speed_m_s
        f = np.clip((t - self.climb_s) / max(cruise_s, 1e-9), 0.0, 1.0)
        xy = a + (b - a) * f[:, None]
        z = np.where(t < self.climb_s, np.clip(t, 0, None) * CLIMB_M_S,
                     np.where(t < self.climb_s + cruise_s, self.alt_m,
                              np.clip(self.alt_m - (t - self.climb_s - cruise_s) * CLIMB_M_S, 0.0, self.alt_m)))
        return np.column_stack([xy, z])

    def velocity(self, t: float) -> np.ndarray:
        tt = t - self.start_s
        cruise_s = self.length_m / self.speed_m_s
        if tt < 0 or tt > self.climb_s * 2 + cruise_s:
            return np.zeros(3)
        if tt < self.climb_s:
            return np.array([0.0, 0.0, CLIMB_M_S])
        if tt < self.climb_s + cruise_s:
            d = (np.array(self.b) - np.array(self.a)) / max(self.length_m, 1e-9)
            return np.array([d[0] * self.speed_m_s, d[1] * self.speed_m_s, 0.0])
        return np.array([0.0, 0.0, -CLIMB_M_S])


def make_plans(n: int, seed: int) -> list[Plan]:
    """n pilots around the hub (half outbound, half inbound), filing in random order."""
    rng = np.random.default_rng(seed)
    plans = []
    for i in range(n):
        ang = rng.uniform(0, 2 * math.pi)
        dist = rng.uniform(400, 800)
        far = (dist * math.cos(ang), dist * math.sin(ang))
        hub = tuple(rng.normal(0, 8, 2))
        a, b = (hub, far) if i % 2 == 0 else (far, hub)
        alt = PREFERRED_ALT_M if rng.random() < 0.7 else float(rng.choice(LEVELS_M[:3]))
        start = float(rng.uniform(0, START_WINDOW_S))
        plans.append(Plan(i + 1, a, b, alt, float(rng.uniform(9, 13)), start, alt, start))
    plans.sort(key=lambda p: p.start_s + rng.uniform(-20, 20))  # filing order is not take-off order
    return plans


def aim_rogue(plans: list[Plan]) -> Plan:
    """The pilot who didn't file: crosses the middle of the latest accepted flight's cruise at right angles, at
    its height and at the same moment (the worst case the strategic check never saw)."""
    flying = [p for p in plans if math.isfinite(p.start_s)]
    target = max(flying, key=lambda p: p.start_s + p.climb_s + 0.5 * p.length_m / p.speed_m_s)
    t_mid = target.start_s + target.climb_s + 0.5 * target.length_m / target.speed_m_s
    mid = target.at(t_mid)[0]
    d = (np.array(target.b) - np.array(target.a)) / max(target.length_m, 1e-9)
    n = np.array([-d[1], d[0]])
    a, b = mid[:2] - n * ROGUE_FROM_M, mid[:2] + n * ROGUE_FROM_M
    start = t_mid - target.alt_m / CLIMB_M_S - ROGUE_FROM_M / ROGUE_SPEED_M_S
    return Plan(99, tuple(a), tuple(b), target.alt_m, ROGUE_SPEED_M_S, start, target.alt_m, start, filed=False)


def plan_samples(p: Plan, dt: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    t = np.arange(p.start_s, p.end_s + dt, dt)
    return t, p.at(t)


def plans_conflict(p: Plan, q: Plan) -> bool:
    """Would they come too close (airborne, within the time buffer)?"""
    if p.start_s > q.end_s + PLAN_TIME_BUFFER_S or q.start_s > p.end_s + PLAN_TIME_BUFFER_S:
        return False
    tp, xp = plan_samples(p)
    tq, xq = plan_samples(q)
    air_p, air_q = xp[:, 2] > 1.0, xq[:, 2] > 1.0
    near_t = np.abs(tp[:, None] - tq[None, :]) <= PLAN_TIME_BUFFER_S
    dh = np.hypot(xp[:, None, 0] - xq[None, :, 0], xp[:, None, 1] - xq[None, :, 1])
    dv = np.abs(xp[:, None, 2] - xq[None, :, 2])
    return bool(np.any(near_t & (dh < PLAN_SEP_H_M) & (dv < PLAN_SEP_V_M) & air_p[:, None] & air_q[None, :]))


def deconflict(plans: list[Plan]) -> tuple[list[Plan], dict]:
    """First come, first served: each plan in filing order must fit around the ones already accepted.
    Try another altitude level first (closest to the wish), then later start times."""
    accepted: list[Plan] = []
    found = moved_alt = delayed = 0
    total_delay = 0.0
    for p in plans:
        if not any(plans_conflict(p, q) for q in accepted):
            accepted.append(p)
            continue
        found += 1
        done = False
        for delay in np.arange(0.0, MAX_DELAY_S + 1e-9, DELAY_STEP_S):
            for alt in sorted(LEVELS_M, key=lambda a: abs(a - p.wanted_alt_m)):
                p.alt_m, p.start_s = alt, p.wanted_start_s + float(delay)
                if not any(plans_conflict(p, q) for q in accepted):
                    done = True
                    break
            if done:
                break
        if not done:  # refused: it doesn't fly
            p.start_s = math.inf
            continue
        moved_alt += p.alt_m != p.wanted_alt_m
        if p.start_s > p.wanted_start_s:
            delayed += 1
            total_delay += p.start_s - p.wanted_start_s
        accepted.append(p)
    refused = [p.pilot for p in plans if not math.isfinite(p.start_s)]
    return accepted, {"plan_conflicts": found, "plans_new_alt": moved_alt, "plans_delayed": delayed,
                      "delay_total_s": round(total_delay, 0), "plans_refused": len(refused)}


@dataclass
class Heard:
    t_msg: float  # the message's own timestamp
    pos: np.ndarray
    vel: np.ndarray


@dataclass
class Drone:
    plan: Plan
    listens: bool
    broadcasts: bool
    priority: int  # lower = filed earlier = keeps its way
    offset_m: float = 0.0  # tactical height change
    offset_target_m: float = 0.0
    clear_since: float = 0.0
    nav_err: np.ndarray = field(default_factory=lambda: np.zeros(3))
    heard: dict = field(default_factory=dict)
    next_rid_s: float = 0.0
    manoeuvres: int = 0

    def pos(self, t: float) -> np.ndarray:
        p = self.plan.at(t)[0]
        if p[2] > 0.5:
            p = p + self.nav_err + np.array([0.0, 0.0, self.offset_m])
        return p


def rid_location(d: Drone, t: float) -> bytes:
    """The drone's Location message as broadcast (real bytes)."""
    p = d.pos(t)
    v = d.plan.velocity(t)
    lat, lon = RID.to_latlon(float(p[0]), float(p[1]))
    loc = RID.Location(lat, lon, alt_geo_m=float(p[2]), height_m=float(p[2]),
                       track_deg=RID.track_deg(v[0], v[1]), speed_m_s=float(math.hypot(v[0], v[1])),
                       vspeed_m_s=float(v[2]), status=2 if p[2] > 0.5 else 1, time_s_of_hour=t % 3600.0)
    return loc.encode()


def receive_prob(dist_m: float, range_m: float) -> float:
    return 1.0 if dist_m < 0.6 * range_m else max(0.0, (range_m - dist_m) / (0.4 * range_m))


def predicted_conflict(own: Drone, t: float, offset: float, others: list[tuple[np.ndarray, np.ndarray]]) -> float:
    """Smallest 'closeness' with any predicted drone over the look-ahead (< 1 = conflict); own path = its plan."""
    ks = np.arange(0.0, DAA_LOOKAHEAD_S + 1e-9, 1.0)
    mine = own.plan.at(t + ks) + own.nav_err
    mine[:, 2] += np.where(mine[:, 2] > 0.5, offset, 0.0)
    worst = math.inf
    for p0, v in others:
        theirs = p0[None, :] + v[None, :] * ks[:, None]
        dh = np.hypot(*(mine[:, :2] - theirs[:, :2]).T) / DAA_SEP_H_M
        dv = np.abs(mine[:, 2] - theirs[:, 2]) / DAA_SEP_V_M
        air = (mine[:, 2] > 1.0) & (theirs[:, 2] > 1.0)
        c = np.where(air, np.maximum(dh, dv), math.inf)
        worst = min(worst, float(c.min()))
    return worst


@dataclass
class Result:
    t: np.ndarray
    pos: dict[int, np.ndarray]  # pilot -> (T x 3)
    los_pairs: set
    los_events: int
    nmac_events: int
    closest_m: float
    manoeuvres: int
    rid_sent: int
    rid_heard_by_drones: int
    observer: dict
    min_sep_series: np.ndarray
    first_messages: dict


def fly(plans: list[Plan], rogue: Plan | None, rogue_mode: str, tactical: bool, broadcast: str,
        seed: int) -> Result:
    rng = np.random.default_rng(seed + 1000)
    range_m = BROADCASTS[broadcast][1]
    flying = [p for p in plans if math.isfinite(p.start_s)]
    drones = [Drone(p, tactical, True, k) for k, p in enumerate(flying)]
    if rogue is not None:
        drones.append(Drone(rogue, False, rogue_mode == "no_plan", 10**6))
    for d in drones:
        d.next_rid_s = float(rng.uniform(0, 1))
    t_end = min(MAX_TIME_S, max(d.plan.end_s for d in drones) + 5.0)
    times = np.arange(0.0, t_end, DT_S)
    pos = {d.plan.pilot: np.zeros((len(times), 3)) for d in drones}
    in_los: set = set()
    los_pairs: set = set()
    los_events = nmac_events = 0
    in_nmac: set = set()
    closest = math.inf
    min_sep = np.full(len(times), np.nan)
    rid_sent = rid_heard = 0
    obs_seen: dict[int, tuple[float, np.ndarray]] = {}
    obs_err, obs_visible, obs_air = [], 0, 0
    first_messages: dict = {}
    pending: list[tuple[float, int, int, bytes]] = []  # (arrival time, sender, receiver (-1 = observer), bytes)
    a_nav = math.exp(-DT_S / NAV_TAU_S)
    next_daa = 0.0
    for i, t in enumerate(times):
        for d in drones:
            d.nav_err = a_nav * d.nav_err + math.sqrt(1 - a_nav**2) * NAV_ERR_M * rng.normal(size=3) * [1, 1, 0.5]
            step = 2.0 * DT_S  # 2 m/s for the height change
            d.offset_m += float(np.clip(d.offset_target_m - d.offset_m, -step, step))
        now = {d.plan.pilot: d.pos(t) for d in drones}
        for d in drones:
            pos[d.plan.pilot][i] = now[d.plan.pilot]
        # Remote ID: each broadcaster sends its Location once a second
        for d in drones:
            if not d.broadcasts or t < d.next_rid_s:
                continue
            d.next_rid_s += 1.0
            if now[d.plan.pilot][2] < 0.5 and d.plan.at(t)[0][2] < 0.5 and t > d.plan.end_s:
                continue
            msg = rid_location(d, t)
            rid_sent += 1
            if math.hypot(*d.plan.velocity(t)[:2]) > 1.0:  # an example message from the cruise, for the lesson
                first_messages.setdefault(d.plan.pilot, msg)
            for e in drones:
                if e is d or not e.listens:
                    continue
                if rng.random() < receive_prob(float(np.linalg.norm(now[d.plan.pilot] - now[e.plan.pilot])), range_m):
                    pending.append((t + rng.uniform(0.05, 0.3), d.plan.pilot, e.plan.pilot, msg))
            od = float(np.linalg.norm(now[d.plan.pilot] - np.array([*OBSERVER_XY, 1.5])))
            if rng.random() < receive_prob(od, range_m):
                pending.append((t + rng.uniform(0.05, 0.3), d.plan.pilot, -1, msg))
        keep = []
        by_id = {d.plan.pilot: d for d in drones}
        for arr, snd, rcv, msg in pending:
            if arr > t:
                keep.append((arr, snd, rcv, msg))
                continue
            loc = RID.decode(msg)[0]
            x, y = RID.to_xy(loc.lat_deg, loc.lon_deg)
            tr = math.radians(loc.track_deg)
            v = np.array([loc.speed_m_s * math.sin(tr), loc.speed_m_s * math.cos(tr), loc.vspeed_m_s])
            h = Heard(loc.time_s_of_hour, np.array([x, y, loc.height_m or 0.0]), v)
            if rcv == -1:
                obs_seen[snd] = (loc.time_s_of_hour, h.pos)
            else:
                by_id[rcv].heard[snd] = h
                rid_heard += 1
        pending = keep
        # the observer's phone: how far off is what it shows?
        for d in drones:
            p = now[d.plan.pilot]
            if p[2] > 1.0 and d.broadcasts:
                obs_air += 1
                if d.plan.pilot in obs_seen and t - obs_seen[d.plan.pilot][0] < 3.0:
                    obs_visible += 1
                    obs_err.append(float(np.linalg.norm(obs_seen[d.plan.pilot][1] - p)))
        # tactical detect-and-avoid
        if tactical and t >= next_daa:
            next_daa = t + DAA_EVERY_S
            for d in drones:
                if not d.listens or d.plan.at(t)[0][2] < 1.0:
                    continue
                others = []  # the drones WE must give way to: filed earlier, or don't listen (won't move)
                for pid, h in d.heard.items():
                    age = t - h.t_msg
                    o = by_id[pid]
                    if age > DAA_STALE_S or (o.listens and o.priority > d.priority):
                        continue
                    others.append((h.pos + h.vel * age, h.vel))
                if not others:
                    if d.offset_target_m != 0.0 and t - d.clear_since > DAA_CLEAR_S:
                        d.offset_target_m = 0.0
                    continue
                current = predicted_conflict(d, t, d.offset_target_m, others)
                if current >= 1.0:
                    if d.offset_target_m != 0.0 and predicted_conflict(d, t, 0.0, others) >= 1.0:
                        if t - d.clear_since > DAA_CLEAR_S:
                            d.offset_target_m = 0.0
                    else:
                        d.clear_since = t
                    continue
                best = max((DAA_STEP_M, -DAA_STEP_M, 2 * DAA_STEP_M, -2 * DAA_STEP_M),
                           key=lambda off: (predicted_conflict(d, t, off, others)
                                            if 20.0 <= d.plan.alt_m + off <= LEVELS_M[-1] else -1.0))
                if d.offset_target_m == 0.0 and best != 0.0:
                    d.manoeuvres += 1  # a new avoidance manoeuvre (changing its mind mid-way isn't counted)
                d.offset_target_m = best
                d.clear_since = t
        # judge on the truth
        ids = list(now)
        sep = math.inf
        for a in range(len(ids)):
            pa = now[ids[a]]
            if pa[2] < 1.0:
                continue
            for b in range(a + 1, len(ids)):
                pb = now[ids[b]]
                if pb[2] < 1.0:
                    continue
                dh = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                dv = abs(pa[2] - pb[2])
                d3 = math.hypot(dh, dv)
                closest = min(closest, d3)
                if dv < LOS_V_M:
                    sep = min(sep, dh)
                key = (ids[a], ids[b])
                if dh < LOS_H_M and dv < LOS_V_M:
                    if key not in in_los:
                        los_events += 1
                        in_los.add(key)
                        los_pairs.add(key)
                else:
                    in_los.discard(key)
                if d3 < NMAC_M:
                    if key not in in_nmac:
                        nmac_events += 1
                        in_nmac.add(key)
                else:
                    in_nmac.discard(key)
        min_sep[i] = sep if math.isfinite(sep) else np.nan
    observer = {"visible_pct": round(100.0 * obs_visible / max(obs_air, 1), 1),
                "pos_err_mean_m": round(float(np.mean(obs_err)), 1) if obs_err else None,
                "pos_err_p95_m": round(float(np.percentile(obs_err, 95)), 1) if obs_err else None}
    return Result(times, pos, los_pairs, los_events, nmac_events, closest if math.isfinite(closest) else math.nan,
                  sum(d.manoeuvres for d in drones), rid_sent, rid_heard, observer, min_sep, first_messages)


def run(pilots: int = 8, deconfliction: str = "strategic", rogue: str = "none", broadcast: str = "wifi",
        seed: int = 0) -> tuple[list[Plan], Plan | None, dict, Result]:
    plans = make_plans(pilots, seed)
    stats = {"plan_conflicts": 0, "plans_new_alt": 0, "plans_delayed": 0, "delay_total_s": 0.0, "plans_refused": 0}
    if deconfliction in ("strategic", "both"):
        plans, stats = deconflict(plans)
    rogue_plan = aim_rogue(plans) if rogue != "none" else None
    res = fly(plans, rogue_plan, rogue, deconfliction == "both", broadcast, seed)
    return plans, rogue_plan, stats, res
