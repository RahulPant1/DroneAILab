"""🧠 Sense-and-avoid: fly somewhere WITHOUT a map, seeing obstacles only with a forward depth camera.

Fly-me-there (travel.py) knows every tree and tower from the world's map, so it plans a safe height before it sets
off. Real drones mostly don't have such a map. This one only has its eyes:

  1. Depth camera   forward, level (a stabilised gimbal), 64 × 48 px, 90° wide, rendered from the TRUE pose.
                    'stereo' = true depth + error that grows with distance² (two cameras a few cm apart, like DJI's
                    obstacle sensors or an Intel RealSense); useful to 30 m. Fog, dusk and night shorten that.
                    'mono' (Lab only) = ONE ordinary camera + the Depth Anything network, scaled by the flat ground.
  2. Memory         every pixel that hits something above the ground becomes a 1 m cube in a short-term memory
                    (kept 30 s; counted after 2 sightings, so a single noisy pixel isn't a wall). The memory is what
                    lets it remember a tower that has left the picture while it turns away.
  3. Decide         'how far is it clear?' along the way to the goal, in a 4 m wide, 5 m tall corridor.
                    Clear far enough to stop at full speed (v²/2a + 6 m) -> carry on.
                    Blocked -> brake, then look at what it is:
                      thin (< 8 m wide: a mast, a tower)      -> go ROUND (it's a few metres extra)
                      wide, and its top is in the picture     -> climb OVER it (top + 4 m), if under the 50 m limit
                      wide, top not in the picture            -> climb 8 m and look again ('peek')
                      no way found                            -> stop, turn and look around
  4. Speed          never faster than it can stop within what it can see clear (and slow when the nose, i.e. the
                    camera, isn't pointing where it's going).

Unknown space counts as free (optimistic), like most real local planners: that's why the camera must look where the
drone goes. Units: metres, seconds, radians; ENU (x east, y north, z up).
"""

from __future__ import annotations

import base64
import math

import numpy as np

from backend.autonomy import openworld as W
from backend.autonomy.tracking import cull_boxes
from backend.autonomy.travel import ACCEL_M_S2, ARRIVE_AGL_M, LOOKAHEAD_S, MIN_TRAVEL_SPEED_M_S
from backend.sim.control import Setpoint
from backend.sim.pilot import MAX_FLY_ALT_M
from backend.vision import conditions as weathermod
from backend.vision.render import Camera, _intersect_boxes, look_rotation

DEPTH_CAM = Camera(64, 48, 90.0)
SENSE_HZ = 10.0
RANGE_M = 30.0  # stereo depth is useful to about here
STEREO_SIGMA_K = 0.002  # 1σ depth error = k × depth² (10 m: 0.2 m, 30 m: 1.8 m)
VOXEL_M = 1.0
MEMORY_S = 30.0
MIN_HITS = 2
CRUISE_M = 15.0  # no map: one height for the whole trip (over the trees and houses, not the landmarks)
CORRIDOR_HALF_M = 2.0  # the drone + room to spare, each side
BAND_M = 2.5  # above and below the drone
MARGIN_M = 6.0  # stop this far before an obstacle
THIN_M = 8.0  # narrower than this: go round, not over
OVER_M = 4.0  # climb this far above the top
PEEK_M = 8.0
CEILING_M = MAX_FLY_ALT_M - 1.0
HEADINGS_DEG = (20, 40, 60, 80, 100)
BLIND_TURN_M_S = 1.5  # flying where the camera isn't looking: this slow
STUCK_LOOK_S = 6.0
SEND_IMAGE_EVERY_S = 0.25
SEND_POINTS_EVERY_S = 0.5


def sensor_range_m(cond: weathermod.Conditions | None) -> float:
    """How far the depth camera can see in these conditions: fog cuts it (like the lidar), dusk halves it; at night
    it sees only what the drone's own light lights up."""
    r = RANGE_M
    if cond is None:
        return r
    if cond.fog_m:
        r = min(r, weathermod.lidar_reach_m(RANGE_M, cond))
    if cond.light == "dusk":
        r = min(r, 0.6 * RANGE_M)
    if cond.light == "night":
        r = min(r, 10.0 if cond.led else 0.0)
    return r


def depth_view(cam_pos: np.ndarray, yaw_rad: float, boxes, rng: np.random.Generator | None,
               reach_m: float = RANGE_M) -> tuple[np.ndarray, np.ndarray]:
    """The stereo depth picture from the TRUE pose: (H, W) depth along the lens's axis (inf = nothing within reach),
    and the camera-to-world rotation used. Only depth is worked out (no colours): cheap."""
    R = look_rotation(yaw_rad, 0.0)
    rc = DEPTH_CAM.rays_cam().reshape(-1, 3)
    rays = rc @ R.T
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = np.where(rays[:, 2] < -1e-6, -float(cam_pos[2]) / rays[:, 2], np.inf)
    near = cull_boxes(DEPTH_CAM, cam_pos, R, boxes, reach_m + 5.0)
    t = tg
    if near:
        tb, _, _ = _intersect_boxes(cam_pos, rays, near)
        t = np.minimum(tg, tb)
    dist = t * np.linalg.norm(rays, axis=1)
    t = np.where((dist <= reach_m) & (t > 0.1), t, np.inf)  # beyond its reach it sees nothing (cut BEFORE the noise)
    if rng is not None:
        ok = np.isfinite(t)
        t[ok] = np.maximum(0.1, t[ok] + rng.normal(0.0, 1.0, int(ok.sum())) * STEREO_SIGMA_K * t[ok] ** 2)
    return t.reshape(DEPTH_CAM.height, DEPTH_CAM.width), R


def depth_points(depth: np.ndarray, cam_pos_est: np.ndarray, yaw_est_rad: float, cam: Camera = DEPTH_CAM,
                 pitch_rad: float = 0.0, min_above_m: float = 1.0) -> np.ndarray:
    """Depth picture -> world points (N, 3), placed with the drone's ESTIMATED pose. The ground is left out: only
    points clearly above it (more than `min_above_m` + 2σ of the stereo depth error) are obstacles."""
    R = look_rotation(yaw_est_rad, pitch_rad)
    rc = cam.rays_cam().reshape(-1, 3)
    t = depth.reshape(-1)
    ok = np.isfinite(t)
    if not ok.any():
        return np.zeros((0, 3))
    p = cam_pos_est + (rc[ok] * t[ok, None]) @ R.T
    keep = p[:, 2] > min_above_m + 2.0 * STEREO_SIGMA_K * t[ok] ** 2
    return p[keep]


class Memory:
    """What it has seen lately: 1 m cubes, each with a sighting count and when it was last seen."""

    def __init__(self):
        self.cells: dict[tuple[int, int, int], list] = {}
        self.version = 0
        self._arr: np.ndarray | None = None

    def add(self, pts: np.ndarray, t: float) -> None:
        if len(pts):
            keys = np.unique(np.floor(pts / VOXEL_M).astype(int), axis=0)
            for k in map(tuple, keys):
                c = self.cells.get(k)
                if c is None:
                    self.cells[k] = [1, t]
                else:
                    c[0] += 1
                    c[1] = t
        old = [k for k, c in self.cells.items() if t - c[1] > MEMORY_S]
        for k in old:
            del self.cells[k]
        self._arr = None
        self.version += 1

    def points(self) -> np.ndarray:
        """Centres of the cubes seen at least MIN_HITS times."""
        if self._arr is None:
            ks = [k for k, c in self.cells.items() if c[0] >= MIN_HITS]
            self._arr = (np.array(ks, float) + 0.5) * VOXEL_M if ks else np.zeros((0, 3))
        return self._arr

    def free_along(self, xy: np.ndarray, z: float, heading_rad: float, max_m: float = 60.0) -> float:
        """How far it's clear from (xy, z) along a heading, in the corridor (inf = nothing remembered in the way)."""
        P = self.points()
        if not len(P):
            return math.inf
        u = np.array([math.cos(heading_rad), math.sin(heading_rad)])
        rel = P[:, :2] - xy
        along = rel @ u
        lat = np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0])
        m = (along > 0) & (along < max_m) & (lat < CORRIDOR_HALF_M + VOXEL_M / 2) & (np.abs(P[:, 2] - z) < BAND_M + VOXEL_M / 2)
        return float(along[m].min()) if m.any() else math.inf

    def blocking(self, xy: np.ndarray, heading_rad: float, at_m: float) -> tuple[float, float]:
        """The thing in the way at `at_m` ahead: its width across the way (m) and its top (m)."""
        P = self.points()
        u = np.array([math.cos(heading_rad), math.sin(heading_rad)])
        rel = P[:, :2] - xy
        along = rel @ u
        lat = rel[:, 0] * u[1] - rel[:, 1] * u[0]
        m = (along > at_m - 1.0) & (along < at_m + 5.0) & (np.abs(lat) < 15.0)
        if not m.any():
            return 0.0, 0.0
        near = m & (np.abs(lat) < CORRIDOR_HALF_M * 2)
        top = float(P[near, 2].max() + VOXEL_M / 2) if near.any() else float(P[m, 2].max() + VOXEL_M / 2)
        # width: the run of occupied 1 m slots across the way that contains the corridor's middle
        slots = set(np.round(lat[m]).astype(int).tolist())
        mid = min(slots, key=abs)
        lo = hi = mid
        while lo - 1 in slots or lo - 2 in slots:
            lo -= 1 if lo - 1 in slots else 2
        while hi + 1 in slots or hi + 2 in slots:
            hi += 1 if hi + 1 in slots else 2
        return float(hi - lo + 1) * VOXEL_M, top


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class SenseTraveller:
    """Fly-me-there with eyes only: same outside as travel.Traveller (setpoint, snapshot, phase), no map inside.
    mode 'sense' = depth camera + memory; 'blind' = no sensing at all (it flies straight at the cruise height)."""

    def __init__(self, start_xy, goal_xy, start_alt_m: float, speed_m_s: float, label: str, mode: str = "sense",
                 cruise_m: float = CRUISE_M, seed: int = 0):
        if mode not in ("sense", "blind"):
            raise ValueError("Eyes-only travel is 'sense' or 'blind'.")
        self.mode = mode
        self.label = label
        self.start = np.array(start_xy, float)
        self.goal = np.array(goal_xy, float)
        self.cruise = float(cruise_m)
        self.speed = max(MIN_TRAVEL_SPEED_M_S, float(speed_m_s))
        self.phase = "climb"
        self.alt = max(start_alt_m, 0.0)
        self.alt_target = self.cruise
        self.state = "cruise"  # cruise | over | peek | round | stuck | failed
        self.heading: float | None = None
        self.side = 0
        self.v = 0.0
        self.hold: np.ndarray | None = None
        self.free_m = math.inf  # clear distance along where it's flying (from the memory)
        self.reach_m = RANGE_M
        self.memory = Memory()
        self.rng = np.random.default_rng(seed + 31)
        self.msg = "Climbing to the cruise height."
        self.events: list[str] = []
        self.started_s: float | None = None
        self.arrived_s: float | None = None
        self.next_sense_s = 0.0
        self._boxes: list = []
        self._boxes_at: np.ndarray | None = None
        self._stuck_s = 0.0
        self._clear_s = 0.0
        self.depth: np.ndarray | None = None
        self._img_sent = -1.0
        self._pts_sent = (-1, -1.0)
        self.flown_m = 0.0
        self._last_xy: np.ndarray | None = None
        self.max_alt_m = 0.0
        self.decisions: list[tuple[float, str]] = []  # (t, what) for the Lab

    # ---- sensing (10 Hz, from the live sim: TRUE pose for the picture, estimate for placing what it saw) ----
    def sense(self, truth, est, t: float, cond=None) -> None:
        if self.mode == "blind" or t < self.next_sense_s:
            return
        self.next_sense_s = t + 1.0 / SENSE_HZ
        cam = truth.pos_m.astype(float).copy()
        if self._boxes_at is None or np.hypot(*(cam[:2] - self._boxes_at)) > 10.0:
            self._boxes = [b for b, _ in W.boxes_near(float(cam[0]), float(cam[1]), RANGE_M + 15.0)]
            self._boxes_at = cam[:2].copy()
        self.reach_m = sensor_range_m(cond)
        if self.reach_m <= 0.5:
            self.depth = np.full((DEPTH_CAM.height, DEPTH_CAM.width), np.inf)
            self.memory.add(np.zeros((0, 3)), t)
            return
        yaw_true = float(truth.euler_rad()[2])
        self.depth, _ = depth_view(cam, yaw_true, self._boxes, self.rng, self.reach_m)
        pts = depth_points(self.depth, np.asarray(est.pos_m, float), float(est.euler_rad()[2]))
        self.memory.add(pts, t)
        if self.phase == "cruise":
            self._decide(np.asarray(est.pos_m, float), t)

    def add_points(self, pts: np.ndarray, t: float, est_pos: np.ndarray, reach_m: float) -> None:
        """For other depth sources (the Lab's mono camera): points already in the world frame."""
        self.reach_m = reach_m
        self.memory.add(pts, t)
        if self.phase == "cruise":
            self._decide(np.asarray(est_pos, float), t)

    def _need(self) -> float:
        return self.speed ** 2 / (2 * ACCEL_M_S2) + MARGIN_M

    def _say(self, t: float, state: str, msg: str) -> None:
        if state != self.state:
            self.decisions.append((round(t, 1), state))
            self.events.append(msg)
        self.state, self.msg = state, msg

    def _decide(self, pos: np.ndarray, t: float) -> None:
        if self.mode == "blind":
            return
        xy, z = pos[:2], float(pos[2])
        g = self.goal - xy
        dist = float(np.hypot(*g))
        hg = math.atan2(g[1], g[0])
        need = min(self._need(), dist + MARGIN_M)
        mem = self.memory
        free_g = mem.free_along(xy, z, hg)
        st = self.state
        if st == "peek":
            if z < self.alt_target - 1.0:
                self.heading = hg
                return
            st = "cruise"  # up there: look again
        if st == "over":
            low = mem.free_along(xy, self.cruise, hg)
            if free_g < need:  # taller than it looked: think again
                st = "cruise"
            elif low >= need and dist > 0:
                self.alt_target = self.cruise  # past it: back down to the cruise height
                self._say(t, "cruise", "✅ Over it. Back down to the cruise height.")
                self.heading = hg
                return
            else:
                self.heading = hg
                return
        if st == "round":
            if free_g >= need + 5.0:
                self._clear_s += 1.0 / SENSE_HZ
                if self._clear_s >= 0.5:
                    self._say(t, "cruise", "✅ The way to the goal is clear again.")
                    self.heading = hg
                    self._clear_s = 0.0
                    return
            else:
                self._clear_s = 0.0
            h = self._round_heading(xy, z, hg, need)
            if h is not None:
                self.heading = h
                return
            st = "cruise"
        if st == "stuck":
            self._stuck_s += 1.0 / SENSE_HZ
            if free_g >= need:
                self._say(t, "cruise", "✅ Found a way.")
                self.heading = hg
                return
            h = self._round_heading(xy, z, hg, need)
            if h is not None:
                self._say(t, "round", f"↪ Going round to the {'left' if self.side > 0 else 'right'}.")
                self.heading = h
                return
            if self._stuck_s > STUCK_LOOK_S:
                if z + PEEK_M <= CEILING_M:
                    self.alt_target = min(z + PEEK_M, CEILING_M)
                    self._stuck_s = 0.0
                    self._say(t, "peek", "⬆ No way round that I can see: climbing to look over.")
                else:
                    self._say(t, "failed", "🛑 I can't find a way: stopping here. Fly it yourself!")
                return
            self.heading = (self.heading if self.heading is not None else hg) + math.radians(45.0) / SENSE_HZ
            return
        # cruising
        if free_g >= need:
            self.heading = hg
            self._say(t, "cruise", self.msg if self.state == "cruise" else "✅ Clear ahead.")
            return
        width, top = mem.blocking(xy, hg, free_g)
        view_top = z + free_g * math.tan(math.radians(DEPTH_CAM.hfov_deg / 2) * DEPTH_CAM.height / DEPTH_CAM.width)
        top_seen = top < view_top - 1.5
        if width >= THIN_M and top_seen and top + OVER_M <= CEILING_M:
            self.alt_target = top + OVER_M
            self.heading = hg
            self._say(t, "over", f"⬆ Something {width:.0f} m wide, {top:.0f} m tall, {free_g:.0f} m ahead: climbing over it "
                                 f"to {self.alt_target:.0f} m.")
            return
        if width >= THIN_M and not top_seen and z + PEEK_M <= CEILING_M:
            self.alt_target = min(z + PEEK_M, CEILING_M)
            self.heading = hg
            self._say(t, "peek", f"⬆ Something wide ahead and I can't see its top: climbing {PEEK_M:.0f} m to look.")
            return
        self.side = 0
        h = self._round_heading(xy, z, hg, need)
        why = (f"thin ({width:.0f} m wide)" if width < THIN_M else
               f"too tall for the {MAX_FLY_ALT_M:.0f} m limit" if top_seen else "its top is out of sight")
        if h is None:
            self._stuck_s = 0.0
            self._say(t, "stuck", f"🛑 Blocked {free_g:.0f} m ahead, no clear way: stopping to look round.")
            return
        self.heading = h
        self._say(t, "round", f"↪ Something {free_g:.0f} m ahead, {why}: going round to the {'left' if self.side > 0 else 'right'}.")

    def _round_heading(self, xy, z, hg, need) -> float | None:
        """The smallest turn away from the goal's direction that's clear far enough, on the side already chosen."""
        sides = (self.side,) if self.side else (1, -1)
        best = None
        for s in sides:
            for d in HEADINGS_DEG:
                h = hg + s * math.radians(d)
                f = self.memory.free_along(xy, z, h)
                if f >= need:
                    if best is None or d < best[0] or (d == best[0] and f > best[2]):
                        best = (d, s, f, h)
                    break
        if best is None and self.side:
            self.side = 0
            return self._round_heading(xy, z, hg, need)
        if best is None:
            return None
        self.side = best[1]
        return best[3]

    # ---- flying (every physics step) ----
    def setpoint(self, est, t_s: float, dt_s: float, yaw_rad: float) -> Setpoint:
        if self.started_s is None:
            self.started_s = t_s
        x, y, z = (float(v) for v in est.pos_m)
        xy = np.array([x, y])
        if self._last_xy is not None:
            self.flown_m += float(np.hypot(*(xy - self._last_xy)))
        self._last_xy = xy
        self.max_alt_m = max(self.max_alt_m, z)
        if self.phase == "climb":
            if z >= self.cruise - 0.5:
                self.phase = "cruise"
                self.msg = "👁 Cruising with eyes only." if self.mode == "sense" else "🙈 Cruising blind: no map, no eyes."
            return Setpoint(armed=True, alt_m=self.cruise, position_control=True, x_m=float(self.start[0]),
                            y_m=float(self.start[1]), yaw_rad=yaw_rad)
        if self.phase == "cruise":
            g = self.goal - xy
            dist = float(np.hypot(*g))
            hg = math.atan2(g[1], g[0])
            h = hg if (self.heading is None or self.mode == "blind") else self.heading
            if self.mode == "sense":
                self.free_m = self.memory.free_along(xy, z, h)
            stop = self.state in ("peek", "stuck", "failed") or (self.state == "over" and z < self.alt_target - 1.0
                                                                   and self.free_m < self._need())
            v_see = math.sqrt(2 * ACCEL_M_S2 * max(min(self.free_m, self.reach_m if self.mode == "sense" else 1e9) - MARGIN_M, 0.0))
            v_goal = math.sqrt(2 * ACCEL_M_S2 * max(dist - 0.3, 0.0))
            v = min(self.speed, v_see, v_goal)
            if self.mode == "sense" and abs(wrap(yaw_rad - h)) > math.radians(30):
                v = min(v, BLIND_TURN_M_S)  # the camera isn't looking that way yet
            if stop:
                v = 0.0
            self.v = min(v, self.v + ACCEL_M_S2 * dt_s)
            if dist < 1.0:
                self.phase = "descend"
                self.v = 0.0
            yaw = h
            if self.v < 0.2:
                if self.hold is None:
                    self.hold = xy.copy()
                hx, hy = self.hold
                return Setpoint(armed=True, alt_m=self.alt_target, position_control=True, x_m=float(hx), y_m=float(hy),
                                yaw_rad=yaw_rad + wrap(yaw - yaw_rad))
            self.hold = None
            u = np.array([math.cos(h), math.sin(h)])
            carrot = xy + u * self.v * LOOKAHEAD_S
            return Setpoint(armed=True, alt_m=self.alt_target, position_control=True, x_m=float(carrot[0]),
                            y_m=float(carrot[1]), yaw_rad=yaw_rad + wrap(yaw - yaw_rad),
                            vel_ff_m_s=(float(u[0] * self.v), float(u[1] * self.v), 0.0))
        # descend at the goal: 3 m above anything remembered right below, else above the ground
        below = self.memory.points()
        top = 0.0
        if len(below):
            m = np.hypot(below[:, 0] - self.goal[0], below[:, 1] - self.goal[1]) < 2.5
            top = float(below[m, 2].max() + VOXEL_M / 2) if m.any() else 0.0
        arrive = top + ARRIVE_AGL_M
        if (self.phase == "descend" and abs(z - arrive) < 0.3 and math.hypot(x - self.goal[0], y - self.goal[1]) < 0.6
                and math.hypot(*est.vel_m_s[:2]) < 0.3):
            self.phase = "arrived"
            self.arrived_s = t_s
        return Setpoint(armed=True, alt_m=arrive, position_control=True, x_m=float(self.goal[0]), y_m=float(self.goal[1]),
                        yaw_rad=yaw_rad)

    def remaining_m(self, x: float, y: float) -> float:
        return float(np.hypot(*(self.goal - np.array([x, y])))) if self.phase in ("climb", "cruise") else 0.0

    def snapshot(self, x: float, y: float, t_s: float) -> dict:
        left = self.remaining_m(x, y)
        out = {"label": self.label, "phase": self.phase, "goal": [round(float(v), 2) for v in self.goal],
               "route": [[round(float(self.start[0]), 2), round(float(self.start[1]), 2)],
                         [round(float(self.goal[0]), 2), round(float(self.goal[1]), 2)]],
               "cruise_alt_m": round(self.alt_target, 1), "tallest": None, "remaining_m": round(left, 1),
               "eta_s": round(left / self.speed, 0) if left else 0, "speed_m_s": self.speed, "detours": [],
               "seconds": round((t_s if self.arrived_s is None else self.arrived_s)
                                - (t_s if self.started_s is None else self.started_s), 1)}
        sense = {"mode": self.mode, "state": self.state, "msg": self.msg, "reach_m": round(self.reach_m, 1),
                 "free_m": None if not math.isfinite(self.free_m) else round(self.free_m, 1),
                 "heading_deg": None if self.heading is None else round(math.degrees(self.heading), 1),
                 "image": None, "points": None, "w": DEPTH_CAM.width, "h": DEPTH_CAM.height}
        if self.depth is not None and t_s - self._img_sent >= SEND_IMAGE_EVERY_S:
            self._img_sent = t_s
            d = np.where(np.isfinite(self.depth), self.depth, RANGE_M)
            img = (255 * (1.0 - np.clip(d / RANGE_M, 0, 1))).astype(np.uint8)  # near = bright
            sense["image"] = base64.b64encode(img.tobytes()).decode()
        v, sent = self._pts_sent
        if self.memory.version != v and t_s - sent >= SEND_POINTS_EVERY_S:
            self._pts_sent = (self.memory.version, t_s)
            P = self.memory.points()
            if len(P) > 600:
                P = P[np.argsort(np.hypot(P[:, 0] - x, P[:, 1] - y))[:600]]
            sense["points"] = np.round(P, 1).tolist()
        out["sense"] = sense
        return out
