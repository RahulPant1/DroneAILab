"""🔁 Loop closure: recognising a place you've been before, and using it to undo the drift.

Visual odometry (flow.py) always drifts a little: each measurement is relative to the last one, so small errors add
up. But when the drone comes back over ground it has already seen, it can compare what it sees NOW with what it saw
THEN, and that comparison doesn't depend on anything in between. That's loop closure, the heart of SLAM.

How it works here:
  1. MEMORY: every PLACE_SPACING_M of flight, a picture from a wider downward camera is turned into a small
     NORTH-UP MAP TILE (an orthophoto: each tile pixel is a fixed patch of ground, using the estimated attitude and
     the rangefinder's height), stored with where the drone BELIEVED it was.
  2. RECOGNITION: when the estimate says it's near a stored place it left at least MIN_LOOP_M of flying ago, the
     current view is turned into a tile at the same scale, and the two tiles are phase-correlated (as in flow.py).
     A north-up tile only differs from the stored one by a slide, so the slide IS the position difference.
  3. CHECKING: a field of wheat looks like every other field of wheat (perceptual aliasing). A match must be sharp
     (quality >= QUALITY_LOOP), the correction must be plausible for the distance flown, and two matches in a row
     must agree.
  4. CORRECTING: a pose graph. The places are nodes; consecutive places are linked by what odometry said
     (trusted less the longer the hop), and the loop adds one strong link. Least squares finds the positions that
     fit all links best: the error is spread back along the loop, and the drone's estimate jumps to the corrected
     position. Because the compass keeps the heading from drifting, only positions are unknown, and the problem is
     linear: one matrix solve (real SLAM also corrects headings, which needs an iterative solver such as g2o).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .flow import RANGEFINDER_MAX_M, RANGEFINDER_NOISE_M, camera_rotation, phase_correlate, surface_fn
from .render import Camera, render

PLACE_CAMERA = Camera(96, 96, 90.0)  # wider than the flow camera: a bigger patch of ground per picture
TILE_PX = 64  # stored tiles: 64 x 64 (the same size phase_correlate is built for)
TILE_CELLS_PER_M_HEIGHT = 0.025  # tile pixel size = 2.5 % of the height (6.4 m tile at 4 m up)
PLACE_SPACING_M = 1.5
MIN_LOOP_M = 30.0  # a "loop" is a place left at least this far (of flying) ago
DRIFT_PER_M = 0.05  # assume odometry may have drifted up to 5 % of the distance flown since a place...
DRIFT_FLOOR_M = 1.0  # ...plus this
QUALITY_LOOP = 9.0  # a place match must be this sharp (measured: real revisits 11-35, different places 3-5)
AGREE_M = 0.4  # two matches in a row must imply corrections this close
TRY_EVERY_S = 0.5
MAX_TRIES = 3  # candidate places per attempt
MAX_PLACES = 1500
LOOP_SIGMA_M = 0.05  # how much a confirmed loop link is trusted
ODO_SIGMA_PER_M = 0.03  # how much an odometry hop is trusted (per metre)


@dataclass
class Place:
    tile: np.ndarray  # TILE_PX x TILE_PX, north up, 0-1 (NaN-free; outside the picture = the tile's mean)
    cell_m: float
    pos: np.ndarray  # where it is believed to be (east, north); corrected after each loop closure
    odo: np.ndarray  # odometry hop from the previous place
    path_m: float  # distance flown when it was stored
    t_s: float
    truth: np.ndarray | None = None  # where it REALLY was (only for grading the map afterwards; never used to navigate)


@dataclass
class Closure:
    t_s: float
    at: list[float]  # where it was (corrected), east/north
    seen: list[float]  # the place it recognised
    fix_m: float  # how far the drone's estimate jumped
    quality: float
    ago_m: float  # how long ago (in flying distance) it had been there


def tile_cell_m(height_m: float) -> float:
    return float(np.clip(height_m * TILE_CELLS_PER_M_HEIGHT, 0.04, 0.6))


def ortho_tile(img: np.ndarray, R_est: np.ndarray, range_m: float, cell_m: float, cam: Camera = PLACE_CAMERA) -> tuple[np.ndarray, float]:
    """Turn a downward picture into a north-up map tile centred straight below the camera: each tile pixel is a
    cell_m square of flat ground. Needs the (estimated) attitude and the height. Returns the tile and the share of
    its pixels the picture actually covered."""
    h = range_m * -R_est[2, 2]  # height above the ground (the rangefinder looks along the tilted axis)
    c = (np.arange(TILE_PX) - (TILE_PX - 1) / 2) * cell_m
    gx, gy = np.meshgrid(c, -c)  # row 0 = north
    v = np.stack([gx, gy, np.full_like(gx, -h)], axis=-1).reshape(-1, 3) @ R_est  # world -> camera frame
    f = cam.focal_px
    with np.errstate(divide="ignore", invalid="ignore"):
        u = f * v[:, 0] / v[:, 2] + cam.width / 2 - 0.5
        w = f * v[:, 1] / v[:, 2] + cam.height / 2 - 0.5
    ok = (v[:, 2] > 0) & (u >= 0) & (u <= cam.width - 1) & (w >= 0) & (w <= cam.height - 1)
    u0 = np.clip(np.floor(u), 0, cam.width - 2).astype(int)
    w0 = np.clip(np.floor(w), 0, cam.height - 2).astype(int)
    tu, tw = np.clip(u - u0, 0, 1), np.clip(w - w0, 0, 1)
    val = (img[w0, u0] * (1 - tu) * (1 - tw) + img[w0, u0 + 1] * tu * (1 - tw)
           + img[w0 + 1, u0] * (1 - tu) * tw + img[w0 + 1, u0 + 1] * tu * tw)
    cover = float(ok.mean())
    mean = float(val[ok].mean()) if ok.any() else 0.5
    tile = np.where(ok, val, mean).reshape(TILE_PX, TILE_PX)
    return tile, cover


def match(stored: np.ndarray, current: np.ndarray, cell_m: float) -> tuple[np.ndarray, float]:
    """Where the current tile's centre is compared with the stored tile's centre (east, north metres), and the
    match quality."""
    du, dv, q = phase_correlate(stored, current)
    return np.array([-du * cell_m, dv * cell_m]), q


MAX_LOOP_LINKS = 90  # loop links used in one solve (the newest); keeps every matrix below ~100 x 100


def _tridiagonal_solve(d: np.ndarray, e: np.ndarray, B: np.ndarray) -> np.ndarray:
    """Solve T X = B for a symmetric tridiagonal T (diagonal d, off-diagonal e): the Thomas algorithm, O(n)."""
    n = len(d)
    X = B.astype(float).copy()
    cp = np.zeros(max(n - 1, 0))
    den = d[0]
    if n > 1:
        cp[0] = e[0] / den
    X[0] /= den
    for i in range(1, n):
        den = d[i] - e[i - 1] * cp[i - 1]
        if i < n - 1:
            cp[i] = e[i] / den
        X[i] = (X[i] - e[i - 1] * X[i - 1]) / den
    for i in range(n - 2, -1, -1):
        X[i] -= cp[i] * X[i + 1]
    return X


def solve_pose_graph(odo: np.ndarray, pos: np.ndarray, loops: list[tuple[int, int, np.ndarray]],
                     first: int = 1) -> np.ndarray:
    """Positions of all nodes (N x 2) that best fit the links. Nodes before `first` stay where they are (pos); node i
    follows node i-1 by odo[i] (trusted less for long hops); each loop (a, b, d) says node a = node b + d (trusted a
    lot). Linear least squares: minimise the sum of (link error / its sigma)². Solving only from `first` on (the
    recognised place) keeps it quick: a loop doesn't move what came before it.

    The normal equations are a chain (tridiagonal: each node is linked to the next) plus one small extra term per
    loop link, so: solve the chain in O(n) and add the loops with the Woodbury identity. Every matrix stays small
    (a big dense solve was ~1000 x slower on this laptop: numpy's maths library goes multi-threaded above ~100 x 100)."""
    n = len(odo)
    first = max(1, first)
    if n <= first:
        return pos.copy()
    m = n - first
    diag = np.zeros(m)
    off = np.zeros(max(m - 1, 0))  # off[k] couples unknowns k and k+1
    rhs = np.zeros((m, 2))
    for i in range(first, n):  # odometry: x_i - x_(i-1) = odo_i
        w = 1.0 / (ODO_SIGMA_PER_M * float(np.hypot(*odo[i])) + 0.01) ** 2
        k = i - first
        diag[k] += w
        rhs[k] += w * odo[i]
        if i - 1 >= first:
            diag[k - 1] += w
            off[k - 1] -= w
            rhs[k - 1] -= w * odo[i]
        else:
            rhs[k] += w * pos[i - 1]
    cols = []
    w_loop = 1.0 / LOOP_SIGMA_M**2
    for a, b, d in [lk for lk in loops if max(lk[0], lk[1]) >= first][-MAX_LOOP_LINKS:]:  # loop: x_a - x_b = d
        if a >= first and b >= first:
            u = np.zeros(m)
            u[a - first], u[b - first] = 1.0, -1.0
            cols.append(u)
            rhs[a - first] += w_loop * d
            rhs[b - first] -= w_loop * d
        else:  # one end is fixed: only the free end's diagonal and right-hand side change
            free, fixed, sign = (a, b, 1.0) if a >= first else (b, a, -1.0)
            diag[free - first] += w_loop
            rhs[free - first] += w_loop * (pos[fixed] + sign * d)
    if not cols:
        x = _tridiagonal_solve(diag, off, rhs)
    else:
        U = np.column_stack(cols)  # (T + w U U^T) x = rhs  ->  Woodbury
        Y = _tridiagonal_solve(diag, off, np.hstack([rhs, U]))
        Yr, Yu = Y[:, :2], Y[:, 2:]
        S = np.eye(U.shape[1]) / w_loop + U.T @ Yu
        x = Yr - Yu @ np.linalg.solve(S, U.T @ Yr)
    out = pos.copy()
    out[first:] = x
    return out


@dataclass
class LoopCloser:
    """Remembers places and closes loops. Call step(sim) every physics step (it does its work a few times a second),
    after the odometry (FlowNav) has run."""

    surface: str = "grass"
    seed: int = 0
    boxes_fn: object = None
    enabled: bool = True
    conditions: object = None  # 🌦 vision/conditions.Conditions
    places: list[Place] = field(default_factory=list)
    closures: list[Closure] = field(default_factory=list)
    loops: list[tuple[int, int, np.ndarray]] = field(default_factory=list)
    rejected: int = 0  # candidate matches that failed a check
    attempts: int = 0

    def __post_init__(self) -> None:
        self.rng = np.random.default_rng([self.seed, 99])
        self.path_m = 0.0
        self._last_est: np.ndarray | None = None
        self._last_place_est: np.ndarray | None = None
        self._next_try_s = 0.0
        self._pending: tuple[float, np.ndarray] | None = None  # (time, implied correction) of an unconfirmed match
        self.version = 0  # bumps when the remembered path changes (new place or a loop correction)
        self.pairs: list[tuple] = []  # (remembered tile, current tile, quality, how long ago) of the first closures

    # -- the camera (from the TRUE pose, like every sensor here) --
    def _shoot(self, truth) -> tuple[np.ndarray, float | None]:
        pos = np.asarray(truth.pos_m, float)
        R = camera_rotation(truth.quat)
        boxes = self.boxes_fn(float(pos[0]), float(pos[1]), pos[2] * 1.2 + 4.0) if self.boxes_fn else []
        c = self.conditions
        weather = c is not None and not c.clear
        shot = render(PLACE_CAMERA, pos, R, boxes, rng=None if weather else self.rng,
                      ground_fn=surface_fn(self.surface, truth.time_s))
        grey = shot["rgb"] @ np.array([0.299, 0.587, 0.114])
        if weather:
            from .conditions import camera as weather_camera
            grey, _ = weather_camera(grey, shot["depth_m"], c, self.rng)
        c = PLACE_CAMERA.width // 2
        d = float(np.mean(shot["depth_m"][c - 1:c + 1, c - 1:c + 1]))
        return grey, (d + RANGEFINDER_NOISE_M * float(self.rng.standard_normal()) if d <= RANGEFINDER_MAX_M else None)

    def step(self, sim) -> None:
        ekf = sim.estimator
        truth = sim.state
        if ekf is None or getattr(ekf, "kind", "") != "ekf" or truth.pos_m[2] < 0.5:
            return
        est = ekf.state.pos_m[:2].copy()
        self._truth = truth.pos_m[:2].copy()
        if self._last_est is not None:
            self.path_m += float(np.hypot(*(est - self._last_est)))
        self._last_est = est
        new_place = self._last_place_est is None or np.hypot(*(est - self._last_place_est)) >= PLACE_SPACING_M
        try_now = self.enabled and truth.time_s >= self._next_try_s and bool(self._candidates(est))
        if not (new_place or try_now):
            return
        img, rng_m = self._shoot(truth)
        R_est = camera_rotation(ekf.state.quat)
        if rng_m is None:
            rng_m = max(float(ekf.state.pos_m[2]), 0.5) / max(-R_est[2, 2], 0.3)
        if try_now:
            self._next_try_s = truth.time_s + TRY_EVERY_S
            self._try_close(sim, img, R_est, rng_m, est)
            est = ekf.state.pos_m[:2].copy()
        if new_place:
            self._remember(img, R_est, rng_m, est, truth.time_s)

    def _remember(self, img, R_est, rng_m, est, t_s) -> None:
        cell = tile_cell_m(rng_m * -R_est[2, 2])
        tile, cover = ortho_tile(img, R_est, rng_m, cell)
        if cover < 0.6:
            return
        odo = np.zeros(2) if self._last_place_est is None else est - self._last_place_est
        self.places.append(Place(tile.astype(np.float32), cell, est.copy(), odo, self.path_m, t_s, self._truth.copy()))
        self._last_place_est = est.copy()
        if len(self.places) > MAX_PLACES:  # forget the oldest (and the loops that used them)
            self.places.pop(0)
            self.places[0].odo = np.zeros(2)
            self.loops = [(a - 1, b - 1, d) for a, b, d in self.loops if b >= 1]
        self.version += 1

    def _candidates(self, est: np.ndarray) -> list[int]:
        out = []
        for i, p in enumerate(self.places):
            ago = self.path_m - p.path_m
            if ago < MIN_LOOP_M:
                break  # places are in order: the rest are even more recent
            reach = DRIFT_FLOOR_M + DRIFT_PER_M * ago + 0.3 * TILE_PX * p.cell_m
            d = float(np.hypot(*(p.pos - est)))
            if d <= reach:
                out.append((d, i))
        return [i for _, i in sorted(out)[:MAX_TRIES]]

    def _try_close(self, sim, img, R_est, rng_m, est) -> None:
        best = None
        for i in self._candidates(est):
            p = self.places[i]
            tile, cover = ortho_tile(img, R_est, rng_m, p.cell_m)
            if cover < 0.6:
                continue
            self.attempts += 1
            d, q = match(p.tile, tile, p.cell_m)
            where = p.pos + d  # where the drone is, according to the remembered place
            fix = where - est
            ago = self.path_m - p.path_m
            if q < QUALITY_LOOP or np.hypot(*fix) > DRIFT_FLOOR_M + DRIFT_PER_M * ago:
                self.rejected += 1
                continue
            if best is None or q > best[2]:
                best = (i, d, q, fix, ago, tile)
        if best is None:
            return
        i, d, q, fix, ago, tile = best
        t = sim.state.time_s
        pend = self._pending
        self._pending = (t, fix)
        if pend is None or t - pend[0] > 1.0 or np.hypot(*(fix - pend[1])) > AGREE_M:
            return  # wait for a second, agreeing match
        self._pending = None
        if len(self.pairs) < 3:
            self.pairs.append((self.places[i].tile.copy(), tile.astype(np.float32), round(q, 1), round(ago, 1)))
        self._close(sim, i, d, q, ago, img, R_est, rng_m)

    def _close(self, sim, i: int, d: np.ndarray, q: float, ago: float, img, R_est, rng_m) -> None:
        """A confirmed loop: store this spot as a place linked to place i, solve the graph, move the estimate."""
        ekf = sim.estimator
        est = ekf.state.pos_m[:2].copy()
        cell = tile_cell_m(rng_m * -R_est[2, 2])
        tile, _ = ortho_tile(img, R_est, rng_m, cell)
        self.places.append(Place(tile.astype(np.float32), cell, est.copy(), est - self._last_place_est, self.path_m,
                                 sim.state.time_s, sim.state.pos_m[:2].copy()))
        self.loops.append((len(self.places) - 1, i, d))
        pos = solve_pose_graph(np.array([p.odo for p in self.places]), np.array([p.pos for p in self.places]),
                               self.loops, first=i + 1)
        for p, new in zip(self.places, pos):
            p.pos = new
        now = pos[-1]
        jump = now - est
        # move the EKF to the corrected position: a relocalisation, like a GPS reset (and say how sure it is)
        e = ekf.state
        e.pos_m = np.array([now[0], now[1], e.pos_m[2]])
        ekf.P[0:2, :] = 0.0
        ekf.P[:, 0:2] = 0.0
        ekf.P[0, 0] = ekf.P[1, 1] = LOOP_SIGMA_M**2 + 0.05**2
        self._last_est = now.copy()
        self._last_place_est = now.copy()
        self.closures.append(Closure(sim.state.time_s, now.round(2).tolist(), self.places[i].pos.round(2).tolist(),
                                     round(float(np.hypot(*jump)), 2), round(q, 1), round(ago, 1)))
        self.version += 1

    def path(self, every: int = 2) -> list[list[float]]:
        """The remembered path (corrected), for drawing."""
        return [[round(float(p.pos[0]), 2), round(float(p.pos[1]), 2)] for p in self.places[::every]]

    def stats(self) -> dict:
        return {"places": len(self.places), "closures": len(self.closures), "attempts": self.attempts,
                "rejected": self.rejected,
                "last_fix_m": self.closures[-1].fix_m if self.closures else None}
