"""🧗 Going OVER things, not only around: a 3D lidar, a height map, and a planner that weighs climbing energy.

The exploration drone (explore.py) flies at one height with a flat 2D lidar: to it every wall is infinitely tall,
so a spot outside the walls is unreachable. Real drones get over obstacles in one of these ways; DroneLab has two:

  "over" (1a)  climb to a SAFE HEIGHT you set (like ArduPilot's RTL_ALT), fly straight across, come down. Simple and
               reliable, but only as good as that number: set it below the tallest obstacle and it hits it.
  "3d"   (1b)  a 3D lidar (several rings of beams tilted up and down) measures how TALL things are. A 2.5D height map
               keeps, per cell, the highest hit and whether a beam has passed ABOVE it (so the top is known). The
               planner then finds the cheapest way in ENERGY: around (longer, level) or over (shorter, but climbing
               costs much more power than flying level). An obstacle whose top it hasn't seen can only be gone around.

Energy model (rough, honest about it): flying level costs about the hover power for the time it takes; climbing costs
that too, PLUS lifting the weight (m·g·Δh) through propellers that are only ~50 % efficient; descending costs hover
power for the time it takes. With a 1 kg drone that makes 1 m of climb cost about as much as 1.5-2 m of level flight.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

from .world import Box

# ---- the 3D lidar ----
RING_ELEV_DEG = (-15.0, 0.0, 10.0, 20.0, 35.0, 50.0, 65.0)  # ring 0 deg = the flat lidar the rest of the code uses
AZIMUTHS = 72
RANGE_M = 8.0
CLEAR_ABOVE_M = 0.8  # fly this far above an obstacle's top
MAX_ALT_M = 15.0  # the highest a go-to may climb
PLAN_RES_M = 0.4  # coarser than the 0.2 m map: planning has to finish in a few ms in the live view
HOLD_HIGH_M = 4.0  # if the next climb comes within this distance, don't come down in between

# ---- energy ----
CLIMB_M_S = 1.0
DESCEND_M_S = 1.0
PROP_EFFICIENCY = 0.5  # of the extra power when climbing, how much becomes height (rest: air churned)
G = 9.81


@dataclass
class Energy:
    """How much energy (J) flying costs: per metre level, per metre climbed, per metre descended."""

    mass_kg: float = 1.0
    hover_w: float = 120.0
    cruise_m_s: float = 1.5

    @property
    def level_j_m(self) -> float:
        return self.hover_w / self.cruise_m_s

    @property
    def climb_j_m(self) -> float:
        return self.hover_w / CLIMB_M_S + self.mass_kg * G / PROP_EFFICIENCY

    @property
    def descend_j_m(self) -> float:
        return self.hover_w / DESCEND_M_S

    def route_j(self, horizontal_m: float, up_m: float, down_m: float) -> float:
        return horizontal_m * self.level_j_m + up_m * self.climb_j_m + down_m * self.descend_j_m


def ring_directions() -> tuple[np.ndarray, np.ndarray]:
    """(azimuth relative to the nose, elevation) of every beam, ring by ring."""
    az = np.tile(np.linspace(0.0, 2 * math.pi, AZIMUTHS, endpoint=False), len(RING_ELEV_DEG))
    el = np.repeat(np.radians(RING_ELEV_DEG), AZIMUTHS)
    return az, el


def cast3d(boxes: list[Box], x: float, y: float, z: float, world_az: np.ndarray, el: np.ndarray,
           range_m: float = RANGE_M) -> np.ndarray:
    """Distance along each 3D beam to the first box (slab method in 3D). range_m = nothing hit.
    Beams going down stop at the ground (z = 0) without a hit: the ground isn't an obstacle here."""
    d = np.column_stack([np.cos(el) * np.cos(world_az), np.cos(el) * np.sin(world_az), np.sin(el)])
    out = np.full(len(d), float(range_m))
    down = d[:, 2] < -1e-9
    out[down] = np.minimum(out[down], z / -d[down, 2])  # where it reaches the ground
    if not boxes:
        return out
    lo = np.array([[b.x_min, b.y_min, 0.0] for b in boxes])
    hi = np.array([[b.x_max, b.y_max, b.height_m] for b in boxes])
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d  # (n, 3)
        t1 = (lo[None, :, :] - np.array([x, y, z])[None, None, :]) * inv[:, None, :]
        t2 = (hi[None, :, :] - np.array([x, y, z])[None, None, :]) * inv[:, None, :]
    tmin = np.nanmax(np.minimum(t1, t2), axis=2)
    tmax = np.nanmin(np.maximum(t1, t2), axis=2)
    hit = (tmax >= np.maximum(tmin, 0.0)) & (tmin < range_m)
    t = np.where(hit, np.maximum(tmin, 0.0), np.inf).min(axis=1)
    ground_first = down & (out < t)
    return np.where(ground_first, out, np.minimum(out, t))


class HeightMap:
    """2.5D map on the same cells as the occupancy grid: per cell the highest lidar hit, and the highest point at
    which a beam passed through the cell WITHOUT hitting anything. If a beam passed above the highest hit, the
    obstacle's top is known; if not, it might go up forever (as far as the drone knows)."""

    def __init__(self, x0: float, y0: float, nx: int, ny: int, res: float):
        self.x0, self.y0, self.nx, self.ny, self.res = x0, y0, nx, ny, res
        self.top = np.full((nx, ny), -np.inf)  # highest hit (m)
        self.pass_z = np.full((nx, ny), -np.inf)  # highest beam that went through without a hit
        self.hits: np.ndarray = np.zeros((0, 3))  # last scan's hit points (for drawing)
        self._steps = np.arange(0.0, RANGE_M, res / 2)

    def pad(self, left: int, right: int, down: int, up: int) -> None:
        """Grow the map (new cells unknown), like Grid.pad."""
        w = ((left, right), (down, up))
        self.top = np.pad(self.top, w, constant_values=-np.inf)
        self.pass_z = np.pad(self.pass_z, w, constant_values=-np.inf)
        self.x0 -= left * self.res
        self.y0 -= down * self.res
        self.nx, self.ny = self.top.shape

    def _ij(self, x, y):
        return (np.floor((x - self.x0) / self.res).astype(int), np.floor((y - self.y0) / self.res).astype(int))

    def integrate(self, x: float, y: float, z: float, world_az: np.ndarray, el: np.ndarray, ranges: np.ndarray,
                  ground_r: np.ndarray) -> None:
        """One 3D scan from (x, y, z), placed at the ESTIMATED position. `ground_r` = where each beam would reach
        the ground (a beam ending there hit the ground, not an obstacle)."""
        c = np.cos(el)
        dx, dy, dz = c * np.cos(world_az), c * np.sin(world_az), np.sin(el)
        s = self._steps[None, :]
        along = s < (ranges[:, None] - self.res * 0.7)
        px, py, pz = x + dx[:, None] * s, y + dy[:, None] * s, z + dz[:, None] * s
        ok = along & (pz > 0.05)
        i, j = self._ij(px[ok], py[ok])
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        np.maximum.at(self.pass_z, (i[inside], j[inside]), pz[ok][inside])
        hit = (ranges < RANGE_M - 1e-6) & (ranges < ground_r - 1e-6)
        hx, hy, hz = x + dx[hit] * ranges[hit], y + dy[hit] * ranges[hit], z + dz[hit] * ranges[hit]
        i, j = self._ij(hx, hy)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        np.maximum.at(self.top, (i[inside], j[inside]), hz[inside])
        self.hits = np.column_stack([hx, hy, hz])

    def need_alt(self, fly_alt: float, keep_out_m: float, unknown_top: np.ndarray | None = None) -> np.ndarray:
        """Height the drone must fly at over each cell: fly_alt where nothing was hit, top + CLEAR_ABOVE where the
        top is known (also in the keep-out ring around it), inf where an obstacle's top is unknown or too high."""
        has = np.isfinite(self.top)
        need = np.where(has, np.where(self.pass_z > self.top, self.top + CLEAR_ABOVE_M, np.inf), fly_alt)
        if unknown_top is not None:  # e.g. seen by the flat lidar only: there's something, height unknown
            need = np.where(unknown_top & ~has, np.inf, need)
        need = np.where(need > MAX_ALT_M, np.inf, need)
        r = int(math.ceil(keep_out_m / self.res))
        out = need.copy()
        for ddx in range(-r, r + 1):
            for ddy in range(-r, r + 1):
                if math.hypot(ddx, ddy) * self.res > keep_out_m:
                    continue
                src = need[max(0, -ddx):self.nx - max(0, ddx), max(0, -ddy):self.ny - max(0, ddy)]
                dst = out[max(0, ddx):self.nx - max(0, -ddx), max(0, ddy):self.ny - max(0, -ddy)]
                np.maximum(dst, src, out=dst)
        return np.maximum(out, fly_alt)


def coarsen(need: np.ndarray, k: int) -> np.ndarray:
    """k x k blocks -> one cell with the block's MAX need (safe: never lower than any fine cell)."""
    nx, ny = need.shape
    px, py = (-nx) % k, (-ny) % k
    a = np.pad(need, ((0, px), (0, py)), constant_values=np.inf)
    return a.reshape(a.shape[0] // k, k, a.shape[1] // k, k).max(axis=(1, 3))


_MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)] + [(dx, dy, math.sqrt(2)) for dx in (1, -1) for dy in (1, -1)]


def plan_over(need: np.ndarray, start: tuple[int, int], goal: tuple[int, int], res: float, energy: Energy,
              allow_climb: bool = True, fly_alt: float = 1.5) -> tuple[list[tuple[int, int]], float] | None:
    """Cheapest path in energy over the height map: each cell is flown at its needed height, so moving between cells
    costs the level distance plus any climb or descent. allow_climb=False = the flat drone's choice (around only).
    Returns (cells, joules) or None."""
    nx, ny = need.shape
    passable = np.isfinite(need) if allow_climb else (need <= fly_alt + 1e-6)
    passable[start] = True
    if not passable[goal]:
        return None
    lvl, up, dn = energy.level_j_m * res, energy.climb_j_m, energy.descend_j_m
    dist = np.full((nx, ny), np.inf)
    parent: dict = {}
    dist[start] = 0.0
    heap = [(0.0, start)]
    h_need = np.where(np.isfinite(need), need, fly_alt)
    while heap:
        d, (i, j) = heapq.heappop(heap)
        if (i, j) == goal:
            break
        if d > dist[i, j]:
            continue
        hi = h_need[i, j]
        for dx, dy, step in _MOVES:
            a, b = i + dx, j + dy
            if not (0 <= a < nx and 0 <= b < ny) or not passable[a, b]:
                continue
            if dx and dy and not (passable[i + dx, j] and passable[i, j + dy]):
                continue
            dh = h_need[a, b] - hi
            nd = d + step * lvl + (dh * up if dh > 0 else -dh * dn)
            if nd < dist[a, b]:
                dist[a, b] = nd
                parent[(a, b)] = (i, j)
                heapq.heappush(heap, (nd, (a, b)))
    if not np.isfinite(dist[goal]):
        return None
    cells = [goal]
    while cells[-1] != start:
        cells.append(parent[cells[-1]])
    cells.reverse()
    return cells, float(dist[goal])


def altitude_profile(points: list[tuple[float, float]], needs: list[float], fly_alt: float) -> list[float]:
    """Height along a path: what each point needs, but stay up between two climbs less than HOLD_HIGH_M apart
    (coming down 3 m only to climb 3 m again costs more than staying)."""
    n = len(points)
    s = [0.0]
    for a, b in zip(points, points[1:]):
        s.append(s[-1] + math.dist(a, b))
    out = []
    for k in range(n):
        before = max((needs[i] for i in range(k + 1) if s[k] - s[i] <= HOLD_HIGH_M), default=fly_alt)
        after = max((needs[i] for i in range(k, n) if s[i] - s[k] <= HOLD_HIGH_M), default=fly_alt)
        out.append(max(needs[k], min(before, after)))
    return out


def route_energy(points: list[tuple[float, float]], alts: list[float], start_alt: float, energy: Energy) -> dict:
    """Horizontal length, total climb and descent, and energy of a route flown at these heights."""
    horiz = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    zs = [start_alt, *alts]
    up = sum(max(0.0, b - a) for a, b in zip(zs, zs[1:]))
    down = sum(max(0.0, a - b) for a, b in zip(zs, zs[1:]))
    return {"length_m": round(horiz, 1), "climb_m": round(up, 1), "descent_m": round(down, 1),
            "energy_j": round(energy.route_j(horiz, up, down)), "top_m": round(max(alts, default=start_alt), 1)}
