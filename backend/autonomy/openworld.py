"""🌍 The open world: an endless countryside generated from a seed, the same every time, so you can learn your way.

It is built in square CHUNKS (CHUNK_M across). Any chunk can be generated on its own, in any order, from
(seed, chunk x, chunk y) alone, so the world has no edge: the browser asks for the chunks around the drone as it
flies, and the simulator builds the same chunks to know what the drone can hit.

What's in it:
  - surfaces on a 2 m grid: grass, forest floor, crop fields (3 crops), roads, water, sand;
  - roads on a wobbly grid (every ROAD_SPACING_M), villages of houses at some crossroads;
  - forests (dense trees), single trees in the meadows, lakes with beaches;
  - named LANDMARKS near home (a windmill, a lighthouse on an island, a castle, ...) to navigate by.

Trees, houses and landmarks are upright boxes (autonomy.world.Box) for collisions, like every other obstacle in
DroneLab. Everything uses the ENU frame: x east, y north, metres from home (the take-off pad at 0, 0).
"""

from __future__ import annotations

import base64
import math
from dataclasses import dataclass, field
from functools import lru_cache

import numpy as np

from backend.vision.render import value_noise

from .world import DRONE_RADIUS_M, Box

SEED = 2026
CHUNK_M = 64.0
CELL_M = 2.0  # surface grid
CELLS = int(CHUNK_M / CELL_M)  # 32 x 32 per chunk
RANGE_M = 5000.0  # the pilot may fly this far from home (the world itself never ends)
VILLAGE_CENTRE_R_M = 45.0  # 📦 a village centre is a no-fly zone (radius round the crossroads)
COIN_TRAIL_CHANCE = 0.35  # share of chunks with a trail of coins
COIN_RADIUS_M = 1.4  # fly this close (centre to centre) to collect one
STAR_ABOVE_M = 4.0  # each landmark's ⭐ floats this far above its top
STAR_VALUE = 10
HOME_CLEAR_M = 30.0  # nothing grows on the take-off meadow

# surface codes (the frontend has the same table)
GRASS, FOREST, WHEAT, PLOUGHED, GREENS, ROAD, WATER, SAND = range(8)
SURFACE_NAMES = ("grass", "forest floor", "wheat field", "ploughed field", "vegetable field", "road", "water", "sand")

ROAD_SPACING_M = 256.0
ROAD_OFFSET_M = (48.0, -80.0)  # the first north-south road is 48 m east of home; the first east-west one 80 m south
ROAD_HALF_WIDTH_M = 3.5
ROAD_WOBBLE_M = 18.0

PLOT_M = (46.0, 34.0)  # farm plots
FOREST_SEED = 23  # picked so that about a fifth is forest and home starts in open meadow

BIG_LAKE = (-210.0, -190.0, 80.0)  # x, y, radius: the lighthouse stands on an island in the middle
ISLAND_R_M = 10.0


@dataclass(frozen=True)
class Landmark:
    id: str
    name: str
    icon: str
    x_m: float
    y_m: float
    height_m: float
    boxes: tuple[Box, ...]
    clear_m: float = 25.0  # no trees or houses this close (so you can land next to it)

    def to_dict(self) -> dict:
        return {"id": self.id, "name": self.name, "icon": self.icon, "x_m": self.x_m, "y_m": self.y_m,
                "height_m": self.height_m}


def _square(x: float, y: float, half: float, h: float) -> Box:
    return Box(x - half, x + half, y - half, y + half, h)


LANDMARKS: tuple[Landmark, ...] = (
    Landmark("windmill", "the Windmill", "🌬", 130.0, 215.0, 17.0, (_square(130.0, 215.0, 2.6, 17.0),)),
    Landmark("water_tower", "the Water Tower", "🗼", 290.0, -40.0, 24.0, (_square(290.0, -40.0, 3.2, 24.0),)),
    Landmark("mast", "the Radio Mast", "📡", -250.0, 150.0, 60.0, (_square(-250.0, 150.0, 0.8, 60.0),)),
    Landmark("lighthouse", "the Lighthouse", "💡", BIG_LAKE[0], BIG_LAKE[1], 21.0,
             (_square(BIG_LAKE[0], BIG_LAKE[1], 1.8, 21.0),), clear_m=ISLAND_R_M),
    Landmark("castle", "the Castle", "🏰", -70.0, 400.0, 16.0, (
        Box(-86.0, -54.0, 384.0, 388.0, 8.0), Box(-86.0, -54.0, 412.0, 416.0, 8.0),  # south and north walls
        Box(-86.0, -82.0, 388.0, 412.0, 8.0), Box(-58.0, -54.0, 388.0, 412.0, 8.0),  # west and east walls
        _square(-84.0, 386.0, 3.0, 13.0), _square(-56.0, 386.0, 3.0, 13.0),  # corner towers
        _square(-84.0, 414.0, 3.0, 13.0), _square(-56.0, 414.0, 3.0, 13.0),
        _square(-70.0, 400.0, 5.0, 16.0),  # the keep
    ), clear_m=35.0),
    Landmark("wheel", "the Big Wheel", "🎡", 400.0, 330.0, 26.0, (Box(399.0, 401.0, 317.0, 343.0, 26.0),)),
)
LANDMARK_BY_ID = {lm.id: lm for lm in LANDMARKS}


# ---- the ground: what surface is where (vectorised over arrays of points) ----

def _ks(across: np.ndarray, offset: float):
    k0 = np.floor((np.min(across) - offset) / ROAD_SPACING_M) - 1
    k1 = np.ceil((np.max(across) - offset) / ROAD_SPACING_M) + 1
    return range(int(k0), int(k1) + 1)


def road_distance(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Distance (m, roughly) from each point to the nearest road centre line."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    d = np.full(x.shape, np.inf)
    for k in _ks(x, ROAD_OFFSET_M[0]):  # north-south roads: x = centre(y)
        cx = ROAD_OFFSET_M[0] + k * ROAD_SPACING_M + ROAD_WOBBLE_M * np.sin(y / 97.0 + k * 1.7)
        d = np.minimum(d, np.abs(x - cx))
    for k in _ks(y, ROAD_OFFSET_M[1]):  # east-west roads: y = centre(x)
        cy = ROAD_OFFSET_M[1] + k * ROAD_SPACING_M + ROAD_WOBBLE_M * np.sin(x / 97.0 + k * 1.7 + 0.9)
        d = np.minimum(d, np.abs(y - cy))
    return d


def _lake_value(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """< 0 = water, small positive = beach. Random lakes from noise, plus the Big Lake (with its island)."""
    n = value_noise(x, y, 170.0, SEED + 1) + 0.12 * (value_noise(x, y, 23.0, SEED + 6) - 0.5)
    v = (n - 0.2) * 300.0  # noise lakes: ~metres from the shore
    bx, by, br = BIG_LAKE
    d = np.hypot(x - bx, y - by)
    wob = 14.0 * (value_noise(x, y, 30.0, SEED + 7) - 0.5)
    big = d + wob - br
    island = ISLAND_R_M - d
    v = np.maximum(np.minimum(v, big), island)  # the island is always dry land
    # keep home and the other landmarks dry
    near = np.hypot(x, y) - 70.0
    for lm in LANDMARKS:
        if lm.id != "lighthouse":
            near = np.minimum(near, np.hypot(x - lm.x_m, y - lm.y_m) - lm.clear_m - 20.0)
    return np.where(near < 0, np.maximum(v, -near), v)


def _plot_hash(px: np.ndarray, py: np.ndarray) -> np.ndarray:
    from backend.vision.render import _hash01
    return _hash01(px, py, SEED + 5)


def surface_at(x, y) -> np.ndarray:
    """Surface code at each point (see SURFACE_NAMES)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    out = np.full(x.shape, GRASS, dtype=np.uint8)
    forest = value_noise(x, y, 140.0, SEED + FOREST_SEED) > 0.64
    # Farmland: a patchwork of rectangular plots (each plot is one crop, or meadow) where the farm noise is high.
    px, py = np.floor((x + 7.0) / PLOT_M[0]), np.floor((y + 3.0) / PLOT_M[1])
    plot = _plot_hash(px, py)
    farm = value_noise(x, y, 160.0, SEED + 3) > 0.45
    is_field = farm & (plot < 0.6) & ~forest
    crop = (plot[is_field] / 0.2).astype(int)  # 0, 1, 2
    out[is_field] = np.array([WHEAT, PLOUGHED, GREENS], dtype=np.uint8)[np.minimum(crop, 2)]
    out[forest] = FOREST
    clear = np.hypot(x, y) < HOME_CLEAR_M + 10.0
    for lm in LANDMARKS:
        clear |= np.hypot(x - lm.x_m, y - lm.y_m) < lm.clear_m
    out[clear] = GRASS
    lake = _lake_value(x, y)
    out[lake < 6.0] = SAND
    out[lake < 0.0] = WATER
    out[road_distance(x, y) < ROAD_HALF_WIDTH_M] = ROAD
    return out


# ---- what stands on it: trees, houses, landmarks ----

@dataclass
class Chunk:
    cx: int
    cy: int
    surface: np.ndarray  # (CELLS, CELLS) uint8, row 0 = south
    trees: list[tuple[float, float, float, float, float]] = field(default_factory=list)  # x, y, height, crown r, shade
    houses: list[tuple] = field(default_factory=list)  # x, y, w (east), d (north), wall h, roof h, colour 0-1, ridge_ew
    boxes: list[tuple[Box, str]] = field(default_factory=list)  # for collisions, with what it is
    coins: list[tuple[str, float, float, float, int]] = field(default_factory=list)  # id, x, y, z, value (🪙 1, ⭐ 10)

    def to_dict(self) -> dict:
        return {"cx": self.cx, "cy": self.cy, "coins": [[c[0], round(c[1], 2), round(c[2], 2), round(c[3], 2), c[4]] for c in self.coins],
                "surface": base64.b64encode(np.ascontiguousarray(self.surface).tobytes()).decode("ascii"),
                "trees": [[round(v, 2) for v in t] for t in self.trees],
                "houses": [[round(v, 2) if isinstance(v, float) else v for v in h] for h in self.houses]}


def _rng(*key: int) -> np.random.Generator:
    return np.random.default_rng([SEED, *[k & 0xFFFFFFFF for k in key]])


def _crossroads_near(x0: float, y0: float, x1: float, y1: float):
    """Road crossings (i, j, x, y) whose village could reach into the box (x0..x1, y0..y1)."""
    m = 120.0
    out = []
    for i in range(int(math.floor((x0 - m - ROAD_OFFSET_M[0]) / ROAD_SPACING_M)), int(math.ceil((x1 + m - ROAD_OFFSET_M[0]) / ROAD_SPACING_M)) + 1):
        for j in range(int(math.floor((y0 - m - ROAD_OFFSET_M[1]) / ROAD_SPACING_M)), int(math.ceil((y1 + m - ROAD_OFFSET_M[1]) / ROAD_SPACING_M)) + 1):
            out.append((i, j, *_crossing_xy(i, j)))
    return out


@lru_cache(maxsize=64)
def village_houses(i: int, j: int) -> tuple[tuple, ...]:
    """The houses of the village at road crossing (i, j), or none (not every crossing has a village)."""
    r = _rng(11, i, j)
    if r.random() > 0.55:
        return ()
    vx, vy = _crossing_xy(i, j)
    if math.hypot(vx, vy) < 90.0:
        return ()
    houses: list[tuple] = []
    for arm in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        along = 16.0
        reach = 50.0 + 60.0 * r.random()
        while along < reach:
            for side in (-1, 1):
                if r.random() < 0.3:
                    continue
                w, d = 7.0 + 4.0 * r.random(), 6.0 + 3.0 * r.random()
                off = ROAD_HALF_WIDTH_M + 3.0 + max(w, d) / 2 + 2.0 * r.random()
                if arm[0]:  # an east-west arm: follow the east-west road, houses north and south of it
                    hx = vx + arm[0] * along
                    hy = ROAD_OFFSET_M[1] + j * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(hx / 97.0 + j * 1.7 + 0.9) + side * off
                    ridge_ew = 1
                else:
                    hy = vy + arm[1] * along
                    hx = ROAD_OFFSET_M[0] + i * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(hy / 97.0 + i * 1.7) + side * off
                    ridge_ew = 0
                    w, d = d, w
                wall = 3.0 + 2.5 * r.random()
                roof = 1.6 + 1.4 * r.random()
                houses.append((float(hx), float(hy), float(w), float(d), float(wall), float(roof), float(r.random()), ridge_ew))
            along += 15.0 + 8.0 * r.random()
    # no houses in water, on landmarks' ground or on home's meadow
    keep = []
    for h in houses:
        x, y = h[0], h[1]
        if _lake_value(np.array([x]), np.array([y]))[0] < 8.0 or math.hypot(x, y) < HOME_CLEAR_M + 15:
            continue
        if any(math.hypot(x - lm.x_m, y - lm.y_m) < lm.clear_m + 10 for lm in LANDMARKS):
            continue
        if road_distance(np.array([x]), np.array([y]))[0] < ROAD_HALF_WIDTH_M + min(h[2], h[3]) / 2:
            continue  # a wobble pushed it onto the other road
        keep.append(h)
    return tuple(keep)


def road_ns_x(y: float, i: int) -> float:
    """Centre line of north-south road i at y (road_distance's formula)."""
    return ROAD_OFFSET_M[0] + i * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(y / 97.0 + i * 1.7)


def road_ew_y(x: float, j: int) -> float:
    """Centre line of east-west road j at x."""
    return ROAD_OFFSET_M[1] + j * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(x / 97.0 + j * 1.7 + 0.9)


def crossing_xy(i: int, j: int) -> tuple[float, float]:
    return _crossing_xy(i, j)


def _crossing_xy(i: int, j: int) -> tuple[float, float]:
    """Where north-south road i crosses east-west road j (both wobble: a few fixed-point steps)."""
    x, y = ROAD_OFFSET_M[0] + i * ROAD_SPACING_M, ROAD_OFFSET_M[1] + j * ROAD_SPACING_M
    for _ in range(4):
        x = ROAD_OFFSET_M[0] + i * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(y / 97.0 + i * 1.7)
        y = ROAD_OFFSET_M[1] + j * ROAD_SPACING_M + ROAD_WOBBLE_M * math.sin(x / 97.0 + j * 1.7 + 0.9)
    return x, y


VILLAGE_NAMES = ("Applebrook", "Bramblewick", "Cobblestone", "Dewmere", "Elmhurst", "Fernvale", "Goosefoot",
                 "Hollybush", "Ivydale", "Juniper Cross", "Kettlewell", "Larkspur", "Meadowsweet", "Nettlebed",
                 "Oakhollow", "Pebbleford", "Quillby", "Rushmoor", "Saltmarsh", "Thistledown", "Upton Green",
                 "Willowbank")


@lru_cache(maxsize=256)
def village(i: int, j: int) -> dict | None:
    """The village at road crossing (i, j): its name, centre and radius (houses + a margin), or None."""
    houses = village_houses(i, j)
    if not houses:
        return None
    cx, cy = _crossing_xy(i, j)
    r = VILLAGE_CENTRE_R_M  # the village centre (the houses also go on along the roads: those are "over a house")
    name = VILLAGE_NAMES[int(_rng(17, i, j).integers(len(VILLAGE_NAMES)))]
    return {"id": f"v{i}_{j}", "name": name, "x_m": round(cx, 2), "y_m": round(cy, 2), "radius_m": round(r, 1),
            "houses": len(houses)}


def villages_near(x: float, y: float, r_m: float) -> list[dict]:
    """Every village whose centre is within r_m of (x, y)."""
    out = []
    for i, j, cx, cy in _crossroads_near(x - r_m, y - r_m, x + r_m, y + r_m):
        if math.hypot(cx - x, cy - y) <= r_m:
            v = village(i, j)
            if v:
                out.append(v)
    return out


def _house_box(h: tuple) -> Box:
    x, y, w, d, wall, roof = h[:6]
    return Box(x - w / 2, x + w / 2, y - d / 2, y + d / 2, wall + roof)


@lru_cache(maxsize=1024)
def chunk(cx: int, cy: int) -> Chunk:
    """Chunk (cx, cy) covers x in [cx, cx+1) * CHUNK_M and y in [cy, cy+1) * CHUNK_M."""
    x0, y0 = cx * CHUNK_M, cy * CHUNK_M
    centres = (np.arange(CELLS) + 0.5) * CELL_M
    gx, gy = np.meshgrid(x0 + centres, y0 + centres)
    surface = surface_at(gx, gy)
    c = Chunk(cx, cy, surface)

    # houses: from the villages nearby, those whose centre is in this chunk
    for i, j, _, _ in _crossroads_near(x0, y0, x0 + CHUNK_M, y0 + CHUNK_M):
        for h in village_houses(i, j):
            if x0 <= h[0] < x0 + CHUNK_M and y0 <= h[1] < y0 + CHUNK_M:
                c.houses.append(h)
                c.boxes.append((_house_box(h), "a house"))
    # houses from neighbouring chunks can overlap our edge: keep trees clear of all of them
    nearby_houses = [h for i, j, _, _ in _crossroads_near(x0 - 20, y0 - 20, x0 + CHUNK_M + 20, y0 + CHUNK_M + 20)
                     for h in village_houses(i, j)]

    # trees: random candidates, kept on forest floor (all) and grass (a few)
    r = _rng(7, cx, cy)
    n = 170
    tx = x0 + r.random(n) * CHUNK_M
    ty = y0 + r.random(n) * CHUNK_M
    keep_p = r.random(n)
    height = 5.0 + 6.0 * r.random(n)
    crown = 1.3 + 0.9 * r.random(n)
    shade = r.random(n)
    surf = surface_at(tx, ty)
    ok = ((surf == FOREST) | ((surf == GRASS) & (keep_p < 0.035)))
    ok &= road_distance(tx, ty) > ROAD_HALF_WIDTH_M + 2.5
    ok &= _lake_value(tx, ty) > 8.0
    ok &= np.hypot(tx, ty) > HOME_CLEAR_M
    for lm in LANDMARKS:
        ok &= np.hypot(tx - lm.x_m, ty - lm.y_m) > lm.clear_m
    for h in nearby_houses:
        ok &= (np.abs(tx - h[0]) > h[2] / 2 + 3.0) | (np.abs(ty - h[1]) > h[3] / 2 + 3.0)
    for k in np.flatnonzero(ok):
        t = (float(tx[k]), float(ty[k]), float(height[k]), float(crown[k]), float(shade[k]))
        c.trees.append(t)
        half = 0.55 * t[3]  # the crown's middle (the drone brushes the edge of the leaves and gets away with it)
        c.boxes.append((Box(t[0] - half, t[0] + half, t[1] - half, t[1] + half, t[2]), "a tree"))

    for lm in LANDMARKS:
        if x0 <= lm.x_m < x0 + CHUNK_M and y0 <= lm.y_m < y0 + CHUNK_M:
            c.boxes.extend((b, lm.name) for b in lm.boxes)
            c.coins.append((f"star_{lm.id}", lm.x_m, lm.y_m, lm.height_m + STAR_ABOVE_M, STAR_VALUE))  # ⭐ on top

    # 🪙 coin trails: some chunks have a short line of coins floating a few metres up, clear of everything solid
    rc = _rng(13, cx, cy)
    if rc.random() < COIN_TRAIL_CHANCE and math.hypot(x0 + 32, y0 + 32) > 20:
        sx, sy = x0 + 10 + rc.random() * 44, y0 + 10 + rc.random() * 44
        ang = rc.random() * 2 * math.pi
        z = 2.5 + rc.random() * 3.0
        n = int(rc.integers(4, 8))
        for k in range(n):
            x, y = sx + math.cos(ang) * 2.5 * k, sy + math.sin(ang) * 2.5 * k
            zk = z + 1.2 * math.sin(k * 0.9)  # a gentle wave, like a game
            if any(b.distance_2d(x, y) < 1.5 and zk < b.height_m + 1.0 for b, _ in c.boxes):
                continue
            if _lake_value(np.array([x]), np.array([y]))[0] < 0:
                zk = max(zk, 3.0)  # over the lake: still collectable, but don't make them dive
            c.coins.append((f"c{cx}_{cy}_{k}", x, y, zk, 1))
    return c


def chunk_of(x: float, y: float) -> tuple[int, int]:
    return int(math.floor(x / CHUNK_M)), int(math.floor(y / CHUNK_M))


def chunks_around(x: float, y: float, radius: int) -> list[Chunk]:
    cx, cy = chunk_of(x, y)
    return [chunk(cx + i, cy + j) for j in range(-radius, radius + 1) for i in range(-radius, radius + 1)]


def boxes_near(x: float, y: float, r_m: float) -> list[tuple[Box, str]]:
    """Every obstacle that comes within r_m (horizontally) of (x, y). Landmark boxes can poke out of their chunk,
    so one extra ring of chunks is searched."""
    k = int(math.ceil(r_m / CHUNK_M)) + 1
    out = []
    for c in chunks_around(x, y, k):
        for b, what in c.boxes:
            if b.distance_2d(x, y) <= r_m:
                out.append((b, what))
    return out


class Collider:
    """Fast 'did the drone hit something?' for the live view: the obstacles of the 3 x 3 chunks around the drone as
    NumPy arrays, rebuilt only when the drone moves into another chunk."""

    def __init__(self) -> None:
        self._key: tuple[int, int] | None = None
        self._lo = self._hi = np.zeros((0, 3))
        self._what: list[str] = []
        self._coins: list[tuple[str, float, float, float, int]] = []

    def coins_near(self, x: float, y: float) -> list[tuple[str, float, float, float, int]]:
        """The coins of the 3 x 3 chunks around (x, y) (same cache as the obstacles)."""
        self.hit(x, y, 1e9)  # refresh the cache if the drone changed chunk (z far up: no obstacle hit)
        return self._coins

    def hit(self, x: float, y: float, z: float) -> str | None:
        key = chunk_of(x, y)
        if key != self._key:
            self._key = key
            near = boxes_near(x, y, CHUNK_M)
            self._lo = np.array([[b.x_min, b.y_min, 0.0] for b, _ in near]).reshape(-1, 3)
            self._hi = np.array([[b.x_max, b.y_max, b.height_m] for b, _ in near]).reshape(-1, 3)
            self._what = [w for _, w in near]
            self._coins = [cn for ch in chunks_around(x, y, 1) for cn in ch.coins]
        if not self._what:
            return None
        p = np.array([x, y, z])
        gap = np.maximum(np.maximum(self._lo[:, :2] - p[:2], 0.0), p[:2] - self._hi[:, :2])
        touching = (np.hypot(gap[:, 0], gap[:, 1]) < DRONE_RADIUS_M) & (z < self._hi[:, 2])
        idx = np.flatnonzero(touching)
        return self._what[idx[0]] if len(idx) else None


def info() -> dict:
    """What the frontend needs once: sizes, the surface names and the landmarks."""
    return {"seed": SEED, "chunk_m": CHUNK_M, "cell_m": CELL_M, "cells": CELLS, "range_m": RANGE_M,
            "surfaces": list(SURFACE_NAMES), "landmarks": [lm.to_dict() for lm in LANDMARKS]}
