"""✨ A drone light show: many drones with coloured lights draw pictures in the night sky.

Real show companies (Intel, Verge Aero, the open-source Skybrush) solve two problems, and so does this module:

1. WHO GOES WHERE? When the picture changes, every drone must pick a spot in the new picture. Choose the matching
   that makes the SUM OF SQUARED distances smallest (the Hungarian algorithm), then fly every drone in a straight
   line, all starting and finishing together: their paths never cross. (Turpin, Michael & Kumar, "CAPT", 2014: with
   synchronised straight lines, the squared-distance assignment keeps the drones at least as far apart as the
   start and end spots are; if two paths came too close, swapping their goals would make the sum smaller.)
   A greedy rule (each spot grabs the nearest free drone) is simpler, and its paths cross.

2. SMOOTH MOVES: every drone follows a minimum-jerk path (smooth start and stop) with its own little autopilot
   (a PD controller with limited acceleration), and the wind pushes it about, so it never follows perfectly.
   Two drones closer than COLLIDE_M = their propellers touch: both fall.

The show stands in a vertical "screen": a plane SHOW_DIST_M east of home, facing west (you watch from home, looking
east). A shape's u axis (right, as you see it) is south (-y in the world), v is up.
Show drones are simple point masses (50 full drone simulations at 500 Hz would be far too slow for the live view):
what matters here is the planning, and their own tracking error.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

SHOW_DIST_M = 45.0  # the screen is this far east of home
SCREEN_W_M = 36.0
SCREEN_H_M = 22.0
SCREEN_BOTTOM_M = 8.0
GROUND_SPACING_M = 2.0  # take-off grid
MIN_SPOT_GAP_M = 1.2  # spots in a picture are at least this far apart
COLLIDE_M = 0.4  # centre to centre: propellers touch
DRONE_A_MAX = 4.0  # m/s²
PEAK_SPEED_M_S = 3.0  # transitions are timed so the longest move peaks at this speed
MIN_JERK_PEAK = 1.875  # a minimum-jerk move's peak speed is 1.875 x its average speed
HOLD_S = 5.0
KP, KD = 6.0, 4.0  # each drone's own position controller (ω ≈ 2.4 rad/s, well damped)
WIND_SIGMA_M_S2 = 0.25  # gusts, as a random acceleration (smoothed)
MAX_DRONES = 50
METHODS = {"hungarian": "Smart: least total squared distance (no crossings)",
           "greedy": "Greedy: each spot takes the nearest free drone",
           "random": "Random: anyone goes anywhere"}
SHAPES = ("heart", "star", "smiley", "circle", "spiral", "drone")
COLOURS = {"heart": "#ff3b5c", "star": "#ffd23f", "circle": "#4cc9f0", "spiral": "#c77dff", "drone": "#06d6a0",
           "text": "#ffffff", "drawing": None, "smiley": None, "grid": "#8899aa"}


# ---- pictures: n spots in the screen (u right, v up, in metres; centred on the screen) ----

def _resample(poly: np.ndarray, n: int, closed: bool) -> np.ndarray:
    """n points evenly spaced along a polyline (by distance)."""
    pts = np.vstack([poly, poly[:1]]) if closed else poly
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = cum[-1]
    s = np.linspace(0, total, n, endpoint=not closed) if n > 1 else np.array([0.0])
    k = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1)
    t = (s - cum[k]) / np.where(seg[k] > 0, seg[k], 1)
    return pts[k] + (pts[k + 1] - pts[k]) * t[:, None]


def _curves(name: str) -> list[tuple[np.ndarray, bool]]:
    """The strokes of a picture in a -1..1 box: (points, closed)."""
    t = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    if name == "heart":
        x = 16 * np.sin(t) ** 3
        y = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
        return [(np.c_[x, y + 2.5] / 17.0, True)]
    if name == "circle":
        return [(np.c_[np.cos(t), np.sin(t)], True)]
    if name == "star":
        a = np.pi / 2 + np.arange(10) * np.pi / 5
        r = np.where(np.arange(10) % 2, 0.42, 1.0)
        return [(np.c_[r * np.cos(a), r * np.sin(a)], True)]
    if name == "spiral":
        s = np.linspace(0, 1, 400)
        a = 3.2 * 2 * np.pi * s
        return [(np.c_[s * np.cos(a), s * np.sin(a)], False)]
    if name == "smiley":
        m = np.linspace(np.pi * 1.15, np.pi * 1.85, 100)
        return [(np.c_[np.cos(t), np.sin(t)], True), (np.c_[0.55 * np.cos(m), 0.55 * np.sin(m) + 0.05], False),
                (np.c_[-0.35 + 0.1 * np.cos(t[::8]), 0.35 + 0.12 * np.sin(t[::8])], True),
                (np.c_[0.35 + 0.1 * np.cos(t[::8]), 0.35 + 0.12 * np.sin(t[::8])], True)]
    if name == "drone":  # a quadcopter from above: four rotors and the arms
        out = []
        for cx, cy in ((-0.6, 0.6), (0.6, 0.6), (-0.6, -0.6), (0.6, -0.6)):
            out.append((np.c_[cx + 0.35 * np.cos(t), cy + 0.35 * np.sin(t)], True))
        out.append((np.array([[-0.35, 0.35], [0.35, -0.35]]), False))
        out.append((np.array([[0.35, 0.35], [-0.35, -0.35]]), False))
        return out
    raise ValueError(f"Unknown shape '{name}'. Choose one of: {', '.join(SHAPES)}, text or a drawing.")


def _spread(strokes: list[tuple[np.ndarray, bool]], n: int) -> np.ndarray:
    """Share n spots between strokes by their length, then space them evenly along each."""
    lengths = np.array([np.hypot(*np.diff(np.vstack([p, p[:1]]) if c else p, axis=0).T).sum() for p, c in strokes])
    counts = np.maximum(1, np.round(n * lengths / lengths.sum()).astype(int))
    while counts.sum() > n:
        counts[np.argmax(counts)] -= 1
    while counts.sum() < n:
        counts[np.argmax(lengths / counts)] += 1
    return np.vstack([_resample(p, int(k), c) for (p, c), k in zip(strokes, counts)])


# A tiny 5 x 7 font (one string per row, '#' = lit) for words in the sky.
FONT = {
    "A": [".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"], "B": ["####.", "#...#", "#...#", "####.", "#...#", "#...#", "####."],
    "C": [".####", "#....", "#....", "#....", "#....", "#....", ".####"], "D": ["####.", "#...#", "#...#", "#...#", "#...#", "#...#", "####."],
    "E": ["#####", "#....", "#....", "####.", "#....", "#....", "#####"], "F": ["#####", "#....", "#....", "####.", "#....", "#....", "#...."],
    "G": [".####", "#....", "#....", "#..##", "#...#", "#...#", ".###."], "H": ["#...#", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"],
    "I": ["#####", "..#..", "..#..", "..#..", "..#..", "..#..", "#####"], "J": ["..###", "...#.", "...#.", "...#.", "...#.", "#..#.", ".##.."],
    "K": ["#...#", "#..#.", "#.#..", "##...", "#.#..", "#..#.", "#...#"], "L": ["#....", "#....", "#....", "#....", "#....", "#....", "#####"],
    "M": ["#...#", "##.##", "#.#.#", "#...#", "#...#", "#...#", "#...#"], "N": ["#...#", "##..#", "#.#.#", "#..##", "#...#", "#...#", "#...#"],
    "O": [".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."], "P": ["####.", "#...#", "#...#", "####.", "#....", "#....", "#...."],
    "Q": [".###.", "#...#", "#...#", "#...#", "#.#.#", "#..#.", ".##.#"], "R": ["####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"],
    "S": [".####", "#....", "#....", ".###.", "....#", "....#", "####."], "T": ["#####", "..#..", "..#..", "..#..", "..#..", "..#..", "..#.."],
    "U": ["#...#", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."], "V": ["#...#", "#...#", "#...#", "#...#", "#...#", ".#.#.", "..#.."],
    "W": ["#...#", "#...#", "#...#", "#.#.#", "#.#.#", "##.##", "#...#"], "X": ["#...#", "#...#", ".#.#.", "..#..", ".#.#.", "#...#", "#...#"],
    "Y": ["#...#", "#...#", ".#.#.", "..#..", "..#..", "..#..", "..#.."], "Z": ["#####", "....#", "...#.", "..#..", ".#...", "#....", "#####"],
    "0": [".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."], "1": ["..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."],
    "2": [".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"], "3": ["####.", "....#", "....#", ".###.", "....#", "....#", "####."],
    "4": ["...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."], "5": ["#####", "#....", "####.", "....#", "....#", "#...#", ".###."],
    "6": [".###.", "#....", "#....", "####.", "#...#", "#...#", ".###."], "7": ["#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."],
    "8": [".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."], "9": [".###.", "#...#", "#...#", ".####", "....#", "....#", ".###."],
    "!": ["..#..", "..#..", "..#..", "..#..", "..#..", ".....", "..#.."], "?": [".###.", "#...#", "....#", "...#.", "..#..", ".....", "..#.."],
    "♥": [".#.#.", "#####", "#####", "#####", ".###.", "..#..", "....."], " ": ["....."] * 7,
}
MAX_TEXT = 8


def _text_cells(text: str) -> np.ndarray:
    """Lit pixels of a word in the 5 x 7 font, as (column, row-from-the-top) cells."""
    cells = []
    for k, ch in enumerate(text):
        for r, row in enumerate(FONT[ch]):
            for c, on in enumerate(row):
                if on == "#":
                    cells.append((k * 6 + c, r))
    return np.array(cells, float)


def clean_text(text: str) -> str:
    t = "".join(ch for ch in str(text).upper().replace("<3", "♥") if ch in FONT).strip()[:MAX_TEXT]
    if not t:
        raise ValueError("Type a word: letters, numbers, ! ? or ♥ (8 at most).")
    return t


def _farthest(points: np.ndarray, n: int) -> np.ndarray:
    """Keep n points spread as evenly as possible (farthest-point sampling), in reading order."""
    keep = [int(np.argmin(points[:, 0] + points[:, 1] * 1e-3))]
    d = np.hypot(*(points - points[keep[0]]).T)
    for _ in range(n - 1):
        k = int(np.argmax(d))
        keep.append(k)
        d = np.minimum(d, np.hypot(*(points - points[k]).T))
    return points[sorted(keep)]


@dataclass
class Picture:
    name: str
    spots: np.ndarray  # (n, 3) world positions
    colours: list[str]  # per spot, "#rrggbb" ("#000000" = light off: a spare drone)
    lit: int


def _rainbow(k: int, n: int) -> str:
    h = k / max(n, 1)
    r, g, b = (int(255 * (0.5 + 0.5 * math.cos(2 * math.pi * (h - o)))) for o in (0.0, 1 / 3, 2 / 3))
    return f"#{r:02x}{g:02x}{b:02x}"


def to_world(uv: np.ndarray) -> np.ndarray:
    """Screen (u right as you watch, v up; metres from the screen's centre) -> world ENU."""
    return np.c_[np.full(len(uv), SHOW_DIST_M), -uv[:, 0], SCREEN_BOTTOM_M + SCREEN_H_M / 2 + uv[:, 1]]


def picture(kind: str, n: int, text: str = "", drawing: list | None = None) -> Picture:
    """n spots (and their colours) for a shape, a word, or a drawing (strokes of [u, v] in 0..1, v up)."""
    half = np.array([SCREEN_W_M, SCREEN_H_M]) / 2
    if kind == "text":
        word = clean_text(text)
        cells = _text_cells(word)
        cols, rows = cells[:, 0].max() + 1, 7
        size = min(SCREEN_W_M / cols, SCREEN_H_M / rows, 3.0)
        uv = np.c_[(cells[:, 0] - (cols - 1) / 2) * size, ((rows - 1) / 2 - cells[:, 1]) * size]
        if len(uv) > n:
            uv = _farthest(uv, n)
        lit = len(uv)
        colours = [COLOURS["text"]] * lit
        name = f"“{word}”"
    elif kind == "drawing":
        strokes = []
        for st in drawing or []:
            p = np.asarray(st, float).reshape(-1, 2)
            if len(p) >= 2 and np.all(np.isfinite(p)):
                strokes.append(((np.clip(p, 0, 1) - 0.5) * 2, False))
        if not strokes:
            raise ValueError("Draw something first.")
        uv = _spread(strokes, n) * half * 0.95
        lit = len(uv)
        colours = [_rainbow(k, lit) for k in range(lit)]
        name = "your drawing"
    else:
        uv = _spread(_curves(kind), n) * min(half) * 0.95 * np.array([1.0, 1.0])
        lit = len(uv)
        if kind == "smiley":
            colours = ["#ffd23f"] * lit
        else:
            colours = [COLOURS[kind]] * lit
        name = kind
    uv = _keep_apart(uv)
    spots = to_world(uv)
    if lit < n:  # spare drones wait with their lights off on a line under the picture
        spare = np.linspace(-half[0] * 0.9, half[0] * 0.9, n - lit)
        spots = np.vstack([spots, to_world(np.c_[spare, np.full(n - lit, -half[1] - 2.0)])])
        colours = colours + ["#000000"] * (n - lit)
    return Picture(name, spots, colours, lit)


def _keep_apart(uv: np.ndarray, gap: float = MIN_SPOT_GAP_M) -> np.ndarray:
    """Nudge spots that are too close apart (a few gentle pushes)."""
    uv = uv.copy()
    jitter = np.random.default_rng(len(uv))
    for _ in range(30):
        d = uv[:, None, :] - uv[None, :, :]
        dist = np.hypot(d[..., 0], d[..., 1]) + np.eye(len(uv)) * 1e9
        same = dist < 1e-6  # two spots exactly on top of each other (strokes crossing): nudge one a little
        if same.any():
            uv[np.unique(np.argwhere(same)[:, 0])] += jitter.normal(0, 0.05, (len(np.unique(np.argwhere(same)[:, 0])), 2))
            continue
        close = dist < gap
        if not close.any():
            break
        push = (d / dist[..., None] * ((gap - dist) * close)[..., None]).sum(axis=1) * 0.5
        uv += push
    return uv


def ground_grid(n: int) -> np.ndarray:
    """Take-off spots: a grid on the ground under the screen."""
    cols = int(math.ceil(math.sqrt(n * 2)))
    k = np.arange(n)
    x = SHOW_DIST_M - 4.0 + (k // cols) * GROUND_SPACING_M
    y = ((k % cols) - (cols - 1) / 2) * GROUND_SPACING_M
    return np.c_[x, y, np.zeros(n)]


# ---- who goes where ----

def hungarian(cost: np.ndarray) -> np.ndarray:
    """For a square cost matrix: assignment[i] = the column for row i, with the smallest total cost.
    The Kuhn-Munkres (Hungarian) algorithm with potentials, O(n³): plenty fast for 50 drones."""
    n = cost.shape[0]
    INF = float("inf")
    u, v = np.zeros(n + 1), np.zeros(n + 1)
    p = np.zeros(n + 1, dtype=int)  # p[j] = row matched to column j (1-based; 0 = none)
    way = np.zeros(n + 1, dtype=int)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n + 1, INF)
        used = np.zeros(n + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            cur = cost[i0 - 1] - u[i0] - v[1:]
            free = ~used[1:]
            better = free & (cur < minv[1:])
            minv[1:][better] = cur[better]
            way[1:][better] = j0
            cand = np.where(free, minv[1:], INF)
            j1 = int(np.argmin(cand)) + 1
            delta = cand[j1 - 1]
            u[p[used]] += delta
            v[used] -= delta
            minv[1:][free] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
    out = np.zeros(n, dtype=int)
    out[p[1:] - 1] = np.arange(n)
    return out


def assign(start: np.ndarray, goal: np.ndarray, method: str, rng: np.random.Generator) -> np.ndarray:
    """goal index for each drone."""
    d2 = ((start[:, None, :] - goal[None, :, :]) ** 2).sum(axis=-1)
    n = len(start)
    if method == "hungarian":
        return hungarian(d2)
    if method == "greedy":  # each spot, in order, takes the nearest drone still free
        out = np.full(n, -1)
        free = np.ones(n, dtype=bool)
        for j in range(n):
            i = int(np.argmin(np.where(free, d2[:, j], np.inf)))
            out[i] = j
            free[i] = False
        return out
    if method == "random":
        return rng.permutation(n)
    raise ValueError(f"Unknown method '{method}'. Choose one of: {', '.join(METHODS)}.")


def min_jerk(tau: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Position, speed and acceleration factors of a minimum-jerk move at tau = t / T (0..1)."""
    t = np.clip(tau, 0.0, 1.0)
    s = 10 * t**3 - 15 * t**4 + 6 * t**5
    ds = 30 * t**2 - 60 * t**3 + 30 * t**4
    dds = 60 * t - 180 * t**2 + 120 * t**3
    return s, ds, dds


@dataclass
class Move:
    start: np.ndarray
    goal: np.ndarray
    colours_from: list[str]
    colours_to: list[str]
    duration_s: float
    hold_s: float
    name: str
    closest_planned_m: float  # closest two drones come, if they followed the plan exactly

    def reference(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        T = self.duration_s
        s, ds, dds = min_jerk(np.array(t / T))
        d = self.goal - self.start
        return self.start + d * s, d * ds / T, d * dds / T**2


def plan_move(start: np.ndarray, pic: Picture, colours_from: list[str], method: str, rng, hold_s: float = HOLD_S) -> Move:
    a = assign(start, pic.spots, method, rng)
    goal = pic.spots[a]
    colours = [pic.colours[j] for j in a]
    longest = float(np.max(np.linalg.norm(goal - start, axis=1)))
    T = max(4.0, MIN_JERK_PEAK * longest / PEAK_SPEED_M_S)  # all drones take the same time: synchronised
    m = Move(start.copy(), goal, colours_from, colours, T, hold_s, pic.name, 0.0)
    m.closest_planned_m = closest_approach(m)
    return m


def closest_approach(m: Move, samples: int = 80) -> float:
    best = np.inf
    for t in np.linspace(0, m.duration_s, samples):
        p, _, _ = m.reference(t)
        d = np.linalg.norm(p[:, None, :] - p[None, :, :], axis=-1) + np.eye(len(p)) * 1e9
        best = min(best, float(d.min()))
    return best


@dataclass
class Show:
    """A whole show: take off, a list of pictures, land. step(dt) flies the drones (50 Hz is plenty)."""

    n: int
    program: list[Picture]
    method: str = "hungarian"
    seed: int = 0
    wind_scale: float = 1.0  # gustiness (1 = a light breeze)
    moves: list[Move] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not 2 <= self.n <= MAX_DRONES:
            raise ValueError(f"Between 2 and {MAX_DRONES} drones.")
        self.rng = np.random.default_rng([self.seed, 2718])
        self.home = ground_grid(self.n)
        self.p = self.home.copy()
        self.v = np.zeros_like(self.p)
        self.gust = np.zeros_like(self.p)
        self.crashed = np.zeros(self.n, dtype=bool)
        self.collisions: list[dict] = []
        self.t = 0.0
        self.k = 0  # current move
        self.min_sep_m = np.inf  # closest two flying drones have really been
        lift = Picture("take-off", self.home + np.array([0.0, 0.0, 6.0]), ["#8899aa"] * self.n, self.n)
        land = Picture("landing", self.home, ["#000000"] * self.n, self.n)
        pos, cols = self.home, ["#000000"] * self.n
        for pic in [lift, *self.program, land]:
            # take-off and landing go straight up/down in grid order (no reassignment needed)
            method = "keep" if pic.name in ("take-off", "landing") else self.method
            if method == "keep":
                a = np.arange(self.n)
                order = assign(pos, pic.spots, "hungarian", self.rng) if pic.name == "landing" else a
                goal, colours = pic.spots[order], [pic.colours[j] for j in order]
                longest = float(np.max(np.linalg.norm(goal - pos, axis=1)))
                mv = Move(pos.copy(), goal, cols, colours, max(4.0, MIN_JERK_PEAK * longest / PEAK_SPEED_M_S),
                          1.0 if pic.name != "landing" else 0.0, pic.name, 0.0)
                mv.closest_planned_m = closest_approach(mv)
            else:
                mv = plan_move(pos, pic, cols, method, self.rng)
            self.moves.append(mv)
            pos, cols = mv.goal, mv.colours_to
        self.total_s = sum(m.duration_s + m.hold_s for m in self.moves)

    @property
    def done(self) -> bool:
        return self.k >= len(self.moves)

    def _reference(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, Move]:
        m = self.moves[min(self.k, len(self.moves) - 1)]
        local = self.t
        for mv in self.moves[: self.k]:
            local -= mv.duration_s + mv.hold_s
        p, v, a = m.reference(local)
        return p, v, a, local / m.duration_s, m

    def step(self, dt: float) -> list[str]:
        """Fly every drone toward its reference for dt seconds. Returns news (a new picture, a collision...)."""
        news: list[str] = []
        if self.done:
            return news
        before = self.k
        self.t += dt
        elapsed = sum(mv.duration_s + mv.hold_s for mv in self.moves[: self.k + 1])
        if self.t >= elapsed:
            self.k += 1
            if self.done:
                return ["✨ Show over: everyone has landed."]
        p_ref, v_ref, a_ref, _, m = self._reference()
        if self.k != before or self.t <= dt:
            news.append(f"✨ Now: {m.name}")
        # each drone's own autopilot: PD on the reference + the reference's acceleration, limited
        a = a_ref + KP * (p_ref - self.p) + KD * (v_ref - self.v)
        norm = np.linalg.norm(a, axis=1, keepdims=True)
        a = np.where(norm > DRONE_A_MAX, a * DRONE_A_MAX / np.maximum(norm, 1e-9), a)
        # wind: a gentle random push, smoothed (gusts), stronger higher up
        keep = math.exp(-dt / 2.0)
        self.gust = keep * self.gust + self.wind_scale * WIND_SIGMA_M_S2 * math.sqrt(1 - keep * keep) * self.rng.standard_normal(self.gust.shape)
        self.gust[:, 2] *= 0.3
        a = a + self.gust * (self.p[:, 2:3] > 0.5)
        a[self.crashed] = np.array([0.0, 0.0, -9.81])
        self.v += a * dt
        self.p += self.v * dt
        ground = self.p[:, 2] < 0
        self.p[ground, 2] = 0.0
        self.v[ground] = 0.0
        # collisions: flying drones closer than COLLIDE_M
        flying = ~self.crashed & (self.p[:, 2] > 0.3)
        if flying.sum() >= 2:
            idx = np.flatnonzero(flying)
            q = self.p[idx]
            d = np.linalg.norm(q[:, None, :] - q[None, :, :], axis=-1) + np.eye(len(q)) * 1e9
            self.min_sep_m = min(self.min_sep_m, float(d.min()))
            hit = np.argwhere(np.triu(d < COLLIDE_M))
            for i, j in hit:
                a_, b_ = idx[i], idx[j]
                if self.crashed[a_] or self.crashed[b_]:
                    continue
                self.crashed[[a_, b_]] = True
                self.v[[a_, b_], :2] *= 0.2
                self.collisions.append({"t_s": round(self.t, 2), "drones": [int(a_), int(b_)], "during": m.name,
                                        "at": [round(float(v), 2) for v in self.p[a_]]})
                news.append(f"💥 Drones {a_ + 1} and {b_ + 1} collided during '{m.name}'! Both fall.")
        return news

    def colours_now(self) -> list[str]:
        """Each drone's light: fading from the old picture's colour to the new one during a move."""
        if self.done:
            return ["#000000"] * self.n
        _, _, _, tau, m = self._reference()
        f = float(min_jerk(np.array(tau))[0])
        out = []
        for c0, c1, dead in zip(m.colours_from, m.colours_to, self.crashed):
            if dead:
                out.append("#ff0000")
                continue
            a, b = _rgb(c0), _rgb(c1)
            out.append("#%02x%02x%02x" % tuple(int(round(x * (1 - f) + y * f)) for x, y in zip(a, b)))
        return out

    def snapshot(self) -> dict:
        m = self.moves[min(self.k, len(self.moves) - 1)]
        return {"n": self.n, "method": self.method, "t_s": round(self.t, 1), "total_s": round(self.total_s, 1),
                "scene": m.name, "scene_index": min(self.k, len(self.moves) - 1), "scenes": [mv.name for mv in self.moves],
                "done": self.done, "pos": [[round(float(v), 2) for v in q] for q in self.p], "colours": self.colours_now(),
                "crashed": [int(i) for i in np.flatnonzero(self.crashed)], "collisions": len(self.collisions),
                "min_sep_m": None if not np.isfinite(self.min_sep_m) else round(self.min_sep_m, 2),
                "planned_min_m": round(m.closest_planned_m, 2),
                "paths": _paths(m) if not self.done else None}


def _paths(m: Move) -> list[list[float]]:
    """Start and end of every drone's straight move (to draw the plan)."""
    return [[round(float(a[0]), 2), round(float(a[1]), 2), round(float(a[2]), 2),
             round(float(b[0]), 2), round(float(b[1]), 2), round(float(b[2]), 2)] for a, b in zip(m.start, m.goal)]


def _rgb(h: str) -> tuple[int, int, int]:
    return int(h[1:3], 16), int(h[3:5], 16), int(h[5:7], 16)


def build_program(items: list[dict], n: int) -> list[Picture]:
    """[{kind: heart|star|...|text|drawing, text?, drawing?}, ...] -> pictures (1 to 6 of them)."""
    if not 1 <= len(items) <= 6:
        raise ValueError("A show has 1 to 6 pictures.")
    pics = []
    for it in items:
        kind = str(it.get("kind", ""))
        if kind not in (*SHAPES, "text", "drawing"):
            raise ValueError(f"Unknown picture '{kind}'.")
        pics.append(picture(kind, n, str(it.get("text", "")), it.get("drawing")))
    return pics
