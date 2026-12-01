"""Experiment 18: Who goes where? A light show changes picture: every drone must pick a spot in the new one. The
smart (Hungarian, least total squared distance) assignment against greedy and random ones: paths drawn, the
closest any two drones come, and the collisions."""

from __future__ import annotations

import base64
import math

import numpy as np

from backend.sim.runner import RunResult
from backend.swarm import show as S

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

CHANGES = {
    "heart_star": ("❤️ heart → ⭐ star", {"kind": "heart"}, {"kind": "star"}),
    "word_smiley": ("“HELLO” → 😀 smiley", {"kind": "text", "text": "HELLO"}, {"kind": "smiley"}),
    "spiral_drone": ("🌀 spiral → 🚁 drone", {"kind": "spiral"}, {"kind": "drone"}),
    "circle_heart": ("⭕ circle → ❤️ heart", {"kind": "circle"}, {"kind": "heart"}),
}
IMG_W, IMG_H = 360, 230


def _fly(n: int, change: str, method: str, wind: float, seed: int) -> tuple[S.Show, list[float], list[float], list[int]]:
    _, a, b = CHANGES[change]
    sh = S.Show(n, S.build_program([a, b], n), method, seed=seed, wind_scale=wind)
    t_s, sep, hits = [], [], []
    while not sh.done:
        sh.step(0.02)
        if round(sh.t / 0.02) % 5 == 0:  # 10 Hz is plenty for the plots
            p = sh.p[~sh.crashed & (sh.p[:, 2] > 0.3)]
            if len(p) >= 2:
                d = np.linalg.norm(p[:, None] - p[None], axis=-1) + np.eye(len(p)) * 1e9
                sep.append(round(float(d.min()), 3))
            else:
                sep.append(None)
            t_s.append(round(sh.t, 2))
            hits.append(len(sh.collisions))
    return sh, t_s, sep, hits


def _paths_image(m: S.Move, caption: str) -> dict:
    """Every drone's straight move as a line on the screen (u right, v up), a colour per drone; red rings where two
    planned paths pass closer than the propellers allow."""
    img = np.full((IMG_H, IMG_W, 3), 12, dtype=np.uint8)
    half_w, half_h = S.SCREEN_W_M / 2 + 4, S.SCREEN_H_M / 2 + 4
    centre_z = S.SCREEN_BOTTOM_M + S.SCREEN_H_M / 2

    def px(p: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        u, v = -p[..., 1], p[..., 2] - centre_z
        x = ((u + half_w) / (2 * half_w) * (IMG_W - 1)).round().astype(int)
        y = ((half_h - v) / (2 * half_h) * (IMG_H - 1)).round().astype(int)
        return np.clip(x, 0, IMG_W - 1), np.clip(y, 0, IMG_H - 1)

    n = len(m.start)
    s = np.linspace(0, 1, 300)[:, None]
    for i in range(n):
        h = i / max(n, 1)
        col = [int(255 * (0.55 + 0.45 * math.cos(2 * math.pi * (h - o)))) for o in (0.0, 1 / 3, 2 / 3)]
        x, y = px(m.start[i] + (m.goal[i] - m.start[i]) * s)
        img[y, x] = col
        gx, gy = px(m.goal[i][None])
        img[max(gy[0] - 1, 0):gy[0] + 2, max(gx[0] - 1, 0):gx[0] + 2] = 255
    # where the plan brings two drones too close: a red ring
    for t in np.linspace(0, m.duration_s, 60):
        p, _, _ = m.reference(t)
        d = np.linalg.norm(p[:, None] - p[None], axis=-1) + np.eye(n) * 1e9
        for i, j in np.argwhere(np.triu(d < S.COLLIDE_M)):
            cx, cy = px(((p[i] + p[j]) / 2)[None])
            for a in np.linspace(0, 2 * np.pi, 40):
                xx, yy = int(cx[0] + 5 * math.cos(a)), int(cy[0] + 5 * math.sin(a))
                if 0 <= xx < IMG_W and 0 <= yy < IMG_H:
                    img[yy, xx] = (255, 40, 60)
    return {"w": IMG_W, "h": IMG_H, "colormap": "rgb", "caption": caption,
            "image": base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii")}


def _move_stats(m: S.Move) -> dict:
    d = np.linalg.norm(m.goal - m.start, axis=1)
    return {"total_m": round(float(d.sum()), 1), "longest_m": round(float(d.max()), 1),
            "sum_sq": round(float((d**2).sum()), 1), "time_s": round(m.duration_s, 1), "planned_min_m": round(m.closest_planned_m, 2)}


def run(params: dict, seed: int) -> RunResult:
    n, change, method, wind = int(params["n"]), params["change"], params["method"], float(params["wind"])
    sh, t_s, sep, hits = _fly(n, change, method, wind, seed)
    base, bt, bsep, _ = _fly(n, change, "hungarian", wind, seed) if method != "hungarian" else (sh, t_s, sep, hits)
    k = 2  # moves: take-off, picture A, picture B, landing -> the change is move 2
    st, bst = _move_stats(sh.moves[k]), _move_stats(base.moves[k])
    L = len(t_s)
    telemetry = {"t_s": t_s, "min_sep_m": sep, "collisions": hits,
                 "base_min_sep_m": (bsep + [None] * L)[:L], "touch_m": [S.COLLIDE_M] * L}
    seps = [v for v in sep if v is not None]
    metrics = {"n": n, "collisions": len(sh.collisions), "min_sep_m": round(min(seps), 2) if seps else None,
               "base_collisions": len(base.collisions), "base_min_sep_m": round(min(v for v in bsep if v is not None), 2),
               **{f"change_{k_}": v for k_, v in st.items()}, **{f"base_change_{k_}": v for k_, v in bst.items()},
               "show_s": round(sh.total_s, 1)}
    r = RunResult(run_type="swarm_assignment", config={}, env={}, seed=seed,
                  scenario={"n": n, "change": CHANGES[change][0], "method": method, "wind": wind,
                            "collisions": sh.collisions[:20]},
                  telemetry=telemetry, metrics=metrics)
    r.summary = summarise(params, metrics)
    r.try_next = suggestions(params, metrics)
    names = {k_: v.split(":")[0] for k_, v in S.METHODS.items()}
    frames = [_paths_image(sh.moves[k], f"{names[method]}: {st['planned_min_m']:.2f} m closest planned · "
                                        f"{st['total_m']:.0f} m flown in all")]
    if method != "hungarian":
        frames.append(_paths_image(base.moves[k], f"Smart: {bst['planned_min_m']:.2f} m closest planned · "
                                                  f"{bst['total_m']:.0f} m flown in all"))
    r.plots = plots_to_dicts(
        Plot("paths", f"The change {CHANGES[change][0]}: every drone's straight path", "",
             "As you'd see it from the audience. One colour per drone; white dots = the new picture's spots. Red rings: "
             "the plan itself brings two drones close enough for their propellers to touch.",
             (), kind="images", extra={"frames": frames}),
        Plot("sep", "How close did the two closest drones come?", "distance (m)",
             "At every moment, the gap between the two closest flying drones. Under the dashed line their propellers "
             "touch: a collision, and both fall. The smart assignment never goes below the spacing of the pictures.",
             (Series("min_sep_m", names[method]), Series("base_min_sep_m", "smart" if method != "hungarian" else "–"),
              Series("touch_m", "propellers touch", style="dashed"))),
        Plot("hits", "Collisions so far", "collisions", "Each collision takes two drones out of the show.",
             (Series("collisions", "collisions"),)),
    )
    return r


def summarise(p: dict, m: dict) -> list[str]:
    method = p["method"]
    lines = [f"{m['n']} drones, {CHANGES[p['change']][0]}."]
    if method == "hungarian":
        lines.append(f"Smart assignment: the closest two drones came was {m['min_sep_m']:.2f} m, with "
                     f"{m['collisions']} collisions. Choosing the matching with the smallest SUM OF SQUARED distances, "
                     "and flying everyone in straight lines that start and stop together, means no two paths cross: if "
                     "two did, swapping their spots would make the sum smaller.")
    else:
        lines.append(f"{method.capitalize()} assignment: {m['collisions']} collision{'s' if m['collisions'] != 1 else ''}, "
                     f"closest {m['min_sep_m']:.2f} m. The smart one in the same wind: {m['base_collisions']} collisions, "
                     f"closest {m['base_min_sep_m']:.2f} m.")
        lines.append(f"The change itself: {m['change_total_m']:.0f} m flown in all, the longest move "
                     f"{m['change_longest_m']:.0f} m ({m['change_time_s']:.0f} s), against {m['base_change_total_m']:.0f} m "
                     f"and {m['base_change_longest_m']:.0f} m for the smart plan."
                     + (" Greedy looks sensible spot by spot, but the last spots get whoever is left, from far away, "
                        "right through the others." if method == "greedy" else ""))
    lines.append("Real shows also check the plan in a simulator before flying, and keep the spots well apart: here "
                 f"at least {S.MIN_SPOT_GAP_M:g} m, against propellers touching at {S.COLLIDE_M:g} m.")
    return lines


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["method"] != "greedy":
        out.append(try_next("Greedy: each spot grabs the nearest drone.", method="greedy"))
    if p["method"] != "hungarian":
        out.append(try_next("Smart (Hungarian) assignment.", method="hungarian"))
    if int(p["n"]) < 45:
        out.append(try_next("50 drones: more crowded.", n=50))
    if float(p["wind"]) < 3:
        out.append(try_next("Gusty wind (3x): the drones wobble off their paths.", wind=3.0))
    other = next(k for k in CHANGES if k != p["change"])
    out.append(try_next(f"Another change: {CHANGES[other][0]}.", change=other))
    return out[:4]


EXPERIMENT = Experiment(
    id="swarm_assignment",
    number=18,
    title="Light show: who goes where?",
    objective="Change the picture of a drone light show without two drones ever colliding.",
    concept=(
        "Every drone needs a spot in the new picture: that's an assignment problem.",
        "Least total SQUARED distance + straight, synchronised moves = paths that never cross (CAPT).",
        "Greedy choices look fine one at a time but end badly: the last ones fly through everyone.",
    ),
    params=(
        Param("n", "Drones", "", 30.0, "How many drones in the show.", 6.0, 50.0, 1.0),
        Param("change", "Picture change", "", "heart_star", "From which picture to which.",
              options=tuple((k, v[0]) for k, v in CHANGES.items())),
        Param("method", "Assignment", "", "greedy", "How each drone picks its spot.",
              options=tuple((k, v) for k, v in S.METHODS.items())),
        Param("wind", "Wind", "×", 1.0, "Gustiness (1 = a light breeze).", 0.0, 4.0, 0.5),
    ),
    key_metrics=(
        Metric("collisions", "Collisions", "", 0),
        Metric("min_sep_m", "Closest two drones", "m", 2),
        Metric("base_collisions", "Smart: collisions", "", 0),
        Metric("change_total_m", "Distance flown (the change)", "m", 0),
    ),
    learn_slug="37-light-show",
    runner=run,
)
