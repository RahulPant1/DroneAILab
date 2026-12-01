"""Experiment 17: Loop closure. No GPS: optical flow keeps track of the movement, and slowly drifts. Fly a loop in the
open world; when the drone recognises a place it has seen before, it corrects itself and the path it remembers.
The same flight is flown twice: with and without recognising places."""

from __future__ import annotations

import base64

import numpy as np

from backend.autonomy import openworld as W
from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.environment import EnvConfig
from backend.sim.physics import State
from backend.sim.runner import RunResult, run_headless
from backend.sim.sensors import SensorConfig
from backend.vision import places as P
from backend.vision.flow import FlowNav
from backend.vision.render import to_uint8

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

WIND = EnvConfig(wind_speed_m_s=2.0, wind_direction_deg=30.0, gust_std_m_s=0.5)
LOOPS = {"small": (60.0, 40.0), "big": (100.0, 60.0)}  # east x north, starting at home (the pad)
START_HOLD_S = 3.0
END_HOLD_S = 5.0


CORNER_R_M = 8.0  # corners are flown as arcs...
ACCEL_M_S2 = 1.5  # ...and the speed ramps up and down: a sudden lurch makes the tilt estimate (and so the flow) wrong


def _route(loop: str, laps: int) -> np.ndarray:
    """The rectangle (laps times), starting and ending at home, with rounded corners, as a dense list of points."""
    w, h = LOOPS[loop]
    r = CORNER_R_M
    out: list[tuple[float, float]] = [(0.0, 0.0)]
    corners = [((w, 0.0), 0.0), ((w, h), 90.0), ((0.0, h), 180.0), ((0.0, 0.0), 270.0)]  # corner, heading into it
    for lap in range(laps):
        for k, ((cx, cy), head) in enumerate(corners):
            last = lap == laps - 1 and k == 3
            a = np.radians(head)
            fx, fy = np.cos(a), np.sin(a)  # direction of travel into the corner
            if last:
                out.append((cx, cy))
                break
            lx, ly = -fy, fx  # turning left (anticlockwise loop): the arc's centre is to the left
            ox, oy = cx - fx * r + lx * r, cy - fy * r + ly * r  # arc centre
            for t in np.linspace(0, np.pi / 2, 7):
                ang = a - np.pi / 2 + t  # from "right of centre" round to the new direction
                out.append((ox + r * np.cos(ang), oy + r * np.sin(ang)))
    return np.array(out)


def _reference(pts: np.ndarray, speed: float):
    """Position and velocity along the route at time t: speed ramps up at the start and down at the end."""
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    ramp_s = speed / ACCEL_M_S2
    cruise_s = max(0.0, (total - speed * ramp_s) / speed)

    def s_of(t: float) -> tuple[float, float]:  # distance along and speed (trapezoid)
        t = t - START_HOLD_S
        if t <= 0:
            return 0.0, 0.0
        if t < ramp_s:
            return 0.5 * ACCEL_M_S2 * t * t, ACCEL_M_S2 * t
        d0 = 0.5 * speed * ramp_s
        if t < ramp_s + cruise_s:
            return d0 + speed * (t - ramp_s), speed
        u = min(t - ramp_s - cruise_s, ramp_s)
        return min(total, d0 + speed * cruise_s + speed * u - 0.5 * ACCEL_M_S2 * u * u), max(0.0, speed - ACCEL_M_S2 * u)

    def at(t: float) -> tuple[np.ndarray, np.ndarray]:
        s, v = s_of(t)
        k = min(int(np.searchsorted(cum, s, side="right")) - 1, len(seg) - 1)
        p = pts[k] + (s - cum[k]) / seg[k] * (pts[k + 1] - pts[k])
        return p, (pts[k + 1] - pts[k]) / seg[k] * v

    return at, START_HOLD_S + 2 * ramp_s + cruise_s + END_HOLD_S, total


def _fly(params: dict, seed: int, closing: bool) -> tuple[RunResult, P.LoopCloser]:
    h, speed = float(params["height_m"]), float(params["speed_m_s"])
    ref, duration, _ = _reference(_route(params["loop"], int(params["laps"])), speed)
    boxes = lambda x, y, r: [b for b, _ in W.boxes_near(x, y, r)]  # noqa: E731
    nav = FlowNav("flow", "openworld", seed=seed, boxes_fn=boxes)
    lc = P.LoopCloser("openworld", seed, boxes, enabled=closing)
    seen = [0]  # closures already reported in the telemetry

    def before(sim) -> None:
        sim.sensors.gps_ok = False  # no GPS at all
        nav.before_step(sim)
        if sim.step_count % 25 == 0:
            lc.step(sim)

    def extra(sim) -> dict:
        """The size of a correction, at the moment one happened (NaN = none since the last sample)."""
        n = len(lc.closures)
        fix = max((c.fix_m for c in lc.closures[seen[0]:]), default=float("nan"))
        seen[0] = n
        return {"fix_m": fix}

    def setpoint(t: float) -> Setpoint:
        p, v = ref(t)
        return Setpoint(armed=True, alt_m=h, position_control=True, x_m=float(p[0]), y_m=float(p[1]),
                        vel_ff_m_s=(float(v[0]), float(v[1]), 0.0))  # above 3 m/s the controller needs the speed told

    cfg = get_preset("basic")
    r = run_headless(cfg, setpoint, duration, seed, initial_state=State.hovering(cfg, h), run_type="loop_closure",
                     env=WIND, sensors=SensorConfig(enabled=True, estimator="ekf"), before_step=before,
                     extra_channels=extra)
    T = r.telemetry
    T["fix_m"] = [None if v != v else round(v, 3) for v in T["fix_m"]]  # NaN -> gap
    T["est_err_m"] = [round(float(v), 4) for v in
                      np.hypot(np.subtract(T["x_est_m"], T["x_m"]), np.subtract(T["y_est_m"], T["y_m"]))]
    return r, lc


def _tile_frame(tile: np.ndarray, caption: str) -> dict:
    big = np.kron(to_uint8(tile), np.ones((3, 3), dtype=np.uint8))
    rgb = np.repeat(big[:, :, None], 3, axis=2)
    return {"w": int(rgb.shape[1]), "h": int(rgb.shape[0]), "colormap": "rgb", "caption": caption,
            "image": base64.b64encode(np.ascontiguousarray(rgb).tobytes()).decode("ascii")}


def run(params: dict, seed: int) -> RunResult:
    r, lc = _fly(params, seed, True)
    b, _ = _fly(params, seed, False)
    n = len(r.telemetry["t_s"])
    for src, dst in (("est_err_m", "base_err_m"), ("x_est_m", "base_x_est_m"), ("y_est_m", "base_y_est_m")):
        vals = b.telemetry[src][:n]
        r.telemetry[dst] = vals + [None] * (n - len(vals))
    T = r.telemetry
    t = np.asarray(T["t_s"])
    err, base = np.asarray(T["est_err_m"]), np.array([np.nan if v is None else v for v in T["base_err_m"]])
    lap_s = float(LOOPS[params["loop"]][0] * 2 + LOOPS[params["loop"]][1] * 2) / float(params["speed_m_s"])
    later = t >= START_HOLD_S + lap_s + 3.0  # after the first time back home
    first = lc.closures[0] if lc.closures else None
    big_fixes = [c for c in lc.closures if c.fix_m >= 0.2]
    r.metrics.update({
        "err_final_m": round(float(err[-1]), 2), "base_err_final_m": round(float(base[~np.isnan(base)][-1]), 2),
        "err_max_m": round(float(err.max()), 2), "base_err_max_m": round(float(np.nanmax(base)), 2),
        "err_later_max_m": round(float(err[later].max()), 2) if later.any() else None,
        "base_err_later_max_m": round(float(np.nanmax(base[later])), 2) if later.any() else None,
        "closures": len(lc.closures), "big_fixes": len(big_fixes), "rejected": lc.rejected, "attempts": lc.attempts,
        "places": len(lc.places), "first_fix_m": first.fix_m if first else None,
        "first_closure_s": round(first.t_s, 1) if first else None, "first_ago_m": first.ago_m if first else None,
        "flown_m": round(float(np.sum(np.hypot(np.diff(T["x_m"]), np.diff(T["y_m"])))), 1),
    })
    r.scenario = {**params, "wind": WIND.to_dict(), **r.scenario}
    r.summary = summarise(params, r.metrics)
    r.try_next = suggestions(params, r.metrics)
    plots = [
        Plot("map", "Top-down: the real flight and what the drone believed", "north y (m)",
             "Solid = where it really flew. Yellow dashed = where it thought it was, WITH loop closure: watch it snap "
             "back when it gets home. Red dashed = the same flight without loop closure: the error just stays. Orange "
             "dots = where it recognised a place.",
             (Series("x_m", "real flight"), Series("y_m", "real flight")), kind="map",
             extra={"obstacles": [], "waypoints": [[0.0, 0.0]], "safety_zone_m": 0.0,
                    "planned_route": _route(params["loop"], 1).tolist(),
                    "estimate": [T["x_est_m"][::5], T["y_est_m"][::5]], "estimate_label": "it thought (with loop closure)",
                    "estimate_alt": [T["base_x_est_m"][::5], T["base_y_est_m"][::5]],
                    "estimate_alt_label": "it thought (without)",
                    "tags": [c.at for c in lc.closures if c.fix_m >= 0.05], "tags_label": "recognised a place"}),
        Plot("est_err", "How far off is its position?", "error (m)",
             "Optical flow drifts slowly while it flies. With loop closure the error drops each time it recognises a "
             "place, a 'sawtooth'; without, it only grows.",
             (Series("est_err_m", "with loop closure"), Series("base_err_m", "without"))),
        Plot("fixes", "Each correction", "jump (m)",
             "How far the position estimate jumped at each loop closure. The first one, coming home, is big; after "
             "that it is 'on rails' on its old path and the corrections are tiny.",
             (Series("fix_m", "correction", style="points"),)),
    ]
    if lc.pairs:
        frames = []
        for k, (old, now, q, ago) in enumerate(lc.pairs[:2]):
            frames.append(_tile_frame(old, f"remembered ({ago:.0f} m of flying ago)"))
            frames.append(_tile_frame(now, f"seen now · match quality {q:.0f}"))
        plots.append(Plot("tiles", "\"I've been here before!\"", "",
                          "Left: a north-up map tile it stored the first time. Right: the same patch now, made from the "
                          "current picture at the same scale. Phase correlation finds how far apart they are.",
                          (), kind="images", extra={"frames": frames}))
    r.plots = plots_to_dicts(*plots)
    return r


def summarise(p: dict, m: dict) -> list[str]:
    lines = [f"No GPS, optical flow only, {m['flown_m']:.0f} m around a {p['loop']} loop at {float(p['height_m']):g} m and "
             f"{float(p['speed_m_s']):g} m/s. At the end it was {m['err_final_m']:.2f} m from where it thought it was; "
             f"without loop closure {m['base_err_final_m']:.2f} m."]
    if not m["closures"]:
        lines.append("It never recognised a place. Either it hadn't come back yet, or it had drifted further than it "
                     "searches (5 % of the distance flown), or the view didn't match well enough.")
        return lines
    lines.append(f"It recognised a place for the first time after {m['first_closure_s']:.0f} s, ground it had flown over "
                 f"{m['first_ago_m']:.0f} m earlier, and its position jumped {m['first_fix_m']:.2f} m back toward the "
                 f"truth. In all it closed {m['closures']} loops ({m['big_fixes']} big corrections) and turned down "
                 f"{m['rejected']} matches that didn't pass the checks.")
    if m["err_later_max_m"] is not None:
        lines.append(f"After the first time home, its error stayed under {m['err_later_max_m']:.2f} m "
                     f"(without: up to {m['base_err_later_max_m']:.2f} m): flying over remembered ground it keeps "
                     "re-checking itself, like a walker who knows the path.")
    lines.append("Loop closure can't fix the first lap while it happens: there's nothing to recognise yet. And it fixes "
                 "the error RELATIVE TO WHERE IT HAS BEEN: if it had started out wrong, it would stay consistently wrong.")
    return lines


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["loop"] == "small":
        out.append(try_next("A bigger loop (320 m): more drift to fix.", loop="big"))
    if int(p["laps"]) > 1:
        out.append(try_next("Just one lap: it can only correct at the very end.", laps=1))
    if float(p["speed_m_s"]) < 7:
        out.append(try_next("Faster (8 m/s): the flow drifts more.", speed_m_s=8.0))
    if float(p["height_m"]) < 12:
        out.append(try_next("Higher (15 m): the rangefinder can't reach; the barometer gives the height.", height_m=15.0))
    return out[:4]


EXPERIMENT = Experiment(
    id="loop_closure",
    number=17,
    title="Loop closure: \"I've been here before!\"",
    objective="Fly a loop without GPS; recognise places on the way back and use them to undo the drift.",
    concept=(
        "Odometry (optical flow) is always relative to a moment ago, so its small errors add up.",
        "Recognising a place compares NOW with a picture from long ago: nothing in between adds error.",
        "A pose graph spreads the correction back along the remembered path. This is the heart of SLAM.",
    ),
    params=(
        Param("loop", "Loop", "", "small", "The rectangle to fly, starting at home.",
              options=(("small", "Small: 60 × 40 m (200 m a lap)"), ("big", "Big: 100 × 60 m (320 m a lap)"))),
        Param("laps", "Laps", "", 2.0, "How many times round.", 1.0, 3.0, 1.0),
        Param("speed_m_s", "Speed", "m/s", 5.0, "Flying speed (above 3 m/s the controller is told the speed).", 2.0, 8.0, 0.5),
        Param("height_m", "Height", "m", 5.0, "Flying height. Above 12 m the height comes from the barometer.", 3.0, 20.0, 0.5),
    ),
    key_metrics=(
        Metric("err_final_m", "Error at the end", "m", 2),
        Metric("base_err_final_m", "Without loop closure", "m", 2),
        Metric("first_fix_m", "First correction", "m", 2),
        Metric("closures", "Loops closed", "", 0),
    ),
    learn_slug="35-loop-closure",
    runner=run,
)
