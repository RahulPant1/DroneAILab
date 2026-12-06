"""Experiment 27: Model predictive control vs the PID cascade at fast corners. The reference is a point sliding
along straight lines at a constant speed, turning corners instantly. The PID cascade chases it; an MPC plans the
next second with a model of the drone and its tilt limit, with or without seeing the corner coming."""

from __future__ import annotations

import numpy as np

from backend.autonomy import mpc as M

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

SHOW_EVERY = 2  # telemetry is 50 Hz; plots get 25 Hz


def run(params: dict, seed: int):
    p = params
    r, ref, f = M.fly(p["course"], p["controller"], float(p["speed_m_s"]), float(p["horizon_s"]), seed=seed)
    n = M.numbers(r, ref, f)
    T = r.telemetry
    t = np.asarray(T["t_s"])
    pos = np.column_stack([T["x_m"], T["y_m"], T["z_m"]])
    p_ref, _ = ref.at(t)
    roll, pitch = np.asarray(T["roll_rad"]), np.asarray(T["pitch_rad"])
    tilt = np.degrees(np.arccos(np.clip(np.cos(roll) * np.cos(pitch), -1, 1)))
    k = slice(None, None, SHOW_EVERY)
    tel = {"t_s": t[k], "x_m": pos[k, 0], "y_m": pos[k, 1], "ref_x_m": p_ref[k, 0], "ref_y_m": p_ref[k, 1],
           "track_err_m": np.linalg.norm(pos - p_ref, axis=1)[k], "tilt_deg": tilt[k],
           "tilt_limit_deg": np.full(len(t[k]), round(float(np.degrees(M.TILT_LIMIT_RAD)), 1)),
           "speed_m_s": np.hypot(T["vx_m_s"], T["vy_m_s"])[k], "ref_speed_m_s": np.full(len(t[k]), float(p["speed_m_s"]))}
    r.telemetry = {name: [round(float(v), 3) for v in vals] for name, vals in tel.items()}
    r.metrics = n
    r.scenario = {"course": M.COURSES[p["course"]][0], "controller": M.CONTROLLER_NAMES[p["controller"]],
                  "speed_m_s": p["speed_m_s"], "horizon_s": p["horizon_s"]}
    plans = []
    if isinstance(f, M.MPCFollower):
        plans = [{"path": [[round(float(x), 2), round(float(y), 2)] for x, y, _ in pred], "ok": True}
                 for _, pred in f.plan_log if _ >= ref.t0]
    extra = {"obstacles": [], "waypoints": [[float(x), float(y)] for x, y, _ in ref.points],
             "planned_route": [[float(x), float(y)] for x, y, _ in ref.points], "safety_zone_m": 0.0}
    if plans:
        extra |= {"many": plans, "many_label": "what the MPC planned (every 0.5 s)"}
    plots = [
        Plot("map", "The path", "",
             "Grey: the lines the reference point slides along. Solid: where the drone really flew."
             + (" Green: what the MPC planned for the next horizon, every 0.5 s." if plans else ""),
             (Series("x_m", "x (m)"), Series("y_m", "y (m)")), kind="map", extra=extra),
        Plot("error", "How far behind the moving point", "metres",
             "Distance from where the reference point is right now. Corners are the spikes.",
             (Series("track_err_m", "error (m)"),)),
        Plot("tilt", "Tilt: how hard it is working", "degrees",
             "The tilt sets how hard the drone can accelerate sideways. Both controllers stop at the same limit "
             "(dashed); the MPC plans with it, the cascade just gets clipped.",
             (Series("tilt_deg", "tilt (°)"), Series("tilt_limit_deg", "limit (°)", style="dashed"))),
        Plot("speed", "Speed", "m/s", "Its ground speed, and the reference's (dashed).",
             (Series("speed_m_s", "speed (m/s)"), Series("ref_speed_m_s", "reference (m/s)", style="dashed"))),
    ]
    if isinstance(f, M.MPCFollower):
        # solver times on the chart's time base: the slowest solve in each telemetry interval
        solve_t = np.array(f.solve_t_s)
        tt = np.asarray(r.telemetry["t_s"])
        idx = np.searchsorted(tt, solve_t, side="left").clip(0, len(tt) - 1)
        worst = np.zeros(len(tt))
        np.maximum.at(worst, idx, np.array(f.solve_ms))
        r.telemetry["solve_ms"] = [round(float(v), 3) for v in worst]
        r.telemetry["budget_ms"] = [1000.0 * M.SOLVE_EVERY_S] * len(tt)
        plots.append(Plot("solver", "The price of planning: solver time per step", "milliseconds",
                          f"The slowest solve in each 40 ms of the chart on this computer ({f.c.n} steps of "
                          f"{M.DT_S * 1000:.0f} ms). Flat at the bottom: the limit wasn't touched, one matrix "
                          "product was enough. Spikes: the tilt limit was hit and the solver had to iterate. "
                          "Dashed: the 20 ms it has before the next one.",
                          (Series("solve_ms", "solve time (ms)"), Series("budget_ms", "budget (ms)", style="dashed"))))
    r.plots = plots_to_dicts(*plots)
    r.summary = summarise(p, n)
    r.try_next = suggestions(p, n)
    return r



def summarise(p: dict, n: dict) -> list[str]:
    out = [f"{M.CONTROLLER_NAMES[p['controller']]} on the {M.COURSES[p['course']][0]} at {p['speed_m_s']:.0f} m/s."]
    out.append(f"Behind the moving point: {n['track_err_mean_m']:.2f} m on average, {n['track_err_max_m']:.1f} m at "
               f"worst. Off the lines: {n['path_err_mean_m']:.2f} m on average, swinging {n['path_err_max_m']:.1f} m "
               f"wide at the worst corner. Tilt up to {n['max_tilt_deg']:.0f}°.")
    if p["controller"] == "pid":
        out.append("The cascade only reacts: it doesn't know a corner is coming until the point has turned, and it "
                   "won't add more than 3 m/s to the point's speed to catch up, so every corner leaves it metres behind again.")
    else:
        out.append(f"The solver took {n['solve_ms_mean']:.2f} ms per step on average ({n['solve_ms_max']:.1f} ms at "
                   f"worst) for {n['horizon_steps']} steps ahead; the tilt limit was in play in "
                   f"{n['limit_active_pct']:.0f} % of the steps.")
        if p["controller"] == "mpc_blind":
            out.append("Without preview it assumes the point keeps going straight: it handles its limits well, but "
                       "every corner is a surprise, so it swings wide like the cascade does.")
        elif p["horizon_s"] < 0.5:
            out.append("A very short horizon sees the corner too late to start the turn early.")
    if n["late_at_end_s"] is None:
        out.append("It hadn't settled at the finish 3 s after the reference stopped.")
    return out


def suggestions(p: dict, n: dict) -> list[dict]:
    out = []
    if p["controller"] != "mpc":
        out.append(try_next("Let it see the corners coming (MPC with preview).", controller="mpc"))
    if p["controller"] == "mpc":
        out.append(try_next("The same MPC, without preview.", controller="mpc_blind"))
        if p["horizon_s"] >= 0.5:
            out.append(try_next("A short horizon (0.25 s).", horizon_s=0.25))
        if p["horizon_s"] < 2.0:
            out.append(try_next("A long horizon (2.5 s): better, or just slower?", horizon_s=2.5))
    if p["controller"] != "pid":
        out.append(try_next("The PID cascade.", controller="pid"))
    if p["speed_m_s"] < 12:
        out.append(try_next("Faster: 12 m/s.", speed_m_s=12))
    if p["course"] != "zigzag":
        out.append(try_next("Sharper turns (zigzag).", course="zigzag"))
    return out[:4]


EXPERIMENT = Experiment(
    id="mpc_corners",
    number=27,
    title="MPC vs the PID cascade at fast corners",
    objective="A reference point slides round a course with sharp corners. Who follows it best at speed: the PID "
              "cascade, or a controller that plans ahead with a model of the drone?",
    concept=(
        "A PID cascade reacts to errors that have already happened. It has no model of the drone and doesn't know "
        "what comes next.",
        "Model predictive control (MPC) predicts the next second with a model, picks the best commands within the "
        "drone's limits (here: tilt), flies only the first, and does it all again 20 ms later.",
        "Seeing the reference ahead (preview) lets it start a corner early. The price is a small optimisation "
        "problem every step, which must finish in time.",
    ),
    params=(
        Param("course", "Course", "", "square", "The lines the reference point slides along.",
              options=tuple((k, v[0]) for k, v in M.COURSES.items())),
        Param("speed_m_s", "Speed", "m/s", 8.0, "How fast the reference point slides.", min=2.0, max=12.0, step=1.0),
        Param("controller", "Controller", "", "pid", "Who flies.", options=tuple(M.CONTROLLER_NAMES.items())),
        Param("horizon_s", "MPC horizon", "s", 1.0, "How far ahead the MPC plans (MPC only).", min=0.25, max=2.5,
              step=0.25),
    ),
    key_metrics=(
        Metric("track_err_mean_m", "Behind the point (mean)", "m", 2),
        Metric("path_err_max_m", "Widest swing at a corner", "m", 1),
        Metric("max_tilt_deg", "Max tilt", "°", 0),
        Metric("solve_ms_mean", "Solver time per step", "ms", 2),
    ),
    learn_slug="49-model-predictive-control",
    runner=run,
)
