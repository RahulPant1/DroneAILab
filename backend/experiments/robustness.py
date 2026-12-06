"""Experiment 24: Robustness by Monte Carlo. Fly the same mission dozens of times, each in a slightly different world
(wind, unknown payload, worn and slow motors, sensor noise, GPS drift), count the passes, and find out which of
those things causes the failures."""

from __future__ import annotations

import base64

import numpy as np

from backend.autonomy import mission as Mi
from backend.autonomy.planner import plan_route
from backend.sim import montecarlo as MC
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

MISSIONS = {"slalom": "Slalom (tight gaps)", "patrol": "Square patrol (lots of room)"}
SPEED_M_S = 1.5
PANEL_W, PANEL_H = 260, 180


def _scatter(runs: list[dict], factors: list[str]) -> dict:
    """One panel per factor: across = that factor (low -> high), up = the closest the run came to an obstacle.
    Green = passed, red = failed; the white line is the pass limit."""
    clear = np.array([r["min_clear_m"] for r in runs])
    c_lo, c_hi = min(-0.4, clear.min()), max(1.5, clear.max())
    img = np.full((PANEL_H, PANEL_W * len(factors) + 10 * (len(factors) - 1), 3), 12, np.uint8)
    for k, f in enumerate(factors):
        x0 = k * (PANEL_W + 10)
        img[:, x0:x0 + PANEL_W] = 22
        lo, hi = MC.FACTORS[f][2](MC.SPREADS["large"])
        v = np.array([r["factors"][f] for r in runs])
        lo, hi = min(lo, v.min()), max(hi, v.max(), lo + 1e-6)
        ly = int((c_hi - MC.MIN_CLEAR_M) / (c_hi - c_lo) * (PANEL_H - 1))
        img[ly, x0:x0 + PANEL_W] = 200
        for r, val, c in zip(runs, v, clear):
            px = x0 + 4 + int((val - lo) / (hi - lo) * (PANEL_W - 9))
            py = int(np.clip((c_hi - c) / (c_hi - c_lo) * (PANEL_H - 1), 2, PANEL_H - 3))
            img[py - 2:py + 3, px - 2:px + 3] = (6, 214, 160) if r["passed"] else (239, 71, 111)
    names = "; ".join(f"{'left' if i == 0 else 'right' if i == len(factors) - 1 else 'middle'}: "
                      f"{MC.FACTORS[f][0]} ({MC.FACTORS[f][1]}) low → high" for i, f in enumerate(factors))
    return {"w": img.shape[1], "h": PANEL_H, "colormap": "rgb",
            "image": base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii"),
            "caption": f"{names}. Up = the closest the drone came to an obstacle; white line = {MC.MIN_CLEAR_M} m "
                       "(the pass limit). Green = passed, red = failed."}


def run(params: dict, seed: int) -> RunResult:
    p = params
    n, margin = int(p["runs"]), float(p["margin_m"])
    runs = MC.run_study(p["mission"], n, p["spread"], SPEED_M_S, seed=seed, margin_m=margin)
    passed = np.array([r["passed"] for r in runs])
    k = int(passed.sum())
    lo, hi = MC.wilson(k, n)
    running = [(int(passed[:i + 1].sum()), i + 1) for i in range(n)]
    ci = [MC.wilson(a, b) for a, b in running]
    clear = np.array([r["min_clear_m"] for r in runs])
    worst = int(np.argmin(clear))
    sens = MC.sensitivity(runs)
    telemetry = {
        "t_s": [float(i + 1) for i in range(n)],
        "pass_rate_pct": [round(100 * a / b, 2) for a, b in running],
        "ci_lo_pct": [round(100 * c[0], 2) for c in ci], "ci_hi_pct": [round(100 * c[1], 2) for c in ci],
        "clear_sorted_m": [round(float(v), 3) for v in np.sort(clear)],
        "limit_m": [MC.MIN_CLEAR_M] * n,
        "worst_x_m": [q[0] for q in runs[worst]["path"]], "worst_y_m": [q[1] for q in runs[worst]["path"]],
    }
    whys = [r["why"] for r in runs if not r["passed"]]
    m = {
        "runs": n, "passed": k, "pass_pct": round(100 * k / n, 1), "ci_lo_pct": round(100 * lo, 1),
        "ci_hi_pct": round(100 * hi, 1), "crashed": whys.count("crashed"),
        "too_close": sum(w.startswith("closer") for w in whys), "unfinished": whys.count("didn't finish"),
        "worst_clear_m": round(float(clear[worst]), 2), "worst_run": worst + 1,
        "median_clear_m": round(float(np.median(clear)), 2),
        "top_factor": sens[0]["label"], "top_rho": sens[0]["rho"],
    }
    mission = Mi.scenario_mission(p["mission"], cruise_speed_m_s=SPEED_M_S)
    route, _ = plan_route(mission.waypoints, mission.obstacles, "astar", mission.cruise_alt_m, margin_m=margin)
    res = RunResult(run_type="robustness", config={}, env={}, seed=seed,
                    scenario={"mission": MISSIONS[p["mission"]], "sensitivity": sens,
                              "worst": {k_: runs[worst][k_] for k_ in ("i", "run_seed", "factors", "why", "min_clear_m")}},
                    telemetry=telemetry, metrics=m)
    res.summary = summarise(p, m, sens, runs[worst])
    res.try_next = suggestions(p, m)
    run_x = {"x_label": "runs so far"}
    res.plots = plots_to_dicts(
        Plot("convergence", "Pass rate, and how sure we are", "passed (%)",
             "The solid line is the pass rate so far; the dashed lines are the 95 % range the TRUE pass rate is "
             "probably in. More runs squeeze the range (4× the runs halves it).",
             (Series("pass_rate_pct", "pass rate (%)"), Series("ci_lo_pct", "95 % range, low", style="dashed"),
              Series("ci_hi_pct", "95 % range, high", style="dashed")), extra=run_x),
        Plot("worst", "Every run's closest approach, worst first", "metres from the obstacle",
             "Each dot is one run: how close it came to an obstacle (below 0 = it hit). Below the dashed line = fail.",
             (Series("clear_sorted_m", "closest approach (m)", style="points"),
              Series("limit_m", "pass limit (m)", style="dashed")), extra={"x_label": "runs, worst first"}),
        Plot("map", "All the flights (the worst one bold)", "",
             "Every run's path, green if it passed and red if it failed. The bold line is the worst run.",
             (Series("worst_x_m", "x (m)"), Series("worst_y_m", "y (m)")), kind="map",
             extra={"obstacles": [b.to_dict() for b in mission.obstacles], "waypoints": [list(w) for w in mission.waypoints],
                    "planned_route": [list(q) for q in route], "safety_zone_m": margin,
                    "many": [{"path": r["path"], "ok": r["passed"]} for r in runs]}),
        Plot("sensitivity", "What makes it fail?", "",
             "The two things that mattered most (by rank correlation). If the red dots bunch up on the right, more "
             "of that thing means failure.",
             (), kind="images", extra={"frames": [_scatter(runs, [s["factor"] for s in sens[:2]])]}),
    )
    return res


def summarise(p: dict, m: dict, sens: list[dict], worst: dict) -> list[str]:
    out = [f"{m['passed']} of {m['runs']} flights passed: {m['pass_pct']:.0f} %. With {m['runs']} runs the true pass "
           f"rate is probably between {m['ci_lo_pct']:.0f} % and {m['ci_hi_pct']:.0f} % (95 % range)."]
    if m["passed"] < m["runs"]:
        out.append(f"Failures: {m['crashed']} hit an obstacle, {m['too_close']} came closer than {MC.MIN_CLEAR_M} m, "
                   f"{m['unfinished']} didn't finish.")
    out.append("What mattered most (rank correlation with the closest approach; −1 = more of it always means closer):")
    for s in sens[:3]:
        out.append(f"  • {s['label']}: {s['rho']:+.2f}. Passed {s['pass_low_pct']:.0f} % with the least of it, "
                   f"{s['pass_high_pct']:.0f} % with the most.")
    weak = [s["label"] for s in sens if abs(s["rho"]) < 0.15]
    if weak:
        out.append(f"Hardly mattered here: {', '.join(weak)}.")
    f = worst["factors"]
    out.append(f"Worst run (#{worst['i'] + 1}, {worst['min_clear_m']:.2f} m{', ' + worst['why'] if worst['why'] else ''}): "
               f"wind {f['wind_m_s']:.1f} m/s, payload {f['payload_kg']:.2f} kg, motors {f['thrust_loss_pct']:.0f} % weaker, "
               f"noise ×{f['noise_x']:.1f}, GPS drift {f['gps_drift_m']:.2f} m.")
    if p["margin_m"] < 0.6 and m["pass_pct"] < 90:
        out.append(f"The planner keeps {p['margin_m']:.1f} m from obstacles, but the drone doesn't fly exactly where it "
                   "thinks it is. Give it more room, or better navigation.")
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if m["pass_pct"] < 95:
        out.append(try_next("Plan with a bigger safety margin.", margin_m=min(1.5, round(p["margin_m"] + 0.4, 1))))
    if p["runs"] < 100:
        out.append(try_next("More runs: is the pass rate really that?", runs=min(200, p["runs"] * 3)))
    if p["spread"] != "large":
        out.append(try_next("A harsher world: bigger spreads.", spread="large"))
    if p["mission"] != "patrol":
        out.append(try_next("A mission with more room.", mission="patrol"))
    if p["spread"] != "small":
        out.append(try_next("A gentler world.", spread="small"))
    return out[:4]


EXPERIMENT = Experiment(
    id="robustness",
    number=24,
    title="Robustness: fly it 100 times (Monte Carlo)",
    objective="Fly one mission many times in slightly different worlds, measure how often it passes (and how sure "
              "you can be), and find what causes the failures.",
    concept=(
        "One good flight proves little: wind, payload, motors and sensors are never the same twice.",
        "Monte Carlo: draw each of them at random within believable limits, fly, repeat, count. The more runs, the "
        "surer the pass rate.",
        "Sensitivity: compare the failures with the passes to find which factor matters most, then fix that.",
    ),
    params=(
        Param("mission", "Mission", "", "slalom", "Which mission to fly (A* planner, 1.5 m/s).",
              options=tuple(MISSIONS.items())),
        Param("margin_m", "Planner safety margin", "m", 0.4, "The gap the planner keeps from obstacles.",
              min=0.2, max=1.5, step=0.1),
        Param("spread", "How different each world is", "", "medium",
              "small / medium / large ranges for wind (up to 1.5 / 3 / 6 m/s), payload, motor wear, noise, GPS drift.",
              options=(("small", "small"), ("medium", "medium"), ("large", "large"))),
        Param("runs", "Number of runs", "", 40, "How many flights (3 at a time).", min=10, max=200, step=10),
    ),
    key_metrics=(
        Metric("pass_pct", "Passed", "%", 0),
        Metric("ci_lo_pct", "95 % range, low", "%", 0),
        Metric("ci_hi_pct", "95 % range, high", "%", 0),
        Metric("worst_clear_m", "Worst closest approach", "m", 2),
    ),
    learn_slug="46-monte-carlo-robustness",
    runner=run,
)
