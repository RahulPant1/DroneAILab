"""Experiment 20: Following a moving target. A walker, a cyclist or a car goes along the open world's roads; the drone's
camera finds it, a Kalman filter tracks it, and the autopilot follows. Two ways to follow, flown on the same route:
'position only' (fly to where it was last seen) and 'with speed' (the tracker's position + velocity feedforward)."""

from __future__ import annotations

import numpy as np

from backend.autonomy import tracking as T
from backend.sim.config import get_preset
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

METHOD_NAMES = {"ff": "with speed (feedforward)", "chase": "position only"}
TAKEOFF_ALT_M = 8.0


def _fly(kind: str, method: str, duration_s: float, seed: int, sensors: bool) -> dict:
    """Fly one follow, headless. Returns the chase's per-frame log and its numbers."""
    from backend.autonomy.live import MissionSim
    from backend.games import chase as C

    rt = MissionSim(get_preset("basic"), seed=seed)
    if sensors:
        rt.set_sensors(True, 1.0, True, "ekf")
    rt.chase_command("start", kind, method)
    rt.chase.round_s = duration_s + 30.0  # the round never ends inside the experiment
    for _ in range(400):  # GPS settle (with sensors), then take off
        if rt.gps_settle_left_s() <= 0:
            break
        rt.advance(0.05)
    rt.command("takeoff", alt_m=TAKEOFF_ALT_M)
    t_end = rt.state.time_s + duration_s
    following = False
    while rt.state.time_s < t_end:
        rt.advance(0.05)
        if not following and rt.chase.phase == "on" and rt.state.pos_m[2] > 0.7 * TAKEOFF_ALT_M:
            rt.chase_command("follow")
            following = True
        if rt.chase.phase == "done":
            break
    ch: C.Chase = rt.chase
    crashed = ch.phase == "done" and ch.end_reason == "crash"
    log = np.array([row[:7] + (float(row[7]),) for row in ch.log], dtype=float) if ch.log else np.zeros((0, 8))
    return {"log": log, "kind": ch.kind, "lost": ch.tracker.n_lost, "rejected": ch.tracker.n_rejected,
            "crashed": crashed, "turns": list(ch.mover.turns), "track_err": list(ch.track_err),
            "frames": ch.frames, "seen": ch.frames_seen}


def _numbers(f: dict, skip_s: float = 12.0) -> dict:
    """In view %, distance error etc., after the first `skip_s` seconds (the drone flies over from home first)."""
    L = f["log"]
    if len(L) == 0:
        return {"in_view_pct": 0.0, "dist_err_m": None, "dist_err_max_m": None, "behind_m": None}
    t0 = L[0, 0]
    m = L[:, 0] >= t0 + skip_s
    d = np.hypot(L[:, 1] - L[:, 3], L[:, 2] - L[:, 4])
    sd = f["kind"].standoff_m
    err = np.abs(d[m] - sd) if m.any() else np.abs(d - sd)
    return {"in_view_pct": round(100.0 * float(L[:, 7].mean()), 1),
            "dist_err_m": round(float(err.mean()), 2), "dist_err_max_m": round(float(err.max()), 1),
            "behind_m": round(float(np.median(d[m]) - sd), 1) if m.any() else None}


def run(params: dict, seed: int) -> RunResult:
    kind, method = str(params["target"]), str(params["method"])
    dur, sensors = float(params["duration_s"]), params["sensors"] == "on"
    other = "chase" if method == "ff" else "ff"
    mine = _fly(kind, method, dur, seed, sensors)
    base = _fly(kind, other, dur, seed, sensors)  # same seed = the same route for the target
    a, b = _numbers(mine), _numbers(base)
    L, B = mine["log"], base["log"]
    n = len(L)
    t = (L[:, 0] - L[0, 0]).round(2) if n else np.zeros(0)
    d = np.hypot(L[:, 1] - L[:, 3], L[:, 2] - L[:, 4]) if n else np.zeros(0)
    bd = np.hypot(B[:, 1] - B[:, 3], B[:, 2] - B[:, 4]) if len(B) else np.zeros(0)
    bd = np.concatenate([bd, np.full(max(0, n - len(bd)), np.nan)])[:n]
    # the tracker's error starts at its first sighting: line it up with the end of the log
    trk = np.concatenate([np.full(max(0, n - len(mine["track_err"])), np.nan), np.array(mine["track_err"], float)])[-n:] if n else np.zeros(0)
    tv = np.hypot(*np.gradient(L[:, 1:3], L[:, 0], axis=0).T) if n > 2 else np.zeros(n)
    sd = mine["kind"].standoff_m

    def clean(v) -> list:
        return [None if not np.isfinite(x) else round(float(x), 3) for x in v]

    telemetry = {"t_s": t.tolist(), "dist_m": clean(d), "base_dist_m": clean(bd), "standoff_m": [sd] * n,
                 "seen": [int(x) for x in (L[:, 7] if n else [])], "track_err_m": clean(trk),
                 "target_speed_m_s": clean(tv), "x_m": clean(L[:, 3]), "y_m": clean(L[:, 4]),
                 "target_x_m": clean(L[:, 1]), "target_y_m": clean(L[:, 2])}
    te = [x for x in mine["track_err"] if np.isfinite(x)]
    metrics = {"in_view_pct": a["in_view_pct"], "base_in_view_pct": b["in_view_pct"],
               "dist_err_m": a["dist_err_m"], "base_dist_err_m": b["dist_err_m"],
               "dist_err_max_m": a["dist_err_max_m"], "behind_m": a["behind_m"], "base_behind_m": b["behind_m"],
               "track_err_m": round(float(np.mean(te)), 2) if te else None,
               "track_err_max_m": round(float(np.max(te)), 1) if te else None,
               "lost": mine["lost"], "base_lost": base["lost"], "crashed": mine["crashed"],
               "turns": sum(x != "straight" for x in mine["turns"]), "standoff_m": sd,
               "target_speed_m_s": mine["kind"].cruise_m_s}
    lost_at = [[float(L[i, 1]), float(L[i, 2])] for i in range(1, n) if L[i - 1, 7] and not L[i, 7]]
    r = RunResult(run_type="target_tracking", config={}, env={}, seed=seed,
                  scenario={"target": kind, "method": method, "duration_s": dur, "sensors": sensors,
                            "turns": mine["turns"]},
                  telemetry=telemetry, metrics=metrics)
    r.summary = summarise(params, metrics, mine["kind"])
    r.try_next = suggestions(params, metrics)
    r.plots = plots_to_dicts(
        Plot("map", "Top-down: the target, the drone and the tracker", "north y (m)",
             f"Solid = where the drone flew ({METHOD_NAMES[method]}). Dashed = where the {mine['kind'].name.replace('the ', '')} "
             "really went (on the road). Dots = where the camera stopped seeing it (trees, houses, a corner).",
             (Series("x_m", "drone"), Series("y_m", "drone")), kind="map",
             extra={"estimate": [telemetry["target_x_m"], telemetry["target_y_m"]], "estimate_label": "the target",
                    "tags": lost_at[:60], "tags_label": "lost sight of it", "planned_route": [], "waypoints": [],
                    "obstacles": []}),
        Plot("distance", "How far behind it?", "distance (m)",
             f"Horizontal distance from the drone to the target. The dashed line is where it should be "
             f"({sd:.0f} m behind). 'Position only' can't go faster than 3 m/s, so anything faster gets away.",
             (Series("dist_m", METHOD_NAMES[method]), Series("base_dist_m", METHOD_NAMES[other]),
              Series("standoff_m", "ideal distance", style="dashed"))),
        Plot("tracker", "How good is the tracker's guess?", "metres / m/s",
             "Tracker error = how far the Kalman filter's position is from the truth. It grows while the target is "
             "hidden (the filter only predicts) and snaps back at the next sighting. 'Seen' = 1 when the camera saw it.",
             (Series("track_err_m", "tracker error (m)"), Series("seen", "seen (1 = yes)", style="points"),
              Series("target_speed_m_s", "target's speed (m/s)", style="dashed"))),
    )
    return r


def summarise(p: dict, m: dict, kind) -> list[str]:
    name = METHOD_NAMES[p["method"]]
    other = METHOD_NAMES["chase" if p["method"] == "ff" else "ff"]
    lines = [f"Following {kind.name} ({kind.cruise_m_s:g} m/s on the straight) for {p['duration_s']:.0f} s, {name}: the "
             f"camera saw it {m['in_view_pct']:.0f} % of the time; the other way ({other}) saw it {m['base_in_view_pct']:.0f} %."]
    if m["crashed"]:
        lines.append("💥 It crashed into something on the way: see the map.")
    if m["behind_m"] is not None:
        lines.append(f"It stayed on average {m['dist_err_m']:.1f} m off the ideal distance ({kind.standoff_m:.0f} m behind); "
                     f"typically {m['behind_m']:+.1f} m from it (+ = further back). {other.capitalize()}: "
                     f"{m['base_behind_m']:+.1f} m." if m["base_behind_m"] is not None else "")
    if kind.cruise_m_s > 3.0:
        lines.append("A plain position controller has a speed limit (3 m/s here, like WPNAV_SPEED on ArduPilot): it can "
                     "never catch something faster. Feedforward tells it the target's speed, so it flies at that speed and "
                     "only corrects the small leftover error.")
    else:
        lines.append("A walker is slower than the position controller's 3 m/s limit, so both ways can keep up.")
    if m["track_err_m"] is not None:
        lines.append(f"The tracker was on average {m['track_err_m']:.2f} m from the truth (worst {m['track_err_max_m']:.1f} m, "
                     f"usually while it was hidden). Lost it {m['lost']} time{'s' if m['lost'] != 1 else ''}.")
    if m["turns"]:
        lines.append(f"It turned at {m['turns']} crossroads: a constant-velocity filter overshoots each corner until the "
                     "next sightings show the new direction.")
    if p["sensors"] == "on":
        lines.append("With noisy sensors, the drone's own position error goes straight into where it thinks the target is.")
    return [x for x in lines if x]


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["method"] == "ff":
        out.append(try_next("Same route, position only: does it keep up?", method="chase"))
    else:
        out.append(try_next("Same route, with speed feedforward.", method="ff"))
    if p["target"] != "walker":
        out.append(try_next("A walker (1.4 m/s): slower than the 3 m/s limit.", target="walker"))
    if p["target"] != "car":
        out.append(try_next("A car (8 m/s).", target="car"))
    if p["sensors"] == "off":
        out.append(try_next("Noisy sensors: GPS error goes into the target's position too.", sensors="on"))
    out.append(try_next("Another seed = another route (more corners?)."))
    return out[:4]


EXPERIMENT = Experiment(
    id="target_tracking",
    number=20,
    title="Following a moving target",
    objective="Find a moving target with the camera, track it with a Kalman filter, and follow it: position only vs speed feedforward.",
    concept=(
        "Detect: find the target in the picture (here by its colour). Geolocate: pixel -> ray -> where it meets the "
        "target's height, using the drone's own position and heading.",
        "Track: a Kalman filter turns noisy, sometimes missing sightings into a position AND a velocity, and keeps "
        "predicting while the target is hidden.",
        "Follow: fly to a point behind it. Tell the controller the target's speed (feedforward) and it doesn't fall behind.",
    ),
    params=(
        Param("target", "Target", "", "car", "What moves along the roads.",
              options=(("walker", "🚶 walker 1.4 m/s"), ("bike", "🚲 cyclist 4.5 m/s"), ("car", "🚗 car 8 m/s"))),
        Param("method", "Follow", "", "ff", "How the autopilot follows (the other way is flown too, for comparison).",
              options=(("ff", "with speed (feedforward)"), ("chase", "position only"))),
        Param("duration_s", "Duration", "s", 60.0, "How long to follow.", 30.0, 120.0, 10.0),
        Param("sensors", "Sensors", "", "off", "Perfect position, or noisy GPS + EKF.",
              options=(("off", "perfect"), ("on", "noisy GPS + EKF"))),
    ),
    key_metrics=(
        Metric("in_view_pct", "In the camera's picture", "%", 0),
        Metric("dist_err_m", "Off the ideal distance (mean)", "m", 1),
        Metric("track_err_m", "Tracker error (mean)", "m", 2),
        Metric("lost", "Times lost", "", 0),
    ),
    learn_slug="41-following-a-target",
    runner=run,
)
