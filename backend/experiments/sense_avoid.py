"""Experiment 21: Map vs eyes. Fly across the open world to a spot behind an obstacle, four ways: with the world's map
(plans a safe height before it goes), with a stereo depth camera and no map, with ONE ordinary camera and an AI
depth network (Depth Anything V2) and no map, or blind (no map, no camera). Does it get there, and how?"""

from __future__ import annotations

import math

import numpy as np

from backend.autonomy import avoid as A
from backend.autonomy import openworld as W
from backend.sim.config import get_preset
from backend.sim.runner import RunResult
from backend.vision import conditions as weathermod

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

# where to fly (from home), what's in the way, and the cruise height for the map-free modes
SCENARIOS = {
    "mast": ("📡 Past the Radio Mast (60 m tall, 1.6 m wide)", (-300.0, 180.0), A.CRUISE_M),
    "water_tower": ("🗼 Past the Water Tower (24 m, 6 m wide)", (348.0, -48.0), A.CRUISE_M),
    "wheel": ("🎡 Past the big wheel (26 m tall, 26 m wide)", (480.0, 396.0), A.CRUISE_M),
    "forest": ("🌲 Low over a forest (trees 5-11 m, flying at 8 m)", (212.0, -212.0), 8.0),
}
WEATHER = {"clear": weathermod.CLEAR, "fog": weathermod.Conditions("day", 40.0, "none", False),
           "dusk": weathermod.Conditions("dusk", None, "none", False)}
MONO_CAM = A.Camera(128, 96, 90.0)
MONO_PITCH_RAD = math.radians(-15.0)  # tilted down a little: it needs ground in view to know the scale
MONO_HZ = 3.0
MONO_MIN_ABOVE_M = 2.0  # one camera's depth is rougher: only points clearly off the ground count
FILM_EVERY_S = 0.5
TIME_LIMIT_S = 240.0


def _mono_points(truth, est, cond, rng) -> tuple[np.ndarray, np.ndarray | None]:
    """One ordinary camera -> Depth Anything -> scaled by the flat ground in view -> world points."""
    from backend.vision import depth as D
    from backend.vision.flow import openworld_ground
    from backend.vision.render import flat_ground_depth, look_rotation, render

    cam_pos = truth.pos_m.astype(float).copy()
    yaw = float(truth.euler_rad()[2])
    R = look_rotation(yaw, MONO_PITCH_RAD)
    boxes = A.cull_boxes(MONO_CAM, cam_pos, R, [b for b, _ in W.boxes_near(float(cam_pos[0]), float(cam_pos[1]), 60.0)], 60.0)
    out = render(MONO_CAM, cam_pos, R, boxes, ground_fn=openworld_ground(0.0), rng=rng)
    rgb = out["rgb"]
    if not cond.clear:
        rgb, _ = weathermod.camera(rgb, out["depth_m"], cond, rng)
    disp = D.predict(rgb, long_side=252)
    est_z = float(est.pos_m[2])
    flat = flat_ground_depth(MONO_CAM, look_rotation(float(est.euler_rad()[2]), MONO_PITCH_RAD), est_z)
    fit = D.fit_disparity(disp, flat, D.ground_mask(flat, 5.0, 45.0))
    if fit is None:
        return np.zeros((0, 3)), None
    z = D.to_metres(disp, *fit, max_m=A.RANGE_M + 10.0)
    reach = A.sensor_range_m(cond)
    z = np.where(z <= reach, z, np.inf)
    pts = A.depth_points(z, np.asarray(est.pos_m, float), float(est.euler_rad()[2]), MONO_CAM, MONO_PITCH_RAD,
                         MONO_MIN_ABOVE_M)
    return pts, z


def _fly(scenario: str, mode: str, weather: str, speed: float, seed: int) -> dict:
    from backend.autonomy.live import MissionSim

    _, goal, cruise = SCENARIOS[scenario]
    rt = MissionSim(get_preset("basic"), seed=seed)
    rt.load_openworld(True)
    rt.cruise_m_s = speed
    cond = WEATHER[weather]
    if not cond.clear:
        rt.set_weather(**cond.to_dict())
    rng = np.random.default_rng(seed + 5)
    if mode == "map":
        rt.start_travel(goal[0], goal[1], scenario, mode="map")
    else:
        rt.start_travel(goal[0], goal[1], scenario, mode="blind" if mode == "blind" else "sense")
        rt.travel.cruise = cruise
        rt.travel.alt_target = cruise
    tr = rt.travel
    if mode == "mono":
        tr.mode = "sense"
        tr.sense = lambda *a, **k: None  # its own stereo camera is switched off: the mono camera feeds it below
    boxes = [b for b, _ in W.boxes_near(goal[0] / 2, goal[1] / 2, math.hypot(*goal) / 2 + 40.0)]
    centres = np.array([[(b.x_min + b.x_max) / 2, (b.y_min + b.y_max) / 2] for b in boxes]) if boxes else np.zeros((0, 2))
    tel = {k: [] for k in ("t_s", "x_m", "y_m", "z_m", "alt_target_m", "speed_m_s", "clearance_m", "free_m")}
    film, next_film, next_mono = [], 0.0, 0.0
    crashed, last_depth = None, None
    while rt.state.time_s < TIME_LIMIT_S:
        rt.advance(0.05)
        s, est = rt.state, rt.sim.estimate
        if mode == "mono" and rt.travel is tr and tr.phase == "cruise" and s.time_s >= next_mono:
            next_mono = s.time_s + 1.0 / MONO_HZ
            pts, last_depth = _mono_points(s, est, cond, rng)
            tr.add_points(pts, s.time_s, est.pos_m, A.sensor_range_m(cond))
        hit = [n for n in rt.notices if n.startswith(("💥", "💦"))]
        if hit:
            crashed = hit[0]
            break
        if rt.travel is None:
            break
        if round(s.time_s / 0.05) % 2 == 0:  # 10 Hz telemetry
            p = s.pos_m
            clear = math.inf
            if len(centres):
                near = np.argsort(np.hypot(centres[:, 0] - p[0], centres[:, 1] - p[1]))[:12]
                for i in near:
                    b = boxes[i]
                    dz = max(0.0, float(p[2]) - b.height_m)
                    clear = min(clear, math.hypot(b.distance_2d(float(p[0]), float(p[1])), dz))
            tel["t_s"].append(round(s.time_s, 2))
            tel["x_m"].append(round(float(p[0]), 2))
            tel["y_m"].append(round(float(p[1]), 2))
            tel["z_m"].append(round(float(p[2]), 2))
            tel["alt_target_m"].append(round(float(getattr(tr, "alt_target", getattr(getattr(tr, "p", None), "cruise_alt_m", 0.0))), 2))
            tel["speed_m_s"].append(round(float(np.hypot(*s.vel_m_s[:2])), 2))
            tel["clearance_m"].append(None if not math.isfinite(clear) else round(clear, 2))
            f = getattr(tr, "free_m", math.inf)
            tel["free_m"].append(None if not math.isfinite(f) else round(f, 1))
        if mode in ("sense", "mono") and s.time_s >= next_film and tr.phase == "cruise":
            next_film = s.time_s + FILM_EVERY_S
            d = last_depth if mode == "mono" else tr.depth
            if d is not None and len(film) < 120:
                from backend.vision.depth import depth_byte_image
                import base64
                img = depth_byte_image(d, A.RANGE_M)
                film.append({"w": img.shape[1], "h": img.shape[0], "colormap": "depth",
                             "caption": f"{s.time_s:.1f} s · {getattr(tr, 'msg', '')[:70]}",
                             "image": base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii")})
    outcome = "crashed" if crashed else ("arrived" if tr.phase == "arrived" else
                                          "stopped" if getattr(tr, "state", "") == "failed" else "timeout")
    seen = tr.memory.points() if hasattr(tr, "memory") else np.zeros((0, 3))
    return {"tel": tel, "outcome": outcome, "crash": crashed, "time_s": (tr.arrived_s or rt.state.time_s) - (tr.started_s or 0.0),
            "decisions": list(getattr(tr, "decisions", [])), "seen": seen, "film": film, "boxes": boxes,
            "plan_alt": getattr(getattr(tr, "p", None), "cruise_alt_m", None), "goal": goal}


def run(params: dict, seed: int) -> RunResult:
    scen, mode, weather, speed = params["scenario"], params["mode"], params["weather"], float(params["speed_m_s"])
    if mode == "mono":
        from backend.vision import depth as D
        ok, why = D.available()
        if not ok:
            raise ValueError(f"The mono (AI depth) camera needs Depth Anything: {why}")
    f = _fly(scen, mode, weather, speed, seed)
    tel = f["tel"]
    xs, ys = np.array(tel["x_m"]), np.array(tel["y_m"])
    flown = float(np.sum(np.hypot(np.diff(xs), np.diff(ys)))) if len(xs) > 1 else 0.0
    straight = math.hypot(*f["goal"])
    clears = [c for c in tel["clearance_m"] if c is not None]
    counts = {k: sum(1 for _, s in f["decisions"] if s == k) for k in ("round", "over", "peek", "stuck")}
    metrics = {"outcome": f["outcome"], "arrived": f["outcome"] == "arrived", "time_s": round(f["time_s"], 1),
               "flown_m": round(flown, 0), "straight_m": round(straight, 0),
               "extra_pct": round(100.0 * (flown / straight - 1.0), 1) if f["outcome"] == "arrived" else None,
               "max_alt_m": round(max(tel["z_m"]) if tel["z_m"] else 0.0, 1),
               "min_clearance_m": round(min(clears), 2) if clears else None, "seen_cubes": int(len(f["seen"])),
               **{f"n_{k}": v for k, v in counts.items()}, "plan_alt_m": f["plan_alt"]}
    title, goal, cruise = SCENARIOS[scen]
    gx, gy = goal
    route_boxes = [b for b in f["boxes"] if _seg_dist(b, gx, gy) < 30.0][:200]
    seen = f["seen"]
    if len(seen) > 400:
        seen = seen[np.random.default_rng(0).choice(len(seen), 400, replace=False)]
    r = RunResult(run_type="sense_and_avoid", config={}, env={}, seed=seed,
                  scenario={"scenario": title, "mode": mode, "weather": weather, "speed_m_s": speed,
                            "decisions": f["decisions"][:40], "crash": f["crash"]},
                  telemetry=tel, metrics=metrics)
    r.summary = summarise(params, metrics, f)
    r.try_next = suggestions(params, metrics)
    plots = [
        Plot("map", "Top-down: the way it flew", "north y (m)",
             "Solid = where it flew. Dashed = the straight line to the goal. Grey boxes = what's really there (the drone "
             "only knew them in 'map' mode). Dots = the cubes its camera saw and remembered.",
             (Series("x_m", "flown path"), Series("y_m", "flown path")), kind="map",
             extra={"estimate": [[0.0, gx], [0.0, gy]], "estimate_label": "straight line to the goal",
                    "tags": [[round(float(p[0]), 1), round(float(p[1]), 1)] for p in seen], "tags_label": "what the camera saw",
                    "obstacles": [{"x_min": b.x_min, "x_max": b.x_max, "y_min": b.y_min, "y_max": b.y_max, "height_m": b.height_m}
                                  for b in route_boxes],
                    "planned_route": [], "waypoints": [[0.0, 0.0], [gx, gy]], "safety_zone_m": 0.0}),
        Plot("alt", "Height", "height (m)",
             "How high it flew, and the height it was aiming for. 'Map' picks one safe height before it sets off; "
             "eyes-only starts at the cruise height and climbs only for wide things it sees in the way.",
             (Series("z_m", "height"), Series("alt_target_m", "aiming for", style="dashed"))),
        Plot("clear", "How close did it come?", "metres / m/s",
             "Clearance = distance from the drone to the nearest obstacle (0 = touching). Clear ahead = what the camera "
             "says is free where it's going (empty = nothing seen). Speed drops when the clear distance gets short.",
             (Series("clearance_m", "clearance (m)"), Series("free_m", "clear ahead (m)", style="points"),
              Series("speed_m_s", "speed (m/s)", style="dashed"))),
    ]
    if f["film"]:
        plots.append(Plot("film", "What the depth camera saw", "",
                          "The forward depth picture twice a second (bright = near). The caption is what it was doing.",
                          (), kind="images", extra={"frames": f["film"], "video": True, "fps": 4}))
    r.plots = plots_to_dicts(*plots)
    return r


def _seg_dist(b, gx: float, gy: float) -> float:
    cx, cy = (b.x_min + b.x_max) / 2, (b.y_min + b.y_max) / 2
    L2 = gx * gx + gy * gy
    s = max(0.0, min(1.0, (cx * gx + cy * gy) / L2))
    return math.hypot(cx - s * gx, cy - s * gy)


def summarise(p: dict, m: dict, f: dict) -> list[str]:
    mode = p["mode"]
    name = {"map": "With the map", "sense": "Eyes only (stereo depth camera)", "mono": "Eyes only (one camera + AI depth)",
            "blind": "Blind (no map, no camera)"}[mode]
    lines = []
    if m["outcome"] == "arrived":
        lines.append(f"{name}: arrived in {m['time_s']:.0f} s, {m['flown_m']:.0f} m flown for {m['straight_m']:.0f} m in a "
                     f"straight line ({m['extra_pct']:+.0f} %), highest {m['max_alt_m']:.0f} m.")
    elif m["outcome"] == "crashed":
        lines.append(f"{name}: 💥 crashed: {f['crash']}")
    elif m["outcome"] == "stopped":
        lines.append(f"{name}: it stopped and gave up: it couldn't see a way.")
    else:
        lines.append(f"{name}: still not there after {TIME_LIMIT_S:.0f} s.")
    if mode == "map":
        lines.append(f"It knew everything before it set off, so it chose {m['plan_alt_m']:.0f} m (over everything on the way "
                     "that isn't too tall) and went round anything taller. Real drones rarely have such a map.")
    elif mode == "blind":
        lines.append("No map and no eyes: it flies straight at the cruise height and hits whatever is taller.")
    else:
        bits = []
        if m["n_round"]:
            bits.append(f"went round {m['n_round']}×")
        if m["n_over"]:
            bits.append(f"climbed over {m['n_over']}×")
        if m["n_peek"]:
            bits.append(f"climbed to look {m['n_peek']}×")
        lines.append(("It " + ", ".join(bits) + ". ") if bits else "Nothing got in the way at its height. ")
        lines.append("The rule: thin things (masts, towers) are cheaper to go round; wide things (a row of trees, a wall) "
                     "are cheaper to climb over, if the top is in sight and under the 50 m limit.")
        if m["min_clearance_m"] is not None:
            lines.append(f"Closest it came to anything: {m['min_clearance_m']:.1f} m.")
        if mode == "mono":
            lines.append("One camera can't measure distance by itself: the AI guesses relative depth, and the flat ground "
                         "in view (the drone knows its height) turns that into metres. Thin poles are the hardest.")
        if p["weather"] != "clear":
            lines.append(f"In {p['weather']} it sees only {A.sensor_range_m(WEATHER[p['weather']]):.0f} m, so it never flies "
                         "faster than it can stop within that.")
    return lines


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    for mode, text in (("sense", "Same trip with eyes only (no map)."), ("blind", "Same trip blind: no map, no camera."),
                       ("mono", "One ordinary camera + AI depth instead of stereo."), ("map", "Same trip with the map.")):
        if p["mode"] != mode:
            out.append(try_next(text, mode=mode))
    if p["mode"] in ("sense", "mono") and p["weather"] == "clear":
        out.insert(1, try_next("In fog: it sees only 13 m.", weather="fog"))
    return out[:4]


EXPERIMENT = Experiment(
    id="sense_and_avoid",
    number=21,
    title="Map vs eyes (sense and avoid)",
    objective="Fly past a tall obstacle without a map: see it with a depth camera, brake, then climb over or go round.",
    concept=(
        "With a map, the safe way is planned before take-off. Without one, the drone must SEE obstacles in time to stop: "
        "never fly faster than you can stop within what you can see (v² = 2·a·d).",
        "A depth camera gives distance per pixel: stereo (two cameras) directly, one camera only with an AI guess "
        "scaled by something it knows (the ground). Pixels above the ground become remembered obstacle cubes.",
        "Thin and tall: go round. Wide and low: climb over. Can't see the top: climb to look.",
    ),
    params=(
        Param("scenario", "Trip", "", "mast", "What stands in the way.",
              options=tuple((k, v[0]) for k, v in SCENARIOS.items())),
        Param("mode", "Navigation", "", "sense", "What it knows about the world.",
              options=(("sense", "👁 eyes only: stereo depth"), ("mono", "👁 eyes only: 1 camera + AI depth"),
                       ("map", "🗺 the map"), ("blind", "🙈 blind"))),
        Param("weather", "Weather", "", "clear", "Fog and dusk shorten how far the camera sees.",
              options=(("clear", "clear"), ("fog", "fog (40 m)"), ("dusk", "dusk"))),
        Param("speed_m_s", "Speed", "m/s", 8.0, "Cruise speed.", 4.0, 12.0, 1.0),
    ),
    key_metrics=(
        Metric("outcome", "Result", "", 0),
        Metric("time_s", "Time", "s", 0),
        Metric("extra_pct", "Extra distance", "%", 0),
        Metric("min_clearance_m", "Closest to anything", "m", 1),
    ),
    learn_slug="42-sense-and-avoid",
    runner=run,
)
