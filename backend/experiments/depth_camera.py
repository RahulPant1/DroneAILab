"""Experiment 14: Depth from one camera. A real-world AI model (Depth Anything V2 small) guesses how far everything is
from a single picture; the ground in view turns its guess into metres; a simple rule brakes before the obstacle."""

from __future__ import annotations

import math

import numpy as np

from backend.autonomy.explore import WORLDS
from backend.sim.runner import RunResult
from backend.vision import depth as D
from backend.vision.render import Camera, flat_ground_depth, look_rotation, render, to_uint8

from .base import Experiment, ExperimentError, Metric, Param, Plot, Series, plots_to_dicts, try_next

CAMERA = Camera(320, 240, 70.0)
SPEED_M_S = 1.0
HEIGHT_M = 1.5
STEP_S = 0.5
END_M = 0.6  # the approach ends this far from the obstacle
SCENES = {
    # world, start (x, y), heading (deg, counter-clockwise from east), what it flies at
    "forest": ("forest", (2.0, 2.0), 45.0, "the trees"),
    "building": ("rooms", (8.5, 1.0), 90.0, "the cupboard at the end of the hall"),
}
SHOW_FRAMES = 3


def _b64(a: np.ndarray) -> str:
    import base64
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode("ascii")


_DEPTH_STOPS = [(0.0, (20, 24, 82)), (0.35, (64, 67, 170)), (0.6, (205, 70, 120)), (0.85, (250, 170, 50)), (1.0, (252, 250, 180))]


def _depth_rgb(b: np.ndarray) -> np.ndarray:
    """The Lab's 'depth' colours (frontend PALETTES.depth) for a byte image: 0 = black, 1..255 = far..near."""
    v = (b.astype(float) - 1) / 254
    xs = [s for s, _ in _DEPTH_STOPS]
    out = np.stack([np.interp(v, xs, [c[k] for _, c in _DEPTH_STOPS]) for k in range(3)], axis=-1)
    out[b == 0] = (8, 10, 16)
    return out.astype(np.uint8)


def run(params: dict, seed: int) -> RunResult:
    ok, why = D.available()
    if not ok:
        raise ExperimentError(why)
    world_id, (x0, y0), heading_deg, target = SCENES[params["scene"]]
    walls = WORLDS[world_id].walls
    z = HEIGHT_M
    yaw = math.radians(heading_deg)
    R = look_rotation(yaw, -math.radians(params["tilt_deg"]))
    flat = flat_ground_depth(CAMERA, R, z)
    rng = np.random.default_rng(seed)
    # How far the straight line goes before hitting something at the camera's height (the true answer key).
    level = render(Camera(9, 9, 2.0), (x0, y0, z), look_rotation(yaw, 0.0), walls)["depth_m"]
    run_len = float(np.min(level)) - END_M
    if not math.isfinite(run_len) or run_len < 1.0:
        raise ExperimentError("Nothing ahead to fly at from there.")
    t_s, xs, ys, true_ahead, cam_ahead, abs_rel, refused, frames = [], [], [], [], [], [], [], []
    stop_t = stop_true = None
    n = int(run_len / (SPEED_M_S * STEP_S)) + 1
    for k in range(n):
        t = k * STEP_S
        d = min(t * SPEED_M_S, run_len)
        x, y = x0 + d * math.cos(yaw), y0 + d * math.sin(yaw)
        shot = render(CAMERA, (x, y, z), R, walls, seed=1, rng=rng)
        disp = D.predict(shot["rgb"])
        valid = np.isfinite(shot["depth_m"]) & (shot["depth_m"] < 60)
        if params["scale"] == "truth":
            fit = D.fit_disparity(disp, shot["depth_m"], valid, robust=False)
            cal = {"ok": fit is not None, "a": fit and fit[0], "b": fit and fit[1], "why": "fit failed"}
        else:
            cal = D.ground_calibrate(disp, flat)
        est = D.to_metres(disp, cal["a"], cal["b"]) if cal["ok"] else None
        ta = D.obstacle_ahead(shot["depth_m"], flat)
        ca = D.obstacle_ahead(est, flat) if est is not None else None
        t_s.append(round(t, 3))
        xs.append(round(x, 3))
        ys.append(round(y, 3))
        true_ahead.append(None if ta is None else round(ta, 3))
        cam_ahead.append(None if ca is None else round(ca, 3))
        abs_rel.append(D.errors(est, shot["depth_m"], valid)["abs_rel"] if est is not None else None)
        refused.append(0.0 if cal["ok"] else 1.0)
        if stop_t is None and (not cal["ok"] or (ca is not None and ca < params["stop_m"])):
            stop_t, stop_true = t, ta
        frames.append((t, shot, est, cal))
    picks = sorted({0, len(frames) // 2, len(frames) - 1})[:SHOW_FRAMES]
    max_m = 25.0
    shown = []
    for i in picks:
        t, shot, est, cal = frames[i]
        h, w = CAMERA.height, CAMERA.width
        label = f"{t:.1f} s · {true_ahead[i] or 0:.1f} m to go"
        shown.append({"w": w, "h": h, "colormap": "rgb", "image": _b64(to_uint8(shot["rgb"])), "caption": f"camera · {label}"})
        if est is not None:
            shown.append({"w": w, "h": h, "colormap": "depth", "image": _b64(D.depth_byte_image(est, max_m)),
                          "caption": f"AI depth (AbsRel {abs_rel[i]:.2f})"})
        else:
            shown.append({"w": w, "h": h, "colormap": "depth", "image": _b64(np.zeros((h, w), np.uint8)),
                          "caption": "AI depth: can't scale it (" + cal["why"].split(" (")[0] + ")"})
        shown.append({"w": w, "h": h, "colormap": "depth", "image": _b64(D.depth_byte_image(shot["depth_m"], max_m)),
                      "caption": "true depth"})
    film = []
    for (t, shot, est, cal), ta in zip(frames, true_ahead):
        left = to_uint8(shot["rgb"])[::2, ::2]
        right = _depth_rgb(D.depth_byte_image(est, max_m))[::2, ::2] if est is not None else np.zeros_like(left)
        pic = np.concatenate([left, right], axis=1)
        film.append({"w": int(pic.shape[1]), "h": int(pic.shape[0]), "colormap": "rgb", "image": _b64(pic),
                     "caption": f"{t:.1f} s · {ta or 0:.1f} m to go · " + ("AI depth" if est is not None else "can't scale the AI depth")})
    rels = [v for v in abs_rel if v is not None]
    pairs = [(c, t) for c, t in zip(cam_ahead, true_ahead) if c is not None and t is not None]
    metrics = {
        "median_abs_rel": round(float(np.median(rels)), 3) if rels else None,
        "ahead_error_m": round(float(np.median([abs(c - t) for c, t in pairs])), 2) if pairs else None,
        "refused": int(sum(refused)),
        "stopped_at_m": None if stop_true is None else round(stop_true, 2),
        "frames": len(frames),
    }
    r = RunResult(run_type="depth_camera", config={}, env={}, seed=seed,
                  scenario={"scene": params["scene"], "target": target, "stop_t_s": stop_t},
                  telemetry={"t_s": t_s, "x_m": xs, "y_m": ys, "true_ahead_m": true_ahead, "cam_ahead_m": cam_ahead,
                             "abs_rel": abs_rel, "refused": refused},
                  metrics=metrics)
    r.summary = summarise(params, r)
    r.try_next = suggestions(params, r)
    r.plots = plots_to_dicts(
        Plot("ahead", "How far is the obstacle?", "distance (m)",
             f"Flying at {SPEED_M_S:.0f} m/s straight at {target}. Solid = the true distance to the nearest thing ahead; "
             "dots = what the camera + AI said. Gaps = it couldn't put metres on its guess.",
             (Series("true_ahead_m", "true"), Series("cam_ahead_m", "camera + AI", style="points"))),
        Plot("abs_rel", "How wrong is the whole depth picture?", "error (share of the distance)",
             "AbsRel: the average error of every pixel as a share of its true distance (0.1 = 10 % off). "
             "Dashed line up at 1 = a frame it refused to scale.",
             (Series("abs_rel", "AbsRel", style="points"), Series("refused", "refused", style="dashed"))),
        Plot("frames", "What the camera saw, what the AI thought", "",
             "Each row: the picture, the AI's depth in metres, the true depth. Yellow = near (0.4 m), dark blue = far (25 m), black = sky.",
             (), kind="images", extra={"frames": shown}),
        Plot("film", "The whole approach as a film", "",
             "Every picture on the way in (left) and the AI's depth (right). Press play, or save it as a video.",
             (), kind="images", extra={"frames": film, "video": True, "fps": 2}),
    )  # fmt: skip
    return r


def summarise(p: dict, r: RunResult) -> list[str]:
    m = r.metrics
    lines = []
    if m["median_abs_rel"] is not None:
        lines.append(f"Depth Anything's picture was {m['median_abs_rel'] * 100:.0f} % off on a typical frame "
                     f"({'scaled with the TRUE depth: the best it could do' if p['scale'] == 'truth' else 'scaled using only the ground in view'}).")
    if m["ahead_error_m"] is not None:
        lines.append(f"Distance to the obstacle ahead: typically {m['ahead_error_m']:.2f} m off.")
    if m["refused"]:
        lines.append(f"{m['refused']} of {m['frames']} frames had too little ground in view to measure against, "
                     "so it refused to guess metres. That only happens close up: a good reason to brake.")
    if m["stopped_at_m"] is not None:
        lines.append(f"The camera brake (stop below {p['stop_m']:.1f} m, or when it can't tell) would have stopped it "
                     f"{m['stopped_at_m']:.2f} m from {r.scenario['target']}.")
    else:
        lines.append("The camera brake never triggered.")
    return lines


def suggestions(p: dict, r: RunResult) -> list[dict]:
    out = []
    if p["scale"] == "ground":
        out.append(try_next("Scale it with the TRUE depth instead: how good is the AI's shape on its own?", scale="truth"))
    else:
        out.append(try_next("Back to what a real drone can do: scale from the ground.", scale="ground"))
    if p["tilt_deg"] < 15:
        out.append(try_next("Tilt the camera down 20°: more ground to measure against.", tilt_deg=20.0))
    else:
        out.append(try_next("Camera level (0°): only the far ground is in view.", tilt_deg=0.0))
    out.append(try_next("Same in the other world.", scene="building" if p["scene"] == "forest" else "forest"))
    out.append(try_next("Brake earlier: below 2.5 m.", stop_m=2.5))
    return out[:4]


EXPERIMENT = Experiment(
    id="depth_camera",
    number=14,
    title="Depth from one camera (AI)",
    objective="Can one camera, with a real AI depth model, tell how far the obstacle ahead is, and stop in time?",
    concept=(
        "Depth Anything V2 (a real model, 25 M parameters, running on this laptop's CPU) guesses depth from ONE picture.",
        "Its guess has no units: a toy house close up and a real one far away look the same. It needs one known distance.",
        "The drone knows its height and tilt, so it knows how far the flat ground ahead is: that sets the scale.",
    ),
    params=(
        Param("scene", "Where", "", "forest", "What it flies at.", options=(("forest", "Forest: trees"), ("building", "Building: down the hall"))),
        Param("scale", "Metres from", "", "ground", "How the AI's unit-less guess is turned into metres.",
              options=(("ground", "The ground in view (real drone)"), ("truth", "The true depth (simulator only)"))),
        Param("tilt_deg", "Camera tilt down", "°", 10.0, "How far the camera looks down.", 0.0, 30.0, 1.0),
        Param("stop_m", "Brake below", "m", 1.5, "The camera brake stops when the obstacle is closer than this.", 0.5, 3.0, 0.1),
    ),
    key_metrics=(
        Metric("median_abs_rel", "Depth error (AbsRel)", "", 2),
        Metric("ahead_error_m", "Obstacle distance error", "m", 2),
        Metric("stopped_at_m", "Brake stopped it at", "m", 2),
        Metric("refused", "Frames it couldn't scale", "", 0),
    ),
    learn_slug="32-real-world-vision",
    runner=run,
)
