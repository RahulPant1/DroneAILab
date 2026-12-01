"""Experiment 15: Photogrammetry. Survey photos of the hill valley -> COLMAP -> where each photo was taken and a 3D map
of the ground, graded against the truth. A good map is saved as terrain 'photomap' you can then fly over."""

from __future__ import annotations

import base64

import numpy as np

from backend.sim.runner import RunResult
from backend.vision import photogrammetry as P
from backend.vision.render import render, to_uint8

from .base import Experiment, ExperimentError, Metric, Param, Plot, Series, plots_to_dicts, try_next

SAVE_MIN_COVERAGE = 0.8
OVERLAPS = {"high": (0.85, 0.7), "normal": (0.75, 0.6), "low": (0.5, 0.3)}  # forward, side


def _b64(a: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode("ascii")


def _height_frame(grid: np.ndarray, lo: float, hi: float, caption: str) -> dict:
    """North-up picture of a height grid: 1-255 = low..high, 0 = no data."""
    g = np.flipud(grid)  # row 0 = north for drawing
    img = np.where(np.isnan(g), 0, 1 + 254 * np.clip((g - lo) / max(hi - lo, 1e-6), 0, 1)).astype(np.uint8)
    return {"w": int(g.shape[1]), "h": int(g.shape[0]), "colormap": "height", "image": _b64(img), "caption": caption}


def _error_frame(err: np.ndarray, span: float, caption: str) -> dict:
    """128 = right, above = too high, below = too low; 0 = no data."""
    e = np.flipud(err)
    img = np.where(np.isnan(e), 0, np.clip(128 + 127 * e / span, 1, 255)).astype(np.uint8)
    return {"w": int(e.shape[1]), "h": int(e.shape[0]), "colormap": "diff", "image": _b64(img), "caption": caption}


def run(params: dict, seed: int) -> RunResult:
    ok, why = P.available()
    if not ok:
        raise ExperimentError(why)
    try:
        front, side = OVERLAPS[params["overlap"]]
        res = P.survey_and_map(alt_m=params["alt_m"], front_overlap=front, side_overlap=side, gps_sigma_m=params["gps_m"],
                               calibrated=params["camera"] == "calibrated", seed=seed)
    except ValueError as exc:
        raise ExperimentError(str(exc)) from None
    photos = res.pop("photo_list")
    placed = res.get("placed", {})
    names = [p.name for p in photos]
    est = [placed.get(n) for n in names]
    telemetry = {
        "t_s": [float(i) for i in range(len(photos))],
        "x_m": [round(float(p.pos_m[0]), 3) for p in photos],
        "y_m": [round(float(p.pos_m[1]), 3) for p in photos],
        "tag_err_m": [round(float(np.linalg.norm(p.geotag_m - p.pos_m)), 3) for p in photos],
        "placed_err_m": [None if e is None else round(float(np.linalg.norm(e - p.pos_m)), 3) for p, e in zip(photos, est)],
    }
    metrics = {k: res.get(k) for k in ("registered", "points", "tag_error_m", "placed_error_m", "grid_err_m",
                                       "height_bias_m", "grid_coverage", "focal_px")}
    metrics["photos"] = len(photos)
    metrics["seconds"] = round(sum(res["times_s"].values()), 1)
    saved = False
    if "grid" in res and res["grid_coverage"] >= SAVE_MIN_COVERAGE:
        P.save_as_terrain(res)
        saved = True
    r = RunResult(run_type="photogrammetry", config={}, env={}, seed=seed,
                  scenario={"times_s": res["times_s"], "saved_terrain": saved, "error": res.get("error"),
                            "true_focal_px": round(P.PHOTO_CAMERA.focal_px, 1)},
                  telemetry=telemetry, metrics=metrics)
    frames = []
    if "grid" in res:
        tg = res["true_grid"]
        lo, hi = float(np.min(tg)), float(np.max(tg))
        frames = [_height_frame(tg, lo, hi, f"true ground ({lo:.0f} to {hi:.0f} m)"),
                  _height_frame(res["grid"], lo, hi, f"COLMAP's map ({res['points']} points)"),
                  _error_frame(res["grid"] - tg, 2.0, f"error: red = too high, blue = too low (±2 m); median {res['grid_err_m']} m")]
    samples = []
    for i in (0, len(photos) // 2):
        shot = render(P.PHOTO_CAMERA, photos[i].pos_m, photos[i].R_wc, terrain=_terrain(), seed=seed)["rgb"][::2, ::2]
        samples.append({"w": shot.shape[1], "h": shot.shape[0], "colormap": "rgb", "image": _b64(to_uint8(shot)),
                        "caption": f"photo {i + 1} of {len(photos)}"})
    ext = [[round(float(p.pos_m[0]), 2), round(float(p.pos_m[1]), 2), float(params["alt_m"]), round(_yaw(p), 3)] for p in photos]
    placed_xy = [e for e in est if e is not None]
    r.summary = summarise(params, r)
    r.try_next = suggestions(params, r)
    r.plots = plots_to_dicts(
        Plot("map", "Where the photos were taken", "north y (m)",
             "Solid = the true flight line, the rectangles = each photo's patch of ground. Dashed = where COLMAP put the "
             "photos (after lining them up with the GPS tags). Orange dots = the GPS tags themselves.",
             (Series("x_m", "true"), Series("y_m", "true")), kind="map",
             extra={"photos": ext,
                    "estimate": [[round(float(e[0]), 3) for e in placed_xy], [round(float(e[1]), 3) for e in placed_xy]],
                    "tags": [[round(float(p.geotag_m[0]), 2), round(float(p.geotag_m[1]), 2)] for p in photos]}),
        Plot("pos_err", "How far off is each photo's position?", "error (m)",
             "Per photo: its GPS tag's error, and the error of the position COLMAP found for it. The fit uses ALL the "
             "tags at once, so their errors mostly cancel.",
             (Series("tag_err_m", "GPS tag", style="points"), Series("placed_err_m", "COLMAP + GPS fit", style="points"))),
        Plot("heights", "The ground: truth, COLMAP's map, and the difference", "",
             "Top-down, north up. Light = high, dark = low. Black = no points there (not enough overlap).",
             (), kind="images", extra={"frames": frames}),
        Plot("photos", "Two of the photos", "", "What the down camera saw (shown at half size).",
             (), kind="images", extra={"frames": samples}),
    )  # fmt: skip
    return r


def _terrain():
    from backend.sim.terrain import hills
    return hills()


def _yaw(p) -> float:
    fwd = p.R_wc[:, 1] * -1  # top of the picture = -down axis
    return float(np.arctan2(fwd[1], fwd[0]))


def summarise(p: dict, r: RunResult) -> list[str]:
    m, s = r.metrics, r.scenario
    if s.get("error") or not m.get("registered"):
        return [s.get("error") or "COLMAP couldn't build a map."]
    lines = [f"COLMAP placed {m['registered']} of {m['photos']} photos and triangulated {m['points']:,} ground points "
             f"in {m['seconds']:.0f} s on the CPU."]
    lines.append(f"The GPS tags were {m['tag_error_m']:.2f} m off on average; the positions COLMAP found (lined up with "
                 f"all the tags at once) were {m['placed_error_m']:.2f} m off.")
    lines.append(f"Ground heights: typically {m['grid_err_m']:.2f} m off, {m['grid_coverage'] * 100:.0f} % of the area mapped.")
    if abs(m["height_bias_m"] or 0) >= 0.2:
        lines.append(f"Most of that is one shift: the whole map sits {abs(m['height_bias_m']):.2f} m too "
                     f"{'low' if m['height_bias_m'] < 0 else 'high'}, the average of the GPS tags' height errors. "
                     "Shape is from the photos; position is only as good as the GPS.")
    if p["camera"] == "self":
        lines.append(f"It wasn't told the lens: it worked out a focal length of {m['focal_px']:.1f} px "
                     f"(the true one is {s['true_focal_px']:.1f}).")
    if s.get("saved_terrain"):
        lines.append("Saved as terrain 'Mapped from survey photos': pick it in the terrain list and fly over your map.")
    return lines


def suggestions(p: dict, r: RunResult) -> list[dict]:
    out = []
    if p["gps_m"] > 0.1:
        out.append(try_next("RTK GPS (2 cm) tags: how good does the map get?", gps_m=0.02))
    else:
        out.append(try_next("Back to normal GPS (1 m).", gps_m=1.0))
    if p["overlap"] != "low":
        out.append(try_next("Cut the overlap to save photos: 50 % / 30 %.", overlap="low"))
    else:
        out.append(try_next("Proper overlap again: 75 % / 60 %.", overlap="normal"))
    if p["camera"] == "calibrated":
        out.append(try_next("Don't tell COLMAP the lens: can it work it out?", camera="self"))
    out.append(try_next("Fly higher (60 m): fewer photos.", alt_m=60.0))
    return out[:4]


EXPERIMENT = Experiment(
    id="photogrammetry",
    number=15,
    title="Photos to a 3D map (COLMAP)",
    objective="Turn a drone's survey photos into a 3D map of the ground with COLMAP, the tool real mappers use.",
    concept=(
        "Find the same little patches in many photos; each one seen from two places can be triangulated into 3D.",
        "Photos alone give shape but no metres or north: the photos' GPS tags fix scale, position and direction.",
        "Overlap is everything: every spot must be in several photos. 70-80 % forward, 60 % to the side is normal.",
    ),
    params=(
        Param("alt_m", "Height", "m", 40.0, "Height above the take-off spot.", 30.0, 70.0, 5.0),
        Param("overlap", "Overlap", "", "normal", "How much each photo shares with the next one (forward / side).",
              options=(("high", "High: 85 % / 70 %"), ("normal", "Normal: 75 % / 60 %"), ("low", "Low: 50 % / 30 %"))),
        Param("gps_m", "GPS error", "m", 1.0, "Error of each photo's GPS tag (1 σ; height 1.5 ×). RTK ≈ 0.02.", 0.02, 3.0, 0.01),
        Param("camera", "Lens", "", "calibrated", "Does COLMAP know the focal length?",
              options=(("calibrated", "Known (calibrated)"), ("self", "Work it out"))),
    ),
    key_metrics=(
        Metric("registered", "Photos placed", "", 0),
        Metric("placed_error_m", "Photo position error", "m", 2),
        Metric("grid_err_m", "Ground height error", "m", 2),
        Metric("grid_coverage", "Area mapped", "", 2),
    ),
    learn_slug="32-real-world-vision",
    runner=run,
)
