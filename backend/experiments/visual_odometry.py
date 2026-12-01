"""Experiment 16: Visual odometry. No GPS at all: a downward camera watches the ground slide past, a rangefinder gives
the height, and the EKF turns that into a velocity (optical flow) or a position (keyframe VO). Compared, in the same
wind, with dead reckoning on the IMU alone."""

from __future__ import annotations

import base64
import math

import numpy as np

from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.environment import EnvConfig
from backend.sim.physics import State
from backend.sim.runner import RunResult, run_headless
from backend.sim.sensors import SensorConfig
from backend.vision import flow as F
from backend.vision.render import to_uint8

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

WIND = EnvConfig(wind_speed_m_s=2.0, wind_direction_deg=30.0, gust_std_m_s=0.5)
HOVER_S = 60.0
SQUARE_M = 10.0
SQUARE_SPEED_M_S = 1.5
SQUARE_LAPS = 2
START_HOLD_S = 4.0
END_HOLD_S = 6.0
FRAME_TIMES_S = (3.0, 20.0, 40.0)


def _square_path() -> np.ndarray:
    corners = [(0.0, 0.0), (SQUARE_M, 0.0), (SQUARE_M, SQUARE_M), (0.0, SQUARE_M)] * SQUARE_LAPS + [(0.0, 0.0)]
    return np.array(corners)


def _reference(flight: str, h: float):
    """Where the drone should be at time t: hold at home, or fly the square (laps) at a steady speed, then hold."""
    if flight == "hover":
        return lambda t: (0.0, 0.0), HOVER_S, 0.0
    pts = _square_path()
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    length = float(cum[-1])

    def at(t: float) -> tuple[float, float]:
        s = min(max(t - START_HOLD_S, 0.0) * SQUARE_SPEED_M_S, length)
        k = min(int(np.searchsorted(cum, s, side="right")) - 1, len(seg) - 1)
        a = (s - cum[k]) / seg[k]
        p = pts[k] + a * (pts[k + 1] - pts[k])
        return float(p[0]), float(p[1])

    return at, START_HOLD_S + length / SQUARE_SPEED_M_S + END_HOLD_S, length


def _fly(method: str, surface: str, h: float, flight: str, seed: int) -> tuple[RunResult, F.FlowNav, list]:
    nav = F.FlowNav(method, surface, seed=seed)
    ref, duration, _ = _reference(flight, h)
    shots: list = []
    film: list = []

    def before(sim) -> None:
        sim.sensors.gps_ok = False  # indoors / jammed: no GPS from the start
        k = nav.n_frames
        nav.before_step(sim)
        if nav.n_frames != k and shots_due(sim.state.time_s):
            shots.append((sim.state.time_s, nav.last_img.copy(), nav.quality, nav.shift_px))
        if nav.n_frames != k and nav.n_frames % 10 == 0:  # the film: every 10th picture (2 a second)
            film.append((sim.state.time_s, nav.last_img.copy(), nav.quality))

    def shots_due(t: float) -> bool:
        return len(shots) < len(FRAME_TIMES_S) and t >= FRAME_TIMES_S[len(shots)]

    def extra(sim) -> dict:
        return {"quality": min(nav.quality, 300.0), "quality_min": F.QUALITY_MIN, "used": 1.0 if nav.ok else 0.0,
                "range_m": nav.range_m if nav.range_m is not None else 0.0,
                "flow_vx_m_s": float(nav.measured_vel[0]), "flow_vy_m_s": float(nav.measured_vel[1])}

    def setpoint(t: float) -> Setpoint:
        x, y = ref(t)
        return Setpoint(armed=True, alt_m=h, position_control=True, x_m=x, y_m=y)

    cfg = get_preset("basic")
    r = run_headless(cfg, setpoint, duration, seed, initial_state=State.hovering(cfg, h), run_type="visual_odometry",
                     env=WIND, sensors=SensorConfig(enabled=True, estimator="ekf"), before_step=before,
                     extra_channels=extra)
    T = r.telemetry
    err = np.hypot(np.subtract(T["x_est_m"], T["x_m"]), np.subtract(T["y_est_m"], T["y_m"]))
    T["est_err_m"] = [round(float(v), 4) for v in err]
    want = np.array([ref(t) for t in T["t_s"]])
    T["off_m"] = [round(float(v), 4) for v in np.hypot(np.subtract(T["x_m"], want[:, 0]), np.subtract(T["y_m"], want[:, 1]))]
    r.scenario["film"] = film
    return r, nav, shots


def _frame(t: float, img: np.ndarray, q: float, shift: tuple[float, float]) -> dict:
    big = np.kron(to_uint8(img), np.ones((3, 3), dtype=np.uint8))  # 64 -> 192 px, sharp pixels
    rgb = np.repeat(big[:, :, None], 3, axis=2)
    ok = "tracked" if q >= F.QUALITY_MIN else "NOT tracked"
    return {"w": int(rgb.shape[1]), "h": int(rgb.shape[0]), "colormap": "rgb",
            "image": base64.b64encode(np.ascontiguousarray(rgb).tobytes()).decode("ascii"),
            "caption": f"t = {t:.0f} s · slid {shift[0]:+.1f}, {shift[1]:+.1f} px · quality {q:.0f} ({ok})"}


def run(params: dict, seed: int) -> RunResult:
    method, surface, flight = params["method"], params["surface"], params["flight"]
    h = float(params["height_m"])
    base_method = "none" if method != "none" else "flow"
    r, nav, shots = _fly(method, surface, h, flight, seed)
    b, bnav, _ = _fly(base_method, surface, h, flight, seed)
    n = len(r.telemetry["t_s"])
    for src, dst in (("est_err_m", "base_err_m"), ("off_m", "base_off_m"), ("x_m", "base_x_m"), ("y_m", "base_y_m")):
        vals = b.telemetry[src][:n]
        r.telemetry[dst] = vals + [None] * (n - len(vals))
    T = r.telemetry
    _, _, path_m = _reference(flight, h)
    err = np.asarray(T["est_err_m"])
    q = np.asarray(T["quality"])
    flown = float(np.sum(np.hypot(np.diff(T["x_m"]), np.diff(T["y_m"]))))
    r.metrics.update({
        "err_final_m": round(float(err[-1]), 2), "err_max_m": round(float(err.max()), 2),
        "drift_pct": round(100 * float(err[-1]) / max(flown, 1e-6), 1) if flight == "square" else None,
        "off_final_m": round(float(T["off_m"][-1]), 2),
        "base_err_final_m": round(float(T["base_err_m"][min(n, len(b.telemetry["t_s"])) - 1]), 2),
        "base_method": base_method, "flown_m": round(flown, 1),
        "quality_median": round(float(np.median(q[q > 0])) if (q > 0).any() else 0.0, 1),
        **{k: v for k, v in nav.stats().items()},
        "texture": round(F.texture_contrast(surface, h), 3),
    })
    r.scenario = {"method": method, "surface": surface, "height_m": h, "flight": flight,
                  "rangefinder_max_m": F.RANGEFINDER_MAX_M, "wind": WIND.to_dict(), **r.scenario}
    r.summary = summarise(params, r.metrics)
    r.try_next = suggestions(params, r.metrics)
    names = F.METHODS
    plots = [
        Plot("map", "Top-down: where it really flew, and where it thought it was", "north y (m)",
             "Solid = the real flight. Dashed = where the drone BELIEVED it was (the estimate it flies by). With a good "
             f"camera the two lie on top of each other. Points = the real flight with {names[base_method].lower()}.",
             (Series("x_m", names[method]), Series("y_m", names[method]),
              Series("base_x_m", names[base_method], style="points"), Series("base_y_m", names[base_method], style="points")),
             kind="map",
             extra={"obstacles": [], "waypoints": [[0.0, 0.0]], "safety_zone_m": 0.0,
                    "planned_route": _square_path().tolist() if flight == "square" else [],
                    "estimate": [T["x_est_m"][::5], T["y_est_m"][::5]]}),
        Plot("est_err", "How wrong is the drone about where it is?", "error (m)",
             "Distance between where it thinks it is and where it really is. There is no GPS to correct it: whatever "
             "the camera can't see adds up.",
             (Series("est_err_m", names[method]), Series("base_err_m", names[base_method]))),
        Plot("quality", "Can the camera see anything to track?", "match quality",
             f"How sharply two pictures line up (peak-to-sidelobe ratio). Below {F.QUALITY_MIN:g} (dashed) the "
             "measurement is thrown away: plain floors and blank walls look like noise. Moving water scores HIGH: it "
             "really does match, just not with the ground.",
             (Series("quality", "match quality"), Series("quality_min", "threshold", style="dashed"))),
    ]
    if method == "flow":
        plots.append(Plot("vel", "Measured vs true speed (east)", "velocity (m/s)",
                          "What the flow camera measured, against the truth. Over water the ripples' own drift is "
                          "added to everything it measures.",
                          (Series("vx_m_s", "true"), Series("flow_vx_m_s", "flow camera", style="points"))))
    film = r.scenario.pop("film", [])
    if film:
        plots.append(Plot("film", "The flow camera, the whole flight", "",
                          "What the 64 × 64 camera under the drone saw, twice a second. A low quality number = nothing "
                          "it could lock onto. Press play, or save it as a video.", (), kind="images",
                          extra={"video": True, "fps": 4, "frames": [
                              {"w": 64, "h": 64, "image": base64.b64encode(to_uint8(img).tobytes()).decode("ascii"),
                               "caption": f"{t:.1f} s · quality {q:.0f}" + ("" if q >= F.QUALITY_MIN else " (can't track)")}
                              for t, img, q in film]}))
    if shots:
        plots.append(Plot("frames", "What the flow camera saw (64 × 64 pixels)", "",
                          "A camera this small is enough: it only needs to tell how far the pattern slid between two "
                          "pictures, 1/20 s apart.", (), kind="images",
                          extra={"frames": [_frame(*s) for s in shots]}))
    r.plots = plots_to_dicts(*plots)
    return r


def summarise(p: dict, m: dict) -> list[str]:
    method, surface, h = p["method"], p["surface"], float(p["height_m"])
    base = F.METHODS[m["base_method"]].lower()
    what = "hovering for a minute" if p["flight"] == "hover" else f"flying {m['flown_m']:.0f} m around a square"
    lines = [f"No GPS, a 2 m/s gusty wind, {what} at {h:g} m over {surface}. At the end the drone was "
             f"{m['err_final_m']:.2f} m from where it thought it was ({m['err_max_m']:.2f} m at worst); with "
             f"{base} it was {m['base_err_final_m']:.2f} m off."]
    if method == "none":
        lines.append("With only the IMU, every tiny accelerometer and tilt error is integrated twice into position: "
                     "it grows and grows. That's why a drone without GPS needs another way to see its own movement.")
        return lines
    if surface == "carpet":
        lines.append(f"The plain carpet gave the camera nothing to lock onto: {m['low_quality_pct']:.0f} % of the "
                     "pictures failed the quality test and were thrown away, so it was dead reckoning after all. At "
                     "least it KNEW: the quality number told it. Real indoor drones put a textured mat on plain floors.")
    elif surface == "water":
        lines.append(f"Over the lake the camera tracked happily (quality {m['quality_median']:.0f}), but the ripples drift "
                     f"with the wind at {math.hypot(*F.WATER_DRIFT_M_S):.2f} m/s, so it measured the WATER's movement. "
                     "The drone 'corrected' for movement that wasn't there and drifted off with the waves. A quality "
                     "score can't catch this: the match is real, just of the wrong thing. That's why flow sensors are "
                     "not trusted over water.")
    else:
        lines.append(f"{m['used_pct']:.0f} % of the {m['frames']} pictures (20 a second) were used; median match "
                     f"quality {m['quality_median']:.0f}.")
        if method == "keyframe":
            lines.append(f"Keyframe VO compares each picture with a REMEMBERED one, so while the keyframe stays in view "
                         f"nothing adds up; errors only add each time it takes a new one ({m['keyframes']} times). "
                         "Optical flow (frame to frame) adds a tiny error twenty times a second.")
        else:
            lines.append("Optical flow measures a speed 20 times a second; speed errors add up into position slowly "
                         "(a random walk), which is why the estimate still creeps a little.")
        if m.get("drift_pct") is not None:
            lines.append(f"Drift: {m['drift_pct']:.1f} % of the distance flown (good visual odometry manages ~1 %).")
    if h > F.RANGEFINDER_MAX_M:
        lines.append(f"At {h:g} m the rangefinder (max {F.RANGEFINDER_MAX_M:g} m) can't reach the ground, so the height "
                     "comes from the barometer: its ±0.15 m noise becomes a few % error in every distance measured.")
    return lines


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["method"] != "keyframe":
        out.append(try_next("Keyframe VO: compare with a remembered picture instead.", method="keyframe"))
    if p["method"] != "flow":
        out.append(try_next("Optical flow, like ArduPilot's flow sensor.", method="flow"))
    if p["surface"] == "grass":
        out.append(try_next("Over a plain carpet: what can it see?", surface="carpet"))
        out.append(try_next("Over a lake with ripples.", surface="water"))
    else:
        out.append(try_next("Back over grass.", surface="grass"))
    if p["flight"] == "hover":
        out.append(try_next("Fly two laps of a 10 m square.", flight="square"))
    if float(p["height_m"]) <= F.RANGEFINDER_MAX_M:
        out.append(try_next("Fly at 20 m: above the rangefinder's reach.", height_m=20.0))
    return out[:4]


EXPERIMENT = Experiment(
    id="visual_odometry",
    number=16,
    title="Flying without GPS: visual odometry",
    objective="Hold position and fly a square with no GPS, using a downward camera to see how the drone moves.",
    concept=(
        "A camera looking down sees the ground slide past; how far it slid (in pixels) times the height gives metres.",
        "Tilting also makes the picture slide: the gyro's attitude removes that part.",
        "Flow measures speed (errors add up slowly); keyframes measure position against a remembered picture.",
    ),
    params=(
        Param("method", "Method", "", "flow", "How the camera's pictures are used.",
              options=tuple(F.METHODS.items())),
        Param("surface", "Ground", "", "grass", "What the camera looks at.", options=tuple(F.SURFACES.items())),
        Param("height_m", "Height", "m", 3.0, "Flying height. The rangefinder reaches 12 m; above that the barometer gives the height.",
              1.0, 25.0, 0.5),
        Param("flight", "Flight", "", "hover", "Hold one spot in the wind, or fly a square.",
              options=(("hover", "Hover 60 s in the wind"), ("square", "Two laps of a 10 m square"))),
    ),
    key_metrics=(
        Metric("err_final_m", "Position error at the end", "m", 2),
        Metric("base_err_final_m", "Comparison run's error", "m", 2),
        Metric("used_pct", "Pictures used", "%", 0),
        Metric("quality_median", "Match quality", "", 0),
    ),
    learn_slug="33-visual-odometry",
    runner=run,
)
