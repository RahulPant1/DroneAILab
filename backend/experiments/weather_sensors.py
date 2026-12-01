"""Experiment 19: Night, fog and rain. The same no-GPS hover on optical flow (Lab 16), in the conditions you choose,
against the same flight on a clear day: the camera's gain and noise, the match quality, and how far the drone's
belief drifts. Plus what the lidar makes of it."""

from __future__ import annotations

import base64

import numpy as np

from backend.autonomy.explore import WORLDS
from backend.autonomy.lidar import RANGE_M, scan
from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.sim.runner import RunResult, run_headless
from backend.sim.sensors import SensorConfig
from backend.vision import conditions as C
from backend.vision import flow as F
from backend.vision.render import to_uint8

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next
from .visual_odometry import WIND

HOVER_S = 40.0
WEATHERS = {"clear": ("Clear air", None, "none"), "mist": ("Mist (300 m)", 300.0, "none"),
            "fog": ("Fog (30 m)", 30.0, "none"), "thick": ("Thick fog (12 m)", 12.0, "none"),
            "light_rain": ("Light rain", None, "light"), "heavy_rain": ("Heavy rain", None, "heavy")}


def _conditions(p: dict) -> C.Conditions:
    _, fog, rain = WEATHERS[p["weather"]]
    return C.Conditions(p["light"], fog, rain, p["led"] == "on")


def _fly(c: C.Conditions, h: float, seed: int, film: bool) -> tuple[RunResult, F.FlowNav, list]:
    nav = F.FlowNav("flow", "grass", seed=seed)
    nav.conditions = c
    frames: list = []

    def before(sim) -> None:
        sim.sensors.gps_ok = False
        k = nav.n_frames
        nav.before_step(sim)
        if film and nav.n_frames != k and nav.n_frames % 10 == 0:
            frames.append((sim.state.time_s, nav.last_img.copy(), nav.quality, nav.gain))

    def extra(sim) -> dict:
        return {"quality": min(nav.quality, 300.0), "gain": nav.gain, "quality_min": F.QUALITY_MIN}

    cfg = get_preset("basic")
    r = run_headless(cfg, Setpoint(armed=True, alt_m=h, position_control=True), HOVER_S, seed,
                     initial_state=State.hovering(cfg, h), run_type="weather_sensors", env=WIND,
                     sensors=SensorConfig(enabled=True, estimator="ekf"), before_step=before, extra_channels=extra)
    T = r.telemetry
    T["est_err_m"] = [round(float(v), 4) for v in
                      np.hypot(np.subtract(T["x_est_m"], T["x_m"]), np.subtract(T["y_est_m"], T["y_m"]))]
    return r, nav, frames


def _lidar_stats(c: C.Conditions, seed: int) -> dict:
    """100 scans in the forest, standing still: how many beams come back, how many are false (raindrops)."""
    rng = np.random.default_rng([seed, 31])
    walls = WORLDS["forest"].walls
    clean = scan(walls, 6.0, 6.0, 1.5)
    real = clean < RANGE_M
    lost = false = 0
    for _ in range(100):
        got = C.lidar(clean, RANGE_M, c, rng)
        lost += int(np.sum(real & (got >= RANGE_M)))
        false += int(np.sum(got < clean - 0.5))
    n = 100 * len(clean)
    return {"lidar_reach_m": round(C.lidar_reach_m(RANGE_M, c), 1),
            "lidar_lost_pct": round(100 * lost / max(1, 100 * int(real.sum())), 1),
            "lidar_false_pct": round(100 * false / n, 1)}


def run(params: dict, seed: int) -> RunResult:
    c = _conditions(params)
    h = float(params["height_m"])
    r, nav, film = _fly(c, h, seed, True)
    b, bnav, _ = _fly(C.CLEAR, h, seed, False)
    n = len(r.telemetry["t_s"])
    r.telemetry["day_err_m"] = (b.telemetry["est_err_m"] + [None] * n)[:n]
    T = r.telemetry
    q = np.asarray(T["quality"])
    r.metrics.update({
        "err_final_m": round(float(T["est_err_m"][-1]), 2), "day_err_final_m": round(float(b.telemetry["est_err_m"][-1]), 2),
        "quality_median": round(float(np.median(q[q > 0])), 1) if (q > 0).any() else 0.0,
        "day_quality_median": round(float(np.median([v for v in b.telemetry["quality"] if v > 0])), 1),
        "gain_median": round(float(np.median(T["gain"])), 1), **nav.stats(), **_lidar_stats(c, seed),
    })
    r.scenario = {"conditions": c.to_dict(), "height_m": h, "weather": WEATHERS[params["weather"]][0], **r.scenario}
    r.summary = summarise(params, r.metrics, c)
    r.try_next = suggestions(params, r.metrics)
    frames = [{"w": 64, "h": 64, "image": base64.b64encode(to_uint8(img).tobytes()).decode("ascii"),
               "caption": f"{t:.1f} s · quality {qq:.0f} · gain ×{g:.0f}"} for t, img, qq, g in film]
    r.plots = plots_to_dicts(
        Plot("est_err", "How far off is the drone's position?", "error (m)",
             "No GPS: only the flow camera keeps the estimate in place. Same flight, same wind, on a clear day (dashed).",
             (Series("est_err_m", "these conditions"), Series("day_err_m", "a clear day", style="dashed"))),
        Plot("quality", "Can the camera still see the ground?", "match quality",
             f"Below {F.QUALITY_MIN:g} (dashed) a picture is thrown away. The camera's gain (right) is how much it brightened "
             "the picture: in the dark it turns up the noise too.",
             (Series("quality", "match quality"), Series("quality_min", "threshold", style="dashed"), Series("gain", "camera gain ×"))),
        Plot("film", "What the flow camera saw", "",
             "Twice a second, after the camera's auto-exposure. Press play, or save it as a video.",
             (), kind="images", extra={"frames": frames, "video": True, "fps": 4}),
    )
    return r


def summarise(p: dict, m: dict, c: C.Conditions) -> list[str]:
    what = f"{p['light']}, {WEATHERS[p['weather']][0].lower()}" + (", 💡 light on" if c.led else "")
    lines = [f"{what}, {float(p['height_m']):g} m up, no GPS: the estimate ended {m['err_final_m']:.2f} m off "
             f"(on a clear day: {m['day_err_final_m']:.2f} m). The camera matched with quality {m['quality_median']:.0f} "
             f"(clear day {m['day_quality_median']:.0f}) and used {m['used_pct']:.0f} % of its pictures."]
    if m["gain_median"] > 1.5:
        lines.append(f"It was dark: the camera turned its gain up ×{m['gain_median']:.0f} to keep the picture bright, and "
                     "that multiplies the noise too." + (" The light under the drone helps, but light fades with the "
                                                         "distance squared: at twice the height, a quarter of the light."
                                                         if c.led else " A light under the drone would help, low down."))
    if c.fog_m:
        lines.append(f"Fog: from {float(p['height_m']):g} m up, only e^(-3.9 × {float(p['height_m']):g} / {c.fog_m:g}) = "
                     f"{np.exp(-3.912 * float(p['height_m']) / c.fog_m):.0%} of the ground's contrast gets through.")
    if c.rain != "none":
        lines.append("Rain: drops near the lens streak every picture differently, so two pictures match less well.")
    lines.append(f"Lidar in the same conditions: it reaches {m['lidar_reach_m']:g} m, loses {m['lidar_lost_pct']:.0f} % of its "
                 f"returns and {m['lidar_false_pct']:.1f} % of beams report a false obstacle close by (a raindrop). A map "
                 "built with log-odds (lesson 26) mostly ignores those: they don't repeat.")
    return lines


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["light"] == "night" and p["led"] == "off":
        out.append(try_next("Switch on the light under the drone.", led="on"))
    if p["led"] == "on" and float(p["height_m"]) < 8:
        out.append(try_next("Same, but 10 m up: does the light still reach?", height_m=10.0))
    if p["light"] == "day":
        out.append(try_next("At night.", light="night"))
    if p["weather"] != "thick":
        out.append(try_next("Thick fog (12 m) from 8 m up.", weather="thick", height_m=8.0))
    if p["weather"] != "heavy_rain":
        out.append(try_next("Heavy rain.", weather="heavy_rain"))
    return out[:4]


EXPERIMENT = Experiment(
    id="weather_sensors",
    number=19,
    title="Night, fog and rain",
    objective="See what darkness, fog and rain do to a drone's camera (and lidar), and what helps.",
    concept=(
        "In the dark a camera turns up its gain: the picture stays bright, but the noise grows with it.",
        "A light on the drone fades with distance squared: strong low down, nearly nothing high up.",
        "Fog fades contrast as e^(-3.9 d / visibility); rain streaks every picture and fools the lidar.",
    ),
    params=(
        Param("light", "Light", "", "night", "Time of day.", options=(("day", "☀️ Day"), ("dusk", "🌇 Dusk"), ("night", "🌙 Night"))),
        Param("weather", "Weather", "", "clear", "Fog or rain.", options=tuple((k, v[0]) for k, v in WEATHERS.items())),
        Param("led", "Light under the drone", "", "off", "A downward light for the camera.", options=(("off", "Off"), ("on", "💡 On"))),
        Param("height_m", "Height", "m", 3.0, "Flying height (the light and the fog both depend on it).", 1.0, 15.0, 0.5),
    ),
    key_metrics=(
        Metric("err_final_m", "Position error after 40 s", "m", 2),
        Metric("day_err_final_m", "Same on a clear day", "m", 2),
        Metric("quality_median", "Match quality", "", 0),
        Metric("gain_median", "Camera gain", "×", 0),
    ),
    learn_slug="39-night-fog-rain",
    runner=run,
)
