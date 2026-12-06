"""Experiment 22: Calibrate the compass and the accelerometer, then fly. A compass inside a drone reads the Earth's
field plus the drone's own (screws, battery, power wires, motors). Turn it through every direction, fit the sphere,
and see what each step of the calibration does to a real flight: hold a spot while turning a full circle in a
2 m/s wind, then fly 18 m and hold again."""

from __future__ import annotations

import base64
import math

import numpy as np

from backend.sim import calibration as C
from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.environment import EnvConfig
from backend.sim.frames import quat_to_euler
from backend.sim.runner import RunResult, run_headless
from backend.sim.sensors import SensorConfig

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

DURATION_S = 70.0
ALT_M = 5.0
SPIN_FROM_S, SPIN_TO_S = 10.0, 40.0  # a full slow turn while holding the spot: every heading
MOVE_AT_S = 45.0
GOAL = (15.0, 10.0)
WIND = EnvConfig(wind_speed_m_s=2.0, wind_direction_deg=30.0, gust_std_m_s=0.5)
PANEL = 150  # px per projection in the point-cloud picture


def _setpoint(t: float) -> Setpoint:
    yaw = 0.0
    if SPIN_FROM_S <= t < SPIN_TO_S:
        yaw = 2 * math.pi * (t - SPIN_FROM_S) / (SPIN_TO_S - SPIN_FROM_S)
    x, y = (0.0, 0.0) if t < MOVE_AT_S else GOAL
    return Setpoint(armed=True, alt_m=ALT_M, position_control=True, x_m=x, y_m=y, yaw_rad=math.remainder(yaw, 2 * math.pi))


def _cloud_image(raw: np.ndarray, corrected: np.ndarray) -> dict:
    """Three side views (X-Y, X-Z, Y-Z) of the readings: red = raw, green = after calibration, white ring = the
    Earth's field strength (where every reading should be)."""
    W, H = 3 * PANEL, PANEL
    img = np.full((H, W, 3), 18, np.uint8)
    lim = max(float(np.abs(raw).max()), C.FIELD_STRENGTH_MG) * 1.1
    pairs = ((0, 1), (0, 2), (1, 2))

    def to_px(a, b, k):
        u = ((a / lim + 1) / 2 * (PANEL - 1)).astype(int) + k * PANEL
        v = ((1 - (b / lim + 1) / 2) * (PANEL - 1)).astype(int)
        return np.clip(u, k * PANEL, (k + 1) * PANEL - 1), np.clip(v, 0, H - 1)

    th = np.linspace(0, 2 * math.pi, 400)
    for k, (i, j) in enumerate(pairs):
        u, v = to_px(C.FIELD_STRENGTH_MG * np.cos(th), C.FIELD_STRENGTH_MG * np.sin(th), k)
        img[v, u] = (200, 200, 200)
        img[:, k * PANEL] = (60, 60, 60)
        for pts, col in ((raw, (239, 71, 111)), (corrected, (6, 214, 160))):
            u, v = to_px(pts[:, i], pts[:, j], k)
            img[v, u] = col
    return {"w": W, "h": H, "colormap": "rgb", "image": base64.b64encode(img.tobytes()).decode("ascii"),
            "caption": "Left to right: X-Y, X-Z, Y-Z (mGauss, body frame). Red = raw readings, green = calibrated, "
                       "white = the Earth's field strength."}


def _expand(params: dict) -> dict:
    """The Lab's 4 settings -> the separate choices: compass fit, compassmot, accelerometer, filter."""
    p = dict(params)
    p["compassmot"] = "yes" if params["method"] == "ellipsoid_mot" else "no"
    p["method"] = "ellipsoid" if params["method"] == "ellipsoid_mot" else params["method"]
    p["accel"] = "no" if params["setup"] == "no_accel" else "yes"
    p["estimator"] = "complementary" if params["setup"] == "complementary" else "ekf"
    return p


def run(params: dict, seed: int) -> RunResult:
    params = _expand(params)
    mount, dance, method = params["mount"], params["dance"], params["method"]
    use_mot, accel_cal = params["compassmot"] == "yes", params["accel"] == "yes"
    rng = np.random.default_rng(seed)
    err = C.MOUNTS[mount][1]
    # 1. the dance: readings while turning it by hand (motors off)
    raw = np.array([C.measure(q, err, rng) for q in C.dance(dance, rng)])
    cal = C.calibrate_compass(raw, method)
    saved = cal if cal.ok else C.MagCal(method="none")  # a refused calibration isn't saved
    # 2. compassmot (props on, held down, throttle up)
    mot_k, interference = C.compassmot(err, rng)
    if use_mot:
        saved.motor_mG_per_A = mot_k
    # 3. accelerometer: 6 positions
    acal = C.six_pose(C.ACCEL_FRESH, rng)
    acc_b, acc_s = C.accel_residual(C.ACCEL_FRESH, acal if accel_cal else None)

    def before(sim):
        if sim.sensors is not None and sim.sensors.compass_fn is None:
            sim.sensors.compass_fn = C.compass_function(err, saved, np.random.default_rng(seed + 11),
                                                        lambda: C.current_A(sim.physics.last_rotor_power_w))
            sim.sensors.accel_error = (acc_b, acc_s)

    def extra(sim):
        yaw = quat_to_euler(sim.state.quat)[2]
        return {"compass_err_deg": round(math.degrees(C.wrap(sim.sensors.readings.compass_rad - yaw)), 2),
                "yaw_err_deg": round(math.degrees(C.wrap(quat_to_euler(sim.estimate.quat)[2] - yaw)), 2),
                "current_a": round(C.current_A(sim.physics.last_rotor_power_w), 1)}

    r = run_headless(get_preset("basic"), _setpoint, DURATION_S, seed=seed, env=WIND,
                     sensors=SensorConfig(enabled=True, estimator=params["estimator"]), before_step=before,
                     extra_channels=extra, run_type="sensor_calibration", telemetry_every_n_steps=50)
    T = r.telemetry
    t = np.array(T["t_s"])
    x, y, z = np.array(T["x_m"]), np.array(T["y_m"]), np.array(T["z_m"])
    flying = t > 5.0
    crashed = bool(np.any(z[flying] < 0.05))
    spin = (t >= SPIN_FROM_S) & (t < SPIN_TO_S)
    end = t >= DURATION_S - 10.0
    cerr = np.abs(np.array(T["compass_err_deg"]))[flying]
    yerr = np.abs(np.array(T["yaw_err_deg"]))[flying]
    m = {
        "cal_saved": bool(cal.ok and method != "none"), "fitness_mG": None if cal.fitness_mG is None else round(cal.fitness_mG, 1),
        "coverage_pct": None if cal.coverage is None else round(100 * cal.coverage),
        "interference_pct": round(interference, 0),
        "compass_err_max_deg": round(float(cerr.max()), 1), "compass_err_rms_deg": round(float(np.sqrt(np.mean(cerr ** 2))), 1),
        "yaw_err_max_deg": round(float(yerr.max()), 1),
        "hold_max_m": round(float(np.hypot(x[spin], y[spin]).max()), 2),
        "end_hold_m": round(float(np.hypot(x[end] - GOAL[0], y[end] - GOAL[1]).max()), 2),
        "crashed": crashed,
        "level_err_deg": round(C.level_error_deg(acc_b), 2),
        "hover_current_a": round(float(np.median(np.array(T["current_a"])[spin])), 1),
    }
    r.metrics.update(m)
    corrected = cal.apply(raw) if cal.method != "none" and cal.fitness_mG is not None else raw
    params_ap = (cal.ardupilot_params() if cal.ok and method != "none" else {})
    if use_mot:
        params_ap.update({f"COMPASS_MOT_{a}": round(float(-k), 2) for a, k in zip("XYZ", mot_k)})
        params_ap["COMPASS_MOTCT"] = 2
    if accel_cal:
        params_ap.update(acal["params"])
    r.scenario = {"mount": C.MOUNTS[mount][0], "dance": C.DANCES[dance][0], "method": method, "why_refused": cal.why,
                  "ardupilot_params": params_ap}
    r.summary = summarise(params, m, cal)
    r.try_next = suggestions(params, m, cal)
    plots = [
        Plot("cloud", "The calibration dance: compass readings", "",
             "Every reading should sit on the white ring (the Earth's field is the same strength whichever way the "
             "drone points). Red = raw: moved off-centre (hard iron) and squashed (soft iron). Green = after the "
             "calibration. A flat dance only draws one ring: the fit can't tell what the up-down part should be.",
             (), kind="images", extra={"frames": [_cloud_image(raw, corrected)]}),
        Plot("heading", "Heading error in flight", "degrees",
             "Compass = what the compass says minus where the nose really points. Estimate = the filter's heading "
             "error (it also uses the gyro, so it smooths the compass). The full turn (10-40 s) shows every "
             "heading; the error from a bad calibration changes with the heading. Motor current adds more.",
             (Series("compass_err_deg", "compass error"), Series("yaw_err_deg", "estimated heading error"))),
        Plot("map", "Top-down: holding a spot, then flying 18 m", "north y (m)",
             "It should stay on the first cross while it turns, then go to the second. A heading error makes it push "
             "the wrong way when it corrects: it circles round the spot (a 'toilet bowl').",
             (Series("x_m", "where it really flew"), Series("y_m", "where it really flew")), kind="map",
             extra={"estimate": [T["x_est_m"], T["y_est_m"]] if "x_est_m" in T else None,
                    "estimate_label": "where it thought it was",
                    "waypoints": [[0.0, 0.0], list(GOAL)], "obstacles": [], "planned_route": [], "safety_zone_m": 0.0}),
        Plot("height", "Height and current", "m / A",
             "Height should stay at 5 m. The battery current (A) is what the motor wires make the compass feel.",
             (Series("z_m", "height (m)"), Series("z_est_m", "estimated height (m)", style="dashed"),
              Series("current_a", "current (A)", style="points"))),
    ]
    r.plots = plots_to_dicts(*plots)
    return r


def summarise(p: dict, m: dict, cal: C.MagCal) -> list[str]:
    out = []
    if p["method"] == "none":
        out.append("No compass calibration: the drone uses the raw readings.")
    elif cal.ok:
        out.append(f"Calibration accepted: fit error {m['fitness_mG']} mG (limit {C.FIT_LIMIT_MG:.0f}), "
                   f"{m['coverage_pct']} % of directions covered.")
    else:
        out.append(f"Calibration REFUSED (not saved, so it flew uncalibrated). {cal.why}")
    out.append(f"In flight the compass was up to {m['compass_err_max_deg']:.0f}° wrong (RMS {m['compass_err_rms_deg']:.0f}°); "
               f"the filter's heading up to {m['yaw_err_max_deg']:.0f}°.")
    if m["crashed"]:
        out.append("💥 It hit the ground.")
    out.append(f"While turning on the spot it wandered up to {m['hold_max_m']:.1f} m; at the end it held within "
               f"{m['end_hold_m']:.1f} m of the second spot.")
    out.append(f"Motor interference (compassmot): {m['interference_pct']:.0f} % of the Earth's field at full throttle "
               + ("(fine)." if m["interference_pct"] < C.INTERFERENCE_OK_PCT else
                  "(borderline)." if m["interference_pct"] < C.INTERFERENCE_BAD_PCT else
                  "(too much: ArduPilot's advice is to move the compass away from the power wires).")
               + ("" if p["compassmot"] == "yes" else " Not compensated in this run."))
    if p["accel"] != "yes":
        out.append(f"Accelerometer NOT calibrated: its bias makes 'level' {m['level_err_deg']:.1f}° off and its height "
                   "maths drift. DroneLab's filter has no accelerometer-bias states, so it can't learn them (ArduPilot's "
                   "EKF3 learns some in flight, and refuses to arm at all until you've calibrated).")
    return out


def suggestions(p: dict, m: dict, cal: C.MagCal) -> list[dict]:
    out = []
    if p["method"] != "ellipsoid" or p["compassmot"] != "yes":
        if p["method"] != "ellipsoid":
            out.append(try_next("Fit offsets AND the squash (ellipsoid).", method="ellipsoid"))
        if m["interference_pct"] > 20:
            out.append(try_next("Fit the ellipsoid and compensate the motor current (compassmot).", method="ellipsoid_mot"))
    if p["dance"] != "full":
        out.append(try_next("Turn it on all six sides.", dance="full"))
    if p["mount"] == "near_wires":
        out.append(try_next("Move the compass up a mast, away from the wires.", mount="clean"))
    if p["accel"] != "yes":
        out.append(try_next("Calibrate the accelerometer (6 positions).", setup="ekf"))
    if not out:
        out.append(try_next("Now see what happens with no calibration at all.", method="none", mount="near_wires"))
        out.append(try_next("No calibration, and the simple complementary filter.", method="none", setup="complementary"))
        out.append(try_next("Spin it flat only: does ArduPilot accept that?", dance="flat"))
        out.append(try_next("Skip the accelerometer calibration.", setup="no_accel"))
    return out[:4]


EXPERIMENT = Experiment(
    id="sensor_calibration",
    number=22,
    title="Calibrate the compass and accelerometer",
    objective="Calibrate a compass mounted in a drone (and its accelerometer), then see what each step does to a flight.",
    concept=(
        "The compass feels the drone's own magnetism too: an offset (hard iron), a squash (soft iron) and the "
        "motor current. Calibration fits the sphere the readings should lie on.",
        "The fit needs readings from every direction: a drone spun only flat can't be calibrated.",
        "A wrong heading makes position corrections push the wrong way: the drone circles ('toilet bowls').",
    ),
    params=(
        Param("mount", "Compass position", "", "near_wires", "Where the compass sits.",
              options=tuple((k, v[0]) for k, v in C.MOUNTS.items())),
        Param("dance", "Calibration dance", "", "full", "How it was turned while calibrating.",
              options=tuple((k, v[0]) for k, v in C.DANCES.items())),
        Param("method", "Compass calibration", "", "ellipsoid_mot", "What the calibration fits.",
              options=(("none", "none"), ("sphere", "offsets only (sphere)"),
                       ("ellipsoid", "offsets + squash (ellipsoid)"),
                       ("ellipsoid_mot", "ellipsoid + motor current (compassmot)"))),
        Param("setup", "Filter and accelerometer", "", "ekf", "Which filter combines the sensors; is the accelerometer calibrated?",
              options=(("ekf", "Kalman filter (EKF), accelerometer calibrated"),
                       ("complementary", "complementary filter, accelerometer calibrated"),
                       ("no_accel", "Kalman filter, accelerometer NOT calibrated"))),
    ),
    key_metrics=(
        Metric("compass_err_max_deg", "Compass error (max)", "°", 0),
        Metric("hold_max_m", "Wander while turning", "m", 1),
        Metric("fitness_mG", "Fit error", "mG", 1),
        Metric("interference_pct", "Motor interference", "%", 0),
    ),
    learn_slug="43-sensor-calibration",
    runner=run,
)
