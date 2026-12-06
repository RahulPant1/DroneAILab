"""Experiment 26: System identification. The drone you built isn't the one on the spec sheet. Fly a short test
flight, fit a physical model to its log (motor lag, roll effectiveness, thrust-to-weight, drag), check the model on
data it didn't see, retune the controller, and fly again."""

from __future__ import annotations

import math

import numpy as np

from backend.sim import sysid as SI
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

SHOW_EVERY = 5  # the log is 250 Hz; plots get 50 Hz
NAMES = {"b_roll": ("roll effectiveness b", "rad/s² per unit", 1), "tau_s": ("motor lag τ", "s", 3),
         "t_over_m": ("thrust-to-weight T_max/m", "m/s² per motor", 2), "hover_pct": ("hover throttle", "%", 1),
         "c1_over_m": ("linear drag c1/m", "1/s", 3), "c2_over_m": ("quadratic drag c2/m", "1/m", 4),
         "d_roll": ("roll damping d", "1/s", 2)}


def run(params: dict, seed: int) -> RunResult:
    p = params
    real = SI.real_config(p["build"])
    noise = 1.0 if p["noise"] == "clean" else 5.0
    log, r = SI.fly_log(real, SI.spec(), p["excite"], noise, seed)
    ident = SI.identify(log)
    tuned_cfg = SI.retuned(SI.spec(), ident)
    log2, _ = SI.fly_log(real, tuned_cfg, p["excite"], noise, seed)
    true = SI.truth(real)
    before, after = SI.step_response(log), SI.step_response(log2)
    t = log["t_s"]
    shake = (t >= SI.ROLL_FROM_S) & (t < SI.ROLL_TO_S)
    pred = SI.predict_roll(log, ident, shake)
    k = slice(None, None, SHOW_EVERY)
    n = len(t[k])
    T = {
        "t_s": t[k], "p_meas_deg_s": np.degrees(SI.lowpass(log["p_rad_s"]))[k], "p_model_deg_s": np.degrees(pred)[k],
        "roll_deg": np.degrees(log["roll_rad"])[k], "roll_after_deg": np.degrees(log2["roll_rad"][:len(t)])[k][:n],
        "roll_sp_deg": np.degrees(log["roll_sp_rad"])[k], "z_m": log["z_m"][k], "z_after_m": log2["z_m"][:len(t)][k][:n],
        "alt_sp_m": log["alt_setpoint_m"][k], "vx_m_s": log["vx_gps_m_s"][k], "fx_m_s2": SI.lowpass(log["fx_m_s2"], 2.0)[k],
    }
    T = {name: [None if not np.isfinite(v) else round(float(v), 4) for v in vals] for name, vals in T.items()}
    errs = {key: 100.0 * (ident[key] - true[key]) / true[key] for key in NAMES if true[key]}
    m = {f"{key}_id": round(ident[key], 4) for key in NAMES} | {f"{key}_true": round(true[key], 4) for key in NAMES}
    m |= {f"{key}_err_pct": round(v, 1) for key, v in errs.items()}
    m |= {"fit_vaf": round(ident["fit_vaf"], 3), "check_vaf": round(ident["check_vaf"], 3),
          "rate_kp_new": round(tuned_cfg.gains.rate_kp, 1), "att_kp_new": round(tuned_cfg.gains.att_kp, 2),
          "hover_sag_before_m": round(before["hover_sag_m"], 2), "hover_sag_after_m": round(after["hover_sag_m"], 2),
          "alt_err_before_m": round(before["alt_step_err_m"], 2), "alt_err_after_m": round(after["alt_step_err_m"], 2),
          "overshoot_before_deg": round(before["overshoot_deg"], 2), "overshoot_after_deg": round(after["overshoot_deg"], 2),
          "rise_before_s": before["rise_s"], "rise_after_s": after["rise_s"],
          "worst_err_pct": round(max(abs(errs[k_]) for k_ in ("b_roll", "tau_s", "t_over_m", "hover_pct")), 1)}
    v_top = top_speed(ident, 25.0)
    m["top_speed_25deg_m_s"] = round(v_top, 1)
    res = RunResult(run_type="system_id", config=real.to_dict(), env={}, seed=seed,
                    scenario={"build": SI.BUILDS[p["build"]][0], "ardupilot": ardupilot(ident)},
                    telemetry=T, metrics=m)
    res.summary = summarise(p, m)
    res.try_next = suggestions(p, m)
    res.plots = plots_to_dicts(
        Plot("fit", "Does the model match the drone?", "roll rate (°/s)",
             f"Measured roll rate (solid) and the identified model's prediction (dashed), restarted from the log every "
             f"0.5 s. The model was fitted on {SI.ROLL_FROM_S:.0f}-{(SI.ROLL_FROM_S + SI.ROLL_TO_S) / 2:.0f} s; "
             f"after that it is predicting data it never saw.",
             (Series("p_meas_deg_s", "measured (°/s)"), Series("p_model_deg_s", "model (°/s)", style="dashed"))),
        Plot("roll", "Roll: spec tuning vs retuned", "roll (°)",
             f"The roll angle asked for (dotted), with the spec sheet's tuning (solid) and after retuning for the "
             f"identified numbers (dashed). The single step at {SI.STEP_FROM_S} s shows overshoot and speed best.",
             (Series("roll_sp_deg", "asked (°)", style="points"), Series("roll_deg", "spec tuning (°)"),
              Series("roll_after_deg", "retuned (°)", style="dashed"))),
        Plot("alt", "Height: spec tuning vs retuned", "height (m)",
             "The test flight's altitude steps. With the wrong hover thrust the drone sags (or floats) and the "
             "steps go wide; the retuned controller knows the real thrust-to-weight.",
             (Series("alt_sp_m", "asked (m)", style="points"), Series("z_m", "spec tuning (m)"),
              Series("z_after_m", "retuned (m)", style="dashed"))),
        Plot("drag", "The coast: only drag slows it", "m/s and m/s²",
             f"After a dash ({SI.DASH_FROM_S:.0f}-{SI.DASH_TO_S:.0f} s) the drone flies level: the accelerometer feels "
             "nothing but drag. Fitting acceleration against speed gives the drag.",
             (Series("vx_m_s", "speed (m/s)"), Series("fx_m_s2", "felt acceleration (m/s²)", style="dashed"))),
    )
    return res


def top_speed(ident: dict, tilt_deg: float) -> float:
    """Level flight at that tilt: forward push g·tan(tilt) = drag (c1/m + c2/m·v)·v."""
    a = ident["c2_over_m"]
    b = ident["c1_over_m"]
    c = -9.81 * math.tan(math.radians(tilt_deg))
    return (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a) if a > 1e-9 else -c / max(b, 1e-9)


def ardupilot(ident: dict) -> dict:
    """What you'd change on an ArduCopter with these numbers (approximately: its thrust curve isn't ours)."""
    return {"MOT_THST_HOVER": round(ident["hover_pct"] / 100.0, 3),
            "rate gains (ATC_RAT_RLL_P/I/D)": "scale by spec b / measured b, then run AUTOTUNE to fine-tune",
            "motor lag": f"{ident['tau_s'] * 1000:.0f} ms (slow ESCs or big props: softer ATC_ANG_RLL_P / ATC_INPUT_TC)"}


def summarise(p: dict, m: dict) -> list[str]:
    out = [f"The real drone: {SI.BUILDS[p['build']][0]}. Identified from the test flight (vs the truth):"]
    for key in ("b_roll", "tau_s", "t_over_m", "hover_pct", "c1_over_m", "c2_over_m"):
        name, unit, d = NAMES[key]
        out.append(f"  • {name}: {m[key + '_id']:.{d}f} {unit} (true {m[key + '_true']:.{d}f}, "
                   f"{m.get(key + '_err_pct', 0):+.0f} %)")
    out.append(f"The roll model explains {100 * m['fit_vaf']:.0f} % of the roll acceleration it was fitted on, and "
               f"predicts the other half with {100 * m['check_vaf']:.0f} % of the variation explained.")
    out.append(f"Roll damping is too small to measure well here ({m['d_roll_id']:.2f} vs {m['d_roll_true']:.2f} 1/s): "
               "it barely changes the motion, so the data can't pin it down.")
    out.append(f"With the spec tuning: hover sag {m['hover_sag_before_m']:+.2f} m, altitude steps off by up to "
               f"{m['alt_err_before_m']:.1f} m, roll overshoot {m['overshoot_before_deg']:.1f}°. Retuned (rate P "
               f"{m['rate_kp_new']}, attitude P {m['att_kp_new']}): {m['hover_sag_after_m']:+.2f} m, "
               f"{m['alt_err_after_m']:.1f} m, {m['overshoot_after_deg']:.1f}°.")
    if m["rise_after_s"] and m["rise_before_s"] and m["rise_after_s"] > m["rise_before_s"] + 0.03:
        out.append(f"The price for the slow motors: the roll responds a little slower ({m['rise_before_s']:.2f} -> "
                   f"{m['rise_after_s']:.2f} s to 90 %).")
    out.append(f"Drag: at a 25° tilt it would top out at about {m['top_speed_25deg_m_s']:.0f} m/s.")
    if p["noise"] == "noisy" and max(abs(m["c1_over_m_err_pct"]), abs(m["c2_over_m_err_pct"])) > 25:
        out.append("The drag is the first thing a shaky log spoils: the coast lasts only a few seconds, and the "
                   "accelerometer's drag signal is small next to the vibration.")
    out.append(f"On ArduPilot: MOT_THST_HOVER ≈ {m['hover_pct_id'] / 100:.2f}.")
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["build"] == "as_spec":
        out.append(try_next("A heavier build.", build="heavy"))
    if p["build"] != "big_props":
        out.append(try_next("Bigger props, slower motors.", build="big_props"))
    if p["noise"] == "clean":
        out.append(try_next("A shaky log (vibration: 5x the IMU noise).", noise="noisy"))
    out.append(try_next("The other test signal.", excite="doublet" if p["excite"] == "chirp" else "chirp"))
    if p["build"] != "draggy":
        out.append(try_next("A draggy build (prop guards + gimbal).", build="draggy"))
    return out[:4]


EXPERIMENT = Experiment(
    id="system_id",
    number=26,
    title="System identification: measure your drone, then retune",
    objective="Fly a test flight on a drone that isn't quite the spec sheet's, fit its real numbers from the log, "
              "check the model, retune the controller and fly again.",
    concept=(
        "A controller is tuned for a drone. Change the battery, props or frame, and its numbers change.",
        "Shake each axis (a sweep or quick blips), log motors and IMU, and fit a small physical model: motor lag, "
        "how hard the motors spin it, thrust-to-weight, drag.",
        "Check the model on data it didn't see; then retune from it. This is what ArduPilot's SYSID mode and "
        "AUTOTUNE are about.",
    ),
    params=(
        Param("build", "The real drone", "", "heavy", "How the drone you built differs from the spec sheet.",
              options=tuple((k, v[0]) for k, v in SI.BUILDS.items())),
        Param("excite", "Test signal", "", "chirp", "How the roll axis is shaken during the test.",
              options=(("chirp", "sweep (0.3 → 4 Hz)"), ("doublet", "doublets (quick ± blips)"))),
        Param("noise", "Log quality", "", "clean", "IMU noise in the log.",
              options=(("clean", "clean"), ("noisy", "shaky (5x noise: vibration)"))),
    ),
    key_metrics=(
        Metric("worst_err_pct", "Worst identification error", "%", 1),
        Metric("check_vaf", "Model check (on unseen data)", "", 3),
        Metric("hover_sag_before_m", "Hover sag, spec tuning", "m", 2),
        Metric("hover_sag_after_m", "Hover sag, retuned", "m", 2),
    ),
    learn_slug="48-system-identification",
    runner=run,
)
