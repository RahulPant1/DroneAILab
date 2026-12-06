"""🚁 System identification: work out the drone's real numbers from a flight log, then retune for them.

The controller is set up for the drone on the SPEC sheet. The drone you built is a bit different: a heavier battery,
bigger props, a camera gimbal that catches the wind. Its controller then pushes too little or too much. System
identification flies a short TEST FLIGHT that shakes each axis (like ArduPilot's SYSID mode), logs what the motors
were told and what the IMU felt, and fits a small physical model to the log:

  roll axis:  dp/dt = b·u_lagged − d·p        (u = left motors minus right motors, as fractions of full thrust;
                                               u_lagged = u through the motors' spin-up lag, time constant τ)
              b = arm·T_max / I_xx  (how hard the motors can spin it), d = air damping, τ = motor lag
  vertical:   thrust/mass felt along the body z axis = (T_max/m) · Σ motor fractions (lagged)
              -> the hover throttle (ArduPilot's MOT_THST_HOVER) = m·g / (4·T_max)
  drag:       coasting level, the accelerometer feels only drag: f = −(c1/m + c2/m·|v|)·v

τ is found by trying values and keeping the best fit; b, d (and the others) by least squares. The fit is checked on
the half of the log it did NOT see. Then: retune = scale the rate gains by b_spec / b_real (the controller's loop gain
comes back to what it was designed for) and tell it the real hover thrust.
"""

from __future__ import annotations

import math

import numpy as np

from .config import DroneConfig, get_preset
from .control import Setpoint
from .frames import quat_to_rotation_matrix
from .physics import MOTOR_XY_UNIT, QuadcopterPhysics, State
from .runner import run_headless
from .sensors import ACCEL_NOISE_M_S2, GPS_VEL_NOISE_M_S, GYRO_NOISE_RAD_S

G = 9.81
LOG_EVERY_N = 2  # 250 Hz (physics runs at 500 Hz)
LOG_DT_S = 0.002 * LOG_EVERY_N
ALT_M = 6.0
STEP_FROM_S, STEP_S, STEP_DEG = 5.5, 0.8, 12.0  # one roll step: how the tuning responds
ROLL_FROM_S, ROLL_TO_S = 7.5, 21.5
DASH_FROM_S, DASH_TO_S, COAST_TO_S = 22.5, 25.5, 33.5
DURATION_S = 35.5
TAUS_S = np.round(np.arange(0.01, 0.161, 0.005), 3)
FILTER_HZ = 12.0

BUILDS = {  # build -> (label, changes to the spec drone)
    "as_spec": ("exactly as the spec sheet", {}),
    "heavy": ("heavy: a bigger battery + camera (+50 % mass)", {"mass": 1.5}),
    "big_props": ("bigger props: +40 % thrust, motors 2.5x slower to spin up", {"thrust": 1.4, "tau": 2.5}),
    "draggy": ("draggy: prop guards + a gimbal (4x the drag)", {"drag": 4.0}),
}


def spec() -> DroneConfig:
    return get_preset("basic")


def real_config(build: str) -> DroneConfig:
    s = spec()
    c = BUILDS[build][1]
    return s.with_changes(mass_kg=s.mass_kg * c.get("mass", 1.0),
                          motor_max_thrust_n=s.motor_max_thrust_n * c.get("thrust", 1.0),
                          motor_time_constant_s=s.motor_time_constant_s * c.get("tau", 1.0),
                          drag_linear_n_s_m=s.drag_linear_n_s_m * c.get("drag", 1.0),
                          drag_quadratic_n_s2_m2=s.drag_quadratic_n_s2_m2 * c.get("drag", 1.0))


def truth(cfg: DroneConfig) -> dict:
    """The numbers identification should find, from a config."""
    return {"b_roll": cfg.arm_length_m / math.sqrt(2) * cfg.motor_max_thrust_n / cfg.inertia_kg_m2[0],
            "d_roll": cfg.angular_drag_nm_s_rad / cfg.inertia_kg_m2[0], "tau_s": cfg.motor_time_constant_s,
            "t_over_m": cfg.motor_max_thrust_n / cfg.mass_kg,
            "hover_pct": 100 * cfg.mass_kg * G / (4 * cfg.motor_max_thrust_n),
            "c1_over_m": cfg.drag_linear_n_s_m / cfg.mass_kg, "c2_over_m": cfg.drag_quadratic_n_s2_m2 / cfg.mass_kg}


def test_setpoint(t: float, excite: str) -> Setpoint:
    """The test flight: hover, altitude steps, one roll step, a roll shake in attitude mode, a dash, then coast level."""
    alt = ALT_M + (1.5 if 2.0 <= t < 3.5 else -1.0 if 3.5 <= t < 5.0 else 0.0)
    if STEP_FROM_S <= t < ROLL_FROM_S:
        on = t < STEP_FROM_S + STEP_S
        return Setpoint(armed=True, alt_m=alt, roll_rad=math.radians(STEP_DEG) if on else 0.0, position_control=False)
    if ROLL_FROM_S <= t < ROLL_TO_S:
        s = t - ROLL_FROM_S
        if excite == "chirp":  # a sweep from 0.3 to 4 Hz: every speed of wiggle
            f0, f1, T = 0.3, 4.0, ROLL_TO_S - ROLL_FROM_S
            roll = math.radians(10) * math.sin(2 * math.pi * (f0 * s + (f1 - f0) * s * s / (2 * T)))
        else:  # doublets: +, −, −, + steps of 0.4 s (like a pilot's quick stick blips)
            k = int(s / 0.4) % 6
            roll = math.radians(12) * (1, -1, -1, 1, 0, 0)[k]
        return Setpoint(armed=True, alt_m=alt, roll_rad=roll, position_control=False)
    if DASH_FROM_S <= t < DASH_TO_S:
        return Setpoint(armed=True, alt_m=alt, pitch_rad=math.radians(25), position_control=False)
    if DASH_TO_S <= t < COAST_TO_S:
        return Setpoint(armed=True, alt_m=alt, position_control=False)  # level: only drag slows it
    return Setpoint(armed=True, alt_m=alt, position_control=ROLL_FROM_S > t)


def fly_log(real: DroneConfig, controller: DroneConfig, excite: str, noise: float, seed: int = 0):
    """Fly the test flight: the physics is the REAL drone, the controller believes `controller`. Returns
    (log dict of numpy arrays at 250 Hz, RunResult)."""
    rng = np.random.default_rng([seed, 5])
    swapped = {"done": False}

    def before(sim) -> None:
        if not swapped["done"]:
            sim.physics = QuadcopterPhysics(real)
            swapped["done"] = True

    def extra(sim) -> dict:
        st = sim.state
        rot = quat_to_rotation_matrix(st.quat)
        f_body = rot.T @ (sim.physics.last_accel_m_s2 + np.array([0.0, 0.0, G]))
        gy = st.rate_rad_s + noise * GYRO_NOISE_RAD_S * rng.standard_normal(3)
        ac = f_body + noise * ACCEL_NOISE_M_S2 * rng.standard_normal(3)
        return {"p_rad_s": float(gy[0]), "q_rad_s": float(gy[1]), "fx_m_s2": float(ac[0]), "fy_m_s2": float(ac[1]),
                "fz_m_s2": float(ac[2]), "roll_sp_rad": float(sim.controller.last_tilt_sp_rad[0])}

    r = run_headless(controller, lambda t: test_setpoint(t, excite), DURATION_S, seed,
                     initial_state=State.hovering(controller, ALT_M), run_type="sysid", before_step=before,
                     extra_channels=extra, telemetry_every_n_steps=LOG_EVERY_N)
    T = r.telemetry
    log = {k: np.asarray(v, dtype=float) for k, v in T.items()}
    # GPS-like velocity: 10 Hz with its noise, held between fixes (what a real log has)
    vx = log["vx_m_s"] + noise * GPS_VEL_NOISE_M_S * rng.standard_normal(len(log["t_s"]))
    hold = (np.arange(len(vx)) // int(0.1 / LOG_DT_S)) * int(0.1 / LOG_DT_S)
    log["vx_gps_m_s"] = vx[hold]
    return log, r


def lowpass(x: np.ndarray, hz: float = FILTER_HZ, dt: float = LOG_DT_S) -> np.ndarray:
    """A 2nd-order (two first-order passes, forward and back: no delay) low-pass, so both sides of a fit see the
    same filtering."""
    a = 1 - math.exp(-2 * math.pi * hz * dt)
    y = np.empty_like(x)
    for direction in (1, -1):
        src = x if direction == 1 else y[::-1].copy()
        out = np.empty_like(src)
        acc = src[0]
        for i, v in enumerate(src):
            acc += a * (v - acc)
            out[i] = acc
        y = out if direction == 1 else out[::-1]
    return y


def lag(u: np.ndarray, tau: float, dt: float = LOG_DT_S) -> np.ndarray:
    a = 1 - math.exp(-dt / tau)
    out = np.empty_like(u)
    acc = u[0]
    for i, v in enumerate(u):
        out[i] = acc
        acc += a * (v - acc)
    return out


def roll_input(log: dict) -> np.ndarray:
    """u = Σ (left/right sign) · motor fraction: + = more thrust on the left (+y) side = positive roll torque."""
    pct = np.stack([log[f"motor{i}_pct"] for i in range(1, 5)], axis=1) / 100.0
    return pct @ MOTOR_XY_UNIT[:, 1]


def fit_roll(log: dict, mask: np.ndarray) -> dict:
    """dp/dt = b·lag(u, τ) − d·p, on the samples in mask. Try each τ; least squares for b, d; keep the best."""
    p = lowpass(log["p_rad_s"])
    pdot = np.gradient(p, LOG_DT_S)
    u_raw = roll_input(log)
    best = None
    for tau in TAUS_S:
        u = lowpass(lag(u_raw, tau))
        A = np.stack([u[mask], -p[mask]], axis=1)
        coef, *_ = np.linalg.lstsq(A, pdot[mask], rcond=None)
        res = pdot[mask] - A @ coef
        err = float(np.mean(res ** 2))
        if best is None or err < best[0]:
            best = (err, tau, coef)
    err, tau, (b, d) = best
    vaf = 1 - err / float(np.var(pdot[mask]))
    return {"b_roll": float(b), "d_roll": float(d), "tau_s": float(tau), "fit_vaf": float(vaf)}


def fit_thrust(log: dict, mask: np.ndarray, tau: float) -> dict:
    """fz (thrust/mass felt along body z) = (T_max/m) · Σ lagged motor fractions."""
    pct = np.stack([lag(log[f"motor{i}_pct"] / 100.0, tau) for i in range(1, 5)], axis=1).sum(axis=1)
    fz = lowpass(log["fz_m_s2"])
    k = float(np.sum(pct[mask] * fz[mask]) / np.sum(pct[mask] ** 2))
    return {"t_over_m": k, "hover_pct": 100 * G / (4 * k)}


def fit_drag(log: dict) -> dict:
    """Coasting level after the dash: fx = −(c1/m)·v − (c2/m)·|v|·v (the accelerometer feels only the drag)."""
    t = log["t_s"]
    m = (t > DASH_TO_S + 0.6) & (t < COAST_TO_S) & (np.abs(log["pitch_rad"]) < math.radians(3))
    v = lowpass(log["vx_gps_m_s"], 2.0)[m]
    fx = lowpass(log["fx_m_s2"], 2.0)[m]
    A = np.stack([-v, -np.abs(v) * v], axis=1)
    (c1, c2), *_ = np.linalg.lstsq(A, fx, rcond=None)
    return {"c1_over_m": float(c1), "c2_over_m": float(c2), "coast_speed_max_m_s": float(np.max(np.abs(v)) if len(v) else 0)}


def identify(log: dict) -> dict:
    """All the fits. Roll on the first half of the shake, checked on the second half."""
    t = log["t_s"]
    mid = 0.5 * (ROLL_FROM_S + ROLL_TO_S)
    train = (t >= ROLL_FROM_S) & (t < mid)
    test = (t >= mid) & (t < ROLL_TO_S)
    roll = fit_roll(log, train)
    check = validate_roll(log, roll, test)
    hover = (t > 1.0) & (t < ROLL_FROM_S)
    out = {**roll, **fit_thrust(log, hover, roll["tau_s"]), **fit_drag(log), "check_vaf": check["vaf"]}
    return out


def predict_roll(log: dict, ident: dict, mask: np.ndarray, horizon_s: float = 0.5) -> np.ndarray:
    """Run the identified model from the measured roll rate, restarting from the log every `horizon_s` (an open-loop
    model of an axis with no spring drifts away; short runs show whether it captures the dynamics)."""
    u = lag(roll_input(log), ident["tau_s"])
    p_meas = log["p_rad_s"]
    p_lp = lowpass(p_meas)
    out = np.full(len(u), np.nan)
    every = int(horizon_s / LOG_DT_S)
    idx = np.flatnonzero(mask)
    p = 0.0
    for n, i in enumerate(idx):
        if n % every == 0:
            p = p_lp[i]
        out[i] = p
        p += LOG_DT_S * (ident["b_roll"] * u[i] - ident["d_roll"] * p)
    return out


def validate_roll(log: dict, ident: dict, mask: np.ndarray) -> dict:
    pred = predict_roll(log, ident, mask)
    meas = lowpass(log["p_rad_s"])
    e = (meas - pred)[mask]
    return {"vaf": float(1 - np.var(e) / np.var(meas[mask])), "rms_rad_s": float(np.sqrt(np.mean(e ** 2)))}


def retuned(controller: DroneConfig, ident: dict) -> DroneConfig:
    """The controller, retuned for what was measured.
    1. Hover thrust: a mass so its thrust-to-weight is the measured one (it works in newtons: only the ratio counts).
       Its inertia comes from that mass too, so this already moves its idea of b toward the real one.
    2. Loop gain: × (b it now believes / b measured), so rate error -> spin-up is what the gains were designed for.
    3. Slower motors than the spec (τ): a gentler ATTITUDE loop, att_kp × √(τ_spec / τ). Without it the angle
       overshoots; the price is a slightly slower response. (Lowering the RATE gain instead made it overshoot more:
       the outer loop then waits on an even slower inner loop.)"""
    g = controller.gains
    new = controller.with_changes(mass_kg=controller.motor_max_thrust_n / ident["t_over_m"])
    k = truth(new)["b_roll"] / ident["b_roll"]
    soft = math.sqrt(min(1.0, controller.motor_time_constant_s / ident["tau_s"])) if ident["tau_s"] > 1.3 * controller.motor_time_constant_s else 1.0
    return new.with_changes(gains={"rate_kp": float(np.clip(g.rate_kp * k, 1.0, 80.0)),
                                   "rate_ki": float(np.clip(g.rate_ki * k, 0.0, 20.0)),
                                   "att_kp": float(g.att_kp * soft)})


def step_response(log: dict) -> dict:
    """The roll step (+12° for 0.8 s): rise time to 90 %, overshoot. And the altitude: sag in hover (the hover
    thrust guess) and the worst error during the altitude steps."""
    t = log["t_s"]
    m = (t >= STEP_FROM_S) & (t < STEP_FROM_S + STEP_S)
    r = np.degrees(log["roll_rad"][m])
    tt = t[m] - STEP_FROM_S
    reached = r >= 0.9 * STEP_DEG
    hov = (t > 0.5) & (t < 2.0)
    steps = (t > 2.0) & (t < STEP_FROM_S)
    return {"rise_s": float(tt[np.argmax(reached)]) if reached.any() else None,
            "overshoot_deg": float(max(0.0, r.max() - STEP_DEG)),
            "hover_sag_m": float(np.mean(ALT_M - log["z_m"][hov])),
            "alt_step_err_m": float(np.max(np.abs(log["z_m"][steps] - log["alt_setpoint_m"][steps])))}


def roll_tracking(log: dict) -> dict:
    """How well the roll angle followed its setpoint during the shake."""
    t = log["t_s"]
    m = (t >= ROLL_FROM_S) & (t < ROLL_TO_S)
    e = np.degrees(log["roll_rad"][m] - log["roll_sp_rad"][m])
    return {"roll_err_rms_deg": float(np.sqrt(np.mean(e ** 2))), "roll_err_max_deg": float(np.max(np.abs(e)))}
