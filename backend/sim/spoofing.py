"""🛡 GPS spoofing, and how a drone can notice it (defensive: a simulated attack on a simulated drone).

A spoofer transmits fake GPS signals, stronger than the real satellites. The receiver locks onto them and reports
whatever position the spoofer wants. Two kinds:
  - a JUMP: the fix suddenly moves (crude, or a cheap jammer-spoofer taking over);
  - a DRAG ("carry-off"): the fix starts exactly where the drone is, then slides away slowly, position AND velocity
    consistent with each other, so it looks like real flying. A drone holding position flies the OTHER way to
    "correct" the movement it thinks it sees, and the spoofer leads it wherever it likes.

What the drone can check, using only what it already carries:
  1. the EKF's own innovation gates (5 σ): catch a jump, then give in after 10 s (EKF3's retry: "maybe I'm the one
     who is wrong"). A slow drag never trips them.
  2. an innovation MONITOR: each innovation (GPS minus the filter's prediction, ÷ its expected size) squared and
     summed is the NIS; it should average 2 (two numbers, each ~1). Averaged over 2 s it stays near 2-3 on a quiet
     flight. A HASTY spoofer who speeds the fake drift up quickly makes the GPS disagree with what the IMU feels:
     the NIS shoots up. A CAREFUL one (0.05 m/s², then a steady speed) is invisible: at constant velocity nothing
     accelerates, so the IMU has nothing to contradict. This is the main lesson: the GPS/IMU filter alone can't
     catch a careful spoofer.
  3. a CROSS-CHECK with an independent sensor the spoofer can't touch: a downward optical-flow camera measures the
     velocity over the ground (here modelled as the true velocity + noise, as vision/flow.py measures it).
     GPS velocity and flow velocity must agree; so must how far each says the drone moved in the last 5 s.
On an alarm the drone stops using GPS: with flow it holds position on flow; without, it lands where it is.
Real receivers also watch signal strength, the AGC and the satellites' clock and power patterns (not modelled).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

ATTACK_START_S = 20.0
HOLD_ALT_M = 10.0
DURATION_S = 80.0
JUMP_M = 12.0
ACCEL_M_S2 = {"drag": 0.05, "hasty": 1.0}  # how fast the spoofer speeds the fake drift up: careful vs hasty
FAKE_DIR = np.array([1.0, 0.0])  # the fake fix slides east
WARMUP_S = 10.0  # the checks start once the filter has settled
# innovation monitor: the mean NIS over the last 2 s (20 fixes). For a healthy filter 20 fixes x 2 numbers give a
# chi-squared(40) / 20: above 3.7 only 1 time in 1000. Quiet flights here peak near 3; 4.5 leaves room.
MON_WINDOW = 20
MON_LIMIT = 4.5
# flow cross-check
FLOW_HZ = 10.0
FLOW_NOISE_M_S = 0.1
FLOW_TAU_S = 3.0
FLOW_VEL_LIMIT_M_S = 0.2  # quiet flights: up to ~0.1
FLOW_POS_WINDOW_S = 10.0
FLOW_POS_LIMIT_M = 3.5  # quiet flights with poor GPS: up to ~2.8 (the GPS wanders; flow doesn't)
ALARM_HOLD_S = 1.0  # the test must fail this long before it counts (one bad reading is not an attack)
REJECT_ALARM_S = 2.0  # GPS rejected by the EKF gates this long = alarm too (for the two real detectors)
LAND_M_S = 0.7


class Spoofer:
    """Where the fake fix is, relative to the truth: (position offset, velocity offset) at time t."""

    def __init__(self, kind: str, speed_m_s: float):
        self.kind, self.speed = kind, speed_m_s

    def offset(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        dt = t - ATTACK_START_S
        if self.kind == "none" or dt < 0:
            return np.zeros(2), np.zeros(3)
        if self.kind == "jump":
            return JUMP_M * FAKE_DIR, np.zeros(3)
        acc = ACCEL_M_S2[self.kind]
        t_ramp = self.speed / acc
        if dt < t_ramp:
            v, d = acc * dt, 0.5 * acc * dt * dt
        else:
            v, d = self.speed, 0.5 * self.speed * t_ramp + self.speed * (dt - t_ramp)
        return d * FAKE_DIR, np.array([v * FAKE_DIR[0], v * FAKE_DIR[1], 0.0])


@dataclass
class Guard:
    """The detector + the response. detector: 'gates' (EKF only) | 'monitor' | 'flow'."""
    detector: str
    alarm_s: float | None = None
    why: str = ""
    _nis_p: deque = field(default_factory=lambda: deque(maxlen=MON_WINDOW))
    _nis_v: deque = field(default_factory=lambda: deque(maxlen=MON_WINDOW))
    mon_stat: float = 0.0
    flow_stat: float = 0.0
    flow_pos_stat: float = 0.0
    _bad_since: float | None = None
    _rej_since: float | None = None
    _flow_mean: np.ndarray = field(default_factory=lambda: np.zeros(2))
    _gps_vel: np.ndarray | None = None
    _hist: deque = field(default_factory=lambda: deque(maxlen=int(FLOW_POS_WINDOW_S * FLOW_HZ) + 1))
    _flow_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    _gps_xy: np.ndarray | None = None
    rejected_gps: int = 0
    flow_resets: int = 0

    # -- inputs ---------------------------------------------------------------------------------------------------
    def on_gps(self, t: float, pos_innov, pos_var, vel_innov, vel_var) -> None:
        self._nis_p.append(float(np.sum(pos_innov ** 2 / pos_var)))
        self._nis_v.append(float(np.sum(vel_innov[:2] ** 2 / vel_var[:2])))
        if len(self._nis_v) == MON_WINDOW:
            self.mon_stat = max(float(np.mean(self._nis_p)), float(np.mean(self._nis_v)))

    def on_flow(self, t: float, flow_v: np.ndarray, gps_v: np.ndarray | None, gps_xy: np.ndarray | None) -> None:
        self._flow_xy = self._flow_xy + flow_v / FLOW_HZ
        if gps_v is not None:
            a = math.exp(-1 / (FLOW_HZ * FLOW_TAU_S))
            self._flow_mean = a * self._flow_mean + (1 - a) * (gps_v[:2] - flow_v)
            self.flow_stat = float(np.linalg.norm(self._flow_mean))
        if gps_xy is not None:
            self._hist.append((self._flow_xy.copy(), np.asarray(gps_xy, float).copy()))
            if len(self._hist) == self._hist.maxlen:
                (f0, g0), (f1, g1) = self._hist[0], self._hist[-1]
                self.flow_pos_stat = float(np.linalg.norm((g1 - g0) - (f1 - f0)))

    # -- decision -------------------------------------------------------------------------------------------------
    def check(self, t: float, ekf_ratio: float) -> bool:
        """Call at 10 Hz. Returns True the moment an alarm is raised."""
        if self.alarm_s is not None or t < WARMUP_S:
            return False
        if ekf_ratio > 1.0:
            self._rej_since = t if self._rej_since is None else self._rej_since
        else:
            self._rej_since = None
        why = ""
        if self.detector != "gates" and self._rej_since is not None and t - self._rej_since >= REJECT_ALARM_S:
            why = f"the EKF rejected GPS for {REJECT_ALARM_S:.0f} s"
        elif self.detector == "monitor" and self.mon_stat > MON_LIMIT:
            why = f"GPS innovations too big for 2 s (NIS {self.mon_stat:.1f} > {MON_LIMIT})"
        elif self.detector == "flow" and self.flow_stat > FLOW_VEL_LIMIT_M_S:
            why = f"GPS and flow velocity disagree by {self.flow_stat:.2f} m/s"
        elif self.detector == "flow" and self.flow_pos_stat > FLOW_POS_LIMIT_M:
            why = f"GPS moved {self.flow_pos_stat:.1f} m more than flow in {FLOW_POS_WINDOW_S:.0f} s"
        if not why:
            self._bad_since = None
            return False
        self._bad_since = t if self._bad_since is None else self._bad_since
        if t - self._bad_since >= ALARM_HOLD_S:
            self.alarm_s, self.why = t, why
            return True
        return False


def fly(attack: str, speed_m_s: float, detector: str, gps: str, seed: int = 0):
    """Hover at HOLD_ALT_M over (0, 0); the attack starts at ATTACK_START_S. Returns (RunResult, Guard, spoofer)."""
    from backend.sim.config import get_preset
    from backend.sim.control import Setpoint
    from backend.sim.environment import EnvConfig
    from backend.sim.physics import State
    from backend.sim.runner import run_headless
    from backend.sim.sensors import SensorConfig

    cfg = get_preset("basic")
    poor = gps == "poor"
    sensors = SensorConfig(enabled=True, estimator="ekf", gps_drift_m=1.2 if poor else 0.3,
                           gps_noise_scale=2.0 if poor else 1.0)
    env = EnvConfig(wind_speed_m_s=2.0, wind_direction_deg=60.0, gust_std_m_s=0.6)
    spoof = Spoofer(attack, speed_m_s)
    guard = Guard(detector)
    flow_rng = np.random.default_rng([seed, 99])
    state = {"landing": False, "land_from_s": 0.0, "hooked": False, "n": 0}
    every = 50  # physics steps per 10 Hz tick (500 Hz physics)

    def before(sim) -> None:
        t = sim.state.time_s
        ekf = sim.estimator
        if not state["hooked"]:
            ekf.on_gps = lambda p, pv, v, vv: guard.on_gps(t_now[0], p, pv, v, vv) if v is not None else None
            state["hooked"] = True
        t_now[0] = t
        pos_off, vel_off = spoof.offset(t)
        sim.sensors.gps_glitch_m = pos_off
        sim.sensors.gps_vel_glitch_m_s = vel_off
        state["n"] += 1
        if state["n"] % every:
            return
        truth = sim.state
        flow_ok = detector == "flow" and 1.0 < truth.pos_m[2] < 30.0
        flow_v = truth.vel_m_s[:2] + FLOW_NOISE_M_S * flow_rng.standard_normal(2) if flow_ok else None
        r = sim.sensors.readings
        gps_alive = guard.alarm_s is None
        if flow_v is not None:
            guard.on_flow(t, flow_v, r.gps_vel_m_s if gps_alive else None, r.gps_xy_m if gps_alive else None)
        if guard.check(t, ekf.test_ratio["gps_pos"]):
            sim.sensors.gps_ok = False  # response: stop listening to GPS
            if detector != "flow":
                state["landing"], state["land_from_s"] = True, t
            elif flow_v is not None:
                # Switching source: the filter's velocity may already be wrong (the spoofer pulled it), and it is
                # sure of itself, so it would reject flow as "impossible". Like EKF3 on a source change: reset the
                # velocity to the new sensor and admit the uncertainty.
                ekf.est.vel_m_s[:2] = flow_v
                ekf.P[3:5, :] = 0.0
                ekf.P[:, 3:5] = 0.0
                ekf.P[3, 3] = ekf.P[4, 4] = 0.3 ** 2
                guard.flow_resets += 1
        if guard.alarm_s is not None and flow_v is not None:
            ekf.fuse_velocity_xy("flow", flow_v, FLOW_NOISE_M_S ** 2)
        guard.rejected_gps = ekf.rejected["gps_pos"]

    t_now = [0.0]

    def setpoint(t: float) -> Setpoint:
        if state["landing"]:
            # No GPS and no flow: the position estimate will wander, so don't chase it. Like ArduPilot's EKF
            # failsafe -> LAND: stay level and come down where it is (the wind will push it a little).
            alt = max(0.0, HOLD_ALT_M - LAND_M_S * (t - state["land_from_s"]))
            return Setpoint(armed=alt > 0.05, alt_m=alt, position_control=False)
        return Setpoint(armed=True, alt_m=HOLD_ALT_M, position_control=True)

    def extra(sim) -> dict:
        pos_off, _ = spoof.offset(sim.state.time_s)
        return {"fake_x_m": round(float(pos_off[0]), 3), "mon_stat": round(guard.mon_stat, 3),
                "flow_stat": round(guard.flow_stat, 3), "flow_pos_stat": round(guard.flow_pos_stat, 3),
                "gps_ratio": round(min(sim.estimator.test_ratio["gps_pos"], 20.0), 3),
                "alarm": 0.0 if guard.alarm_s is None else 1.0}

    r = run_headless(cfg, setpoint, DURATION_S, seed, initial_state=State.hovering(cfg, HOLD_ALT_M),
                     run_type="gps_spoofing", env=env, sensors=sensors, before_step=before, extra_channels=extra)
    return r, guard, spoof


def numbers(r, guard: Guard, attack: str) -> dict:
    """How far it was really dragged, when it noticed, and false alarms."""
    T = r.telemetry
    t = np.asarray(T["t_s"])
    x, y, z = (np.asarray(T[k]) for k in ("x_m", "y_m", "z_m"))
    off = np.hypot(x, y)
    est_off = np.hypot(np.asarray(T["x_est_m"]), np.asarray(T["y_est_m"]))
    at = guard.alarm_s
    before_attack = at is not None and at < ATTACK_START_S
    i_alarm = int(np.searchsorted(t, at)) if at is not None else None
    return {
        "alarm": at is not None, "alarm_s": None if at is None else round(at, 1),
        "detect_after_s": None if at is None or before_attack or attack == "none" else round(at - ATTACK_START_S, 1),
        "false_alarm": bool(before_attack or (attack == "none" and at is not None)), "why": guard.why,
        "dragged_at_alarm_m": None if i_alarm is None else round(float(off[min(i_alarm, len(off) - 1)]), 2),
        "dragged_max_m": round(float(off.max()), 2), "end_off_m": round(float(off[-1]), 2),
        # what it believed until it stopped trusting GPS (afterwards, with no GPS, the estimate wanders anyway)
        "thought_max_m": round(float(est_off[:i_alarm or len(est_off)].max()), 2), "landed": bool(z[-1] < 0.2),
        "gps_rejected": guard.rejected_gps,
    }
