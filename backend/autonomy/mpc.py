"""🎛 Model predictive control (MPC) vs the PID cascade, at fast corners.

The reference is the simplest a mission can give: a point that slides along straight lines at a constant speed
and turns corners instantly. Nothing can follow that exactly at speed (a 90° corner at 8 m/s would need infinite
acceleration), so the question is who copes best.

  pid        The cascade (control.CascadedController), told where the point is and how fast it moves (velocity
             feedforward). It reacts to errors: it doesn't know a corner is coming until it has passed it.
  mpc_blind  An MPC that plans 1 s ahead with a model of the drone, its tilt limit and its drag, but assumes the
             reference keeps going straight. It handles the limits well, but it is surprised by every corner too.
  mpc        The same MPC, shown where the reference will really be over the next horizon (preview). It starts
             turning before the corner and picks the best compromise the tilt limit allows.

The MPC (every 20 ms):
  model, per axis   p' = v, v' = a + drag, and a follows the command u through two small lags (the attitude loop:
                    measured τ = 0.09 s each, see `TAU_ACC_S`)
  cost              Σ w_p·(p - p_ref)² + w_v·(v - v_ref)² + w_u·(u - u_ref)² + w_du·(Δu)² over the horizon
  limit             |u_xy| ≤ g·tan(tilt limit) (a disc: the thrust can tilt any way, but only so far); u_z boxed
  solver            the cost is quadratic in the commands U, so with the model "condensed" it is ½UᵀHU + gᵀU.
                    Unconstrained: U = -H⁻¹g (one precomputed solve). If that breaks the limit: FISTA = projected
                    gradient descent with momentum, pushing each step's u back onto the disc (≤ 300 iterations).
  output            only the first command is flown (control law "accel"), then it all happens again 20 ms later
                    with fresh measurements: the "receding horizon". That is what makes it feedback.

Everything is judged on the TRUE position: distance from the moving reference, distance from the path (worst =
how wide it swings at the corners), and the solver's time per step (the price of planning).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from backend.sim.config import DroneConfig, get_preset
from backend.sim.control import (
    GRAVITY_M_S2,
    MAX_CLIMB_ACCEL_M_S2,
    MAX_SINK_ACCEL_M_S2,
    MAX_TILT_AGILE_RAD,
    Setpoint,
    drag_feedforward_m_s2,
)
from backend.sim.environment import EnvConfig
from backend.sim.frames import body_up_in_world
from backend.sim.physics import State
from backend.sim.runner import RunResult, run_headless

CONTROLLERS = ("pid", "mpc_blind", "mpc")
CONTROLLER_NAMES = {"pid": "PID cascade + velocity feedforward", "mpc_blind": "MPC, no preview",
                    "mpc": "MPC with preview"}
ALT_M = 5.0
SETTLE_S = 1.0
HOLD_AFTER_S = 3.0
DT_S = 0.05  # the MPC's model step
SOLVE_EVERY_S = 0.02  # 50 Hz
TAU_ACC_S = 0.09  # each of the two lags between the acceleration asked for and the one felt (measured)
W_POS, W_VEL, W_U, W_DU = 1.0, 0.08, 0.002, 0.02
W_TERMINAL = 4.0  # the last step counts more: it stands for "and after the horizon"
FISTA_MAX_IT = 300
FISTA_TOL = 1e-4
TILT_LIMIT_RAD = MAX_TILT_AGILE_RAD  # the same limit the cascade uses when flying with feedforward
ACC_XY_MAX_M_S2 = GRAVITY_M_S2 * math.tan(TILT_LIMIT_RAD)

COURSES = {  # id -> (label, corner points in x, y at ALT_M)
    "square": ("square, 30 m sides (90° corners)", [(0, 0), (30, 0), (30, 30), (0, 30), (0, 0)]),
    "zigzag": ("zigzag (sharp 120° turns)", [(0, 0), (20, 6), (0, 12), (20, 18), (0, 24), (20, 30)]),
    "hairpin": ("hairpin: out 40 m, a U-turn 8 m wide, back", [(0, 0), (40, 0), (40, 8), (0, 8)]),
}


class Reference:
    """A point sliding along a polyline at a constant speed, starting at t0. Sharp corners, no smoothing."""

    def __init__(self, points: np.ndarray, speed_m_s: float, t0: float):
        self.points = np.asarray(points, dtype=float)
        self.seg = np.diff(self.points, axis=0)
        self.len = np.linalg.norm(self.seg, axis=1)
        self.cum = np.concatenate([[0.0], np.cumsum(self.len)])
        self.speed = speed_m_s
        self.t0 = t0

    @property
    def duration_s(self) -> float:
        return float(self.cum[-1]) / self.speed

    def at(self, t: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """(positions, velocities) at time(s) t; before the start it waits at the first point, after the end at the last."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        s = np.clip((t - self.t0) * self.speed, 0.0, self.cum[-1])
        i = np.clip(np.searchsorted(self.cum, s, side="right") - 1, 0, len(self.seg) - 1)
        f = (s - self.cum[i]) / np.maximum(self.len[i], 1e-9)
        pos = self.points[i] + self.seg[i] * f[:, None]
        moving = ((t - self.t0) >= 0) & (s < self.cum[-1])
        vel = self.seg[i] / np.maximum(self.len[i], 1e-9)[:, None] * self.speed * moving[:, None]
        return pos, vel


@dataclass
class Condensed:
    """The model over the horizon, written as predictions = Phi·state + Gam·U + Gd·drag."""

    n: int
    Pp: np.ndarray  # N x 4: position from the initial state [p, v, a, b]
    Pv: np.ndarray
    Gp: np.ndarray  # N x N: position from the commands
    Gv: np.ndarray
    Ep: np.ndarray  # N x N: position from the per-step drag acceleration
    Ev: np.ndarray
    H: np.ndarray
    H_inv: np.ndarray
    L: float  # largest eigenvalue of H: the gradient step is 1/L
    wp: np.ndarray
    wv: np.ndarray


def axis_model(dt: float = DT_S, tau: float = TAU_ACC_S) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """One axis, state [p, v, a, b]: u -> b (first lag) -> a (second lag); v' = a + drag; exact lags, Euler for p, v."""
    al = 1.0 - math.exp(-dt / tau)
    A = np.array([[1.0, dt, 0.5 * dt * dt, 0.0],
                  [0.0, 1.0, dt, 0.0],
                  [0.0, 0.0, 1.0 - al, al],
                  [0.0, 0.0, 0.0, 1.0 - al]])
    B = np.array([0.0, 0.0, 0.0, al])
    E = np.array([0.5 * dt * dt, dt, 0.0, 0.0])
    return A, B, E


def condense(n: int) -> Condensed:
    """Stack the model over n steps and build the cost's Hessian (the same for every axis)."""
    A, B, E = axis_model()
    Pp, Pv = np.zeros((n, 4)), np.zeros((n, 4))
    Gp, Gv, Ep, Ev = (np.zeros((n, n)) for _ in range(4))
    Ak = np.eye(4)
    powers = [np.eye(4)]
    for k in range(n):
        Ak = A @ Ak
        powers.append(Ak)
        Pp[k], Pv[k] = Ak[0], Ak[1]
    for k in range(n):  # prediction k (after k+1 steps)
        for j in range(k + 1):  # command j acts through A^(k-j) B
            M = powers[k - j]
            Gp[k, j], Gv[k, j] = (M @ B)[0], (M @ B)[1]
            Ep[k, j], Ev[k, j] = (M @ E)[0], (M @ E)[1]
    wp = np.full(n, W_POS)
    wv = np.full(n, W_VEL)
    wp[-1] *= W_TERMINAL
    wv[-1] *= W_TERMINAL
    D = np.eye(n) - np.eye(n, k=-1)
    H = Gp.T @ (wp[:, None] * Gp) + Gv.T @ (wv[:, None] * Gv) + W_U * np.eye(n) + W_DU * D.T @ D
    return Condensed(n, Pp, Pv, Gp, Gv, Ep, Ev, H, np.linalg.inv(H), float(np.linalg.eigvalsh(H).max()), wp, wv)


def project_xy(U: np.ndarray, a_max: float) -> np.ndarray:
    """Push each step's horizontal command back inside the disc |u| ≤ a_max."""
    r = np.linalg.norm(U, axis=1)
    k = np.where(r > a_max, a_max / np.maximum(r, 1e-12), 1.0)
    return U * k[:, None]


def solve(c: Condensed, g: np.ndarray, a_max: float, z_lo: float, z_hi: float,
          warm: np.ndarray | None = None) -> tuple[np.ndarray, int]:
    """Minimise ½UᵀHU + gᵀU for the three axes (U is N x 3) with the disc on x, y and a box on z.

    Returns (U, iterations); iterations = 0 when the unconstrained answer already obeys the limits. `warm`: last
    time's answer moved one step on (a good first guess: the plan rarely changes much in 20 ms)."""
    U = -c.H_inv @ g

    def proj(V: np.ndarray) -> np.ndarray:
        V = V.copy()
        V[:, :2] = project_xy(V[:, :2], a_max)
        V[:, 2] = np.clip(V[:, 2], z_lo, z_hi)
        return V

    P = proj(U)
    if np.allclose(P, U):
        return U, 0
    if warm is not None:
        W = proj(warm)
        if 0.5 * np.sum(W * (c.H @ W)) + np.sum(g * W) < 0.5 * np.sum(P * (c.H @ P)) + np.sum(g * P):
            P = W
    U = P
    Y, tk = U.copy(), 1.0
    for it in range(1, FISTA_MAX_IT + 1):
        U_new = proj(Y - (c.H @ Y + g) / c.L)
        t_new = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * tk * tk))
        Y = U_new + ((tk - 1.0) / t_new) * (U_new - U)
        done = float(np.abs(U_new - U).max()) < FISTA_TOL
        U, tk = U_new, t_new
        if done:
            break
    return U, it


class MPCFollower:
    """Flies the reference with the MPC. `setpoint_for(est, t, truth)` every step; solves every SOLVE_EVERY_S."""

    def __init__(self, ref: Reference, cfg: DroneConfig, horizon_s: float = 1.0, preview: bool = True):
        self.ref = ref
        self.cfg = cfg
        self.preview = preview
        self.c = condense(max(2, int(round(horizon_s / DT_S))))
        self.u_prev = np.zeros(3)
        self.b = np.zeros(3)  # the model's hidden first lag, kept by running the model on what was flown
        self.a = np.zeros(3)
        self.U_last: np.ndarray | None = None
        self._t_solve = -1.0
        self._t_last_solve: float | None = None
        self._t_model = None
        self.solve_ms: list[float] = []
        self.solve_t_s: list[float] = []
        self.iterations: list[int] = []
        self.limited_share = 0  # solves where the limit was active
        self.plan_log: list[tuple[float, np.ndarray]] = []  # (t, predicted positions) now and then, for the plot
        self.sp = Setpoint(armed=True, alt_m=ALT_M, position_control=True, law="accel", acc_ff_m_s2=(0.0, 0.0, 0.0))
        self.done = False

    def _references(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        times = t + DT_S * np.arange(1, self.c.n + 1)
        if self.preview:
            return self.ref.at(times)
        p0, v0 = self.ref.at(t)  # no preview: "it will keep going the way it is going now"
        return p0 + v0 * (times - t)[:, None], np.repeat(v0, self.c.n, axis=0)

    def _measured_accel(self, est: State) -> np.ndarray:
        """The model's 'a' now: horizontal from the tilt (thrust ≈ weight), vertical from the model itself."""
        up = body_up_in_world(est.quat)
        a = self.a.copy()
        a[:2] = GRAVITY_M_S2 * up[:2] / max(up[2], 0.3)
        return a

    def setpoint_for(self, est: State, t: float, truth: State | None = None) -> Setpoint:
        if self._t_model is not None:  # run the model's lags on the command flown since last time
            dt = t - self._t_model
            if dt > 0:
                al = 1.0 - math.exp(-dt / TAU_ACC_S)
                self.a += al * (self.b - self.a)
                self.b += al * (self.u_prev - self.b)
        self._t_model = t
        if t - self._t_solve < SOLVE_EVERY_S - 1e-9:
            return self.sp
        self._t_solve = t
        c = self.c
        pr, vr = self._references(t)
        drag = -np.array([drag_feedforward_m_s2(self.cfg, v) for v in vr])  # N x 3, the model's disturbance
        a_now = self._measured_accel(est)
        g = np.zeros((c.n, 3))
        for k in range(3):
            s0 = np.array([est.pos_m[k], est.vel_m_s[k], a_now[k], self.b[k]])
            ep = c.Pp @ s0 + c.Ep @ drag[:, k] - pr[:, k]
            ev = c.Pv @ s0 + c.Ev @ drag[:, k] - vr[:, k]
            u_ref = -drag[:, k]
            g[:, k] = c.Gp.T @ (c.wp * ep) + c.Gv.T @ (c.wv * ev) - W_U * u_ref
            g[0, k] -= W_DU * self.u_prev[k]
        start = time.perf_counter()
        warm = None
        if self.U_last is not None:  # shift last answer by the time since (in model steps), repeat the end
            k = min(int(round((t - self._t_last_solve) / DT_S)), c.n - 1) if self._t_last_solve is not None else 0
            warm = np.vstack([self.U_last[k:], np.repeat(self.U_last[-1:], k, axis=0)])
        self._t_last_solve = t
        U, it = solve(c, g, ACC_XY_MAX_M_S2, -MAX_SINK_ACCEL_M_S2, MAX_CLIMB_ACCEL_M_S2, warm)
        self.solve_ms.append(1000.0 * (time.perf_counter() - start))
        self.solve_t_s.append(t)
        self.iterations.append(it)
        self.limited_share += it > 0
        self.U_last = U
        self.u_prev = U[0].copy()
        self.sp.acc_ff_m_s2 = tuple(float(x) for x in U[0])
        p_ref, _ = self.ref.at(t)
        self.sp.x_m, self.sp.y_m, self.sp.alt_m = (float(x) for x in p_ref[0])
        if len(self.plan_log) == 0 or t - self.plan_log[-1][0] >= 0.5:
            self.plan_log.append((t, self.predict(est, a_now, U, drag)))
        return self.sp

    def predict(self, est: State, a_now: np.ndarray, U: np.ndarray, drag: np.ndarray) -> np.ndarray:
        """Where the MPC expects to be over the horizon (N x 3)."""
        c = self.c
        out = np.zeros((c.n, 3))
        for k in range(3):
            s0 = np.array([est.pos_m[k], est.vel_m_s[k], a_now[k], self.b[k]])
            out[:, k] = c.Pp @ s0 + c.Gp @ U[:, k] + c.Ep @ drag[:, k]
        return out


class PIDFollower:
    """The cascade: chase the moving point, told its velocity (feedforward). No acceleration feedforward: the
    reference's acceleration is zero on the straights and infinite at the corners."""

    def __init__(self, ref: Reference):
        self.ref = ref
        self.sp = Setpoint(armed=True, alt_m=ALT_M, position_control=True)
        self.done = False

    def setpoint_for(self, est: State, t: float, truth: State | None = None) -> Setpoint:
        p, v = self.ref.at(t)
        self.sp.x_m, self.sp.y_m, self.sp.alt_m = (float(x) for x in p[0])
        self.sp.vel_ff_m_s = tuple(float(x) for x in v[0]) if t >= self.ref.t0 else None
        return self.sp


def course_points(course: str) -> np.ndarray:
    if course not in COURSES:
        raise ValueError(f"Unknown course '{course}'. Choose one of: {', '.join(COURSES)}.")
    return np.array([[x, y, ALT_M] for x, y in COURSES[course][1]], dtype=float)


def fly(course: str, controller: str, speed_m_s: float, horizon_s: float = 1.0, config: DroneConfig | None = None,
        env: EnvConfig | None = None, seed: int = 0) -> tuple[RunResult, Reference, object]:
    """Fly one course with one controller (calm air unless env says otherwise)."""
    if controller not in CONTROLLERS:
        raise ValueError(f"Unknown controller '{controller}'. Choose one of: {', '.join(CONTROLLERS)}.")
    cfg = config or get_preset("basic")
    pts = course_points(course)
    ref = Reference(pts, speed_m_s, SETTLE_S)
    follower = PIDFollower(ref) if controller == "pid" else MPCFollower(ref, cfg, horizon_s, controller == "mpc")
    init = State.hovering(cfg, ALT_M)
    init.pos_m[:2] = pts[0, :2]
    duration = SETTLE_S + ref.duration_s + HOLD_AFTER_S
    r = run_headless(cfg, follower, duration, seed=seed, initial_state=init, run_type="mpc", env=env)
    return r, ref, follower


def path_distance(pos: np.ndarray, pts: np.ndarray) -> np.ndarray:
    from .agile import distance_to_path_m
    return distance_to_path_m(pos, pts)


def numbers(r: RunResult, ref: Reference, follower) -> dict:
    """Tracking error (vs the moving point), path error (vs the lines), corner swing, tilt, solver cost."""
    T = r.telemetry
    t = np.asarray(T["t_s"])
    pos = np.column_stack([T["x_m"], T["y_m"], T["z_m"]])
    p_ref, _ = ref.at(t)
    moving = (t >= ref.t0) & (t <= ref.t0 + ref.duration_s)
    err = np.linalg.norm(pos - p_ref, axis=1)
    path = path_distance(pos[t >= ref.t0], ref.points)
    roll, pitch = np.asarray(T["roll_rad"]), np.asarray(T["pitch_rad"])
    tilt = np.degrees(np.arccos(np.clip(np.cos(roll) * np.cos(pitch), -1, 1)))
    end = ref.points[-1]
    after = t >= ref.t0 + ref.duration_s
    near = np.linalg.norm(pos - end, axis=1) < 1.0
    arrived = np.nonzero(after & near)[0]
    out = {
        "track_err_mean_m": round(float(err[moving].mean()), 2),
        "track_err_max_m": round(float(err[moving].max()), 2),
        "path_err_mean_m": round(float(path.mean()), 2),
        "path_err_max_m": round(float(path.max()), 2),
        "max_tilt_deg": round(float(tilt[t >= ref.t0].max()), 1),
        "alt_err_max_m": round(float(np.abs(pos[t >= ref.t0, 2] - ALT_M).max()), 2),
        "late_at_end_s": round(float(t[arrived[0]] - (ref.t0 + ref.duration_s)), 2) if len(arrived) else None,
        "course_time_s": round(ref.duration_s, 2),
    }
    out |= {"solve_ms_mean": None, "solve_ms_max": None}  # the cascade has no solver: a few multiplications per step
    if isinstance(follower, MPCFollower) and follower.solve_ms:
        ms = np.array(follower.solve_ms)
        out |= {"solve_ms_mean": round(float(ms.mean()), 2), "solve_ms_max": round(float(ms.max()), 2),
                "limit_active_pct": round(100.0 * follower.limited_share / len(ms), 1),
                "iterations_max": int(max(follower.iterations)), "horizon_steps": follower.c.n}
    return out
