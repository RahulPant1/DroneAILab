"""✈ Fixed-wing and VTOL (quadplane) flight in DroneLab's own NumPy physics.

A wing makes lift from forward speed: L = ½ρV²·S·CL(α), where α (the angle of attack) is the angle between the
wing and the air flowing past it. CL grows with α until about 14°, then the airflow separates from the top of the
wing and lift collapses: the STALL. Drag D = ½ρV²·S·(CD0 + k·CL²): the second part is the price of making lift.
A plane only needs thrust to cancel drag, about a tenth of its weight, where a multirotor must hold up all of it.

The model ("point mass + attitude"): position and velocity are integrated from the real forces (lift, drag,
thrust, gravity, the lift motors), with α from the attitude and the air-relative velocity, so stall, glide,
turns, wind and transitions all come out of the physics. The attitude (bank φ, pitch θ) follows the autopilot's
commands through a 0.25 s lag, standing in for the inner attitude loops (as in ArduPlane). Turns are
coordinated: the nose follows the air-relative direction of flight (no sideslip). θ is nose-UP positive here.

The autopilot is ArduPlane-like:
  L1 guidance    steer for a point L1 metres ahead on the track: lateral acceleration 2·V²·sin(η)/L1, bank = atan(a/g)
  TECS           total energy (height + speed) is the throttle's job; the balance between them is the pitch's
                 job. Below the minimum speed the balance is given to speed only (stall prevention).
  Quadplane      four lift motors hover it like a multirotor; to TRANSITION, the forward motor runs flat out while
                 the lift motors hold height; once the airspeed passes ARSPD_MIN the wing takes over and the lift
                 motors ramp down over Q_TRANS_S. Back-transition: forward motor off, lift motors on, slow down,
                 hover, land.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

RHO = 1.225
G = 9.81
DT_S = 0.01
TELEMETRY_EVERY = 10  # 10 Hz


@dataclass(frozen=True)
class Airframe:
    """A small electric plane (or the same with four lift motors on booms)."""

    name: str
    mass_kg: float
    wing_area_m2: float = 0.40
    span_m: float = 1.6
    cl0: float = 0.25
    cl_alpha: float = 5.0  # per radian
    alpha_stall_deg: float = 14.0
    cd0: float = 0.030
    oswald: float = 0.8
    thrust_static_n: float = 16.0
    prop_pitch_speed_m_s: float = 32.0  # the forward prop gives no thrust above this airspeed
    prop_disk_m2: float = 0.045
    motor_eff: float = 0.75
    lift_max_n: float = 0.0  # four lift motors together (0 = a plain plane)
    lift_disk_m2: float = 0.203  # 4 x 10-inch props
    lift_fm: float = 0.6  # rotor figure of merit
    lift_motor_eff: float = 0.8
    tau_att_s: float = 0.25

    @property
    def k_induced(self) -> float:
        ar = self.span_m**2 / self.wing_area_m2
        return 1.0 / (math.pi * self.oswald * ar)

    @property
    def cl_max(self) -> float:
        return self.cl0 + self.cl_alpha * math.radians(self.alpha_stall_deg)

    def stall_speed(self, bank_rad: float = 0.0) -> float:
        """Level flight needs L = m·g / cos(bank): below this speed even the most lift isn't enough."""
        return math.sqrt(2 * self.mass_kg * G / (RHO * self.wing_area_m2 * self.cl_max * math.cos(bank_rad)))

    def cl(self, alpha: float) -> float:
        a_s = math.radians(self.alpha_stall_deg)
        if alpha <= a_s:
            return self.cl0 + self.cl_alpha * max(alpha, -0.3)
        return max(0.6 * self.cl_max, self.cl_max - 3.0 * (alpha - a_s))  # separated flow: lift collapses

    def cd(self, cl: float, alpha: float) -> float:
        extra = 1.2 * math.sin(alpha) ** 2 if alpha > math.radians(self.alpha_stall_deg) else 0.0
        return self.cd0 + self.k_induced * cl * cl + extra

    def best_glide(self) -> tuple[float, float]:
        """(L/D max, its speed): where CD0 = k·CL²."""
        cl = math.sqrt(self.cd0 / self.k_induced)
        ld = cl / (2 * self.cd0)
        v = math.sqrt(2 * self.mass_kg * G / (RHO * self.wing_area_m2 * cl))
        return ld, v


AIRFRAMES = {
    "plane": Airframe("plane (hand-launched, 2.0 kg)", 2.0),
    "quadplane": Airframe("quadplane VTOL (2.5 kg: + lift motors and booms)", 2.5, cd0=0.045, lift_max_n=50.0),
}
ARSPD_MIN_M_S = 12.0  # the wing takes over above this (ArduPlane's ARSPD_FBW_MIN / Q_ASSIST_SPEED idea)
Q_TRANS_S = 2.0
MAX_BANK_RAD = math.radians(45.0)
STALL_NOSE_DROP_RAD = math.radians(-15.0)
STALL_REATTACH_RAD = math.radians(5.0)
MIN_GROUNDSPEED_M_S = 5.0  # into a strong wind, fly faster through the air so it still gets somewhere (MIN_GNDSPD)
STALL_MIN_S = 1.0  # a stall takes about a second to recover from, even with the nose down
HOVER_SPEED_M_S = 5.0  # the quadplane's top speed as a multirotor (like Q_WP_SPEED)
PITCH_MIN_RAD, PITCH_MAX_RAD = math.radians(-20.0), math.radians(25.0)
L1_PERIOD_S = 17.0  # NAVL1_PERIOD
L1_DAMPING = 0.75


@dataclass
class State:
    pos: np.ndarray
    vel: np.ndarray
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0  # ENU: 0 = east, counter-clockwise
    lift_n: float = 0.0  # the lift motors' total thrust now (they lag their command)
    on_ground: bool = False
    stalled: bool = False
    touchdown_vz: float = 0.0


def body_axes(s: State) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Forward, left-wing and up axes (world frame) from yaw, pitch (nose up +) and roll (right wing down +)."""
    cp, sp, cy, sy = math.cos(s.pitch), math.sin(s.pitch), math.cos(s.yaw), math.sin(s.yaw)
    x = np.array([cp * cy, cp * sy, sp])
    y0 = np.array([-sy, cy, 0.0])
    z0 = np.cross(x, y0)
    cr, sr = math.cos(s.roll), math.sin(s.roll)
    return x, cr * y0 + sr * z0, cr * z0 - sr * y0


@dataclass
class Forces:
    alpha: float = 0.0
    airspeed: float = 0.0
    lift_n: float = 0.0
    drag_n: float = 0.0
    thrust_n: float = 0.0
    p_forward_w: float = 0.0
    p_lift_w: float = 0.0


class Physics:
    def __init__(self, af: Airframe, wind: np.ndarray, rng: np.random.Generator):
        self.af = af
        self.wind = wind
        self.rng = rng
        self.drop = 0.0  # a wing dropping in a stall (one wing stalls first)
        self.stall_s = 0.0

    def step(self, s: State, roll_cmd: float, pitch_cmd: float, throttle: float, lift_cmd_n: float,
             yaw_cmd: float | None = None) -> Forces:
        af = self.af
        k = 1.0 - math.exp(-DT_S / af.tau_att_s)
        if s.stalled:  # the elevator can't hold the nose up any more: it drops (a stable plane's way out)
            pitch_cmd = min(pitch_cmd, STALL_NOSE_DROP_RAD)
        s.roll += k * (float(np.clip(roll_cmd, -1.2, 1.2)) + self.drop - s.roll)
        s.pitch += k * (float(np.clip(pitch_cmd, -0.8, 0.8)) - s.pitch)
        s.lift_n += (1.0 - math.exp(-DT_S / 0.1)) * (float(np.clip(lift_cmd_n, 0.0, af.lift_max_n)) - s.lift_n)
        va = s.vel - self.wind
        V = float(np.linalg.norm(va))
        vh = math.hypot(va[0], va[1])
        if vh > 3.0:
            s.yaw = math.atan2(va[1], va[0])  # coordinated: the nose follows the airflow
        elif yaw_cmd is not None:
            s.yaw = yaw_cmd
        x, _, z = body_axes(s)
        f = Forces(airspeed=V)
        force = np.array([0.0, 0.0, -af.mass_kg * G])
        if V > 0.5:
            vhat = va / V
            f.alpha = math.atan2(-float(va @ z), float(va @ x))
            cl = af.cl(f.alpha)
            q = 0.5 * RHO * V * V * af.wing_area_m2
            f.lift_n = q * cl
            f.drag_n = q * af.cd(cl, f.alpha)
            ldir = z - float(z @ vhat) * vhat
            n = float(np.linalg.norm(ldir))
            if n > 1e-6:
                force += f.lift_n * ldir / n
            force -= f.drag_n * vhat
        wingborne = s.lift_n < 0.3 * af.mass_kg * G  # the lift motors aren't holding it up
        a_s = math.radians(af.alpha_stall_deg)
        # the flow separates above the stall angle and only re-attaches well below it (hysteresis)
        stalled = V > 2.0 and wingborne and (f.alpha > a_s or (s.stalled and (
            f.alpha > a_s - STALL_REATTACH_RAD or self.stall_s < STALL_MIN_S)))
        self.stall_s = self.stall_s + DT_S if stalled else 0.0
        if stalled and not s.stalled:
            self.drop = float(self.rng.choice([-1.0, 1.0])) * math.radians(self.rng.uniform(15.0, 35.0))
        elif not stalled:
            self.drop *= 0.98
        s.stalled = stalled
        v_fwd = max(0.0, float(va @ x))
        f.thrust_n = float(np.clip(throttle, 0.0, 1.0)) * af.thrust_static_n * max(0.0, 1.0 - v_fwd / af.prop_pitch_speed_m_s)
        force += f.thrust_n * x + s.lift_n * z
        if f.thrust_n > 0:  # momentum theory with the incoming air (v_fwd)
            vi = -v_fwd / 2 + math.sqrt(v_fwd**2 / 4 + f.thrust_n / (2 * RHO * af.prop_disk_m2))
            f.p_forward_w = f.thrust_n * (v_fwd + vi) / af.motor_eff
        if s.lift_n > 0:
            f.p_lift_w = s.lift_n**1.5 / math.sqrt(2 * RHO * af.lift_disk_m2) / af.lift_fm / af.lift_motor_eff
        s.vel = s.vel + force / af.mass_kg * DT_S
        s.pos = s.pos + s.vel * DT_S
        s.on_ground = False
        if s.pos[2] <= 0.0 and s.vel[2] <= 0.0:  # on the ground: it can't sink into it (or slide on it)
            s.touchdown_vz = float(s.vel[2])
            s.pos[2] = 0.0
            s.vel[:] = 0.0
            s.on_ground = True
        return f


@dataclass
class TECS:
    """Total Energy Control, simplified. Specific energies (per kg): height g·h, speed V²/2."""

    af: Airframe
    thr_i: float = 0.0
    pitch_i: float = 0.0
    v_prev: float | None = None
    vdot: float = 0.0

    def update(self, s: State, f: Forces, h_cmd: float, v_cmd: float, throttle_allowed: bool = True,
               speed_only: bool = False, climb_ff: float = 0.0) -> tuple[float, float]:
        af = self.af
        V = max(f.airspeed, 1.0)
        if self.v_prev is not None:
            self.vdot += 0.1 * ((V - self.v_prev) / DT_S - self.vdot)
        self.v_prev = V
        v_min = 1.15 * af.stall_speed(abs(s.roll))
        underspeed = V < v_min
        climb_cmd = float(np.clip(climb_ff + 0.3 * (h_cmd - s.pos[2]), -3.0, 4.0))
        acc_cmd = float(np.clip(0.5 * (max(v_cmd, v_min) - V), -1.5, 1.5))
        hdot = float(s.vel[2])
        ste_dem, ste = G * climb_cmd + V * acc_cmd, G * hdot + V * self.vdot
        # balance: >0 means "more height, less speed". Speed only when slow (stall prevention) or gliding.
        w = 0.0 if (underspeed or speed_only or not throttle_allowed) else 1.0
        seb_dem = w * G * climb_cmd - V * acc_cmd
        seb = w * G * hdot - V * self.vdot
        # throttle: trim from the drag at this speed, plus a PI on the energy rate
        cl_need = 2 * af.mass_kg * G / (RHO * V * V * af.wing_area_m2 * max(math.cos(s.roll), 0.5))
        drag = 0.5 * RHO * V * V * af.wing_area_m2 * (af.cd0 + af.k_induced * cl_need**2)
        t_avail = max(af.thrust_static_n * (1.0 - V / af.prop_pitch_speed_m_s), 0.5)
        thr_ff = (drag + af.mass_kg * (G * climb_cmd + V * acc_cmd) / V) / t_avail
        err = ste_dem - ste
        self.thr_i = float(np.clip(self.thr_i + 0.01 * err * DT_S, -0.3, 0.3))
        throttle = float(np.clip(thr_ff + 0.03 * err + self.thr_i, 0.0, 1.0)) if throttle_allowed else 0.0
        # pitch: the flight path for the wanted climb + the wing's trim angle, plus a PI on the balance
        alpha_trim = (min(cl_need, af.cl_max * 0.9) - af.cl0) / af.cl_alpha
        gamma = math.asin(float(np.clip(w * climb_cmd / V, -0.5, 0.5)))
        b_err = seb_dem - seb
        self.pitch_i = float(np.clip(self.pitch_i + 0.002 * b_err * DT_S, -0.2, 0.2))
        pitch = gamma + alpha_trim + 0.012 * b_err + self.pitch_i
        if w == 0.0:  # speed only: pitch alone holds the speed (nose down to speed up), height is what's left
            pitch = alpha_trim - 0.1 + 0.05 * (V - max(v_cmd, v_min)) + self.pitch_i
        return throttle, float(np.clip(pitch, PITCH_MIN_RAD, PITCH_MAX_RAD))


def l1_bank(s: State, a: np.ndarray, b: np.ndarray) -> float:
    """L1 guidance along the leg a->b (ground frame, so wind is handled)."""
    vg = s.vel[:2]
    speed = max(float(np.linalg.norm(vg)), 3.0)
    l1 = L1_DAMPING * L1_PERIOD_S * speed / math.pi
    ab = b - a
    lab = float(np.linalg.norm(ab))
    u = ab / max(lab, 1e-6)
    p = s.pos[:2]
    along = float((p - a) @ u)
    cross = p - (a + u * along)
    xt = float(np.linalg.norm(cross))
    ahead = math.sqrt(max(l1 * l1 - xt * xt, 0.0)) if xt < l1 else 0.0
    target = a + u * (along + ahead) if xt < l1 else a + u * along
    to_t = target - p
    eta = math.atan2(vg[0] * to_t[1] - vg[1] * to_t[0], float(vg @ to_t))
    a_lat = 2.0 * speed * speed / l1 * math.sin(float(np.clip(eta, -math.pi / 2, math.pi / 2)))
    return float(np.clip(-math.atan(a_lat / G), -MAX_BANK_RAD, MAX_BANK_RAD))  # left turn = negative roll


@dataclass
class Mission:
    kind: str
    waypoints: list[tuple[float, float, float]]  # x, y, height
    start: tuple[float, float, float, float]  # x, y, z, heading (rad)
    airborne: bool
    laps: int = 1


MISSIONS = {
    "circuit": "a 400 x 200 m circuit at 60 m, twice",
    "trip": "a 1 km trip and back: take off, fly, land",
    "glide": "motor off at 80 m: glide as far as it can",
    "stall": "motor off at 80 m, the pilot pulls up to hold height",
}
TRIP_M = 1000.0
CRUISE_ALT_M = 60.0


def airspeed_for(v_cmd: float, wind: np.ndarray, pos: np.ndarray, target: np.ndarray | None) -> float:
    """Raise the airspeed so the ground speed toward the target stays above MIN_GROUNDSPEED_M_S."""
    if target is None:
        return v_cmd
    d = target - pos[:2]
    n = float(np.linalg.norm(d))
    if n < 1e-6:
        return v_cmd
    head = -float(wind[:2] @ (d / n))  # headwind component
    return max(v_cmd, MIN_GROUNDSPEED_M_S + head)


def mission_for(kind: str) -> Mission:
    if kind == "circuit":
        return Mission(kind, [(0, 0, 60), (400, 0, 60), (400, 200, 60), (0, 200, 60)], (-100.0, 0.0, 60.0, 0.0), True, 2)
    if kind == "trip":
        return Mission(kind, [(TRIP_M, 0, CRUISE_ALT_M), (TRIP_M, 120, CRUISE_ALT_M), (0, 120, CRUISE_ALT_M)],
                       (0.0, 0.0, 0.0, 0.0), False)
    if kind in ("glide", "stall"):
        return Mission(kind, [(3000, 0, 80)], (0.0, 0.0, 80.0, 0.0), True)
    raise ValueError(f"Unknown mission '{kind}'. Choose one of: {', '.join(MISSIONS)}.")


@dataclass
class Log:
    rows: dict = field(default_factory=lambda: {k: [] for k in (
        "t_s", "x_m", "y_m", "z_m", "airspeed_m_s", "groundspeed_m_s", "alpha_deg", "roll_deg", "pitch_deg",
        "throttle_pct", "lift_n", "p_forward_w", "p_lift_w", "energy_wh", "phase")})

    def add(self, **kw) -> None:
        for k, v in kw.items():
            self.rows[k].append(v)


PHASES = ("hover", "transition", "wing", "back_transition", "landing", "approach", "glide", "landed")
BACK_TRANSITION_BEFORE_M = 150.0
GLIDE_SLOPE_DEG, APPROACH_AIM_BEFORE_M, FLARE_M = 6.0, 60.0, 3.0  # the plane's landing  # the quadplane starts slowing down this far before the landing spot


def fly(aircraft: str, mission: str, cruise_m_s: float = 16.0, wind_m_s: float = 0.0, seed: int = 0,
        max_s: float = 600.0) -> tuple[dict, dict]:
    """Fly one mission. Wind blows FROM the west (towards +x). Returns (telemetry, events)."""
    af = AIRFRAMES[aircraft]
    m = mission_for(mission)
    rng = np.random.default_rng(seed)
    wind = np.array([wind_m_s, 0.0, 0.0])
    phys = Physics(af, wind, rng)
    tecs = TECS(af)
    x0, y0, z0, hdg = m.start
    vtol = af.lift_max_n > 0
    if m.airborne:
        v0 = cruise_m_s * np.array([math.cos(hdg), math.sin(hdg), 0.0]) + wind
        s = State(np.array([x0, y0, z0]), v0, yaw=hdg)
        phase = "glide" if mission in ("glide", "stall") else "wing"
        s.pitch = (2 * af.mass_kg * G / (RHO * cruise_m_s**2 * af.wing_area_m2) - af.cl0) / af.cl_alpha
    elif vtol:
        s = State(np.array([x0, y0, 0.0]), np.zeros(3), yaw=hdg, on_ground=False)
        phase = "hover"
    else:  # hand launch: thrown level at 10 m/s through the air, 2 m up
        s = State(np.array([x0, y0, 2.0]), 10.0 * np.array([math.cos(hdg), math.sin(hdg), 0.0]) + wind, yaw=hdg,
                  pitch=math.radians(5))
        phase = "wing"
    log = Log()
    events: dict = {"stalls": 0, "stall_t": [], "transition_s": None, "back_transition_s": None,
                    "touchdown_v_m_s": None, "touchdown_xy": None, "launch_pos": [x0, y0]}
    energy = 0.0
    wp_i, lap = 0, 0
    if m.kind == "trip":  # the plane glides in from the far end; the quadplane slows down before the pad
        m.waypoints = m.waypoints[:2] + ([(BACK_TRANSITION_BEFORE_M, 120.0, CRUISE_ALT_M)] if vtol else [])
    legs = [np.array(w[:2], dtype=float) for w in m.waypoints]
    prev = np.array([x0, y0], dtype=float)
    trans_t0 = None
    lift_hover = af.mass_kg * G
    hover_target = np.array([x0, y0, CRUISE_ALT_M])
    climb_alt = CRUISE_ALT_M
    landing_spot = np.array([x0, y0 + 120.0]) if mission == "trip" else None
    alt_i = 0.0
    f = Forces()
    t = 0.0
    motor_off_at = 5.0
    was_stalled = False
    done = False
    flare = False
    airborne_once = m.airborne or not vtol
    while t < max_s:
        roll_cmd = pitch_cmd = 0.0
        throttle, lift_cmd = 0.0, 0.0
        yaw_cmd = None
        h_cmd = m.waypoints[wp_i][2] if wp_i < len(m.waypoints) else CRUISE_ALT_M
        target = legs[wp_i] if wp_i < len(legs) else None
        if phase in ("hover", "landing"):  # multirotor-style: lift motors, tilt toward the target
            if phase == "landing":
                hover_target = np.array([*landing_spot, max(0.0, s.pos[2] - 1.5)]) if s.pos[2] > 0.3 else hover_target
            e = hover_target - s.pos
            v_cmd = 0.5 * e[:2]
            n = float(np.linalg.norm(v_cmd))
            if n > HOVER_SPEED_M_S:
                v_cmd *= HOVER_SPEED_M_S / n
            a_des = np.clip(1.5 * (v_cmd - s.vel[:2]), -3.0, 3.0)
            fwd = np.array([math.cos(s.yaw), math.sin(s.yaw)])
            left = np.array([-fwd[1], fwd[0]])
            pitch_cmd = -math.atan(float(a_des @ fwd) / G)
            roll_cmd = -math.atan(float(a_des @ left) / G)
            vz_cmd = float(np.clip(1.0 * e[2], -1.5 if phase == "landing" else -2.0, 2.5))
            az = 2.0 * (vz_cmd - s.vel[2])
            alt_i = float(np.clip(alt_i + 0.5 * (vz_cmd - s.vel[2]) * DT_S, -3, 3))
            lift_cmd = af.mass_kg * (G + az + alt_i) / max(math.cos(s.roll) * math.cos(s.pitch), 0.6)
            yaw_cmd = hdg
            if phase == "hover" and s.pos[2] > climb_alt - 1.0:
                phase, trans_t0 = "transition", t
        elif phase == "transition":
            throttle = 1.0
            pitch_cmd = math.radians(2.0)
            e_z = climb_alt - s.pos[2]
            az = 2.0 * (float(np.clip(1.0 * e_z, -2, 2)) - s.vel[2])
            wing_lift = f.lift_n * math.cos(s.roll)
            lift_cmd = max(0.0, af.mass_kg * (G + az) - wing_lift)
            if f.airspeed >= ARSPD_MIN_M_S:
                if events["transition_s"] is None:
                    events["transition_s"] = round(t - trans_t0, 1)
                    trans_t0 = t
                ramp = 1.0 - (t - trans_t0) / Q_TRANS_S
                throttle, pitch_cmd = tecs.update(s, f, climb_alt, cruise_m_s)
                lift_cmd *= max(ramp, 0.0)
                if ramp <= 0:
                    phase = "wing"
        elif phase in ("wing", "glide"):
            if target is not None:
                roll_cmd = l1_bank(s, prev, target)
            if phase == "glide" and t >= motor_off_at:
                if mission == "stall":  # the pilot holds height with the elevator and ignores the speed
                    alt_i = float(np.clip(alt_i + 0.02 * (80.0 - s.pos[2]) * DT_S, -0.3, 0.3))
                    pitch_cmd = 0.08 * (80.0 - s.pos[2]) - 0.05 * s.vel[2] + alt_i + math.radians(3)
                    throttle = 0.0
                else:
                    throttle, pitch_cmd = tecs.update(s, f, h_cmd, AIRFRAMES[aircraft].best_glide()[1],
                                                      throttle_allowed=False)
            else:
                throttle, pitch_cmd = tecs.update(s, f, h_cmd, airspeed_for(cruise_m_s, wind, s.pos, target))
            # waypoint reached?
            if target is not None and float(np.linalg.norm(target - s.pos[:2])) < 25.0:
                prev = target
                wp_i += 1
                if wp_i >= len(legs):
                    if m.kind == "circuit" and lap + 1 < m.laps:
                        lap += 1
                        wp_i = 0
                    elif m.kind == "circuit":
                        done = True
                    elif m.kind == "trip":
                        if vtol:
                            phase = "back_transition"
                            events["bt_t0"] = t
                        else:
                            phase = "approach"
                    else:
                        wp_i = 0
        elif phase == "back_transition":
            throttle = 0.0
            pitch_cmd = math.radians(6.0)
            e_z = CRUISE_ALT_M - s.pos[2]
            az = 2.0 * (float(np.clip(1.0 * e_z, -2, 2)) - s.vel[2])
            lift_cmd = max(0.0, af.mass_kg * (G + az) - f.lift_n * math.cos(s.roll))
            if math.hypot(s.vel[0], s.vel[1]) < 4.0:  # slow over the ground (in wind the AIR still flows past)
                events["back_transition_s"] = round(t - events.pop("bt_t0"), 1)
                hover_target = np.array([*landing_spot, CRUISE_ALT_M])
                phase = "landing"
                hdg = s.yaw
        elif phase == "approach":  # the plain plane: glide in on a slope to the landing field, flare, touch down
            a_pt, b_pt = np.array([TRIP_M * 0.5, 120.0]), landing_spot
            roll_cmd = l1_bank(s, a_pt, b_pt)
            dist = float(np.linalg.norm(b_pt - s.pos[:2]))
            h_slope = min(CRUISE_ALT_M, max(0.0, dist - APPROACH_AIM_BEFORE_M) * math.tan(math.radians(GLIDE_SLOPE_DEG)))
            flare = flare or s.pos[2] < FLARE_M
            if not flare:
                on_slope = dist - APPROACH_AIM_BEFORE_M < CRUISE_ALT_M / math.tan(math.radians(GLIDE_SLOPE_DEG))
                sink = -math.hypot(s.vel[0], s.vel[1]) * math.tan(math.radians(GLIDE_SLOPE_DEG)) if on_slope else 0.0
                throttle, pitch_cmd = tecs.update(s, f, h_slope, airspeed_for(1.3 * af.stall_speed(), wind, s.pos, b_pt),
                                                  climb_ff=sink)
                throttle = min(throttle, 0.3)
            else:
                throttle, pitch_cmd = 0.0, math.radians(6.0)  # flare: motor off, nose up a little, settle on
        if s.on_ground and airborne_once:
            events["touchdown_v_m_s"] = round(abs(s.touchdown_vz), 2)
            phase = "landed"
        if phase == "landed":
            log.add(t_s=t, x_m=s.pos[0], y_m=s.pos[1], z_m=s.pos[2], airspeed_m_s=0.0, groundspeed_m_s=0.0,
                    alpha_deg=0.0, roll_deg=0.0, pitch_deg=0.0, throttle_pct=0.0, lift_n=0.0, p_forward_w=0.0,
                    p_lift_w=0.0, energy_wh=energy / 3600.0, phase=PHASES.index("landed"))
            events["touchdown_xy"] = [round(float(s.pos[0]), 1), round(float(s.pos[1]), 1)]
            break
        f = phys.step(s, roll_cmd, pitch_cmd, throttle, lift_cmd, yaw_cmd)
        airborne_once = airborne_once or s.pos[2] > 3.0
        if s.stalled and not was_stalled:
            events["stalls"] += 1
            events["stall_t"].append(round(t, 1))
        was_stalled = s.stalled
        energy += (f.p_forward_w + f.p_lift_w) * DT_S
        k = int(round(t / DT_S))
        if k % TELEMETRY_EVERY == 0:
            log.add(t_s=round(t, 2), x_m=float(s.pos[0]), y_m=float(s.pos[1]), z_m=float(s.pos[2]),
                    airspeed_m_s=f.airspeed, groundspeed_m_s=math.hypot(s.vel[0], s.vel[1]),
                    alpha_deg=math.degrees(f.alpha), roll_deg=math.degrees(s.roll), pitch_deg=math.degrees(s.pitch),
                    throttle_pct=100.0 * throttle, lift_n=s.lift_n, p_forward_w=f.p_forward_w, p_lift_w=f.p_lift_w,
                    energy_wh=energy / 3600.0, phase=PHASES.index(phase) if phase in PHASES else PHASES.index("wing"))
        t += DT_S
        if done:
            break
    tel = {k: np.array(v, dtype=float) for k, v in log.rows.items()}
    events["energy_wh"] = round(energy / 3600.0, 2)
    events["duration_s"] = round(t, 1)
    return tel, events
