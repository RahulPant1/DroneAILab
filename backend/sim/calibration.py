"""🧭 Sensor calibration: why a new drone's compass and accelerometer must be calibrated, and how it's done.

A magnetometer (compass) bolted into a drone doesn't just feel the Earth's field:
  hard iron   a constant extra field from magnetised screws, the battery and wires -> an OFFSET
              (the sphere of readings is moved off-centre)
  soft iron   nearby iron bends the field, more in some directions than others -> a MATRIX
              (the sphere is squashed into an ellipsoid)
  motors      the current in the power wires makes its own field -> grows with the throttle (COMPASS_MOT)
Calibrating = turning the drone through every direction, collecting readings that should all lie on a sphere
of the Earth's field strength, and fitting the offset (and matrix) that puts them back on it. ArduPilot's
equivalents: COMPASS_OFS_X/Y/Z (mGauss), COMPASS_DIA_X/Y/Z + COMPASS_ODI_X/Y/Z (the matrix), COMPASS_MOT_X/Y/Z.

An accelerometer has a bias and a scale error per axis. The 6-position calibration puts each axis straight
up and straight down: +g and -g readings give bias = (up + down) / 2 and scale = (up - down) / (2 g).

All maths in NumPy. Frames: body FLU, world ENU (frames.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import GRAVITY_M_S2
from .frames import quat_from_euler, quat_multiply, quat_to_euler, quat_to_rotation_matrix

# The Earth's field where DroneLab flies (a mid-latitude northern site, declination 0): 500 mGauss, dipping 60°
# into the ground. ENU: north = +y, up = +z.
FIELD_STRENGTH_MG = 500.0
INCLINATION_DEG = 60.0
EARTH_FIELD_MG = FIELD_STRENGTH_MG * np.array([0.0, math.cos(math.radians(INCLINATION_DEG)),
                                               -math.sin(math.radians(INCLINATION_DEG))])
FIT_LIMIT_MG = 16.0  # ArduPilot COMPASS_CAL_FIT default: an RMS fit worse than this is refused
COVERAGE_CELLS = 48  # 6 bands of equal area x 8 directions (ArduPilot shows a similar "completion" mask)
COVERAGE_NEEDED = 0.75
INTERFERENCE_OK_PCT = 30.0  # ArduPilot's compassmot advice: < 30 % fine, 30-60 % maybe, > 60 % move the compass
INTERFERENCE_BAD_PCT = 60.0
HOVER_CURRENT_A = 12.0
MAX_CURRENT_A = 35.0


@dataclass(frozen=True)
class MagError:
    """How the drone distorts its compass. measured = soft @ true_body + offset + motor * current + noise."""

    offset_mG: tuple[float, float, float] = (0.0, 0.0, 0.0)
    soft: tuple[tuple[float, float, float], ...] = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    motor_mG_per_A: tuple[float, float, float] = (0.0, 0.0, 0.0)
    noise_mG: float = 3.0


MOUNTS = {
    "clean": ("On a mast, away from the wires", MagError((45.0, -30.0, 20.0),
                                                         ((1.02, 0.01, 0.0), (0.01, 0.99, 0.0), (0.0, 0.0, 1.0)),
                                                         (0.8, -0.5, 1.2))),
    "near_wires": ("Under the battery, next to the power wires",
                   MagError((230.0, -170.0, 110.0), ((1.12, 0.07, -0.04), (0.07, 0.86, 0.05), (-0.04, 0.05, 1.04)),
                            (6.0, -4.0, 9.0))),
}


@dataclass
class MagCal:
    """A compass calibration: corrected = matrix @ (raw - centre - motor * current). Identity/zeros = none."""

    centre_mG: np.ndarray = field(default_factory=lambda: np.zeros(3))
    matrix: np.ndarray = field(default_factory=lambda: np.eye(3))
    motor_mG_per_A: np.ndarray = field(default_factory=lambda: np.zeros(3))
    fitness_mG: float | None = None
    coverage: float | None = None
    method: str = "none"
    ok: bool = True
    why: str = ""

    def apply(self, raw_mG: np.ndarray, current_A: float = 0.0) -> np.ndarray:
        return (np.asarray(raw_mG, float) - self.centre_mG - self.motor_mG_per_A * current_A) @ self.matrix.T

    def ardupilot_params(self) -> dict[str, float]:
        """The same calibration as ArduPilot parameters (ArduPilot ADDS COMPASS_OFS, so it's minus the centre)."""
        m = self.matrix
        out = {f"COMPASS_OFS_{a}": round(float(-c), 1) for a, c in zip("XYZ", self.centre_mG)}
        out.update({"COMPASS_DIA_X": round(float(m[0, 0]), 3), "COMPASS_DIA_Y": round(float(m[1, 1]), 3),
                    "COMPASS_DIA_Z": round(float(m[2, 2]), 3), "COMPASS_ODI_X": round(float(m[0, 1]), 3),
                    "COMPASS_ODI_Y": round(float(m[0, 2]), 3), "COMPASS_ODI_Z": round(float(m[1, 2]), 3)})
        if np.any(self.motor_mG_per_A):
            out.update({f"COMPASS_MOT_{a}": round(float(-k), 2) for a, k in zip("XYZ", self.motor_mG_per_A)})
            out["COMPASS_MOTCT"] = 2  # compensate by current
        return out


def body_field(quat: np.ndarray) -> np.ndarray:
    """The Earth's field as the drone feels it (body frame), for an attitude."""
    return quat_to_rotation_matrix(quat).T @ EARTH_FIELD_MG


def measure(quat: np.ndarray, err: MagError, rng: np.random.Generator | None, current_A: float = 0.0) -> np.ndarray:
    """One raw magnetometer reading (mGauss, body frame)."""
    m = np.asarray(err.soft) @ body_field(quat) + np.asarray(err.offset_mG) + np.asarray(err.motor_mG_per_A) * current_A
    if rng is not None and err.noise_mG > 0:
        m = m + err.noise_mG * rng.standard_normal(3)
    return m


def heading_rad(mag_body_mG: np.ndarray, roll_rad: float, pitch_rad: float) -> float:
    """Tilt-compensated compass heading (ENU yaw: 0 = east, anticlockwise): undo roll and pitch, then compare the
    level field's forward and left parts. North is where the horizontal field points."""
    R_rp = quat_to_rotation_matrix(quat_from_euler(roll_rad, pitch_rad, 0.0))
    m = R_rp @ np.asarray(mag_body_mG, float)  # level frame: x = forward (horizontal), y = left
    # facing yaw ψ, a field pointing north (+y world) reads forward = B sin ψ, left = B cos ψ
    return math.atan2(m[0], m[1])


def wrap(a: float) -> float:
    return math.remainder(a, 2 * math.pi)


# ---- the calibration dance -------------------------------------------------------------------------------------

POSES = {  # which side faces down: (roll, pitch) in degrees
    "level": (0.0, 0.0), "upside down": (180.0, 0.0), "nose down": (0.0, 90.0), "nose up": (0.0, -90.0),
    "left side down": (-90.0, 0.0), "right side down": (90.0, 0.0),
}
DANCES = {
    "full": ("Turned on every side (all six faces down), spinning on each", tuple(POSES)),
    "flat": ("Only spun round flat on the table", ("level",)),
    "half": ("Never turned upside down (four sides)", ("level", "nose down", "nose up", "left side down")),
}


def dance(kind: str, rng: np.random.Generator, per_pose: int = 60) -> list[np.ndarray]:
    """Attitudes (quaternions) met while turning the drone by hand: one full spin on each side, a little wobbly."""
    out = []
    for pose in DANCES[kind][1]:
        roll, pitch = POSES[pose]
        for k in range(per_pose):
            yaw = 2 * math.pi * k / per_pose
            wob = rng.normal(0.0, math.radians(8.0), 2)
            # spin about the axis pointing down in that pose: yaw first, then the pose's tilt (body-frame)
            q_pose = quat_from_euler(math.radians(roll) + wob[0], math.radians(pitch) + wob[1], 0.0)
            q_spin = quat_from_euler(0.0, 0.0, yaw)
            out.append(quat_multiply(q_spin, q_pose))
    return out


def coverage(points_mG: np.ndarray, centre_mG: np.ndarray) -> float:
    """Share of the sphere's directions that have readings (48 cells of equal area)."""
    d = np.asarray(points_mG) - centre_mG
    n = np.linalg.norm(d, axis=1, keepdims=True)
    d = d / np.where(n > 0, n, 1.0)
    band = np.clip(((d[:, 2] + 1.0) / 2.0 * 6).astype(int), 0, 5)  # equal-area bands in z
    sector = np.clip(((np.arctan2(d[:, 1], d[:, 0]) + math.pi) / (2 * math.pi) * 8).astype(int), 0, 7)
    return len(set(zip(band.tolist(), sector.tolist()))) / COVERAGE_CELLS


def sphere_fit(points_mG: np.ndarray) -> tuple[np.ndarray, float]:
    """Offsets only: the centre and radius of the best sphere (|p|² = 2 p·c + (r² - |c|²), least squares)."""
    P = np.asarray(points_mG, float)
    A = np.column_stack([2 * P, np.ones(len(P))])
    sol, *_ = np.linalg.lstsq(A, np.sum(P * P, axis=1), rcond=None)
    c = sol[:3]
    return c, float(math.sqrt(max(sol[3] + c @ c, 1e-9)))


def ellipsoid_fit(points_mG: np.ndarray, strength_mG: float = FIELD_STRENGTH_MG) -> tuple[np.ndarray, np.ndarray]:
    """Offsets AND soft iron: fit a x² + b y² + c z² + 2d xy + 2e xz + 2f yz + 2g x + 2h y + 2i z = 1, then the
    matrix that maps the ellipsoid back onto a sphere of the Earth's field strength. Raises if it isn't one."""
    P = np.asarray(points_mG, float)
    x, y, z = P.T
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z])
    sol, *_ = np.linalg.lstsq(D, np.ones(len(P)), rcond=None)
    a, b, c, d, e, f, g, h, i = sol
    A = np.array([[a, d, e], [d, b, f], [e, f, c]])
    v = np.array([g, h, i])
    centre = -np.linalg.solve(A, v)
    k = 1.0 + centre @ A @ centre
    M = A / k  # (p - centre)^T M (p - centre) = 1
    w, V = np.linalg.eigh(M)
    if np.any(w <= 0):
        raise ValueError("the readings don't make an ellipsoid (not enough directions)")
    W = V @ np.diag(np.sqrt(w)) @ V.T * strength_mG  # symmetric square root, scaled to the field strength
    return centre, W


def fitness_mG(points_mG: np.ndarray, cal: MagCal, strength_mG: float = FIELD_STRENGTH_MG) -> float:
    c = cal.apply(points_mG)
    return float(np.sqrt(np.mean((np.linalg.norm(c, axis=1) - strength_mG) ** 2)))


def calibrate_compass(points_mG: np.ndarray, method: str) -> MagCal:
    """'none' | 'sphere' (offsets) | 'ellipsoid' (offsets + matrix). Checks fitness and coverage as ArduPilot does."""
    P = np.asarray(points_mG, float)
    if method == "none":
        return MagCal(method="none")
    if method == "sphere":
        c, r = sphere_fit(P)
        cal = MagCal(c, np.eye(3) * (FIELD_STRENGTH_MG / r), method="sphere")
    else:
        try:
            c, W = ellipsoid_fit(P)
        except (ValueError, np.linalg.LinAlgError) as e:
            return MagCal(method=method, ok=False, why=f"Fit failed: {e}.", coverage=coverage(P, P.mean(axis=0)))
        cal = MagCal(c, W, method="ellipsoid")
    cal.fitness_mG = fitness_mG(P, cal)
    cal.coverage = coverage(P, cal.centre_mG)
    if cal.coverage < COVERAGE_NEEDED:
        cal.ok, cal.why = False, (f"Only {100 * cal.coverage:.0f} % of directions covered: ArduPilot would keep "
                                  "asking you to turn it (and a fit from too few directions can be badly wrong).")
    elif cal.fitness_mG > FIT_LIMIT_MG:
        cal.ok, cal.why = False, f"Fit error {cal.fitness_mG:.0f} mG is over the {FIT_LIMIT_MG:.0f} mG limit."
    return cal


def compassmot(err: MagError, rng: np.random.Generator, quat: np.ndarray | None = None,
               max_current_A: float = MAX_CURRENT_A) -> tuple[np.ndarray, float]:
    """ArduPilot's COMPASSMOT: props on, drone held down, throttle raised slowly. The field's change against the
    current gives the motor interference per amp. Returns (mG per A, interference % of the Earth's field at full)."""
    q = quat if quat is not None else quat_from_euler(0.0, 0.0, 0.3)
    cur = np.linspace(0.0, max_current_A, 40)
    m = np.array([measure(q, err, rng, float(i)) for i in cur])
    A = np.column_stack([cur, np.ones_like(cur)])
    slope, *_ = np.linalg.lstsq(A, m, rcond=None)
    k = slope[0]
    return k, float(100.0 * np.linalg.norm(k) * max_current_A / FIELD_STRENGTH_MG)


def current_A(rotor_power_w: float, volts: float = 14.8) -> float:
    """Battery current for a rotor power (a rough 80 % efficient ESC + motor), plus 0.5 A for the electronics."""
    return 0.5 + max(rotor_power_w, 0.0) / (0.8 * volts)


def compass_function(err: MagError, cal: MagCal, rng: np.random.Generator, current_fn=lambda: 0.0):
    """For Sensors.compass_fn: the heading this drone's compass reports (distorted, then corrected by `cal`)."""

    def fn(truth) -> float:
        roll, pitch, _ = quat_to_euler(truth.quat)
        i = float(current_fn())
        m = cal.apply(measure(truth.quat, err, rng, i), i)
        return heading_rad(m, roll, pitch)

    return fn


# ---- accelerometer -----------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class AccelError:
    """reading = scale * true + bias, per body axis."""

    bias_m_s2: tuple[float, float, float] = (0.0, 0.0, 0.0)
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)


ACCEL_FRESH = AccelError((0.35, -0.25, 0.45), (1.025, 0.985, 1.03))  # a typical new IMU before calibration


def six_pose(err: AccelError, rng: np.random.Generator, samples: int = 200, noise_m_s2: float = 0.3) -> dict:
    """The 6-position calibration: each axis pointing straight up, then straight down, held still and averaged."""
    bias, scale = np.asarray(err.bias_m_s2), np.asarray(err.scale)
    up, down = np.zeros(3), np.zeros(3)
    for ax in range(3):
        for sign, store in ((1.0, up), (-1.0, down)):
            g = np.zeros(3)
            g[ax] = sign * GRAVITY_M_S2  # at rest the accelerometer feels +g along whichever axis points up
            reads = scale * g + bias + noise_m_s2 * rng.standard_normal((samples, 3))
            store[ax] = reads[:, ax].mean()
    b = (up + down) / 2.0
    s = (up - down) / (2.0 * GRAVITY_M_S2)
    return {"bias_m_s2": b, "scale": s, "up": up, "down": down,
            "params": {**{f"INS_ACCOFFS_{a}": round(float(v), 3) for a, v in zip("XYZ", b)},
                       **{f"INS_ACCSCAL_{a}": round(float(1.0 / v), 4) for a, v in zip("XYZ", s)}}}


def accel_residual(err: AccelError, cal: dict | None) -> tuple[np.ndarray, np.ndarray]:
    """(bias, scale) left after correcting with `cal` (None = uncalibrated): corrected = (reading - b) / s."""
    bias, scale = np.asarray(err.bias_m_s2, float), np.asarray(err.scale, float)
    if cal is None:
        return bias, scale
    b, s = cal["bias_m_s2"], cal["scale"]
    return (bias - b) / s, scale / s


def level_error_deg(bias_m_s2: np.ndarray) -> float:
    """How far off 'level' the drone thinks it is because of an accelerometer bias in x/y (small-angle)."""
    return math.degrees(math.atan2(math.hypot(bias_m_s2[0], bias_m_s2[1]), GRAVITY_M_S2))
