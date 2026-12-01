"""👁 Visual odometry: knowing how you move by watching the ground slide past a downward camera.

Real hardware: a small optical-flow sensor (a PMW3901 or a camera module) looking straight down, plus a rangefinder
(a tiny lidar) to know the height. ArduPilot's EKF3 can fly on it with no GPS at all (EK3_SRC1_VELXY = 5).

How it works here:
  1. CAMERA: a 64 x 64 picture of the ground, rendered from the drone's TRUE pose (render.py), every 1/20 s.
  2. MATCHING: phase correlation. The Fourier transform turns "how far did the picture slide?" into a phase
     difference; transforming back gives a sharp peak at the shift (to a fraction of a pixel). The height of that
     peak is a free QUALITY score: on plain carpet or moving water it is low (nothing solid to lock onto).
  3. GEOMETRY: a pixel shift is an ANGLE. Two things also make the picture slide: moving sideways, and simply
     tilting the camera. Using the ESTIMATED attitude at both moments (from the gyro) removes the tilt part, and the
     rangefinder's distance turns the angle into metres.
  4. FUSION into the EKF, one of two ways:
       - "flow"     frame to frame -> a VELOCITY (what ArduPilot does). Small errors add up as a random walk.
       - "keyframe" against a remembered keyframe -> a POSITION relative to where the keyframe was taken. Hovering
                    over the keyframe, nothing adds up at all; errors only add when the keyframe is replaced.
       - "none"     no camera: dead reckoning on the IMU alone (the baseline).

Camera frame = render.py's (x right, y down in the picture, z out of the lens). Mounted under the drone with the
top of the picture toward the nose: camera x = body -y (right), camera y = body -x (back), camera z = body -z.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from backend.sim.frames import quat_to_rotation_matrix
from backend.sim.runner import PHYSICS_DT_S

from . import conditions as cond
from .render import Camera, fractal, ground_albedo, render

FLOW_CAMERA = Camera(64, 64, 42.0)  # a PMW3901 has 35 x 35 pixels and a 42° view; 64 suits the FFT
R_BODY_CAM = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])  # columns: camera x, y, z in body FLU
RATE_HZ = 20.0
RANGEFINDER_MAX_M = 12.0  # a small lidar (TFmini-class); higher up, the height comes from the barometer instead
RANGEFINDER_NOISE_M = 0.02
MIN_HEIGHT_M = 0.25  # on the ground the camera sees nothing useful
QUALITY_MIN = 8.0  # match quality (peak-to-sidelobe ratio) below this = "I can't see anything to track" (rejected)
MAX_SHIFT_PX = 20.0  # a bigger jump is too far to trust (the overlap gets small)
MAX_ZOOM = 0.12  # height changed more than 12 % between two pictures (a fast climb near the ground): don't trust it
REKEY_SHIFT_PX = 8.0  # keyframe mode: take a new keyframe when the picture has slid this far (quality falls with the slide: ~100 at 1 px, ~20 at 10 px)...
REKEY_YAW_RAD = math.radians(4.0)  # ...or turned this much (phase correlation only measures sliding, not turning)
FLOW_PIXEL_SIGMA = 0.2  # what we tell the EKF about matching noise, in pixels (for a sharp match)
QUALITY_REF = 60.0  # a match this sharp (or sharper) gets the noise above; weaker ones are trusted less (σ x 60 / q)
VO_PIXEL_SIGMA = 0.3
WATER_DRIFT_M_S = (0.45, 0.15)  # ripples blown by the wind: the water's surface pattern moves
METHODS = {"flow": "Optical flow (velocity, like ArduPilot)", "keyframe": "Keyframe VO (position)",
           "none": "No camera (IMU dead reckoning)"}
SURFACES = {"grass": "Grass (lots of texture)", "carpet": "Plain carpet (almost no texture)",
            "water": "A lake (ripples drift with the wind)"}


def camera_rotation(quat) -> np.ndarray:
    """Camera-to-world rotation of the down camera for a drone attitude (quaternion w, x, y, z)."""
    return quat_to_rotation_matrix(np.asarray(quat, float)) @ R_BODY_CAM


# ---- the ground the camera looks at ----

def grass(x: np.ndarray, y: np.ndarray, footprint_m: np.ndarray) -> np.ndarray:
    """Grass for the flow camera: the usual grass (render.ground_albedo) plus blade-scale detail (2-10 cm), which a
    camera a metre up can see. (The usual grass's finest pattern is 35 cm: smooth blobs from close up.)"""
    fine = fractal(x, y, (0.02, 0.05, 0.11), footprint_m, seed=21)
    return np.clip(ground_albedo(x, y, footprint_m) * (1.0 + 0.6 * fine)[:, None], 0, 1)


def carpet(x: np.ndarray, y: np.ndarray, footprint_m: np.ndarray) -> np.ndarray:
    """A plain carpet: one colour with fibres far too fine (2 mm) to show up from flying height."""
    n = fractal(x, y, (0.002, 0.006), footprint_m, seed=31)
    base = np.array([0.55, 0.36, 0.30])
    return np.clip(base[None, :] * (1.0 + 0.3 * n[:, None]), 0, 1)


def water(time_s: float):
    """A lake whose ripple pattern drifts with the wind (WATER_DRIFT_M_S): the camera sees the SURFACE move."""
    vx, vy = WATER_DRIFT_M_S

    def paint(x: np.ndarray, y: np.ndarray, footprint_m: np.ndarray) -> np.ndarray:
        u, v = x - vx * time_s, y - vy * time_s
        n = fractal(u, v, (0.25, 0.8, 2.5), footprint_m, seed=41)
        return np.clip(np.stack([0.18 + 0.2 * n, 0.36 + 0.3 * n, 0.52 + 0.3 * n], axis=-1), 0, 1)

    return paint


def openworld_ground(time_s: float):
    """🌍 The open world's ground: each surface with its own texture (openworld.surface_at says which is where)."""
    from backend.autonomy import openworld as W

    lake = water(time_s)

    def paint(x: np.ndarray, y: np.ndarray, footprint_m: np.ndarray) -> np.ndarray:
        code = W.surface_at(x, y)
        col = grass(x, y, footprint_m)
        forest = code == W.FOREST
        col[forest] *= 0.6
        for c, rgb in ((W.WHEAT, (0.84, 0.73, 0.36)), (W.PLOUGHED, (0.49, 0.36, 0.24)), (W.GREENS, (0.44, 0.64, 0.29))):
            m = code == c
            if m.any():
                rows = 0.85 + 0.15 * np.sin(x[m] * 2 * np.pi / 0.75) * np.clip(1.5 - footprint_m[m] / 0.2, 0, 1)
                n = fractal(x[m], y[m], (0.12, 0.4, 1.3), footprint_m[m], seed=51)
                col[m] = np.clip(np.array(rgb)[None, :] * (rows * (1 + 0.5 * n))[:, None], 0, 1)
        m = code == W.ROAD  # smooth asphalt: only fine grit, which fades out from a few metres up
        if m.any():
            n = fractal(x[m], y[m], (0.03, 0.09), footprint_m[m], seed=61)
            col[m] = np.clip(0.38 * (1 + 0.35 * n)[:, None] * np.ones(3)[None, :], 0, 1)
        m = code == W.SAND
        if m.any():
            n = fractal(x[m], y[m], (0.05, 0.2, 0.7), footprint_m[m], seed=71)
            col[m] = np.clip(np.array([0.84, 0.78, 0.58])[None, :] * (1 + 0.4 * n)[:, None], 0, 1)
        m = code == W.WATER
        if m.any():
            col[m] = lake(x[m], y[m], footprint_m[m])
        return col

    return paint


def surface_fn(name: str, time_s: float):
    if name == "grass":
        return grass
    if name == "carpet":
        return carpet
    if name == "water":
        return water(time_s)
    if name == "openworld":
        return openworld_ground(time_s)
    raise ValueError(f"Unknown surface '{name}'.")


# ---- matching two pictures ----

_HANN = np.outer(np.hanning(FLOW_CAMERA.height), np.hanning(FLOW_CAMERA.width))
_FY, _FX = np.meshgrid(np.fft.fftfreq(FLOW_CAMERA.height), np.fft.fftfreq(FLOW_CAMERA.width), indexing="ij")
LOWPASS_CYCLES_PX = 0.1  # keep the coarse pattern, drop the pixel noise (plain phase correlation boosts noise)
_LOWPASS = np.exp(-(_FX**2 + _FY**2) / (2 * LOWPASS_CYCLES_PX**2))


def _correlate(a: np.ndarray, b: np.ndarray, wb: np.ndarray) -> np.ndarray:
    fa = np.fft.fft2((a - (a * _HANN).sum() / _HANN.sum()) * _HANN)
    fb = np.fft.fft2((b - (b * wb).sum() / wb.sum()) * wb)
    cross = fb * np.conj(fa)
    return np.fft.ifft2(cross / (np.abs(cross) + 1e-9) * _LOWPASS).real


def _peak(r: np.ndarray) -> tuple[float, float, float, int, int]:
    iv, iu = np.unravel_index(int(np.argmax(r)), r.shape)
    H, W = r.shape
    c = r[iv, iu]

    def sub(m1: float, p1: float) -> float:  # Gaussian through three samples (log of a parabola): where is the top?
        if c <= 0 or m1 <= 0 or p1 <= 0:
            return 0.0
        lm, lc, lp = math.log(m1), math.log(c), math.log(p1)
        den = lm - 2 * lc + lp
        return 0.0 if den >= 0 else max(-0.5, min(0.5, 0.5 * (lm - lp) / den))

    du = iu + sub(r[iv, (iu - 1) % W], r[iv, (iu + 1) % W])
    dv = iv + sub(r[(iv - 1) % H, iu], r[(iv + 1) % H, iu])
    if du > W / 2:
        du -= W
    if dv > H / 2:
        dv -= H
    return float(du), float(dv), float(c), int(iv), int(iu)


def phase_correlate(a: np.ndarray, b: np.ndarray) -> tuple[float, float, float]:
    """How far picture b has slid compared with picture a: (du, dv) in pixels (content at pixel p in a is at p + d in
    b), and the QUALITY of the match: how far the correlation peak stands out from everything else (peak-to-sidelobe
    ratio: ~3-5 for noise or a featureless floor, 10+ for a solid match).

    Phase correlation: in the Fourier domain a slide is a phase ramp, so keep only the phase of A* x B and transform
    back: a sharp peak sits at the slide. Every frequency gets equal weight, which also boosts the camera's pixel
    noise, so the finest frequencies are faded out (a Gaussian low-pass); the peak is then Gaussian-shaped, and a
    Gaussian fit through it and its neighbours finds its middle to about 0.05 px.

    Two passes: the window that fades the picture's edges also pulls the answer toward zero (about 1.5 % short: the
    same slide seen through a window that DIDN'T move). The second pass moves picture b's window along by the first
    answer, so both windows sit on the same patch of ground. (Real flow sensors are calibrated for what's left:
    ArduPilot's FLOW_FXSCALER.)"""
    du, dv, _, _, _ = _peak(_correlate(a, b, _HANN))
    shift = (int(round(dv)), int(round(du)))
    r = _correlate(a, b, np.roll(_HANN, shift, axis=(0, 1)) if shift != (0, 0) else _HANN)
    du, dv, c, iv, iu = _peak(r)
    H, W = r.shape
    # peak-to-sidelobe ratio: the peak against the rest, leaving out the peak's own neighbourhood
    mask = np.ones_like(r, dtype=bool)
    rows, cols = (np.arange(iv - 4, iv + 5) % H), (np.arange(iu - 4, iu + 5) % W)
    mask[np.ix_(rows, cols)] = False
    side = r[mask]
    psr = (c - side.mean()) / max(side.std(), 1e-12)
    return du, dv, float(psr)


def zoom_about(img: np.ndarray, k: float, centre: tuple[float, float] | None = None) -> np.ndarray:
    """The picture as it would look from k times further away (k > 1 = after climbing): pixel p of the result shows
    what was at centre + (p - centre) x k. The centre is where the picture grows from when the camera moves straight
    up: the point straight below the drone (not the middle of the picture when it's tilted). Edges repeat."""
    H, W = img.shape
    cx, cy = centre if centre is not None else ((W - 1) / 2, (H - 1) / 2)
    ys = np.clip(cy + (np.arange(H) - cy) * k, 0, H - 1)
    xs = np.clip(cx + (np.arange(W) - cx) * k, 0, W - 1)
    y0, x0 = np.minimum(ys.astype(int), H - 2), np.minimum(xs.astype(int), W - 2)
    ty, tx = (ys - y0)[:, None], (xs - x0)[None, :]
    a, b = img[y0][:, x0], img[y0][:, x0 + 1]
    c, d = img[y0 + 1][:, x0], img[y0 + 1][:, x0 + 1]
    return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty


def _below_px(R_wc: np.ndarray, cam: Camera = FLOW_CAMERA) -> tuple[float, float]:
    """Pixel (x, y) of the point straight below the camera (where a climb zooms the picture from)."""
    d = R_wc.T @ np.array([0.0, 0.0, -1.0])
    f = cam.focal_px
    z = max(d[2], 1e-3)
    return f * d[0] / z + (cam.width - 1) / 2, f * d[1] / z + (cam.height - 1) / 2


@dataclass
class Frame:
    img: np.ndarray  # grey picture
    R_est: np.ndarray  # camera-to-world rotation the drone BELIEVED it had (estimated attitude)
    range_m: float  # distance to the ground along the optical axis (rangefinder, or from the baro height)
    pos_est: np.ndarray  # where the drone believed it was
    t_s: float


def displacement(ref: Frame, cur: Frame, du: float, dv: float, focal_px: float) -> np.ndarray:
    """Horizontal (east, north) movement of the camera from `ref` to `cur`, given the picture slid (du, dv) pixels.

    The middle of the current picture shows the ground spot that was at pixel (-du, -dv) in the reference picture.
    Follow that pixel's ray from the reference camera down to the ground, and the current camera's middle ray down to
    the same spot: the difference of the two camera positions is the movement. Tilt is handled by using each
    moment's own (estimated) attitude, so tilting alone moves nothing."""
    ray_ref = ref.R_est @ np.array([-du / focal_px, -dv / focal_px, 1.0])
    axis_ref = ref.R_est[:, 2]
    h_ref = ref.range_m * -axis_ref[2]  # height above the ground (the range is along the tilted axis)
    to_spot_ref = ray_ref * h_ref / max(-ray_ref[2], 1e-3)
    to_spot_cur = cur.R_est[:, 2] * cur.range_m
    return (to_spot_ref - to_spot_cur)[:2]


def attitude_jacobian(R_est: np.ndarray, range_m: float) -> np.ndarray:
    """How a keyframe position measurement moves with the EKF's attitude error dtheta (world frame, truth = R(dtheta)
    x estimate): the current picture's middle ray was placed with the ESTIMATED tilt, so the spot it hits is off by
    range x (dtheta x axis), and the measured position by the same amount. (The keyframe's own tilt error is old
    and fixed: it counts as noise.)"""
    a = R_est[:, 2]
    skew_a = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return (-range_m * skew_a)[:2]


class FlowNav:
    """The flow camera + rangefinder + the matching, feeding the EKF. Call before_step(sim) every physics step
    (run_headless's hook does that); it does its work 20 times a second."""

    def __init__(self, method: str = "flow", surface: str = "grass", seed: int = 0, boxes_fn=None):
        if method not in METHODS:
            raise ValueError(f"Unknown method '{method}'. Choose one of: {', '.join(METHODS)}.")
        self.method = method
        self.surface = surface
        self.boxes_fn = boxes_fn  # (x, y, r) -> boxes the camera could see (houses, trees); None = open ground
        self.every = max(1, int(round(1.0 / (RATE_HZ * PHYSICS_DT_S))))
        self.rng = np.random.default_rng([seed, 77])
        self.conditions = None  # 🌦 vision/conditions.Conditions (None or clear = daylight, as before)
        self.gain = 1.0  # the camera's auto-exposure gain (it climbs at night)
        self.ref: Frame | None = None
        self.ref_source = "rangefinder"
        self.last_img: np.ndarray | None = None
        self.quality = 0.0
        self.shift_px = (0.0, 0.0)
        self.range_m: float | None = None
        self.height_source = "rangefinder"
        self.measured_vel = np.zeros(2)  # flow: the last measured velocity (east, north)
        self.ok = False
        self.ok_time_s = -1e9
        self.n_frames = self.n_used = self.n_low_quality = self.n_rejected = self.n_keyframes = 0

    def before_step(self, sim) -> None:
        if self.method == "none" or sim.step_count % self.every:
            return
        ekf = sim.estimator
        if ekf is None or getattr(ekf, "kind", "") != "ekf":
            return
        self.step(sim.state, ekf)

    # -- the sensor side: what the camera and the rangefinder measure (from the TRUE state) --
    def sense(self, truth) -> tuple[np.ndarray, float | None] | None:
        pos = np.asarray(truth.pos_m, float)
        if pos[2] < MIN_HEIGHT_M:
            return None
        R = camera_rotation(truth.quat)
        boxes = self.boxes_fn(float(pos[0]), float(pos[1]), max(4.0, pos[2] * 0.6 + 3.0)) if self.boxes_fn else []
        c = self.conditions
        weather = c is not None and not c.clear
        shot = render(FLOW_CAMERA, pos, R, boxes, rng=None if weather else self.rng,
                      ground_fn=surface_fn(self.surface, truth.time_s))
        grey = shot["rgb"] @ np.array([0.299, 0.587, 0.114])
        if weather:  # 🌦 night / fog / rain: darker, washed out, streaked, then the camera's gain and its noise
            grey, self.gain = cond.camera(grey, shot["depth_m"], c, self.rng)
        else:
            self.gain = 1.0
        h, w = FLOW_CAMERA.height // 2, FLOW_CAMERA.width // 2
        d = float(np.mean(shot["depth_m"][h - 1:h + 1, w - 1:w + 1]))
        reach = cond.lidar_reach_m(RANGEFINDER_MAX_M, c) if weather else RANGEFINDER_MAX_M  # fog shortens it too
        rng_m = d + RANGEFINDER_NOISE_M * float(self.rng.standard_normal()) if d <= reach else None
        return grey, rng_m

    # -- the estimator side: turn the pictures into a measurement for the EKF --
    def step(self, truth, ekf) -> None:
        sensed = self.sense(truth)
        if sensed is None:
            self.ref, self.ok, self.range_m = None, False, None
            return
        img, rng_m = sensed
        self.last_img = img
        self.n_frames += 1
        e = ekf.state
        R_est = camera_rotation(e.quat)
        if rng_m is None:  # too high for the rangefinder: height from the (estimated) baro altitude instead
            self.height_source = "baro"
            rng_m = max(float(e.pos_m[2]), MIN_HEIGHT_M) / max(-R_est[2, 2], 0.3)
        else:
            self.height_source = "rangefinder"
        self.range_m = rng_m
        cur = Frame(img, R_est, rng_m, e.pos_m.copy(), truth.time_s)
        if self.ref is None:
            self.ref, self.ref_source = cur, self.height_source
            return
        if self.height_source != self.ref_source:  # rangefinder <-> barometer: heights not comparable, start afresh
            self.ref, self.ref_source = cur, self.height_source
            return
        # Climbing or sinking ZOOMS the picture, which phase correlation (it only knows sliding) can't follow: zoom the
        # reference to the current height first, about the point straight below the drone. Too much zoom in one step
        # (a fast climb, low down) = skip the frame.
        k = (rng_m * -R_est[2, 2]) / (self.ref.range_m * -self.ref.R_est[2, 2])  # ratio of the HEIGHTS
        ref_img = self.ref.img if abs(k - 1) < 0.005 else zoom_about(self.ref.img, k, _below_px(self.ref.R_est))
        du, dv, q = phase_correlate(ref_img, img)
        du, dv = du * k, dv * k  # back to the reference picture's own scale (that's what displacement() expects)
        self.quality, self.shift_px = q, (du, dv)
        good = q >= QUALITY_MIN and math.hypot(du, dv) <= MAX_SHIFT_PX and abs(k - 1) <= MAX_ZOOM
        if not good:
            self.n_low_quality += 1
        f = FLOW_CAMERA.focal_px
        # How much to trust this measurement: a weaker match (dusk, rain, plain ground) is a noisier one. Telling the
        # EKF the daylight noise for a dusk picture made it over-correct the tilt, and it ran away (like EKF3's
        # EK3_FLOW_M_NSE grows with lower flow quality).
        trust = max(1.0, QUALITY_REF / max(q, 1e-6))
        fused = False
        if self.method == "flow":
            if good:
                dt = cur.t_s - self.ref.t_s
                v = displacement(self.ref, cur, du, dv, f) / dt
                self.measured_vel = v
                r = (FLOW_PIXEL_SIGMA * trust * rng_m / f / dt) ** 2 + 0.05**2
                fused = ekf.fuse_velocity_xy("flow", v, r)
            self.ref, self.ref_source = cur, self.height_source  # always compare with the previous picture
        else:  # keyframe
            if good:
                d = displacement(self.ref, cur, du, dv, f)
                r = (VO_PIXEL_SIGMA * trust * rng_m / f) ** 2 + 0.02**2
                fused = ekf.fuse_position_xy("vo", self.ref.pos_est[:2] + d, r, attitude_jacobian(R_est, rng_m))
            yaw_turn = math.acos(max(-1.0, min(1.0, float(self.ref.R_est[:, 0] @ R_est[:, 0]))))
            if not good or math.hypot(du, dv) > REKEY_SHIFT_PX or yaw_turn > REKEY_YAW_RAD:
                # a new keyframe, remembered at where the drone believes it is NOW (any error so far stays)
                self.ref = Frame(img, R_est, rng_m, ekf.state.pos_m.copy(), truth.time_s)
                self.ref_source = self.height_source
                self.n_keyframes += 1
        if good and not fused:
            self.n_rejected += 1
        self.ok = bool(good and fused)
        if self.ok:
            self.n_used += 1
            self.ok_time_s = truth.time_s

    def healthy(self, time_s: float, within_s: float = 1.0) -> bool:
        """Has the camera given the EKF a usable measurement recently?"""
        return time_s - self.ok_time_s <= within_s

    def stats(self) -> dict:
        n = max(self.n_frames, 1)
        return {"frames": self.n_frames, "used_pct": round(100 * self.n_used / n, 1),
                "low_quality_pct": round(100 * self.n_low_quality / n, 1),
                "rejected_pct": round(100 * self.n_rejected / n, 1), "keyframes": self.n_keyframes}


def texture_contrast(name: str, height_m: float) -> float:
    """How much the ground's brightness varies in a flow-camera picture from `height_m` (a quick 'is there anything
    to see?' number, used in explanations)."""
    cam = FLOW_CAMERA
    R = camera_rotation(np.array([1.0, 0, 0, 0]))
    img = render(cam, (0.0, 0.0, height_m), R, ground_fn=surface_fn(name, 0.0))["rgb"].mean(axis=2)
    return float(img.std() / max(img.mean(), 1e-6))


__all__ = ["FlowNav", "phase_correlate", "displacement", "camera_rotation", "FLOW_CAMERA", "METHODS", "SURFACES"]
