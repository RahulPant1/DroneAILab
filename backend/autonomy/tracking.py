"""🎯 Following a moving target: something moves along the open world's roads, the drone's camera finds it, a tracker
works out where it is and where it's going, and the drone follows.

The chain, like a real "follow me" drone (DJI ActiveTrack, Skydio):
  1. RoadMover    the target (a walker, a cyclist or a car) on the road network; it turns at crossroads, slows
                  down for the corner and sometimes stops. Its TRUE position is used only to draw the picture.
  2. Camera       a stabilised gimbal camera (80 × 60 px, 64°) renders what it sees from the drone's TRUE pose,
                  trees and houses included: they can hide the target.
  3. detect()     finds the target's colour in the picture (a colour-blob detector: the simplest detector there is).
  4. geolocate()  pixel -> a ray -> where it meets the target's middle height, using the drone's ESTIMATED pose.
  5. Tracker      a Kalman filter with a constant-velocity model: position AND velocity from noisy sightings; it
                  keeps predicting when the target is hidden ("coasting") and gives up after a while ("lost").
  6. follow_point where the drone should be: behind the target at a stand-off distance, nose and camera on it.
                  Two ways, compared in Lab 20:
                    chase    fly to where it was last seen (position only). The position controller has a speed limit
                             (3 m/s, like ArduPilot's WPNAV_SPEED): fine for a walker, a bike or a car gets away.
                    ff       the Kalman filter's position + velocity FEEDFORWARD: the drone is told the target's speed,
                             so it flies at that speed and only corrects the small error (measured: 0.3 m behind at
                             7.6 m/s). While the target is hidden it follows the prediction.

Units: metres, seconds, radians inside; ENU world frame (x east, y north, z up).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from backend.autonomy import openworld as W
from backend.autonomy.world import Box
from backend.vision import conditions as weathermod
from backend.vision.flow import openworld_ground
from backend.vision.render import Camera, look_rotation, render

# ---- what can be followed ----


@dataclass(frozen=True)
class TargetKind:
    id: str
    icon: str
    name: str
    cruise_m_s: float  # its normal speed
    corner_m_s: float  # its speed round a corner
    accel_m_s2: float
    size_m: tuple[float, float, float]  # length (along the road), width, height
    lane_m: float  # how far right of the road's centre line it keeps
    colour: tuple[float, float, float]  # what the camera looks for
    standoff_m: float  # how far behind it the drone follows
    follow_alt_m: float  # how high
    person: bool  # people: keep at least SAFE_FROM_PEOPLE_M away


KINDS = {
    "walker": TargetKind("walker", "🚶", "the walker", 1.4, 1.2, 0.8, (0.5, 0.5, 1.75), 2.8, (0.86, 0.12, 0.10), 7.0, 8.0, True),
    "bike": TargetKind("bike", "🚲", "the cyclist", 4.5, 2.8, 1.2, (1.8, 0.6, 1.7), 2.3, (0.86, 0.12, 0.10), 10.0, 10.0, True),
    "car": TargetKind("car", "🚗", "the red car", 8.0, 3.5, 2.0, (4.2, 1.8, 1.5), 1.7, (0.86, 0.12, 0.10), 14.0, 12.0, False),
}
SAFE_FROM_PEOPLE_M = 5.0  # real rules (EU open category, UK drone code): keep well away from people you're not with
CORNER_SLOW_M = 15.0  # slow down this far before a crossroads
HOME_BIAS_M = 400.0  # further than this from home, it turns toward home at crossroads (so it stays nearby)
START = ("ns", 0, -20.0, 1)  # road 0 (north-south, ~48 m east of home), 20 m south of home, heading north


class RoadMover:
    """The target: drives (or walks) along the road network's centre lines, keeping to the right.
    axis "ns": road k runs north-south, s = y; axis "ew": road k runs east-west, s = x. d = +1 / -1 along s."""

    def __init__(self, kind: str = "car", seed: int = 0, start: tuple = START):
        if kind not in KINDS:
            raise ValueError(f"Unknown target '{kind}': walker, bike or car.")
        self.kind = KINDS[kind]
        self.rng = np.random.default_rng(seed + 404)
        self.axis, self.k, self.s, self.d = start
        self.speed_m_s = 0.0
        self.stop_left_s = 0.0
        self.time_s = 0.0
        self.turns: list[str] = []
        self._find_next_crossing()

    # -- road geometry --
    def _centre(self, s: float) -> tuple[float, float]:
        return (W.road_ns_x(s, self.k), s) if self.axis == "ns" else (s, W.road_ew_y(s, self.k))

    def _tangent(self, s: float) -> np.ndarray:
        a, b = self._centre(s - 0.5), self._centre(s + 0.5)
        t = self.d * (np.array(b) - np.array(a))
        return t / np.linalg.norm(t)

    @property
    def pos(self) -> np.ndarray:
        """(x, y) of its middle, on the ground."""
        c = np.array(self._centre(self.s))
        t = self._tangent(self.s)
        return c + self.kind.lane_m * np.array([t[1], -t[0]])  # keep right

    @property
    def heading_rad(self) -> float:
        t = self._tangent(self.s)
        return math.atan2(t[1], t[0])

    @property
    def vel(self) -> np.ndarray:
        return self.speed_m_s * self._tangent(self.s)

    def _find_next_crossing(self) -> None:
        """The next crossroads ahead: the index of the crossing road and where it is along this road."""
        off = W.ROAD_OFFSET_M[1] if self.axis == "ns" else W.ROAD_OFFSET_M[0]
        j0 = int(math.floor((self.s - off) / W.ROAD_SPACING_M))
        best = None
        for j in range(j0 - 1, j0 + 3):
            x, y = W.crossing_xy(self.k, j) if self.axis == "ns" else W.crossing_xy(j, self.k)
            sc = y if self.axis == "ns" else x
            ahead = (sc - self.s) * self.d
            if ahead > 0.5 and (best is None or ahead < best[2]):
                best = (j, sc, ahead)
        self.next_j, self.next_s = best[0], best[1]

    def to_crossing_m(self) -> float:
        return (self.next_s - self.s) * self.d * math.hypot(1.0, W.ROAD_WOBBLE_M / 97.0)  # roughly

    # -- moving --
    def step(self, dt_s: float) -> None:
        self.time_s += dt_s
        kd = self.kind
        if self.stop_left_s > 0:
            self.stop_left_s -= dt_s
            want = 0.0
        else:
            want = kd.corner_m_s if self.to_crossing_m() < CORNER_SLOW_M else kd.cruise_m_s
            if kd.person and self.rng.random() < 0.015 * dt_s:  # now and then a person stops (to look, to chat)
                self.stop_left_s = 3.0
        dv = np.clip(want - self.speed_m_s, -2.0 * kd.accel_m_s2 * dt_s, kd.accel_m_s2 * dt_s)
        self.speed_m_s = max(0.0, self.speed_m_s + dv)
        c0, c1 = np.array(self._centre(self.s)), np.array(self._centre(self.s + 0.5 * self.d))
        ds_per_m = 0.5 / max(float(np.linalg.norm(c1 - c0)), 1e-6)
        s_new = self.s + self.d * self.speed_m_s * dt_s * ds_per_m
        if (self.next_s - s_new) * self.d <= 0:  # reached the crossroads
            self._turn()
        else:
            self.s = s_new

    def _turn(self) -> None:
        j, sc = self.next_j, self.next_s
        x, y = W.crossing_xy(self.k, j) if self.axis == "ns" else W.crossing_xy(j, self.k)
        # options: (name, new axis, new road index, new s, new d)
        if self.axis == "ns":
            right = ("right", "ew", j, x, self.d)
            left = ("left", "ew", j, x, -self.d)
        else:
            right = ("right", "ns", j, y, -self.d)
            left = ("left", "ns", j, y, self.d)
        straight = ("straight", self.axis, self.k, sc + 0.6 * self.d, self.d)
        options = [straight, left, right]
        p = np.array([0.4, 0.3, 0.3])
        if math.hypot(x, y) > HOME_BIAS_M:  # far from home: take the way that points most toward it
            def homeward(o):
                _, ax, _, _, d = o
                v = np.array([0.0, d]) if ax == "ns" else np.array([d, 0.0])
                return float(v @ (-np.array([x, y]) / math.hypot(x, y)))
            options.sort(key=homeward, reverse=True)
            p = np.array([0.8, 0.1, 0.1])
        name, self.axis, self.k, s, self.d = options[int(self.rng.choice(3, p=p))]
        self.s = s if name == "straight" else s + 0.6 * self.d
        self.turns.append(name)
        if not self.kind.person and self.rng.random() < 0.3:
            self.stop_left_s = 2.0  # the car stops at the junction to look both ways
        self._find_next_crossing()

    def box(self) -> Box:
        """An upright box round it (axis-aligned, so a little bigger when it isn't going straight east or north)."""
        L, Wd, H = self.kind.size_m
        h = self.heading_rad
        hx = 0.5 * (abs(math.cos(h)) * L + abs(math.sin(h)) * Wd)
        hy = 0.5 * (abs(math.sin(h)) * L + abs(math.cos(h)) * Wd)
        x, y = self.pos
        return Box(x - hx, x + hx, y - hy, y + hy, H)

    def snapshot(self) -> dict:
        x, y = self.pos
        return {"kind": self.kind.id, "x_m": round(float(x), 2), "y_m": round(float(y), 2),
                "heading_rad": round(self.heading_rad, 3), "speed_m_s": round(self.speed_m_s, 2),
                "size_m": list(self.kind.size_m)}


# ---- the camera ----

CAMERA = Camera(80, 60, 64.0)
CAMERA_HZ = 10.0
VIEW_M = 90.0  # boxes further than this aren't drawn (beyond it the haze hides small things anyway)
DEFAULT_PITCH_RAD = math.radians(-30.0)
GIMBAL_RATE_RAD_S = math.radians(90.0)
MIN_PIXELS = 2


def scene_boxes(x: float, y: float) -> list[Box]:
    """The open world's trees, houses and landmarks near (x, y), for the camera."""
    return [b for b, _ in W.boxes_near(x, y, VIEW_M)]


def cull_boxes(cam: Camera, cam_pos: np.ndarray, R: np.ndarray, boxes, max_m: float) -> list[Box]:
    """Only the boxes that can be in the picture: inside the cone round the lens's axis (widened by each box's size),
    and nearer than max_m. Drawing fewer boxes is most of what makes the camera cheap."""
    fwd = R[:, 2]
    half_diag = math.radians(0.5 * cam.hfov_deg) * math.hypot(1.0, cam.height / cam.width)
    keep = []
    for b in boxes:
        c = np.array([(b.x_min + b.x_max) / 2, (b.y_min + b.y_max) / 2, b.height_m / 2]) - cam_pos
        r = 0.5 * math.hypot(b.x_max - b.x_min, b.y_max - b.y_min, b.height_m)
        dist = float(np.linalg.norm(c))
        if dist > max_m + r:
            continue
        if dist > r and math.acos(max(-1.0, min(1.0, float(c @ fwd) / dist))) > half_diag + math.asin(min(1.0, r / dist)):
            continue
        keep.append(b)
    return keep


def look(cam_pos: np.ndarray, yaw_rad: float, pitch_rad: float, boxes: list[Box], target: Box | None,
         colour=(0.86, 0.12, 0.10), time_s: float = 0.0, cond: weathermod.Conditions | None = None,
         rng: np.random.Generator | None = None) -> dict:
    """The gimbal camera's picture from the TRUE pose: {"rgb", "depth_m", "gain"}."""
    R = look_rotation(yaw_rad, pitch_rad)
    keep = cull_boxes(CAMERA, cam_pos, R, boxes, VIEW_M)
    colours = None
    if target is not None:
        keep.append(target)
        colours = {len(keep) - 1: colour}
    out = render(CAMERA, cam_pos, R, keep, seed=0, ground_fn=openworld_ground(time_s), box_colours=colours, rng=rng)
    rgb, gain = out["rgb"], 1.0
    if cond is not None and not cond.clear and rng is not None:
        rgb, gain = weathermod.camera(rgb, out["depth_m"], cond, rng)
    return {"rgb": np.clip(rgb, 0, 1), "depth_m": out["depth_m"], "gain": gain}


def detect(rgb: np.ndarray) -> dict | None:
    """Find the target by its colour: pixels much redder than green and blue, with a red neighbour (a lone red pixel
    is noise). Returns its centre and box in pixels, or None."""
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    red = (r > 0.12) & (r > 1.9 * g) & (r > 1.9 * b)
    near = np.zeros_like(red)
    near[1:, :] |= red[:-1, :]
    near[:-1, :] |= red[1:, :]
    near[:, 1:] |= red[:, :-1]
    near[:, :-1] |= red[:, 1:]
    red &= near
    n = int(red.sum())
    if n < MIN_PIXELS:
        return None
    rows, cols = np.nonzero(red)
    return {"u": float(cols.mean()) + 0.5, "v": float(rows.mean()) + 0.5, "pixels": n,
            "box": [int(cols.min()), int(rows.min()), int(cols.max()) + 1, int(rows.max()) + 1]}


def geolocate(u: float, v: float, cam_pos_est: np.ndarray, yaw_est_rad: float, pitch_rad: float,
              mid_height_m: float) -> tuple[float, float] | None:
    """Where the pixel (u, v) points, on the level of the target's middle (we know roughly how tall a car or a person
    is), from where the drone THINKS it is. None if that ray doesn't come down to it."""
    f = CAMERA.focal_px
    ray = look_rotation(yaw_est_rad, pitch_rad) @ np.array([(u - CAMERA.width / 2) / f, (v - CAMERA.height / 2) / f, 1.0])
    dz = mid_height_m - float(cam_pos_est[2])
    if ray[2] >= -1e-3 or dz >= 0:
        return None
    t = dz / ray[2]
    if t * float(np.linalg.norm(ray)) > 2 * VIEW_M:
        return None
    return float(cam_pos_est[0] + t * ray[0]), float(cam_pos_est[1] + t * ray[1])


def to_rgb_bytes(rgb: np.ndarray) -> bytes:
    return (np.clip(rgb, 0, 1) * 255).astype(np.uint8).tobytes()


# ---- the tracker ----

SEEN_RECENTLY_S = 0.5
LOST_AFTER_S = 4.0
GATE_CHI2 = 13.8  # 99.9 % for 2 numbers: a sighting further off than this is not believed (while tracking)


class Tracker:
    """Kalman filter, constant-velocity model, state [x, y, vx, vy]. Each sighting corrects position; the velocity is
    learned from how the sightings move. Between sightings it predicts; the uncertainty P grows as it does."""

    def __init__(self, accel_sigma_m_s2: float = 1.5):
        self.q = accel_sigma_m_s2 ** 2
        self.x = np.zeros(4)
        self.P = np.diag([1e4, 1e4, 25.0, 25.0])
        self.t = None  # time of the state
        self.t_seen = -1e9
        self.started = False
        self.last_meas: np.ndarray | None = None
        self.n_seen = 0
        self.n_rejected = 0
        self.n_lost = 0
        self._was_lost = False

    def predict_to(self, t: float) -> None:
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.q
        Q1 = np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]]) * q
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = Q1
        Q[np.ix_([1, 3], [1, 3])] = Q1
        self.x = F @ self.x
        if self.state(t) == "lost":
            self.x[2:] *= math.exp(-dt / 2.0)  # lost: stop believing it's still going the same way
        self.P = F @ self.P @ F.T + Q
        self.t = t

    def update(self, t: float, z: tuple[float, float], sigma_m: float) -> bool:
        """A sighting at z (x, y) with this much error (1σ, metres). False if it was rejected by the gate."""
        self.predict_to(t)
        z = np.asarray(z, float)
        R = np.eye(2) * sigma_m ** 2
        if not self.started:
            self.x[:2], self.x[2:] = z, 0.0
            self.P = np.diag([sigma_m ** 2, sigma_m ** 2, 16.0, 16.0])
            self.started = True
        else:
            H = np.zeros((2, 4))
            H[0, 0] = H[1, 1] = 1.0
            y = z - H @ self.x
            S = H @ self.P @ H.T + R
            if self.state(t) == "tracking" and float(y @ np.linalg.solve(S, y)) > GATE_CHI2:
                self.n_rejected += 1
                return False
            K = self.P @ H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            self.P = (np.eye(4) - K @ H) @ self.P
        self.t_seen = t
        self.last_meas = z
        self.n_seen += 1
        self._was_lost = False
        return True

    def state(self, t: float) -> str:
        if not self.started:
            return "searching"
        age = t - self.t_seen
        if age <= SEEN_RECENTLY_S:
            return "tracking"
        return "coasting" if age <= LOST_AFTER_S else "lost"

    def note_lost(self, t: float) -> bool:
        """True once, when it has just become lost."""
        if self.state(t) == "lost" and not self._was_lost:
            self._was_lost = True
            self.n_lost += 1
            return True
        return False

    def position(self, t: float, ahead_s: float = 0.0) -> np.ndarray:
        dt = (t - self.t if self.t is not None else 0.0) + ahead_s
        return self.x[:2] + self.x[2:] * dt

    @property
    def velocity(self) -> np.ndarray:
        return self.x[2:].copy()

    def sigma_m(self) -> float:
        return float(math.sqrt(max(self.P[0, 0], self.P[1, 1])))


def sighting_sigma_m(range_m: float) -> float:
    """How far off one sighting can be: half a pixel at that range, plus the estimate's own error, plus the guess of
    the target's height."""
    return 0.3 + range_m * (0.5 / CAMERA.focal_px) * 2.0


# ---- following ----

METHODS = ("chase", "ff")
MAX_FOLLOW_M_S = 11.0
SEARCH_CLIMB_M = 6.0  # lost: go to where it should be, this much higher, to see further


def follow_point(trk: Tracker, t: float, drone_xy: np.ndarray, kind: TargetKind, method: str) -> dict | None:
    """Where the drone should be now: `standoff_m` behind the target (behind = against its way of travel; if it's
    standing still, on the line from the drone to it). Returns x, y, vel_ff (or None), and the point to look at."""
    if not trk.started:
        return None
    if method == "chase":
        p = trk.last_meas.copy()
        v = np.zeros(2)
    elif method == "ff":
        p, v = trk.position(t), trk.velocity
    else:
        raise ValueError(f"Follow method is one of {', '.join(METHODS)}.")
    speed = float(np.hypot(*v))
    if speed > MAX_FOLLOW_M_S:
        v = v * MAX_FOLLOW_M_S / speed
    est_v = trk.velocity
    if float(np.hypot(*est_v)) > 0.7:
        back = -est_v / float(np.hypot(*est_v))
    else:
        away = drone_xy - p
        back = away / max(float(np.hypot(*away)), 1e-6)
    goal = p + kind.standoff_m * back
    return {"x": float(goal[0]), "y": float(goal[1]), "vel_ff": None if method == "chase" else (float(v[0]), float(v[1])),
            "look": trk.position(t)}


def aim(cam_pos: np.ndarray, look_xy: np.ndarray, mid_height_m: float) -> tuple[float, float]:
    """Yaw (the drone's nose) and gimbal pitch to put a point in the middle of the picture."""
    d = np.array([look_xy[0] - cam_pos[0], look_xy[1] - cam_pos[1]])
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(mid_height_m - float(cam_pos[2]), max(float(np.hypot(*d)), 0.5))
    return yaw, max(-math.pi / 2, min(0.0, pitch))


def clear_alt_m(from_xy, to_xy, base_m: float) -> float:
    """At least `base_m`, and 4 m over anything standing within 8 m of the way from here to there (trees are up to
    11 m tall, so a low follow height only works over open fields and roads)."""
    a, b = np.asarray(from_xy, float), np.asarray(to_xy, float)
    n = int(min(6, max(1, math.ceil(float(np.hypot(*(b - a))) / 8.0))))
    top = 0.0
    for k in range(n + 1):
        x, y = a + (b - a) * (k / n)
        top = max(top, max((bx.height_m for bx, _ in W.boxes_near(float(x), float(y), 8.0)), default=0.0))
    return max(base_m, top + 4.0)
