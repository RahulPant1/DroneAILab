"""🎯 Chase: keep a moving target (a walker, a cyclist or a red car) in your camera's picture for two minutes.

You fly; the drone's tracker (autonomy/tracking.py) does the seeing. With 🔦 Spotlight on (the default), the nose and
the camera stay locked on the target while you steer, like DJI's Spotlight mode. 🤖 Follow hands it all to the
autopilot (ActiveTrack-style): fun to watch, but that round doesn't count for your stars.

Score = the share of the round the camera actually SAW the target (not where it was: what the picture showed). Trees
and houses hide it, and so does flying too far, too high or the wrong way. People get a safety rule: never closer
than 5 m (real drone rules say keep away from people).
Judged on the TRUE state; the tracker works from the drone's ESTIMATE, like a real one.
"""

from __future__ import annotations

import base64
import json
import math
from pathlib import Path

import numpy as np

from backend.autonomy import tracking as T
from backend.games.saves import SAVE_DIR

ROUND_S = 120.0
STAR_PCT = (50.0, 70.0, 85.0)  # % of the round in view for ⭐, ⭐⭐, ⭐⭐⭐
IMAGE_EVERY_S = 0.25  # the camera picture goes to the UI 4 times a second
PRED_AHEAD_S = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
BEST_FILE = SAVE_DIR / "chase_best.json"


def load_best(path: Path | None = None) -> dict:
    path = path or BEST_FILE
    try:
        d = json.loads(path.read_text())
        return {k: float(v) for k, v in d.items() if k in T.KINDS}
    except (OSError, ValueError, TypeError, AttributeError):
        return {}


def save_best(best: dict, path: Path | None = None) -> None:
    path = path or BEST_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(best))


class Chase:
    """One round. `step` is called at 50 Hz with the TRUE state and the drone's estimate."""

    def __init__(self, kind: str = "car", seed: int = 0, method: str = "ff", round_s: float = ROUND_S):
        self.mover = T.RoadMover(kind, seed)
        self.kind = self.mover.kind
        self.tracker = T.Tracker(1.5 if kind == "car" else 1.0)
        self.rng = np.random.default_rng(seed + 77)
        self.round_s = round_s
        self.phase = "intro"  # intro (waiting for take-off) | on | done
        self.mode = "you"  # you | follow
        self.method = method
        self.spotlight = True
        self.used_autopilot = False
        self.time_s = 0.0
        self.in_view_s = 0.0
        self.frames = 0
        self.frames_seen = 0
        self.too_close_n = 0
        self._close = False
        self.pitch_rad = T.DEFAULT_PITCH_RAD
        self.cam_next_t = 0.0
        self.det: dict | None = None
        self.rgb: np.ndarray | None = None
        self.gain = 1.0
        self.img_seq = 0
        self.events: list[list] = []
        self._seq = 0
        self.debrief: dict | None = None
        self.end_reason = ""
        self._boxes: list = []
        self._boxes_at = None
        self._alt_at: tuple[float, float] | None = None
        # for the debrief and Lab 20
        self.dist_err: list[float] = []  # |horizontal distance - stand-off| (m), each camera frame while on
        self.track_err: list[float] = []  # tracker position vs truth (m)
        self.log: list[tuple] = []  # (t, target x, y, drone x, y, est x, y, seen)

    # -- events for the UI (sounds, flashes) --
    def _event(self, kind: str, text: str) -> None:
        self._seq += 1
        self.events = (self.events + [[self._seq, kind, text]])[-8:]

    # -- every step --
    def step(self, truth, est_pos: np.ndarray, est_yaw_rad: float, armed: bool, dt_s: float, t: float,
             cond=None) -> list[str]:
        said: list[str] = []
        if self.phase == "intro":
            if armed and not truth.on_ground:
                self.phase = "on"
                self._event("go", self.kind.name)
                said.append(f"{self.kind.icon} Off it goes! Keep {self.kind.name} in your camera's picture.")
            else:
                return said
        if self.phase != "on":
            return said
        self.time_s += dt_s
        self.mover.step(dt_s)
        if t >= self.cam_next_t:
            self.cam_next_t = t + 1.0 / T.CAMERA_HZ
            said += self._camera(truth, est_pos, est_yaw_rad, t, cond)
        if self.kind.person:
            d = float(np.hypot(*(truth.pos_m[:2] - self.mover.pos)))
            close = d < T.SAFE_FROM_PEOPLE_M and truth.pos_m[2] < 15.0
            if close and not self._close:
                self.too_close_n += 1
                self._event("close", f"{d:.0f} m")
                said.append(f"⚠ Too close: {d:.0f} m from a person! Keep at least {T.SAFE_FROM_PEOPLE_M:.0f} m away.")
            self._close = close
        if self.time_s >= self.round_s:
            said.append(self._finish("time"))
        return said

    def _camera(self, truth, est_pos, est_yaw_rad, t, cond) -> list[str]:
        said = []
        cam = truth.pos_m - np.array([0.0, 0.0, 0.1])
        if self._boxes_at is None or np.hypot(*(cam[:2] - self._boxes_at)) > 15.0:
            self._boxes = T.scene_boxes(float(cam[0]), float(cam[1]))  # trees and houses, refreshed as it flies
            self._boxes_at = cam[:2].copy()
        yaw_true = float(truth.euler_rad()[2])
        view = T.look(cam, yaw_true, self.pitch_rad, self._boxes, self.mover.box(), self.kind.colour, t, cond, self.rng)
        self.rgb, self.gain = view["rgb"], view["gain"]
        self.img_seq += 1
        self.det = T.detect(self.rgb)
        self.frames += 1
        trk = self.tracker
        mid = self.kind.size_m[2] / 2
        if self.det is not None:
            cam_est = np.asarray(est_pos, float) - np.array([0.0, 0.0, 0.1])
            g = T.geolocate(self.det["u"], self.det["v"], cam_est, est_yaw_rad, self.pitch_rad, mid)
            if g is not None:
                rng_m = float(np.hypot(g[0] - cam_est[0], g[1] - cam_est[1]))
                was = trk.state(t)
                if trk.update(t, g, T.sighting_sigma_m(rng_m)):
                    if was == "lost" or was == "searching":
                        self._event("found", self.kind.name)
                        if was == "lost":
                            said.append(f"👀 Found {self.kind.name} again!")
            self.frames_seen += 1
            self.in_view_s += 1.0 / T.CAMERA_HZ
        else:
            trk.predict_to(t)
        if trk.note_lost(t):
            self._event("lost", self.kind.name)
            said.append(f"❓ Lost {self.kind.name}! Go where it was heading: the dotted line shows where it should be.")
        # the gimbal tilts to keep the tracked target in the middle (it can't pan: turning is the drone's job)
        want = T.DEFAULT_PITCH_RAD
        if trk.started and trk.state(t) != "lost":
            _, want = T.aim(cam, trk.position(t), mid)
        step = T.GIMBAL_RATE_RAD_S / T.CAMERA_HZ
        self.pitch_rad += float(np.clip(want - self.pitch_rad, -step, step))
        # measurements for the debrief / Lab
        p = self.mover.pos
        d = float(np.hypot(*(truth.pos_m[:2] - p)))
        self.dist_err.append(abs(d - self.kind.standoff_m))
        if trk.started:
            self.track_err.append(float(np.hypot(*(trk.position(t) - p))))
        self.log.append((round(t, 2), round(float(p[0]), 2), round(float(p[1]), 2), round(float(truth.pos_m[0]), 2),
                         round(float(truth.pos_m[1]), 2), round(float(est_pos[0]), 2), round(float(est_pos[1]), 2),
                         self.det is not None))
        return said

    # -- what the drone should do --
    def follow(self, t: float, est_pos: np.ndarray) -> dict | None:
        """🤖 The autopilot's target: x, y, alt, yaw, vel_ff. None = no idea where the target is: hover and look."""
        trk = self.tracker
        st = trk.state(t)
        if st == "searching" or (st == "lost" and self.method == "chase"):
            return None  # never seen it / a plain chaser has nothing to go on
        f = T.follow_point(trk, t, np.asarray(est_pos[:2], float), self.kind, self.method)
        if f is None:
            return None
        f["search"] = st == "lost"
        if f["search"]:  # where the filter thinks it went (its speed fades): go there, higher up, and look
            p = trk.position(t)
            f["x"], f["y"], f["vel_ff"], f["look"] = float(p[0]), float(p[1]), None, p
        cam = np.asarray(est_pos, float)
        yaw, _ = T.aim(cam, f["look"], self.kind.size_m[2] / 2)
        if float(np.hypot(*(f["look"] - cam[:2]))) < 2.0:
            yaw = None  # right above it: don't spin
        if self._alt_at is None or t - self._alt_at[0] > 0.5:  # what stands below: looked up twice a second
            self._alt_at = (t, T.clear_alt_m(est_pos[:2], (f["x"], f["y"]), self.kind.follow_alt_m))
        f["alt"] = self._alt_at[1] + (T.SEARCH_CLIMB_M if f["search"] else 0.0)
        f["yaw"] = yaw
        return f

    def spotlight_yaw(self, t: float, est_pos: np.ndarray) -> float | None:
        """🔦 Spotlight: the nose turns to the target while you fly."""
        trk = self.tracker
        if not self.spotlight or trk.state(t) in ("searching", "lost"):
            return None
        look = trk.position(t)
        if float(np.hypot(*(look - est_pos[:2]))) < 2.0:
            return None
        return T.aim(np.asarray(est_pos, float), look, 0.0)[0]

    def set_mode(self, mode: str) -> None:
        if mode not in ("you", "follow"):
            raise ValueError("Chase mode is 'you' or 'follow'.")
        self.mode = mode
        if mode == "follow" and self.phase == "on":
            self.used_autopilot = True

    # -- the end --
    def stars(self, pct: float) -> int:
        return sum(pct >= s for s in STAR_PCT)

    def _finish(self, reason: str, best_file: Path | None = None) -> str:
        self.phase = "done"
        self.end_reason = reason
        pct = 100.0 * self.in_view_s / max(self.time_s, 1e-6)
        n = self.stars(pct) if reason == "time" else 0
        counts = not self.used_autopilot and reason == "time"
        best = load_best(best_file)
        new_best = counts and pct > best.get(self.kind.id, -1.0)
        if new_best:
            best[self.kind.id] = round(pct, 1)
            save_best(best, best_file)
        facts = [f"👁 The camera saw {self.kind.name} {pct:.0f} % of the time ({self.in_view_s:.0f} s of {self.time_s:.0f} s)."]
        if self.dist_err:
            facts.append(f"📏 You stayed on average {np.mean(self.dist_err):.1f} m off the ideal distance "
                         f"({self.kind.standoff_m:.0f} m behind).")
        if self.track_err:
            facts.append(f"🧮 The tracker's guess was on average {np.mean(self.track_err):.1f} m from where it really was "
                         f"(worst {max(self.track_err):.1f} m, mostly while it was hidden or turning).")
        if self.tracker.n_lost:
            facts.append(f"❓ Lost it {self.tracker.n_lost} time{'s' if self.tracker.n_lost != 1 else ''}: trees, houses, "
                         "or it turned a corner while the camera looked the other way.")
        if self.kind.person:
            facts.append("✅ Never closer than 5 m to a person: well done." if not self.too_close_n else
                         f"⚠ {self.too_close_n} time{'s' if self.too_close_n != 1 else ''} closer than 5 m to a person.")
        if self.mover.turns:
            facts.append(f"↪ It turned at {sum(x != 'straight' for x in self.mover.turns)} crossroads. A tracker that "
                         "assumes 'it keeps going straight' overshoots every corner: watch the dotted line.")
        if self.used_autopilot:
            facts.append("🤖 The autopilot flew part of this round, so it doesn't count for stars.")
        self.debrief = {"kind": self.kind.id, "pct": round(pct, 1), "stars": n, "counts": counts, "new_best": new_best,
                        "best_pct": best.get(self.kind.id), "reason": reason, "facts": facts,
                        "time_s": round(self.time_s, 1)}
        self._event("finish", f"{pct:.0f} %")
        if reason == "crash":
            return f"💥 Crashed: the chase is over ({pct:.0f} % in view)."
        return (f"{'⭐' * n}{'☆' * (3 - n)} Time! The camera saw {self.kind.name} {pct:.0f} % of the time."
                + (" 🏆 New best!" if new_best else "") + (" (Autopilot round: no stars.)" if not counts else ""))

    def on_crash(self) -> str | None:
        if self.phase == "on":
            return self._finish("crash")
        return None

    # -- for the UI --
    def image_b64(self) -> str | None:
        return None if self.rgb is None else base64.b64encode(T.to_rgb_bytes(self.rgb)).decode()

    def snapshot(self, t: float, drone_xy: np.ndarray) -> dict:
        trk = self.tracker
        st = trk.state(t)
        target = self.mover.snapshot()
        out = {"kind": self.kind.id, "icon": self.kind.icon, "name": self.kind.name, "phase": self.phase,
               "mode": self.mode, "method": self.method, "spotlight": self.spotlight,
               "time_s": round(self.time_s, 1), "round_s": self.round_s,
               "in_view_pct": round(100.0 * self.in_view_s / max(self.time_s, 1e-6), 1) if self.time_s > 0 else 0.0,
               "seen": self.det is not None, "too_close_n": self.too_close_n, "standoff_m": self.kind.standoff_m,
               "distance_m": round(float(np.hypot(target["x_m"] - drone_xy[0], target["y_m"] - drone_xy[1])), 1),
               "target": target, "events": self.events, "debrief": self.debrief, "used_autopilot": self.used_autopilot,
               "gimbal_pitch_deg": round(math.degrees(self.pitch_rad), 1), "gain": round(self.gain, 1),
               "det_box": self.det["box"] if self.det else None, "cam_w": T.CAMERA.width, "cam_h": T.CAMERA.height,
               "tracker": {"state": st}}
        if trk.started:
            p = trk.position(t)
            out["tracker"].update({
                "x_m": round(float(p[0]), 2), "y_m": round(float(p[1]), 2),
                "vel_m_s": [round(float(v), 2) for v in trk.velocity], "sigma_m": round(min(trk.sigma_m(), 99.0), 1),
                "err_m": round(float(np.hypot(p[0] - target["x_m"], p[1] - target["y_m"])), 2),
                "pred": [[round(float(q[0]), 1), round(float(q[1]), 1)] for q in (trk.position(t, a) for a in PRED_AHEAD_S)],
            })
        return out
