"""Rings race: fly through hoops in order, as fast as you can. A game for the live Fly view.

Each ring stands upright in the air. You must fly through it in the direction of its arrow (`heading_deg`,
0 = east, 90 = north, like everything else in the sim), and the rings count only in order.

A ring counts when the drone's CENTRE crosses the ring's plane, going the right way, inside the ring's radius.
That's a physical fact, so it is judged on the TRUE position, not the drone's estimate.

The clock starts when the drone takes off (motors armed) and stops at the last ring, or, on a track with a
`pad`, when it then lands on the pad (🏫 Flight school). Best times per track are
kept in data/race_best.json.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from backend.games.saves import SAVE_DIR

BEST_TIMES_FILE = SAVE_DIR / "race_best.json"
RING_RADIUS_M = 0.9  # big, friendly hoops: the drone (0.3 m) fits through with room to spare
PAD_RADIUS_M = 1.2  # 🛬 a landing counts with the drone's centre this close to the pad's centre


@dataclass(frozen=True)
class Ring:
    """An upright hoop: centre (x, y, z) in metres, flown through toward heading_deg."""

    x_m: float
    y_m: float
    z_m: float
    heading_deg: float = 0.0
    radius_m: float = RING_RADIUS_M

    @property
    def centre(self) -> np.ndarray:
        return np.array([self.x_m, self.y_m, self.z_m])

    @property
    def normal(self) -> np.ndarray:
        """Unit vector pointing the way you must fly through (horizontal)."""
        h = math.radians(self.heading_deg)
        return np.array([math.cos(h), math.sin(h), 0.0])

    def passed(self, p0: np.ndarray, p1: np.ndarray) -> bool:
        """Did the move from p0 to p1 go through this ring, the right way?"""
        n, c = self.normal, self.centre
        d0, d1 = float((p0 - c) @ n), float((p1 - c) @ n)
        if not (d0 < 0.0 <= d1) or d1 - d0 < 1e-9:
            return False  # didn't cross the ring's plane, or crossed it backwards (or slid along it)
        hit = p0 + (p1 - p0) * (-d0 / (d1 - d0)) if d1 != d0 else p1  # where the path met the plane
        return float(np.linalg.norm(hit - c)) <= self.radius_m

    def to_dict(self) -> dict:
        return asdict(self)


# Built-in tracks: easy first. Every one starts on a pad at its start point, facing east.
TRACKS: dict[str, dict] = {
    "flight_school": {
        "stars_s": (35, 20),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "Flight school (start here!)",
        "start": (0.0, 0.0),
        # one new move per ring: straight on, a little left, up high, back down; then land
        "rings": [Ring(4, 0, 2), Ring(9, 2.5, 2), Ring(14, 2.5, 4.5), Ring(19, 2.5, 2)],
        "pad": (24.0, 2.5),
        "tip": "Fly through the glowing rings: straight on (W), a little left (A), up high (R), back down (F). "
               "Then land on the pad (L).",
    },
    "first_flight": {
        "stars_s": (12, 7),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "First flight (3 rings in a row)",
        "start": (0.0, 0.0),
        "rings": [Ring(3, 0, 2), Ring(6, 0, 2), Ring(9, 0, 2)],
        "tip": "Take off, then hold W. All three rings are straight ahead at take-off height.",
    },
    "up_and_down": {
        "stars_s": (16, 10),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "Up and down (use R and F)",
        "start": (0.0, 0.0),
        "rings": [Ring(3, 0, 1.5), Ring(6, 0, 3.0), Ring(9, 0, 1.5), Ring(12, 0, 3.0)],
        "tip": "Rings go low, high, low, high. Hold W and use R (up) and F (down) between them.",
    },
    "zig_zag": {
        "stars_s": (18, 11),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "Zig-zag (use A and D)",
        "start": (0.0, 0.0),
        "rings": [Ring(3, 1.5, 2), Ring(6, -1.5, 2), Ring(9, 1.5, 2), Ring(12, -1.5, 2)],
        "tip": "Rings swap from left to right. Steer with A and D while you fly forward with W.",
    },
    "square_loop": {
        "stars_s": (20, 12),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "Square loop (turn with Q and E)",
        "start": (0.0, 0.0),
        "rings": [Ring(4, 0, 2, 0), Ring(7, 3.5, 2.5, 90), Ring(4, 7, 2, 180), Ring(0.5, 3.5, 2.5, 270)],
        "tip": "Follow the arrows around a square. Turn with Q (left) so W still means 'forward'.",
    },
    "figure_eight": {
        "stars_s": (45, 28),  # ⭐⭐ / ⭐⭐⭐ at or under these times (finishing = ⭐)
        "title": "Figure eight (8 rings, two heights in the middle)",
        "start": (-3.0, -3.0),
        "rings": [Ring(5, 3.5, 2.5, 0), Ring(8.5, 0, 2, 270), Ring(5, -3.5, 2.5, 180), Ring(0, 0, 3.4, 135),
                  Ring(-5, 3.5, 2.5, 180), Ring(-8.5, 0, 2, 270), Ring(-5, -3.5, 2.5, 0), Ring(0, 0, 1.5, 45)],
        "tip": "Round the right loop clockwise, cross the middle HIGH, round the left loop, cross the middle LOW. "
               "Hard by hand: try ✈ Autopilot to see a smooth trajectory fly it.",
    },
}


# 🧩 Code-the-drone courses (games/coding.py): flown by a program, not by hand. Hidden from the race lists.
TRACKS.update({
    "code_straight": {"code": True, "title": "Code: straight on", "start": (0.0, 0.0),
                      "rings": [Ring(3, 0, 2), Ring(6, 0, 2)], "pad": (9.0, 0.0), "tip": "Program it: take off, forward, land."},
    "code_corner": {"code": True, "title": "Code: round the corner", "start": (0.0, 0.0),
                    "rings": [Ring(3, 0, 2), Ring(6, 3, 2, 90)], "pad": (6.0, 6.0), "tip": "Forward, turn left, forward."},
    "code_over": {"code": True, "title": "Code: up and over", "start": (0.0, 0.0),
                  "rings": [Ring(3, 0, 2), Ring(6, 0, 4), Ring(9, 0, 2)], "pad": (11.0, 0.0), "tip": "Forward, up, forward, down."},
    "code_square": {"code": True, "title": "Code: square dance", "start": (0.0, 0.0),
                    "rings": [Ring(2, 0, 2, 0), Ring(4, 2, 2, 90), Ring(2, 4, 2, 180), Ring(0, 2, 2, 270)], "pad": (0.0, 0.0),
                    "tip": "Four sides the same: a repeat?"},
    "code_stairs": {"code": True, "title": "Code: up the stairs", "start": (0.0, 0.0),
                    "rings": [Ring(1.5, 0, 2), Ring(4.5, 0, 3), Ring(7.5, 0, 4)], "pad": (9.0, 0.0), "tip": "Forward 3, up 1, again..."},
})
HAND_TRACKS = [k for k, v in TRACKS.items() if not v.get("code")]  # the ones you race by hand (lists, voice, API)


def stars_for(track_id: str, time_s: float | None) -> int:
    """⭐ for finishing, ⭐⭐ and ⭐⭐⭐ for finishing fast. The times are ~2.2x and ~1.3x a careful autopilot that
    stops at every ring (measured in the live sim at 3 m/s), so 3 stars needs smooth flying, not luck."""
    if time_s is None or "stars_s" not in TRACKS.get(track_id, {}):
        return 0
    two, three = TRACKS[track_id]["stars_s"]
    return 1 + (time_s <= two) + (time_s <= three)


def stars_text(track_id: str, n: int) -> str:
    """'⭐⭐☆ (⭐⭐⭐ under 7 s)': what you got, and what the next star needs."""
    got = "⭐" * n + "☆" * (3 - n)
    if n >= 3 or "stars_s" not in TRACKS.get(track_id, {}):
        return got
    two, three = TRACKS[track_id]["stars_s"]
    return f"{got} ({'⭐⭐ under ' + str(two) if n < 2 else '⭐⭐⭐ under ' + str(three)} s)"


def load_best_times(path: Path | None = None) -> dict[str, float]:
    path = path or BEST_TIMES_FILE
    try:
        data = json.loads(path.read_text())
        return {k: float(v) for k, v in data.items() if k in TRACKS}
    except (OSError, ValueError, AttributeError):
        return {}


def save_best_time(track_id: str, time_s: float, path: Path | None = None) -> bool:
    """Store the time if it beats the best for this track. Returns True for a new best."""
    path = path or BEST_TIMES_FILE
    best = load_best_times(path)
    if track_id in best and best[track_id] <= time_s:
        return False
    best[track_id] = round(time_s, 2)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(best, indent=2))
    except OSError:
        pass  # can't save: still a new best for this session
    return True


class Race:
    """One attempt at a track: which ring is next, and the clock."""

    def __init__(self, track_id: str, best_file: Path | None = None):
        if track_id not in TRACKS:
            raise ValueError(f"Unknown track '{track_id}'. Choose one of: {', '.join(TRACKS)}.")
        self.track_id = track_id
        self.track = TRACKS[track_id]
        self.rings: list[Ring] = self.track["rings"]
        self.pad: tuple[float, float] | None = self.track.get("pad")  # land here to finish (after the rings)
        self.best_file = best_file
        self.best_s: float | None = load_best_times(best_file).get(track_id)  # kept in memory (read once)
        self.restart()

    def restart(self) -> None:
        self.next_ring = 0  # index of the ring to fly through next
        self.start_t_s: float | None = None
        self.finish_s: float | None = None
        self.new_best = False
        self.stars = 0  # ⭐ earned by this lap (0 until a counted finish)
        self.splits_s: list[float] = []

    def update(self, p0: np.ndarray, p1: np.ndarray, t_s: float, armed: bool, autopilot: bool = False) -> list[str]:
        """Advance the game by one physics step (the drone moved p0 -> p1). Returns messages to show.

        autopilot=True: the ✈ autopilot is flying, so a finish is reported but never saved as a best time."""
        said: list[str] = []
        if self.finish_s is not None:
            return said
        if self.start_t_s is None:
            if not armed:
                return said
            self.start_t_s = t_s
            said.append("Go! The clock is running.")
        elapsed = t_s - self.start_t_s
        if self.next_ring == len(self.rings):  # every ring done, a pad to land on
            if self.pad is not None and p1[2] < 0.15 and math.hypot(p1[0] - self.pad[0], p1[1] - self.pad[1]) <= PAD_RADIUS_M:
                return self._finish(elapsed, autopilot, "🛬 Landed on the pad! ")
            return said
        if self.rings[self.next_ring].passed(p0, p1):
            self.splits_s.append(elapsed)
            self.next_ring += 1
            if self.next_ring < len(self.rings):
                said.append(f"Ring {self.next_ring} of {len(self.rings)} ✓ ({elapsed:.1f} s)")
            elif self.pad is not None:
                said.append(f"All {len(self.rings)} rings ✓ Now land on the glowing pad (L)!")
            else:
                return self._finish(elapsed, autopilot)
        return said

    def _finish(self, elapsed: float, autopilot: bool, lead: str = "") -> list[str]:
        self.finish_s = elapsed
        if autopilot:
            return [f"🏁 Autopilot finished in {elapsed:.1f} s (autopilot laps don't count as best times)."]
        self.new_best = save_best_time(self.track_id, elapsed, self.best_file)
        if self.new_best or self.best_s is None:
            self.best_s = round(elapsed, 2)
        self.stars = stars_for(self.track_id, elapsed)
        return [f"{lead}🏁 Finished in {elapsed:.1f} s! {stars_text(self.track_id, self.stars)}"
                + (" 🏆 New best time!" if self.new_best else f" (best: {self.best_s:.1f} s)")]

    def elapsed_s(self, t_s: float) -> float:
        if self.finish_s is not None:
            return self.finish_s
        return 0.0 if self.start_t_s is None else t_s - self.start_t_s

    def info(self) -> dict:
        """What the 3D view needs to draw the track (sent once per change)."""
        return {
            "id": self.track_id,
            "title": self.track["title"],
            "tip": self.track["tip"],
            "start": list(self.track["start"]),
            "rings": [r.to_dict() for r in self.rings],
            "pad": list(self.pad) if self.pad is not None else None,
            "stars_s": list(self.track["stars_s"]) if "stars_s" in self.track else None,
            "code": bool(self.track.get("code")),
        }

    def status(self, t_s: float) -> dict:
        """Live race numbers for every frame."""
        return {
            "next_ring": self.next_ring,
            "total": len(self.rings),
            "time_s": round(self.elapsed_s(t_s), 2),
            "running": self.start_t_s is not None and self.finish_s is None,
            "finished": self.finish_s is not None,
            "land": self.pad is not None and self.next_ring == len(self.rings) and self.finish_s is None,  # 🛬 now land on the pad
            "new_best": self.new_best,
            "best_s": self.best_s,
            "stars": self.stars,
        }
