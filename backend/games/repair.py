"""🔧 Fix the drone: each level hands you a drone with ONE thing wrong in its flight controller. Move one slider,
press 🧪 Test flight, read what it did, and try again until it flies right.

This is PID tuning as a puzzle. Every level has a sweet spot (measured in the live sim, see the numbers below):
too little and too much both fail, each in its own way, and the result card says which way to go and why.

  wobbly   att_kp (how hard it straightens up)  broken 24: it over-corrects and shakes (±10° at 4-5 Hz);
           1-3: it straightens up too slowly and sways past the target. Passes about 4-20.
  lazy     pos_kp (how fast it heads for the target)  broken 0.15: never gets there in time;
           1.6+: it rushes and flies past. Passes about 0.75-1.4.
  windy    vel_ki (remember the error), 8 m/s side wind  broken 0: pushed 1 m off and stays there;
           too much: it starts to wobble. Passes about 0.4-2.5.
  heavy    the weight the controller BELIEVES, with a hidden 0.5 kg parcel and its height memory switched off
           broken 1.0 kg: hovers 0.9 m too low; too heavy a guess: floats too high. Passes 1.4-1.6 (the truth: 1.5).

The test flight is the same for every try (take off to 2 m, fly to the target, hold 8 s) and is judged on the TRUE
state. Only the controller (or its weight belief) changes: the physics is the real drone.
Stars: fixed on the first test that changed the slider = 3, within 3 = 2, later = 1. Best stars in
data/fix_best.json (gitignored; tests monkeypatch BEST_FILE).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from backend.games.saves import SAVE_DIR

BEST_FILE = SAVE_DIR / "fix_best.json"
TEST_ALT_M = 2.0
HOLD_S = 8.0  # after the target is given
TAKEOFF_TIMEOUT_S = 8.0


@dataclass(frozen=True)
class FixLevel:
    id: str
    icon: str
    title: str
    story: str  # what's wrong, as the kid sees it
    knob: str  # att_kp | pos_kp | vel_ki | mass_kg
    label: str  # the slider's name, in plain words
    unit: str
    lo: float
    hi: float
    step: float
    broken: float
    target: tuple[float, float]  # where the test flight goes (x, y) at TEST_ALT_M
    check: str  # shake | arrive | drift | height
    graph: str  # what the result chart shows: tilt | x | y | z
    wind_m_s: float = 0.0  # blowing toward north (pushes +y)
    payload_kg: float = 0.0  # a parcel the controller isn't told about
    lesson: str = "06-exp-pid-tuning"


LEVELS: tuple[FixLevel, ...] = (
    FixLevel("wobbly", "😵", "The wobbly drone",
             "This drone shakes like a jelly! Its flight controller straightens it up far too hard, so it "
             "over-corrects: tips left, too far right, too far left...", "att_kp", "How hard it straightens up",
             "", 1.0, 30.0, 1.0, 24.0, (5.0, 0.0), "shake", "tilt"),
    FixLevel("lazy", "🐌", "The lazy drone",
             "This drone takes forever to get anywhere. When it's far from where it should be, it barely hurries.",
             "pos_kp", "How fast it heads for the target", "", 0.05, 3.0, 0.05, 0.15, (5.0, 0.0), "arrive", "x"),
    FixLevel("windy", "🌬", "Blown away",
             "A strong wind blows from the south. This drone gets pushed off its spot and never quite comes back: "
             "it forgets the error as soon as it sees it.", "vel_ki", "How much it remembers the error", "",
             0.0, 3.0, 0.05, 0.0, (5.0, 0.0), "drift", "y", wind_m_s=8.0, lesson="07-exp-wind"),
    FixLevel("heavy", "📦", "The secret parcel",
             "Someone tied a parcel to this drone and didn't tell its flight controller. It still thinks it weighs "
             "1 kg, and its height memory is switched off, so it can't learn the truth by itself.", "mass_kg",
             "How heavy it thinks it is", "kg", 0.6, 2.5, 0.1, 1.0, (0.0, 0.0), "height", "z", payload_kg=0.5,
             lesson="04-exp-mass-and-thrust"),
)
BY_ID = {lv.id: lv for lv in LEVELS}

# pass marks (see the module docstring for where they come from)
SHAKE_OK_DEG = 0.6  # tilt wobble (std) while holding
ARRIVE_OK_S = 3.2  # within 0.3 m of the target this soon
OVERSHOOT_OK_M = 0.3
DRIFT_OK_M = 0.15  # average distance from the target while holding in the wind
DRIFT_SHAKE_OK_DEG = 0.8
HEIGHT_OK_M = 0.12
FAST_ROCK_HZ = 2.0  # a shake (gain too high: ~4-5 Hz) vs a slow sway (gain too low: ~1 Hz)


def rock_hz(t: np.ndarray, angle_deg: np.ndarray) -> float:
    """How many times a second it rocks back and forth (from the crossings of its average angle)."""
    if len(t) < 3 or t[-1] <= t[0]:
        return 0.0
    a = angle_deg - float(np.mean(angle_deg))
    crossings = int(np.sum(np.signbit(a[1:]) != np.signbit(a[:-1])))
    return crossings / 2.0 / float(t[-1] - t[0])


def load_best(path: Path | None = None) -> dict[str, int]:
    try:
        d = json.loads((path or BEST_FILE).read_text())
        return {k: int(v) for k, v in d.items() if k in BY_ID}
    except (OSError, ValueError, AttributeError, TypeError):
        return {}


def _save_best(level_id: str, stars: int) -> bool:
    best = load_best()
    if stars <= best.get(level_id, 0):
        return False
    best[level_id] = stars
    try:
        BEST_FILE.parent.mkdir(parents=True, exist_ok=True)
        BEST_FILE.write_text(json.dumps(best))
    except OSError:
        pass
    return True


def controller_config(cfg, level: FixLevel, value: float):
    """The config the CONTROLLER uses (the physics keeps the real drone): one knob changed, plus the level's setup."""
    if level.knob == "mass_kg":
        return cfg.with_changes(mass_kg=float(value), gains={"alt_ki": 0.0})
    return cfg.with_changes(gains={level.knob: float(value)})


def judge(level: FixLevel, log: np.ndarray, took_off: bool) -> dict:
    """Did the test flight pass? log rows = [t after the target was given, x, y, z, roll_deg, pitch_deg] (truth).
    Returns {passed, headline, detail, way: 'up' | 'down' | None} in plain words."""
    if not took_off or len(log) < 10:
        return {"passed": False, "way": "up", "headline": "It couldn't even lift off!",
                "detail": "It thinks it's so light that it pushes far too gently to climb. Try a bigger number."}
    t, x, y, z = log[:, 0], log[:, 1], log[:, 2], log[:, 3]
    late = t > t[-1] - 3.0
    tx, ty = level.target
    shake = float(np.std(log[late, 4]) + np.std(log[late, 5]))
    if level.check == "shake":
        over = max(0.0, float(x.max()) - tx)
        if shake > SHAKE_OK_DEG:
            hz = rock_hz(log[late, 0], log[late, 5])
            if hz >= FAST_ROCK_HZ:
                return {"passed": False, "way": "down",
                        "headline": f"Still shaking: it rocked about ±{2 * shake:.0f}°, {hz:.0f} times a second.",
                        "detail": "It straightens up so hard that it overshoots the level position, then over-corrects "
                                  "back again. Try a smaller number."}
            return {"passed": False, "way": "up",
                    "headline": f"Swaying slowly: about ±{2 * shake:.0f}°, once every {1 / max(hz, 0.1):.1f} s.",
                    "detail": "Now it straightens up so gently that it's always late, so it swings past level like a "
                              "pendulum. Try a bigger number."}
        if over > OVERSHOOT_OK_M:
            return {"passed": False, "way": "up", "headline": f"Swaying: it went {over:.2f} m past the target.",
                    "detail": "Now it straightens up too slowly: by the time it's level it has already flown too "
                              "far. Try a bit bigger."}
        return {"passed": True, "way": None, "headline": "Steady as a rock!",
                "detail": f"No shaking (±{2 * shake:.1f}°) and only {over:.2f} m past the target. Real autopilots "
                          "get tuned exactly like this: raise it until it shakes, then back off."}
    if level.check == "arrive":
        reach = next((float(ti) for ti, xi in zip(t, x) if abs(xi - tx) < 0.3), None)
        over = max(0.0, float(x.max()) - tx)
        if over > OVERSHOOT_OK_M:
            return {"passed": False, "way": "down", "headline": f"Too eager: it flew {over:.2f} m past the target.",
                    "detail": "It rushes so fast that it can't stop in time, then has to come back. Try a smaller "
                              "number."}
        if reach is None or reach > ARRIVE_OK_S:
            when = "never got there" if reach is None else f"took {reach:.1f} s to get there"
            return {"passed": False, "way": "up", "headline": f"Too slow: it {when} (goal: {ARRIVE_OK_S:g} s).",
                    "detail": "Being 5 m away only makes it fly gently. Try a bigger number: it will hurry more "
                              "when it's far away."}
        return {"passed": True, "way": None, "headline": f"Quick and neat: there in {reach:.1f} s, {over:.2f} m past.",
                "detail": "Fast enough to get there, gentle enough to stop. That balance is what 'tuning' means."}
    if level.check == "drift":
        off = float(np.hypot(x[late] - tx, y[late] - ty).mean())
        if shake > DRIFT_SHAKE_OK_DEG:
            return {"passed": False, "way": "down", "headline": f"Wobbling (±{2 * shake:.1f}°): it remembers too hard.",
                    "detail": "Its memory of the error keeps growing and pushes too far. Try a smaller number."}
        if off > DRIFT_OK_M:
            return {"passed": False, "way": "up", "headline": f"Blown {off:.2f} m off the spot, and it stayed there.",
                    "detail": "To lean into the wind it needs to be pushed away first, so it never quite gets back. "
                              "With a memory it adds up the error over time and leans a bit more. Try a bigger number."}
        return {"passed": True, "way": None, "headline": f"It holds its spot in the wind: {100 * off:.0f} cm off.",
                "detail": "That's the 'I' in PID: the error, added up over time. Wind, a heavy parcel, a weak motor: "
                          "the I-term learns how much extra push it needs."}
    err = float(np.mean(z[late]) - TEST_ALT_M)
    if abs(err) > HEIGHT_OK_M:
        low = err < 0
        return {"passed": False, "way": "up" if low else "down",
                "headline": f"It hovers {abs(err):.2f} m too {'low' if low else 'high'}.",
                "detail": ("It thinks it's lighter than it is, so it pushes too gently. Try a heavier guess."
                           if low else "It thinks it's heavier than it is, so it pushes too hard. Try a lighter guess.")}
    return {"passed": True, "way": None, "headline": f"Right on 2 m ({100 * err:+.0f} cm).",
            "detail": "It needs to know its weight to know how hard to push. Real autopilots learn it: ArduPilot's "
                      "'hover throttle' is exactly this guess."}


class RepairGame:
    """One level: the slider, the test flights, the stars."""

    def __init__(self, level_id: str):
        if level_id not in BY_ID:
            raise ValueError(f"Unknown fix-it level '{level_id}'. Choose one of: {', '.join(BY_ID)}.")
        self.level = BY_ID[level_id]
        self.value = self.level.broken
        self.tries = 0  # test flights with the slider moved
        self.phase = "idle"  # idle | takeoff | move | landing
        self.t0 = 0.0
        self.log: list[list[float]] = []
        self.result: dict | None = None
        self.fixed = False
        self.stars = 0
        self.best = load_best().get(self.level.id, 0)

    def set_value(self, v) -> str:
        lv = self.level
        try:
            v = float(v)
        except (TypeError, ValueError):
            raise ValueError("The slider needs a number.") from None
        if not math.isfinite(v):
            raise ValueError("The slider needs a number.")
        self.value = round(min(lv.hi, max(lv.lo, v)) / lv.step) * lv.step
        self.value = round(self.value, 3)
        return f"{lv.label}: {self.value:g}{(' ' + lv.unit) if lv.unit else ''}."

    def start_test(self, t_s: float) -> None:
        self.phase, self.t0, self.log, self.result = "takeoff", t_s, [], None

    def record(self, t_s: float, s) -> None:
        roll, pitch, _ = s.euler_rad()
        self.log.append([t_s - self.t0, *(float(v) for v in s.pos_m), math.degrees(roll), math.degrees(pitch)])

    def finish(self, took_off: bool) -> dict:
        moved = abs(self.value - self.level.broken) > 1e-9
        if moved:
            self.tries += 1
        r = judge(self.level, np.array(self.log) if self.log else np.zeros((0, 6)), took_off)
        if r["passed"] and moved and not self.fixed:
            self.fixed = True
            self.stars = 3 if self.tries == 1 else 2 if self.tries <= 3 else 1
            if _save_best(self.level.id, self.stars):
                self.best = self.stars
        elif r["passed"] and not moved:
            r["headline"] += " (You haven't changed anything yet: is it really broken?)"
        r["tries"] = self.tries
        r["stars"] = self.stars
        r["graph"] = self.graph()
        self.result = r
        self.phase = "landing"
        return r

    def graph(self) -> dict:
        """The chart for the result card: the one signal this level is about, at 10 Hz, against its target."""
        lv = self.level
        if not self.log:
            return {"label": "", "unit": "", "t": [], "v": [], "goal": 0.0}
        a = np.array(self.log)[::5]  # 50 Hz -> 10 Hz
        col, label, unit, goal = {
            "tilt": (5, "Tilt forward/back", "°", 0.0),
            "x": (1, "Distance flown", "m", lv.target[0]),
            "y": (2, "Pushed sideways by the wind", "m", lv.target[1]),
            "z": (3, "Height", "m", TEST_ALT_M),
        }[lv.graph]
        return {"label": label, "unit": unit, "t": [round(float(v), 2) for v in a[:, 0]],
                "v": [round(float(v), 3) for v in a[:, col]], "goal": goal}

    def snapshot(self) -> dict:
        lv = self.level
        return {"level": lv.id, "icon": lv.icon, "title": lv.title, "story": lv.story, "label": lv.label,
                "unit": lv.unit, "lo": lv.lo, "hi": lv.hi, "step": lv.step, "broken": lv.broken, "value": self.value,
                "phase": self.phase, "tries": self.tries, "fixed": self.fixed, "stars": self.stars, "best": self.best,
                "result": self.result, "target": list(lv.target), "wind_m_s": lv.wind_m_s}
