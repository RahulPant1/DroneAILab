"""🧩 Code the drone: build a program from blocks (take off, forward 3, turn left, repeat 4 ...), press ▶ Run, and
the drone flies it through a ring course onto the landing pad.

Each level is a rings race (race.TRACKS, "code": True) flown by the program, so the race's own ring and pad rules
judge it (a program lap never counts as a race best time). Stars: finishing = ⭐, a program no longer than `par`
blocks = ⭐⭐, no longer than `best` = ⭐⭐⭐ (on the loop levels only a 🔁 Repeat gets that short).

The runner moves an imaginary "cursor" (x, y, height, heading) block by block, so 'forward 3' always means exactly
3 m along the heading the PROGRAM says, not wherever the wind pushed the drone; the drone flies to the cursor and
the next block starts when it has arrived (within 0.2 m and nearly still). That's how real autopilot missions work.
Best stars per level in data/code_best.json (gitignored; tests monkeypatch BEST_FILE).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from backend.games.saves import SAVE_DIR

BEST_FILE = SAVE_DIR / "code_best.json"
TAKEOFF_ALT_M = 2.0
ARRIVE_M = 0.2
STILL_M_S = 0.35
TURN_OK_RAD = math.radians(4.0)
STEP_TIMEOUT_S = 25.0
MAX_BLOCKS = 40
MAX_STEPS = 200  # after unrolling the repeats

MOVES = {"forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0), "up": (0, 0, 1), "down": (0, 0, -1)}
BLOCKS = {  # kind -> (what the number means, lowest, highest, default)
    "takeoff": None, "land": None,
    **{k: ("m", 1, 20, 3) for k in MOVES},
    "turn_left": ("°", 15, 180, 90), "turn_right": ("°", 15, 180, 90),
    "wait": ("s", 1, 10, 2),
    "repeat": ("times", 2, 10, 4),
}


@dataclass(frozen=True)
class CodeLevel:
    id: str
    track: str  # race.TRACKS id (rings + pad)
    icon: str
    title: str
    goal: str
    hint: str
    par: int  # ⭐⭐ at or under this many blocks
    best: int  # ⭐⭐⭐


LEVELS: tuple[CodeLevel, ...] = (
    CodeLevel("straight", "code_straight", "➡", "Straight on", "Two rings straight ahead, then the pad.",
              "Every program starts with 🛫 Take off and ends with 🛬 Land. The pad is 9 m ahead.", 4, 3),
    CodeLevel("corner", "code_corner", "↪", "Round the corner", "Through the ring, turn left, through the next one.",
              "⟲ Turn left 90° makes 'forward' point a new way. Count the metres on the ground grid.", 6, 5),
    CodeLevel("over", "code_over", "⛰", "Up and over", "The middle ring is high up.",
              "The drone moves one way at a time: forward, then up, then forward again.", 8, 7),
    CodeLevel("square", "code_square", "🔲", "Square dance", "Four rings round a square, back to the pad.",
              "Four sides, all the same: forward 4, turn left. Can a 🔁 Repeat do it with fewer blocks?", 10, 5),
    CodeLevel("stairs", "code_stairs", "📶", "Up the stairs", "Three rings, each one higher.",
              "Forward 3, up 1 ... and again ... and again. That sounds like a 🔁 Repeat!", 8, 5),
)
BY_ID = {lv.id: lv for lv in LEVELS}


class ProgramError(ValueError):
    """A program we won't run: what's wrong, for the kid."""


def check_program(program) -> list[dict]:
    """Validate the blocks from the browser: [{kind, n?, body?}], repeats nest. Returns a clean copy."""
    count = 0

    def clean(blocks, depth: int) -> list[dict]:
        nonlocal count
        if not isinstance(blocks, list):
            raise ProgramError("A program is a list of blocks.")
        out = []
        for b in blocks:
            if not isinstance(b, dict) or b.get("kind") not in BLOCKS:
                raise ProgramError(f"Unknown block: {b!r:.40}.")
            count += 1
            if count > MAX_BLOCKS:
                raise ProgramError(f"That's more than {MAX_BLOCKS} blocks: try a 🔁 Repeat.")
            kind, spec = b["kind"], BLOCKS[b["kind"]]
            c: dict = {"kind": kind}
            if spec is not None:
                _, lo, hi, default = spec
                try:
                    n = float(b.get("n", default))
                except (TypeError, ValueError):
                    raise ProgramError(f"'{kind}' needs a number.") from None
                if not (lo <= n <= hi):
                    raise ProgramError(f"'{kind.replace('_', ' ')} {n:g}': use {lo} to {hi}.")
                c["n"] = n
            if kind == "repeat":
                if depth >= 2:
                    raise ProgramError("A repeat inside a repeat inside a repeat is too deep.")
                c["body"] = clean(b.get("body", []), depth + 1)
                if not c["body"]:
                    raise ProgramError("A 🔁 Repeat needs blocks inside it.")
            out.append(c)
        return out

    cleaned = clean(program, 0)
    if not cleaned:
        raise ProgramError("The program is empty: add some blocks.")
    if len(unroll(cleaned)) > MAX_STEPS:
        raise ProgramError(f"That program has more than {MAX_STEPS} steps once the repeats are unrolled.")
    return cleaned


def count_blocks(program: list[dict]) -> int:
    return sum(1 + (count_blocks(b["body"]) if b["kind"] == "repeat" else 0) for b in program)


def uses_repeat(program: list[dict]) -> bool:
    return any(b["kind"] == "repeat" for b in program)


def unroll(program: list[dict], path: tuple = ()) -> list[tuple[tuple, str, float]]:
    """The steps in the order they run: (path to the block for highlighting, kind, number)."""
    steps = []
    for i, b in enumerate(program):
        p = path + (i,)
        if b["kind"] == "repeat":
            for _ in range(int(b["n"])):
                steps += unroll(b["body"], p)
        else:
            steps.append((p, b["kind"], float(b.get("n", 0.0))))
    return steps


def stars_for(level: CodeLevel, finished: bool, blocks: int) -> int:
    return 0 if not finished else 1 + (blocks <= level.par) + (blocks <= level.best)


def load_best(path: Path | None = None) -> dict[str, int]:
    try:
        d = json.loads((path or BEST_FILE).read_text())
        return {k: int(v) for k, v in d.items() if k in BY_ID}
    except (OSError, ValueError, AttributeError, TypeError):
        return {}


def save_best(level_id: str, stars: int) -> bool:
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


class CodeRun:
    """Runs one program on the live drone: one step at a time, each waiting until the drone has done it."""

    def __init__(self, program: list[dict], start_xy: tuple[float, float], start_yaw: float):
        self.program = program
        self.steps = unroll(program)
        self.i = -1  # the step running now
        self.cursor = [float(start_xy[0]), float(start_xy[1]), 0.0, float(start_yaw)]  # x, y, height, heading
        self.step_t0 = 0.0
        self.status = "running"  # running | done | error | stopped
        self.message = ""
        self.flying = False

    @property
    def path(self) -> list[int] | None:
        return list(self.steps[self.i][0]) if 0 <= self.i < len(self.steps) else None

    def _fail(self, msg: str) -> str:
        self.status, self.message = "error", msg
        return msg

    def update(self, t_s: float, pilot, est, truth) -> str | None:
        """Call at 50 Hz. Drives the pilot; returns a message when something happens (else None)."""
        if self.status != "running":
            return None
        if self.i < 0 or self._step_done(t_s, est, truth):
            self.i += 1
            if self.i >= len(self.steps):
                self.status = "done"
                self.message = "✅ Program finished."
                return self.message
            return self._begin(t_s, pilot, est)
        if t_s - self.step_t0 > STEP_TIMEOUT_S:
            return self._fail(f"⚠ Step {self.i + 1} is taking too long: the drone can't get there.")
        return None

    def _begin(self, t_s: float, pilot, est) -> str | None:
        _, kind, n = self.steps[self.i]
        self.step_t0 = t_s
        c = self.cursor
        if kind == "takeoff":
            if pilot.mode in ("takeoff", "hover"):
                return None  # already up: nothing to do
            c[2] = TAKEOFF_ALT_M
            pilot.takeoff(est, TAKEOFF_ALT_M)
            self.flying = True
            return None
        if kind == "land":
            if pilot.mode not in ("takeoff", "hover"):
                return self._fail("⚠ 🛬 Land: it isn't flying.")
            pilot.land(est)
            return None
        if kind == "wait":
            return None
        if pilot.mode not in ("takeoff", "hover"):
            return self._fail(f"⚠ Step {self.i + 1} ({kind.replace('_', ' ')}): take off first!")
        if kind in ("turn_left", "turn_right"):
            c[3] = math.remainder(c[3] + math.radians(n) * (1 if kind == "turn_left" else -1), 2 * math.pi)
        else:
            fwd, left, up = MOVES[kind]
            h = c[3]
            c[0] += n * (fwd * math.cos(h) - left * math.sin(h))
            c[1] += n * (fwd * math.sin(h) + left * math.cos(h))
            c[2] = c[2] + n * up
            if c[2] < 0.5:
                return self._fail(f"⚠ Step {self.i + 1}: that would fly into the ground!")
        pilot.set_target(c[0], c[1], c[2], c[3])
        return None

    def _step_done(self, t_s: float, est, truth) -> bool:
        _, kind, n = self.steps[self.i]
        speed = float(math.hypot(*est.vel_m_s))
        if kind == "wait":
            return t_s - self.step_t0 >= n
        if kind == "land":
            return truth.on_ground and t_s - self.step_t0 > 1.0
        if kind == "takeoff":
            return abs(float(est.pos_m[2]) - TAKEOFF_ALT_M) < 0.15 and speed < STILL_M_S
        if kind in ("turn_left", "turn_right"):
            yaw = est.euler_rad()[2]
            return abs(math.remainder(yaw - self.cursor[3], 2 * math.pi)) < TURN_OK_RAD and abs(float(est.rate_rad_s[2])) < 0.2
        c = self.cursor
        d = math.dist((float(est.pos_m[0]), float(est.pos_m[1]), float(est.pos_m[2])), (c[0], c[1], c[2]))
        return d < ARRIVE_M and speed < STILL_M_S


class CodeGame:
    """One level: its program runs, and the stars."""

    def __init__(self, level_id: str):
        if level_id not in BY_ID:
            raise ValueError(f"Unknown code level '{level_id}'. Choose one of: {', '.join(BY_ID)}.")
        self.level = BY_ID[level_id]
        self.run: CodeRun | None = None
        self.blocks = 0
        self.repeat = False
        self.result: dict | None = None
        self.best = load_best().get(self.level.id, 0)

    def start(self, program, start_xy, start_yaw) -> str:
        prog = check_program(program)
        self.run = CodeRun(prog, start_xy, start_yaw)
        self.blocks, self.repeat, self.result = count_blocks(prog), uses_repeat(prog), None
        return f"▶ Running your program ({self.blocks} blocks)."

    def finish(self, finished_course: bool, missed_ring: int | None) -> dict:
        lv = self.level
        stars = stars_for(lv, finished_course, self.blocks)
        new = save_best(lv.id, stars) if stars else False
        if new:
            self.best = stars
        self.result = {"finished": finished_course, "stars": stars, "blocks": self.blocks, "par": lv.par,
                       "best_blocks": lv.best, "repeat": self.repeat, "missed_ring": missed_ring, "new_best": new}
        return self.result

    def snapshot(self) -> dict:
        lv, r = self.level, self.run
        return {"level": lv.id, "icon": lv.icon, "title": lv.title, "goal": lv.goal, "hint": lv.hint, "par": lv.par,
                "best_blocks": lv.best, "best": self.best,
                "status": r.status if r else "idle", "step": r.path if r else None,
                "message": r.message if r else "", "result": self.result}
