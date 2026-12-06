"""🗺 The Adventure Trail: one long journey across the open world, in chapters. Each chapter teaches ONE navigation
skill, and the help is taken away bit by bit (the glowing ribbon, then the map, then the landmark labels).

Part 1 (chapters 1-5, about 1.4 km): Home -> the Gate Road -> the Water Tower -> compass legs -> the Windmill ->
clues -> the Castle -> the Windy Valley -> round a village -> Camp, beside the Radio Mast.
Part 2 (chapters 6-8, about 0.5 km): up the Radio Mast (the height limit, and what climbing costs) -> through a fog
bank with no GPS (the camera navigates) -> a night flight round the Lighthouse and a landing on its island.

What a chapter is made of (STEPS, done in order):
  - gate:    a big upright hoop; fly through it the way its arrow points (judged like the race's rings).
  - balloon: fly into it to pop it (within POP_M, in 3D). A HIDDEN balloon only shows up within its reveal_m,
             so you have to get close by heading and distance (a compass leg) or by following clues.
  - reach:   get within radius_m of a place (horizontally, any height): "find the castle's gate".
  - road:    get over a road inside a box: "fly west until you're over a road that runs north-south".
  - shore:   get over the beach or the water inside a box: "keep going south until you reach the lake".
  - land:    touch down on a pad (within radius_m).
Every step done is a CHECKPOINT: crash, and you start again on the ground beside the last one, not at home.

The rules are judged on the TRUE state (where the drone really is), like the race and the coins. "Fly me there"
is locked on the trail: 🆘 Help flies you to the next step, but costs that chapter's third star.

Stars per chapter: ⭐ finished, ⭐ clean (no crash, no rule broken), ⭐ on your own and in time (no help, time <= par).
Progress (chapters unlocked, best stars and times) is kept in data/trail_progress.json.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from backend.autonomy import openworld as W
from backend.sim.pilot import MAX_FLY_ALT_M
from backend.games.saves import SAVE_DIR

PROGRESS_FILE = SAVE_DIR / "trail_progress.json"
GATE_RADIUS_M = 2.5  # big hoops: the race's are 0.9 m
POP_M = 2.5  # fly this close (centre to centre, 3D) to a balloon to pop it
REVEAL_M = 40.0  # a hidden balloon shows up this close (horizontally)
ROAD_REACHED_M = 6.0  # "over the road" = within this of its centre line
RESPAWN_AFTER_S = 2.5  # after a crash: this long to watch it fall, then back to the checkpoint
EVENTS_KEPT = 8
HEADWIND = "headwind"


def compass_to_enu_deg(compass_deg: float) -> float:
    """Compass (clockwise from north) -> the sim's angle (counter-clockwise from east)."""
    return (90.0 - compass_deg) % 360.0


def enu_to_compass_deg(enu_deg: float) -> float:
    return (90.0 - enu_deg) % 360.0


def compass_word(deg: float) -> str:
    return ["north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"][int(round(deg / 45)) % 8]


@dataclass(frozen=True)
class Step:
    """One thing to do. Positions in metres (ENU: x east, y north, z up), from home."""

    kind: str  # gate | balloon | reach | road | shore | land
    label: str  # short name: "Gate 3", "Balloon", "the Castle gate"
    say: str  # the instruction, in words a kid can read (and the drone can say out loud)
    x_m: float
    y_m: float
    z_m: float = 0.0
    heading_deg: float = 0.0  # gate: the way to fly through (sim angle: 0 = east, 90 = north)
    radius_m: float = GATE_RADIUS_M  # gate: hoop radius; reach / land: how close counts
    hidden: bool = False  # balloon / reach: not shown (or labelled) until within reveal_m
    reveal_m: float = REVEAL_M
    leg: tuple[float, float] | None = None  # (compass bearing °, metres) from the previous step: a compass leg
    box: tuple[float, float, float, float] | None = None  # road: x0, x1, y0, y1 where the road counts
    measure: str | None = None  # "headwind": measure ground speed and lean while flying to this one
    help_xy: tuple[float, float] | None = None  # where 🆘 Help flies you (default: just before the step)

    @property
    def xyz(self) -> np.ndarray:
        return np.array([self.x_m, self.y_m, self.z_m])

    @property
    def normal(self) -> np.ndarray:
        h = math.radians(self.heading_deg)
        return np.array([math.cos(h), math.sin(h), 0.0])

    def gate_hit(self, p0: np.ndarray, p1: np.ndarray) -> float | None:
        """Gate: did p0 -> p1 go through the hoop the right way? Returns how far from the centre it went through."""
        n, c = self.normal, self.xyz
        d0, d1 = float((p0 - c) @ n), float((p1 - c) @ n)
        if not (d0 < 0.0 <= d1) or d1 - d0 < 1e-9:
            return None
        hit = p0 + (p1 - p0) * (-d0 / (d1 - d0))
        miss = float(np.linalg.norm(hit - c))
        return miss if miss <= self.radius_m else None

    def help_point(self) -> tuple[float, float]:
        if self.help_xy is not None:
            return self.help_xy
        if self.kind == "gate":
            back = self.xyz - 8.0 * self.normal
            return float(back[0]), float(back[1])
        return self.x_m, self.y_m

    def to_dict(self, revealed: bool = True) -> dict:
        show = revealed or not self.hidden
        return {"kind": self.kind, "label": self.label, "hidden": self.hidden,
                "x_m": round(self.x_m, 2) if show else None, "y_m": round(self.y_m, 2) if show else None,
                "z_m": round(self.z_m, 2) if show else None, "heading_deg": round(self.heading_deg, 1),
                "radius_m": self.radius_m}


@dataclass(frozen=True)
class Chapter:
    id: str
    icon: str
    title: str
    skill: str  # the ONE thing this chapter teaches
    story: str  # the intro card
    tip: str  # how to do it
    start: tuple[float, float, float]  # where it starts on the ground: x, y, compass heading
    steps: tuple[Step, ...]
    hide: tuple[str, ...] = ()  # "minimap" | "beacons" (landmark labels + their marks on the compass tape)
    ribbon: bool = False  # a glowing line through the steps (the training wheels: chapter 1 only)
    wind: tuple[float, float, float] | None = None  # m/s, compass direction it blows FROM, gusts m/s
    zones: bool = False  # village centres are no-fly zones
    lesson: str = "gates"  # which debrief: gates | compass | clues | wind | zones | height | fog | night
    # what the live sim switches on for this chapter (and off again after it):
    #   battery=(cells, mAh) | sensors="ekf" + flow="flow" + gps=False | weather={light, fog_m, led} | precland=True
    setup: tuple[tuple[str, object], ...] = ()

    def needs_ground_start(self) -> bool:
        """Switching the sensors on resets the position estimate: that chapter starts on the ground."""
        return any(k == "sensors" for k, _ in self.setup)

    def route_m(self) -> float:
        pts = [np.array(self.start[:2])] + [np.array([s.x_m, s.y_m]) for s in self.steps]
        return float(sum(np.hypot(*(b - a)) for a, b in zip(pts, pts[1:])))

    def climb_m(self) -> float:
        """Metres up and down along the route (from the ground, step to step)."""
        zs = [0.0] + [s.z_m for s in self.steps]
        return float(sum(abs(b - a) for a, b in zip(zs, zs[1:])))

    def par_s(self) -> float:
        """A generous target time: the route at 2.5 m/s, the climbs and descents at the keys' 0.8 m/s, plus 40 s to
        look around."""
        return round(40.0 + self.route_m() / 2.5 + max(0.0, self.climb_m() - 12.0) / 0.8)


# ---- the route ----

def _road_ew_y(x: float, j: int) -> float:
    """Centre line of east-west road j at x (openworld.road_distance's formula)."""
    return W.ROAD_OFFSET_M[1] + j * W.ROAD_SPACING_M + W.ROAD_WOBBLE_M * math.sin(x / 97.0 + j * 1.7 + 0.9)


def _road_ns_x(y: float, i: int) -> float:
    return W.ROAD_OFFSET_M[0] + i * W.ROAD_SPACING_M + W.ROAD_WOBBLE_M * math.sin(y / 97.0 + i * 1.7)


def _gate_on_ew_road(x: float, z: float, label: str, say: str) -> Step:
    """A gate over east-west road 0, facing along the road (eastward)."""
    y = _road_ew_y(x, 0)
    dy = _road_ew_y(x + 1.0, 0) - _road_ew_y(x - 1.0, 0)
    return Step("gate", label, say, x, y, z, math.degrees(math.atan2(dy, 2.0)))


def _leg_end(x: float, y: float, bearing_deg: float, dist_m: float) -> tuple[float, float]:
    b = math.radians(bearing_deg)
    return x + dist_m * math.sin(b), y + dist_m * math.cos(b)


_C2_START = (272.0, -22.0)
_C2_A = _leg_end(*_C2_START, 350.0, 150.0)
_C2_B = _leg_end(*_C2_A, 270.0, 110.0)
_C3_BALLOON = (_road_ns_x(340.0, 0), 340.0)
_C4_X = -62.0

CHAPTERS: tuple[Chapter, ...] = (
    Chapter(
        "gate_road", "🚪", "The Gate Road", "Steering: height, direction and lining up",
        "Your adventure starts at home. A road of glowing gates leads east to the Water Tower. Fly through every "
        "gate, the way its arrow points.",
        "Take off, climb with R, and hold W. Turn with Q and E so the next gate is straight ahead. Too high? F. "
        "The glowing ribbon shows the way (only in this chapter!).",
        (0.0, 0.0, 180.0),
        (
            Step("gate", "Gate 1", "Fly south through Gate 1, toward the road.", 0.0, -32.0, 3.0, 270.0),
            *[_gate_on_ew_road(x, z, f"Gate {k + 2}", f"Follow the road east: Gate {k + 2}.")
              for k, (x, z) in enumerate([(28.0, 4.0), (62.0, 5.0), (96.0, 6.0), (130.0, 5.0), (164.0, 4.0),
                                         (198.0, 6.0), (232.0, 5.0)])],
            Step("balloon", "the Water Tower balloon", "Last one: pop the balloon by the Water Tower!",
                 *_C2_START, 6.0),
        ),
        ribbon=True, lesson="gates",
    ),
    Chapter(
        "compass_legs", "🧭", "Compass Legs", "Heading, bearing and distance",
        "No map now, and the balloons are hidden! A note from the Water Tower says: fly 350° for 150 m, then 270° "
        "for 110 m, then 000° for 90 m. Where does it lead?",
        "Turn until the compass (top of the screen) shows the bearing under the yellow mark. Then fly straight and "
        "watch the metres count up. Pick a far-away tree on that bearing and fly at it: that keeps you straight. "
        "Houses on the way: fly at 10 m or more.",
        (_C2_START[0], _C2_START[1] - 6.0, 350.0),
        (
            Step("balloon", "Hidden balloon 1", "Leg 1: fly 350° (nearly north) for 150 m. A balloon is hiding there.",
                 *_C2_A, 7.0, hidden=True, leg=(350.0, 150.0)),
            Step("balloon", "Hidden balloon 2", "Leg 2: fly 270° (west) for 110 m. Along the lake's shore.",
                 *_C2_B, 9.0, hidden=True, leg=(270.0, 110.0)),
            Step("reach", "the Windmill", "Leg 3: fly 000° (north) for 90 m. What's there?", 130.0, 215.0, 0.0,
                 radius_m=15.0, leg=(0.0, 90.0)),
        ),
        hide=("minimap",), lesson="compass",
    ),
    Chapter(
        "clues", "🔎", "Follow the Clues", "Reading the land: roads, woods and big buildings",
        "The map AND the labels are gone. Real pilots navigate by what they see: roads, woods, lakes, buildings. "
        "Follow the clues to the Castle.",
        "Look around first (drag the view or turn with Q/E). Roads are long grey lines; woods are dark green. "
        "The compass still tells you which way is north.",
        (122.0, 206.0, 270.0),
        (
            Step("road", "the road", "Clue 1: fly WEST from the Windmill until you are over a road that runs "
                 "north to south.", 55.0, 240.0, 0.0, radius_m=ROAD_REACHED_M, hidden=True, reveal_m=0.0,
                 box=(0.0, 110.0, 200.0, 330.0), help_xy=(_road_ns_x(240.0, 0), 240.0)),
            Step("balloon", "the road balloon", "Clue 2: follow that road NORTH, past a round wood on your left. "
                 "A balloon floats over the road just after the wood.", *_C3_BALLOON, 10.0, hidden=True),
            Step("reach", "the Castle gate", "Clue 3: a castle hides to the north-west (compass about 300°). Find "
                 "it and stop at the gate in the middle of its south wall.", -70.0, 376.0, 0.0, radius_m=10.0,
                 hidden=True, reveal_m=0.0),
        ),
        hide=("minimap", "beacons"), lesson="clues",
    ),
    Chapter(
        "windy_valley", "🌬", "The Windy Valley", "Wind: drift, leaning and headwinds",
        "A strong west wind blows down the valley, with gusts. First the gates go south (the wind pushes you "
        "sideways), then west, straight into the wind.",
        "Gusts push you off the line: steer back with A and D before each gate. Watch the 🌬 meter: your drone "
        "leans into the wind by itself. Into a strong headwind it can only lean 25°, so it slows down. Too hard? "
        "🐢 slow mode holds the line by itself.",
        (-70.0, 368.0, 180.0),
        (
            *[Step("gate", f"Gate {k + 1}", f"Gate {k + 1}: fly south. The wind blows from your right.", _C4_X, y, z,
                   270.0) for k, (y, z) in enumerate([(345.0, 5.0), (315.0, 6.0), (285.0, 5.0), (255.0, 6.0)])],
            *[Step("gate", f"Gate {k + 5}", f"Gate {k + 5}: turn WEST, into the wind. Watch your speed.", x, 225.0, 6.0,
                   180.0, measure=HEADWIND) for k, x in enumerate([-95.0, -130.0, -165.0])],
        ),
        wind=(7.0, 270.0, 2.5), lesson="wind",
    ),
    Chapter(
        "village_detour", "⛔", "Village Detour", "No-fly zones: planning round them",
        "Camp is on the other side of Upton Green. Village centres are no-fly zones (the red circles): drones keep "
        "away from where people are. Find a way round, post the letter, and land at Camp.",
        "Don't fly straight! Go round the red circle, north or south. Over the houses along the roads, stay high. "
        "To land: hover over the pad and press L.",
        (-168.0, 220.0, 270.0),
        (
            Step("balloon", "the post box balloon", "Fly round Upton Green to the post box balloon on its west side.",
                 -262.0, 196.0, 8.0),
            Step("land", "Camp", "Now land on the Camp pad, south-west of the post box. The Radio Mast is close: "
                 "don't hit it!", -300.0, 120.0, 0.0, radius_m=3.0),
        ),
        zones=True, lesson="zones",
    ),
    Chapter(
        "tall_mast", "📡", "The Tall Mast", "Height: the height limit, and what climbing costs",
        "Part 2 begins! The Radio Mast is 60 m tall. Climb beside it to a balloon at 40 m, then get to the balloon on "
        "its far side. Your drone now has a battery: watch what climbing costs.",
        "Hold R to climb (0.8 m/s: it takes a while!), or say \"go to 40 metres\". Your drone can't go above 50 m "
        "(real drones: 120 m by law), so for the mast it's round, not over. Keep 5 m from the mast: it's thin and "
        "hard to see.",
        (-298.0, 122.0, 60.0),
        (
            Step("balloon", "the mast balloon", "Climb to the balloon at 40 m, just east of the mast.", -244.0, 150.0, 40.0),
            Step("balloon", "the far-side balloon", "Now the balloon on the mast's west side, at 30 m. Over the top? "
                 "Or round?", -258.0, 150.0, 30.0, help_xy=(-258.0, 158.0)),
            Step("land", "the Fog-edge camp", "Come down and land at the camp south of the mast, where the fog "
                 "starts.", -250.0, 55.0, 0.0, radius_m=3.0),
        ),
        lesson="height", setup=(("battery", (3, 3000.0)),),
    ),
    Chapter(
        "fog_bank", "🌫", "The Fog Bank", "No GPS: flying on the drone's own guess",
        "Thick fog, and the GPS signal is blocked here (real drones lose GPS near jammers, big buildings and under "
        "bridges). Your drone navigates with its down-camera (optical flow). The see-through ghost is where it THINKS "
        "it is.",
        "Fly 180° (south) for 120 m to a hidden balloon, then on to the lake and land on the beach. Fly above 12 m: "
        "there are houses and trees in the fog. The distances on the left come from the drone's guess, so they can "
        "be a little wrong.",
        (-250.0, 55.0, 180.0),
        (
            Step("balloon", "the fog balloon", "Fly 180° (south) for 120 m. A balloon hides in the fog.", -250.0, -65.0,
                 12.0, hidden=True, reveal_m=25.0, leg=(180.0, 120.0)),
            Step("shore", "the lake", "Keep going south until you're over the lake's beach.", -250.0, -121.0, 0.0,
                 hidden=True, reveal_m=0.0, box=(-300.0, -200.0, -140.0, -100.0), help_xy=(-250.0, -121.0)),
            Step("land", "the Beach camp", "Land on the Beach camp pad, on the sand.", -250.0, -121.0, 0.0,
                 radius_m=3.0),
        ),
        lesson="fog", setup=(("sensors", "ekf"), ("flow", "flow"), ("gps", False), ("weather", {"fog_m": 40.0})),
    ),
    Chapter(
        "night_landing", "🌙", "The Night Landing", "Night flying, and landing on a small pad",
        "The last chapter! Night has fallen over the Big Lake. Fly a lap of honour round the Lighthouse, through four "
        "gates, and land on the little pad on its island. That's the end of the trail!",
        "Follow the lighthouse beam. Switch on the 💡 drone light. To land: hover low over the pad and press L, or let "
        "🎯 Precision landing use the camera (it sees better with the light on).",
        (-250.0, -121.0, 120.0),
        (
            Step("gate", "Gate 1 (north)", "Gate 1 is north of the Lighthouse: fly through it going west.", -210.0, -168.0,
                 5.0, 180.0),
            Step("gate", "Gate 2 (west)", "Round to Gate 2, west of the Lighthouse: go south.", -232.0, -190.0, 5.0, 270.0),
            Step("gate", "Gate 3 (south)", "Gate 3, south: go east.", -210.0, -212.0, 5.0, 0.0),
            Step("gate", "Gate 4 (east)", "Gate 4, east: go north.", -188.0, -190.0, 5.0, 90.0),
            Step("land", "Lighthouse Island", "Land on the island pad, within 1.2 m of the middle.", -205.0, -184.0, 0.0,
                 radius_m=1.2),
        ),
        lesson="night", setup=(("weather", {"light": "night", "led": False}), ("precland", True)),
    ),
)
CHAPTER_IDS = [c.id for c in CHAPTERS]


# ---- where to put a drone down: a clear spot on dry ground ----

def _clear(x: float, y: float) -> bool:
    if any(b.distance_2d(x, y) < 3.5 for b, _ in W.boxes_near(x, y, 4.5)):
        return False
    return int(W.surface_at(np.array([x]), np.array([y]))[0]) != W.WATER


def clear_spot(x: float, y: float, toward_deg: float | None = None) -> tuple[float, float]:
    """The nearest clear spot to (x, y), searching rings outward (first behind the spot, if a direction is given)."""
    if _clear(x, y):
        return x, y
    base = math.radians(toward_deg) + math.pi if toward_deg is not None else 0.0
    for r in (3.0, 6.0, 10.0, 15.0, 22.0, 30.0):
        for k in range(16):
            a = base + (k // 2 + 1) * (math.pi / 8) * (1 if k % 2 else -1) if k else base
            px, py = x + r * math.cos(a), y + r * math.sin(a)
            if _clear(px, py):
                return px, py
    return x, y


def zones_for(ch: Chapter) -> list[tuple[str, float, float, float]]:
    """Village centres near the chapter's route (name, x, y, radius)."""
    if not ch.zones:
        return []
    found: dict[str, tuple] = {}
    for p in [ch.start[:2], *[(s.x_m, s.y_m) for s in ch.steps]]:
        for v in W.villages_near(p[0], p[1], 250.0):
            found[v["id"]] = (v["name"], v["x_m"], v["y_m"], v["radius_m"])
    return list(found.values())


def check_route() -> list[str]:
    """Problems with the built-in route (a test runs this): gates and balloons in trees or houses, pads on water."""
    problems = []
    for ch in CHAPTERS:
        sx, sy, _ = ch.start
        if not _clear(sx, sy):
            problems.append(f"{ch.id}: the start ({sx:.0f}, {sy:.0f}) isn't clear")
        for s in ch.steps:
            near = W.boxes_near(s.x_m, s.y_m, s.radius_m + 2.0)
            if s.kind == "gate":
                hits = [w for b, w in near if b.distance_2d(s.x_m, s.y_m) < s.radius_m + 1.0 and b.height_m > s.z_m - s.radius_m]
            elif s.kind == "balloon":
                hits = [w for b, w in near if b.distance_2d(s.x_m, s.y_m) < POP_M + 1.5 and b.height_m > s.z_m - 3.0]
            elif s.kind == "land":
                hits = [] if _clear(s.x_m, s.y_m) else ["not clear"]
            else:
                hits = []
            if hits:
                problems.append(f"{ch.id} {s.label}: {', '.join(sorted(set(hits)))}")
            if s.kind in ("gate", "balloon") and s.z_m - (s.radius_m if s.kind == "gate" else 0) < 0.5:
                problems.append(f"{ch.id} {s.label}: too low")
    return problems


# ---- progress (kept between visits) ----

def load_progress(path: Path | None = None) -> dict:
    path = path or PROGRESS_FILE
    try:
        d = json.loads(path.read_text())
        return {"unlocked": max(1, min(len(CHAPTERS), int(d.get("unlocked", 1)))),
                "stars": {k: int(v) for k, v in dict(d.get("stars", {})).items() if k in CHAPTER_IDS},
                "best_s": {k: float(v) for k, v in dict(d.get("best_s", {})).items() if k in CHAPTER_IDS}}
    except (OSError, ValueError, TypeError, AttributeError):
        return {"unlocked": 1, "stars": {}, "best_s": {}}


def save_progress(p: dict, path: Path | None = None) -> None:
    path = path or PROGRESS_FILE
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(p, indent=2))
    except OSError:
        pass  # can't save: the progress still counts for this visit


# ---- the game ----

@dataclass
class ChapterRun:
    """What happened in one go at a chapter (for the stars and the debrief)."""

    time_s: float = 0.0
    crashes: int = 0
    help_used: bool = False
    zone_entries: int = 0
    house_passes: int = 0
    flown_m: float = 0.0
    gate_miss_m: list[float] = field(default_factory=list)
    leg_drift_m: list[float] = field(default_factory=list)  # biggest distance off each compass leg's line
    leg_miss_m: list[float] = field(default_factory=list)  # how far from the hidden spot it was when it appeared
    max_tilt_deg: float = 0.0
    headwind: list[tuple[float, float]] = field(default_factory=list)  # (ground speed, tilt°) samples
    cross_push_m: float = 0.0  # biggest sideways distance off the gate line in the wind
    climb_m: float = 0.0  # 🔋 metres climbed, and the battery share it took
    climb_pct: float = 0.0
    level_m: float = 0.0  # metres flown level (not climbing), and its battery share
    level_pct: float = 0.0
    ceiling_hits: int = 0
    guess_off_max_m: float = 0.0  # 🌫 biggest distance between where it thought it was and where it was
    guess_off_water_m: float = 0.0  # ... over the water
    land_miss_m: float | None = None  # 🌙 how far from the pad's middle it touched down
    precland_used: bool = False
    light_at_landing: bool | None = None


class Trail:
    """The trail game: which chapter, which step, checkpoints, and the score. update() is called every physics step."""

    def __init__(self, progress_file: Path | None = None):
        self.progress_file = progress_file
        self.progress = load_progress(progress_file)
        self.chapter_i = 0
        self.step_i = 0
        self.phase = "intro"  # intro | flying | crashed | debrief | done
        self.run = ChapterRun()
        self.revealed = False
        self.zones: list[tuple[str, float, float, float]] = []
        self.checkpoint_label = "the start"
        self.respawn_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)  # x, y, sim yaw (rad)
        self.crash_wait_s = 0.0
        self.debrief: dict | None = None
        self.events: list[list] = []
        self._seq = 0
        self._ticks = 0
        self._in_zone: str | None = None
        self._over_house = False
        self._prev: np.ndarray | None = None
        self._est_prev: np.ndarray | None = None
        self._leg_drift = 0.0
        self._soc: float | None = None
        self._at_ceiling = False

    # -- chapters --
    @property
    def chapter(self) -> Chapter:
        return CHAPTERS[self.chapter_i]

    @property
    def step(self) -> Step | None:
        return self.chapter.steps[self.step_i] if self.step_i < len(self.chapter.steps) else None

    def begin(self, index: int, from_start: bool = True) -> str:
        """Start chapter `index` (0-based). from_start: on the ground at its start (else: where the drone is now)."""
        if not 0 <= index < len(CHAPTERS):
            raise ValueError("No such chapter.")
        if index + 1 > self.progress["unlocked"]:
            raise ValueError(f"Chapter {index + 1} is still locked: finish chapter {self.progress['unlocked']} first.")
        self.chapter_i, self.step_i = index, 0
        self.phase = "intro"
        self.run = ChapterRun()
        self.revealed = False
        self.debrief = None
        self.zones = zones_for(self.chapter)
        self._in_zone, self._over_house, self._prev, self._leg_drift = None, False, None, 0.0
        self._est_prev, self._soc, self._at_ceiling = None, None, False
        sx, sy, heading = self.chapter.start
        self.checkpoint_label = f"the start of chapter {index + 1}"
        self.respawn_pose = (*clear_spot(sx, sy), math.radians(compass_to_enu_deg(heading)))
        self._event("chapter", self.chapter.title)
        ch = self.chapter
        how = "Take off when you're ready." if from_start else "Off you go!"
        return f"{ch.icon} Chapter {index + 1}: {ch.title}. {ch.story} {how}"

    def go(self) -> None:
        if self.phase == "intro":
            self.phase = "flying"

    def _event(self, kind: str, text: str) -> None:
        self._seq += 1
        self.events = (self.events + [[self._seq, kind, text]])[-EVENTS_KEPT:]

    # -- crash, respawn --
    def on_crash(self, what: str) -> None:
        if self.phase in ("flying", "intro"):
            self.phase = "crashed"
            self.run.crashes += 1
            self.crash_wait_s = 0.0
            self._event("crash", what)

    def respawn_due(self) -> bool:
        return self.phase == "crashed" and self.crash_wait_s >= RESPAWN_AFTER_S

    def after_reset(self) -> str | None:
        """The sim was reset (a respawn, or ↺): we're on the ground at the checkpoint."""
        self._prev, self._est_prev, self._soc = None, None, None
        if self.phase == "crashed":
            self.phase = "flying"
            return f"💥 Back at {self.checkpoint_label}. Take off and try again!"
        return None

    # -- every step --
    def update(self, truth, dt_s: float, armed: bool, est_pos: np.ndarray | None = None, soc: float | None = None,
               light: bool = False) -> list[str]:
        """Watch the drone (truth: the TRUE state; est_pos: where it THINKS it is, None with perfect sensors; soc:
        the battery's charge 0-1, None without a battery). Returns messages to show."""
        said: list[str] = []
        pos = truth.pos_m.copy()
        prev, self._prev = self._prev, pos
        self._est_prev = None if est_pos is None else np.array(est_pos, float)
        self._light = light
        if self.phase == "crashed":
            self.crash_wait_s += dt_s
            return said
        if self.phase == "intro":
            if armed and not truth.on_ground:
                self.phase = "flying"  # took off: the clock starts
            else:
                return said
        if self.phase != "flying":
            return said
        if armed:
            self.run.time_s += dt_s
        if prev is None or truth.on_ground and not armed:
            return said
        r = self.run
        if not truth.on_ground:
            r.flown_m += float(np.hypot(*(pos[:2] - prev[:2])))
        s = self.step
        if s is None:
            return said
        self._ticks += 1
        slow = self._ticks % 10 == 0  # 50 Hz is plenty for everything but the gates
        if slow and not truth.on_ground:
            roll, pitch, _ = truth.euler_rad()
            tilt = math.degrees(math.hypot(roll, pitch))
            r.max_tilt_deg = max(r.max_tilt_deg, tilt)
            if s.measure == HEADWIND and self.chapter.wind:
                # ground speed along the way through the gate (west, into the wind), and the lean
                r.headwind.append((float(truth.vel_m_s[:2] @ s.normal[:2]), tilt))
            if self.chapter.lesson == "wind" and s.kind == "gate" and s.measure is None:
                rel = pos[:2] - s.xyz[:2]  # sideways = across the gate's arrow, on the last 30 m before it
                if -30.0 < float(rel @ s.normal[:2]) < 0.0:
                    r.cross_push_m = max(r.cross_push_m, abs(float(rel[0] * s.normal[1] - rel[1] * s.normal[0])))
            if self.chapter.zones:
                said += self._check_rules(pos, truth.on_ground)
            said += self._measure(truth, pos, soc, 10 * dt_s)
        if s.leg is not None and slow and not truth.on_ground:
            a = self._leg_origin()
            d = np.array([s.x_m, s.y_m]) - a
            L = float(np.hypot(*d))
            if L > 1e-6:
                rel = pos[:2] - a
                along = float(rel @ d) / L
                if -10.0 < along < L + 10.0:
                    self._leg_drift = max(self._leg_drift, abs(float(rel[0] * d[1] - rel[1] * d[0])) / L)
        done, note = self._step_done(s, prev, pos, truth)
        if not done:
            return said
        if s.leg is not None:
            r.leg_drift_m.append(round(self._leg_drift, 1))
            self._leg_drift = 0.0
        said.append(note)
        self._event("pop" if s.kind == "balloon" else s.kind, s.label)
        self.step_i += 1
        self.revealed = False
        # this step is the new checkpoint: a clear spot just past it, facing the next step
        nxt = self.step
        face = math.degrees(math.atan2(nxt.y_m - s.y_m, nxt.x_m - s.x_m)) if nxt else s.heading_deg
        cx, cy = (s.xyz + 4.0 * s.normal)[:2] if s.kind == "gate" else (s.x_m, s.y_m)
        self.respawn_pose = (*clear_spot(float(cx), float(cy), face), math.radians(face))
        self.checkpoint_label = s.label
        if nxt is None:
            said.append(self._finish())
        else:
            said.append(nxt.say)
        return said

    def _measure(self, truth, pos: np.ndarray, soc: float | None, dt_s: float) -> list[str]:
        """Every 10th step (dt_s since the last time): the height limit, what climbing costs, how far off the drone's guess is."""
        r, said = self.run, []
        top = pos[2] >= MAX_FLY_ALT_M - 0.7
        if top and not self._at_ceiling:
            r.ceiling_hits += 1
            self._event("ceiling", f"{MAX_FLY_ALT_M:.0f} m")
            said.append(f"⛔ {MAX_FLY_ALT_M:.0f} m: that's as high as this drone may go (real drones: 120 m by law). "
                        "Too tall to fly over? Go round!")
        self._at_ceiling = top
        if soc is not None:
            if self._soc is not None and soc <= self._soc:
                used = 100.0 * (self._soc - soc)
                vz = float(truth.vel_m_s[2])
                if vz > 0.3:
                    r.climb_pct += used
                    r.climb_m += vz * dt_s
                elif abs(vz) < 0.3 and math.hypot(*truth.vel_m_s[:2]) > 1.0:
                    r.level_pct += used
                    r.level_m += math.hypot(*truth.vel_m_s[:2]) * dt_s
            self._soc = soc
        if self._est_prev is not None:
            off = math.hypot(*(self._est_prev[:2] - pos[:2]))
            r.guess_off_max_m = max(r.guess_off_max_m, off)
            if int(W.surface_at(np.array([pos[0]]), np.array([pos[1]]))[0]) == W.WATER:
                r.guess_off_water_m = max(r.guess_off_water_m, off)
        return said

    def note_precland(self) -> None:
        self.run.precland_used = True

    def _leg_origin(self) -> np.ndarray:
        if self.step_i == 0:
            return np.array(self.chapter.start[:2])
        p = self.chapter.steps[self.step_i - 1]
        return np.array([p.x_m, p.y_m])

    def _step_done(self, s: Step, prev: np.ndarray, pos: np.ndarray, truth) -> tuple[bool, str]:
        horiz = math.hypot(pos[0] - s.x_m, pos[1] - s.y_m)
        if s.hidden and not self.revealed and s.reveal_m > 0 and horiz <= s.reveal_m:
            self.revealed = True
            if s.leg is not None:
                self.run.leg_miss_m.append(round(horiz, 1))
            self._event("reveal", s.label)
        if s.kind == "gate":
            miss = s.gate_hit(prev, pos)
            if miss is None:
                return False, ""
            self.run.gate_miss_m.append(round(miss, 2))
            n = len(self.chapter.steps)
            return True, f"✅ {s.label} ({self.step_i + 1}/{n})" + (" Bullseye! 🎯" if miss < 0.6 else "")
        if s.kind == "balloon":
            if float(np.linalg.norm(pos - s.xyz)) <= POP_M:
                return True, f"🎈 Pop! {s.label}."
            return False, ""
        if s.kind == "reach":
            if horiz <= s.radius_m:
                self.revealed = True
                return True, f"📍 You found {s.label}!"
            return False, ""
        if s.kind == "road":
            x0, x1, y0, y1 = s.box
            if x0 <= pos[0] <= x1 and y0 <= pos[1] <= y1:
                if float(W.road_distance(np.array([pos[0]]), np.array([pos[1]]))[0]) <= ROAD_REACHED_M:
                    return True, "🛣 That's the road!"
            return False, ""
        if s.kind == "shore":
            x0, x1, y0, y1 = s.box
            if x0 <= pos[0] <= x1 and y0 <= pos[1] <= y1:
                if int(W.surface_at(np.array([pos[0]]), np.array([pos[1]]))[0]) in (W.SAND, W.WATER):
                    return True, "🏖 The lake! You found it in the fog."
            return False, ""
        if s.kind == "land":
            if truth.on_ground and math.hypot(*truth.vel_m_s[:2]) < 0.5:
                if horiz <= s.radius_m:
                    self.run.land_miss_m = round(horiz, 2)
                    self.run.light_at_landing = bool(getattr(self, "_light", False))
                    return True, f"🛬 Landed at {s.label}, {horiz:.1f} m from the middle."
            return False, ""
        return False, ""

    def _check_rules(self, pos: np.ndarray, on_ground: bool) -> list[str]:
        said = []
        x, y, z = (float(v) for v in pos)
        zone = next((n for n, zx, zy, zr in self.zones if math.hypot(x - zx, y - zy) < zr), None)
        if zone and zone != self._in_zone and not on_ground:
            self.run.zone_entries += 1
            self._event("zone", zone)
            said.append(f"⛔ That's the centre of {zone}: a no-fly zone! Get out and go round it.")
        self._in_zone = zone
        low = any(b.distance_2d(x, y) < 3.0 and z < b.height_m + 6.0 for b, w in W.boxes_near(x, y, 4.0)
                  if w == "a house") and not on_ground
        if low and not self._over_house:
            self.run.house_passes += 1
            said.append("🏠 Low over a house! People don't like drones buzzing their roofs: go higher.")
        self._over_house = low
        return said

    # -- the end of a chapter --
    def stars(self) -> list[dict]:
        r, ch = self.run, self.chapter
        clean = r.crashes == 0 and r.zone_entries == 0
        own = not r.help_used and r.time_s <= ch.par_s()
        why_not_own = ("you used 🆘 Help" if r.help_used else f"{r.time_s:.0f} s (aim for {ch.par_s():.0f} s)")
        return [
            {"name": "Finished", "got": True, "why": "You made it!"},
            {"name": "Clean flight", "got": clean,
             "why": "No crash, no rule broken." if clean else
             ", ".join(t for t in (f"{r.crashes} crash{'es' if r.crashes != 1 else ''}" if r.crashes else "",
                                    f"{r.zone_entries} no-fly zone{'s' if r.zone_entries != 1 else ''}" if r.zone_entries else "") if t)},
            {"name": "On your own, in time", "got": own,
             "why": f"No help, {r.time_s:.0f} s (aim: {ch.par_s():.0f} s)." if own else why_not_own},
        ]

    def facts(self) -> list[str]:
        """What happened, in numbers, and what it means: the chapter's lesson, from the kid's own flight."""
        r, ch = self.run, self.chapter
        out = [f"⏱ {r.time_s:.0f} s · flew {r.flown_m:.0f} m (the trail is {ch.route_m():.0f} m)"]
        if ch.lesson == "gates" and r.gate_miss_m:
            avg = sum(r.gate_miss_m) / len(r.gate_miss_m)
            best = min(r.gate_miss_m)
            out.append(f"🎯 Through the gates on average {avg:.1f} m from the middle (best {best:.1f} m). "
                       + ("Super steady!" if avg < 0.8 else "Line up early: turn first, then fly straight through."))
        if ch.lesson == "compass" and r.leg_drift_m:
            worst = max(r.leg_drift_m)
            out.append("🧭 Biggest drift off a leg's line: " + ", ".join(f"leg {k + 1}: {d:.0f} m" for k, d in enumerate(r.leg_drift_m)) + ".")
            out.append("Pilots fly a bearing by picking a landmark far away on it, and heading straight for it."
                       if worst > 12 else "Dead straight: that's how pilots fly a bearing!")
        if ch.lesson == "clues":
            out.append(f"🔎 You found your way with no map: {r.flown_m:.0f} m flown for a {ch.route_m():.0f} m trail. "
                       "Pilots call this 'pilotage': flying by what you see.")
        if ch.lesson == "wind":
            out.append(f"🌬 The gusts pushed you up to {r.cross_push_m:.1f} m sideways off the gate line.")
            if r.headwind:
                gs = sorted(v for v, _ in r.headwind)
                mid = gs[len(gs) // 2]
                lean = max(t for _, t in r.headwind)
                out.append(f"Into the wind you leaned up to {lean:.0f}° and made {mid:.1f} m/s over the ground. "
                           + ("That's the lean limit (25°): a headwind can be stronger than the drone! Real drones "
                              "have a maximum wind speed." if lean >= 24 else
                              "Try it at 🚀 Fast: the drone hits its 25° lean limit and can't go any faster."))
        if ch.lesson == "zones":
            if r.zone_entries:
                out.append(f"⛔ You crossed a no-fly zone {r.zone_entries} time{'s' if r.zone_entries != 1 else ''}. "
                           "Plan the way round BEFORE you set off.")
            else:
                out.append("⛔ No no-fly zone crossed: a proper flight plan!")
            if r.house_passes:
                out.append(f"🏠 {r.house_passes} low pass{'es' if r.house_passes != 1 else ''} over houses.")
        if ch.lesson == "height":
            if r.climb_m > 5 and r.level_m > 5:
                c10, l10 = 10 * r.climb_pct / r.climb_m, 10 * r.level_pct / r.level_m
                out.append(f"🔋 Climbing {r.climb_m:.0f} m used {r.climb_pct:.1f} % of the battery ({c10:.2f} % per 10 m). "
                           f"Flying {r.level_m:.0f} m level used {r.level_pct:.1f} % ({l10:.2f} % per 10 m).")
                if c10 > l10:
                    out.append(f"Each metre UP cost about {c10 / max(l10, 1e-6):.0f}× a metre along: climbing is slow, "
                               "and the motors work hard all that time (lifting the weight and staying up).")
            if r.ceiling_hits:
                out.append(f"⛔ You reached the {MAX_FLY_ALT_M:.0f} m limit. The mast is 60 m, so going round was the "
                           "only way: tall, thin things are quicker to go round anyway.")
            else:
                out.append("📡 Tall, thin things (masts, towers): go ROUND. Climbing over costs time and battery, and "
                           "the height limit may not let you.")
        if ch.lesson == "fog":
            out.append(f"🌫 With no GPS, the drone's guess was up to {r.guess_off_max_m:.1f} m off. The down-camera "
                       "kept it close by watching the ground slide past.")
            if r.guess_off_water_m > 0:
                out.append(f"💧 Over the water it was up to {r.guess_off_water_m:.1f} m off: water ripples move by "
                           "themselves, so the camera is fooled there.")
        if ch.lesson == "night" and r.land_miss_m is not None:
            how = "with 🎯 precision landing (the camera found the marker)" if r.precland_used else "by hand"
            out.append(f"🎯 You landed {100 * r.land_miss_m:.0f} cm from the middle of the pad, {how}.")
            if r.precland_used and not r.light_at_landing:
                out.append("💡 The light was off: at night the camera turns its gain right up, and the picture gets noisy.")
            elif r.light_at_landing:
                out.append("💡 With the light on, the camera could see the pad close up, like a real drone's landing light.")
        if r.crashes:
            out.append(f"💥 {r.crashes} crash{'es' if r.crashes != 1 else ''}: each one sent you back to a checkpoint.")
        return out

    def _finish(self) -> str:
        ch, r = self.chapter, self.run
        stars = self.stars()
        n = sum(s["got"] for s in stars)
        p = self.progress
        new_best = n > p["stars"].get(ch.id, 0)
        p["stars"][ch.id] = max(n, p["stars"].get(ch.id, 0))
        if ch.id not in p["best_s"] or r.time_s < p["best_s"][ch.id]:
            p["best_s"][ch.id] = round(r.time_s, 1)
        last = self.chapter_i == len(CHAPTERS) - 1
        if not last:
            p["unlocked"] = max(p["unlocked"], self.chapter_i + 2)
        save_progress(p, self.progress_file)
        self.debrief = {"chapter": ch.id, "title": ch.title, "icon": ch.icon, "skill": ch.skill, "stars": stars,
                        "n_stars": n, "new_best": new_best, "facts": self.facts(), "time_s": round(r.time_s, 1),
                        "par_s": ch.par_s(), "last": last}
        self.phase = "done" if last else "debrief"
        self._event("finish", ch.title)
        return (f"{'⭐' * n}{'☆' * (3 - n)} Chapter {self.chapter_i + 1} done: {ch.title} in {r.time_s:.0f} s!"
                + (" That's the end of the trail: you made it all the way to Lighthouse Island!" if last else ""))

    def use_help(self) -> tuple[float, float, str]:
        """🆘: where to fly the drone (x, y, label). Costs the 'on your own' star."""
        s = self.step
        if s is None or self.phase not in ("flying", "intro"):
            raise ValueError("Nothing to help with right now.")
        self.phase = "flying"
        self.run.help_used = True
        self._event("help", s.label)
        x, y = s.help_point()
        return x, y, f"just before {s.label}" if s.kind == "gate" else s.label

    # -- for the UI --
    def info(self) -> dict:
        """Sent when the chapter changes: what to draw. Hidden steps have no position until they show up."""
        ch = self.chapter
        return {
            "chapters": [{"id": c.id, "n": k + 1, "icon": c.icon, "title": c.title, "skill": c.skill,
                          "stars": self.progress["stars"].get(c.id, 0), "best_s": self.progress["best_s"].get(c.id),
                          "locked": k + 1 > self.progress["unlocked"], "start": list(c.start[:2])}
                         for k, c in enumerate(CHAPTERS)],
            "chapter": {"id": ch.id, "n": self.chapter_i + 1, "icon": ch.icon, "title": ch.title, "skill": ch.skill,
                        "story": ch.story, "tip": ch.tip, "hide": list(ch.hide), "ribbon": ch.ribbon,
                        "start": list(ch.start[:2]), "par_s": ch.par_s(), "route_m": round(ch.route_m()),
                        "wind": None if ch.wind is None else {"speed_m_s": ch.wind[0], "from_deg": ch.wind[1], "gust_m_s": ch.wind[2]},
                        "steps": [s.to_dict(revealed=False) for s in ch.steps],
                        "setup": {k: v for k, v in ch.setup},
                        "zones": [{"name": n, "x_m": x, "y_m": y, "radius_m": r} for n, x, y, r in self.zones]},
            "pop_m": POP_M,
        }

    def snapshot(self) -> dict:
        s = self.step
        r = self.run
        out = {"chapter": self.chapter.id, "n": self.chapter_i + 1, "of": len(CHAPTERS), "phase": self.phase,
               "step_i": self.step_i, "steps_n": len(self.chapter.steps), "time_s": round(r.time_s, 1),
               "crashes": r.crashes, "help_used": r.help_used, "zone_entries": r.zone_entries, "zone": self._in_zone,
               "checkpoint": self.checkpoint_label, "events": self.events,
               "respawn_in_s": round(max(0.0, RESPAWN_AFTER_S - self.crash_wait_s), 1) if self.phase == "crashed" else None,
               "debrief": self.debrief, "step": None}
        if s is not None:
            show = self.revealed or not s.hidden
            leg = None
            if s.leg is not None and self._prev is not None:
                a = self._leg_origin()
                d = np.array([s.x_m, s.y_m]) - a
                L = float(np.hypot(*d))
                here = self._est_prev if self._est_prev is not None else self._prev  # what the drone's own counter shows
                rel = here[:2] - a
                leg = {"bearing_deg": s.leg[0], "distance_m": s.leg[1],
                       "flown_m": round(max(0.0, float(rel @ d) / L), 1),
                       "off_line_m": round(float(rel[0] * d[1] - rel[1] * d[0]) / L, 1)}  # + = right of the line
            out["step"] = {"kind": s.kind, "label": s.label, "say": s.say, "revealed": show,
                           "target": [round(s.x_m, 2), round(s.y_m, 2), round(s.z_m, 2)] if show else None,
                           "heading_deg": s.heading_deg, "radius_m": s.radius_m, "leg": leg}
        return out
