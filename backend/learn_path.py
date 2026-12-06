"""🧭 The learning path: every lesson (docs/learn/) and every Lab experiment, in the order to learn them.

The lessons are numbered in the order they were built, not the order to learn them. This module puts them
in six stages, from "how a drone flies" to "the real autopilot", so a learner knows where to start and what
comes next. Each step = one lesson, the Lab experiments that go with it, and where to try it in the app.

`check()` makes sure every lesson and every experiment appears exactly once (a test runs it).
`python -m backend.learn_path --write` regenerates docs/learn/README.md from this list.
"""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass, field
from pathlib import Path

from backend.experiments import EXPERIMENTS

LEARN_DIR = Path(__file__).resolve().parent.parent / "docs" / "learn"
README = LEARN_DIR / "README.md"


@dataclass(frozen=True)
class Step:
    lesson: str  # docs/learn/<lesson>.md
    labs: tuple[str, ...] = ()  # experiment ids
    try_: str = ""  # where to try it in the app
    extra: bool = False  # nice to have, not needed for the next stage


@dataclass(frozen=True)
class Stage:
    id: str
    icon: str
    title: str
    goal: str  # "You'll be able to ..."
    steps: tuple[Step, ...] = field(default_factory=tuple)


PLAY = "🎮 Play → 🎬 Scenes → "
FLY = "🔧 Engineer → Fly → "

STAGES: tuple[Stage, ...] = (
    Stage("flying", "🚁", "How a drone flies",
          "explain thrust-to-weight, why tilting moves a drone sideways, and design a drone that hovers at about 50 % throttle", (
              Step("01-thrust-and-hover", (), FLY + "watch the motor bars while it takes off"),
              Step("03-exp-thrust-and-takeoff", ("thrust_takeoff",)),
              Step("04-exp-mass-and-thrust", ("mass_thrust",)),
              Step("02-roll-pitch-yaw", (), FLY + "fly with W/A/S/D and watch roll and pitch in Telemetry"),
              Step("05-exp-roll-pitch-yaw", ("attitude",)),
              Step("16-battery-and-builder", (), FLY + "🛠 Build your own drone…"),
              Step("10-rings-race", (), PLAY + "🏁 Race rings", extra=True),
              Step("40-adventure-trail", (), PLAY + "🗺 Adventure trail", extra=True),
              Step("38-flight-videos", (), "⏺ Rec, bottom left of the 3D view", extra=True),
          )),
    Stage("control", "🎛", "Control: making it go where you want",
          "tune a PID controller, read a step response, and explain why a controller that plans ahead wins at speed", (
              Step("06-exp-pid-tuning", ("pid_tuning",), FLY + "Drone Studio → Advanced (PID gains)"),
              Step("07-exp-wind", ("wind",), FLY + "Wind slider"),
              Step("21-trajectories", ("agile_flight",), PLAY + "♾️ Figure eight, then the autopilot in 🔧 Fly → Race"),
              Step("48-system-identification", ("system_id",)),
              Step("49-model-predictive-control", ("mpc_corners",)),
          )),
    Stage("knowing", "🧭", "Knowing where you are",
          "explain why a drone only guesses its position, and how GPS, compass, camera and the Kalman filter combine", (
              Step("08-exp-sensor-noise", ("sensor_noise",), FLY + "Sensors on: watch the see-through ghost drone"),
              Step("24-kalman-filter", ("estimators",)),
              Step("43-sensor-calibration", ("sensor_calibration",)),
              Step("25-vibration-and-filters", (), "🔧 Engineer → 🩺 Logs (gyro spectrum)"),
              Step("29-terrain-and-scenery", (), PLAY + "🏔 Hills: height above home vs above the ground"),
              Step("34-open-world-navigation", (), PLAY + "🌍 Open world: turn the GPS off"),
              Step("33-visual-odometry", ("visual_odometry",), PLAY + "🌍 Open world → 👁 optical flow"),
              Step("35-loop-closure", ("loop_closure",)),
              Step("39-night-fog-rain", ("weather_sensors",), "🌦 Weather in the top bar"),
              Step("47-gps-spoofing", ("gps_spoofing",)),
          )),
    Stage("autonomy", "🤖", "Autonomy: let it fly itself",
          "plan a route round obstacles, map a room, follow a target and land on a marker, with the drone deciding", (
              Step("09-exp-missions", ("missions",), FLY + "Course + autopilot"),
              Step("15-sense-and-avoid", (), FLY + "Lidar"),
              Step("26-exploration", ("exploration",), PLAY + "🏠 A house"),
              Step("31-flying-over", (), FLY + "Explore → click the ground to send it"),
              Step("42-sense-and-avoid", ("sense_and_avoid",), PLAY + "🌍 Open world → Fly me there with 👁 Eyes only"),
              Step("41-following-a-target", ("target_tracking",), PLAY + "🎯 Chase"),
              Step("18-precision-landing", ("precision_landing",)),
              Step("17-survey", ("survey",)),
              Step("20-crop-health", ("crop_health",)),
              Step("32-real-world-vision", ("depth_camera", "photogrammetry")),
              Step("37-light-show", ("swarm_assignment",), PLAY + "✨ Light show"),
              Step("11-formation-flight", (), PLAY + "🦆 Friends", extra=True),
              Step("36-delivery-missions", (), PLAY + "📦 Deliveries", extra=True),
              Step("19-ai-mission-planner", (), FLY + "Course: farm → 🧭 Mission planner", extra=True),
              Step("27-voice-commands", (), "🎙 Talk", extra=True),
          )),
    Stage("ardupilot", "🛰", "The real autopilot: ArduPilot",
          "fly ArduPilot's simulator, read a flight log, inject a fault, set parameters, write a Lua script, and "
          "understand the radio link and the flight controller's timing: the same software as on a Pixhawk", (
              Step("12-ardupilot-sitl", (), FLY + "🛰 ArduPilot panel"),
              Step("14-flight-logs", (), "🔧 Engineer → 🩺 Logs"),
              Step("30-preflight-and-hardware-checks", (), "🔧 Engineer → 🩺 Logs → pre-flight check"),
              Step("13-fault-injection", (), FLY + "🛰 ArduPilot panel → faults"),
              Step("46-monte-carlo-robustness", ("robustness",)),
              Step("28-digital-twin", (), FLY + "🛠 Build your own drone… → 🛰 Fly its twin"),
              Step("22-offboard-ardupilot", ()),
              Step("23-companion-computer", ()),
              Step("44-onboard-lua-scripts", ()),
              Step("45-radio-link-mavlink", ("radio_link",)),
              Step("50-flight-controller-timing", ("fc_timing",)),
          )),
    Stage("beyond", "✈", "Beyond the quadcopter",
          "compare planes, VTOL and multirotors, and explain how many drones share the sky safely", (
              Step("51-remote-id-and-deconfliction", ("airspace",)),
              Step("52-fixed-wing-and-vtol", ("fixed_wing",)),
          )),
)


def lesson_title(slug: str) -> str:
    """The lesson's heading without its number ('# 06 · Experiment: PID tuning' -> 'Experiment: PID tuning')."""
    first = (LEARN_DIR / f"{slug}.md").read_text(encoding="utf-8").split("\n", 1)[0]
    return re.sub(r"^#\s*\d+\s*·\s*", "", first).strip()


def check() -> list[str]:
    """Problems with the path: missing or repeated lessons and experiments. Empty = fine."""
    problems: list[str] = []
    lessons = [s.lesson for st in STAGES for s in st.steps]
    labs = [lab for st in STAGES for s in st.steps for lab in s.labs]
    on_disk = sorted(p.stem for p in LEARN_DIR.glob("[0-9][0-9]-*.md"))
    problems += [f"lesson {x} is not on disk" for x in lessons if x not in on_disk]
    problems += [f"lesson {x} is not in the path" for x in on_disk if x not in lessons]
    problems += [f"lesson {x} appears twice" for x in set(lessons) if lessons.count(x) > 1]
    problems += [f"experiment {x} does not exist" for x in labs if x not in EXPERIMENTS]
    problems += [f"experiment {x} is not in the path" for x in EXPERIMENTS if x not in labs]
    problems += [f"experiment {x} appears twice" for x in set(labs) if labs.count(x) > 1]
    return problems


def as_dict() -> dict:
    """The path for the app (GET /api/learn-path), with lesson and experiment titles filled in."""
    return {"stages": [{
        "id": st.id, "icon": st.icon, "title": st.title, "goal": st.goal,
        "steps": [{
            "lesson": s.lesson, "title": lesson_title(s.lesson), "try": s.try_, "extra": s.extra,
            "labs": [{"id": lab, "number": EXPERIMENTS[lab].number, "title": EXPERIMENTS[lab].title} for lab in s.labs],
        } for s in st.steps],
    } for st in STAGES]}


def readme() -> str:
    """docs/learn/README.md: the same path, for reading on GitHub."""
    out = ["# 🧭 Learning path", "",
           "The lessons are numbered in the order they were built. This is the order to **learn** them: six stages,",
           "from how a drone flies to the real autopilot. In the app: 🔧 Engineer → 🧭 Learn (ticks are saved there).", "",
           "For each step: read the lesson, write down what you expect, run the Lab experiment and compare,",
           "try it in the app, then answer the lesson's self-check without looking. *Extra* steps are fun, not required.", ""]
    for i, st in enumerate(STAGES, 1):
        out += [f"## {i} · {st.icon} {st.title}", "", f"You'll be able to {st.goal}.", ""]
        for s in st.steps:
            labs = ", ".join(f"Lab {EXPERIMENTS[lab].number}" for lab in s.labs)
            bits = [b for b in (labs, s.try_, "*extra*" if s.extra else "") if b]
            out.append(f"- [{lesson_title(s.lesson)}]({s.lesson}.md)" + (f": {' · '.join(bits)}" if bits else ""))
        out.append("")
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--write", action="store_true", help="write docs/learn/README.md")
    args = ap.parse_args()
    problems = check()
    if problems:
        raise SystemExit("\n".join(problems))
    if args.write:
        README.write_text(readme(), encoding="utf-8")
        print(f"wrote {README}")
    else:
        print(readme())


if __name__ == "__main__":
    main()
