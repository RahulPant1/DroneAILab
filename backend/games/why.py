"""💡 "Why did that happen?" cards: after a race, a crash or a coded flight, ONE real fact worked out from the
kid's own flight, with the physics behind it in plain words and one thing to try next.

The numbers are the real ones: a drone brakes by tipping back, and the controller never tips it more than
MAX_TILT_RAD (25°), so the hardest it can brake is g·tan(25°) = 4.6 m/s² and it needs v²/(2a) to stop.
Cards rotate (the attempt number picks among the ones that apply), so playing again teaches something new.
Each card has a `short` (two short sentences, what a kid reads) and the full `text` behind a "Why?" button.
"""

from __future__ import annotations

import math

from backend.sim.control import MAX_TILT_RAD
from backend.sim.config import GRAVITY_M_S2

BRAKE_M_S2 = GRAVITY_M_S2 * math.tan(MAX_TILT_RAD)  # ~4.6 m/s²
TILT_LIMIT_DEG = math.degrees(MAX_TILT_RAD)


def stop_distance_m(v_m_s: float) -> float:
    return v_m_s * v_m_s / (2.0 * BRAKE_M_S2)


def _card(icon: str, title: str, text: str, try_: str, lesson: str = "", short: str = "") -> dict:
    return {"icon": icon, "title": title, "short": short or text, "text": text, "try": try_, "lesson": lesson}


def race_card(n: int, top_speed_m_s: float, max_tilt_deg: float, offsets_m: list[float], splits_s: list[float],
              ring_radius_m: float) -> dict:
    """After a hand-flown race: braking, tilting, aiming or corners (whichever apply, rotating with n)."""
    cards = []
    if top_speed_m_s >= 2.5:
        d = stop_distance_m(top_speed_m_s)
        cards.append(_card("🛑", "Why it slides past where you let go",
                           f"Your top speed was {top_speed_m_s:.1f} m/s. A drone can't stop like a car: to brake it tips "
                           f"backwards, and it never tips more than {TILT_LIMIT_DEG:.0f}°, so it slows by at most "
                           f"{BRAKE_M_S2:.1f} m/s every second. From {top_speed_m_s:.1f} m/s that takes {d:.1f} m.",
                           f"Let go about {d:.0f} m before a ring or a turn.", "21-trajectories",
                           f"At {top_speed_m_s:.1f} m/s it needs {d:.1f} m to stop. It brakes by tipping back, and it can only tip so far."))
    if max_tilt_deg >= 8:
        cards.append(_card("↗", "It moves by tipping over",
                           f"You tipped it up to {max_tilt_deg:.0f}°. Propellers only push 'up' from the drone's own "
                           "point of view. To go forward it leans its nose down so part of that push points backwards, "
                           f"like leaning into a run. The flight controller stops at {TILT_LIMIT_DEG:.0f}°: any more and "
                           "the push holding it up gets too small.",
                           "Watch the drone's nose when you press W, then S.", "02-roll-pitch-yaw",
                           f"You tipped it {max_tilt_deg:.0f}°. A drone moves by leaning, like you do when you run."))
    if offsets_m:
        avg = sum(offsets_m) / len(offsets_m)
        cards.append(_card("🎯", "Aim for the middle",
                           f"You went through the rings {100 * avg:.0f} cm from the centre on average. Each ring "
                           f"leaves {100 * ring_radius_m:.0f} cm all round; through the middle, a gust of wind or a late "
                           "turn still fits.",
                           "Line up early: get to the ring's height first, then fly straight at it.", "",
                           f"You went through {100 * avg:.0f} cm from the middle. The middle leaves room for a gust or a late turn."))
    if len(splits_s) >= 3:
        legs = [splits_s[0]] + [b - a for a, b in zip(splits_s, splits_s[1:])]
        k = max(range(len(legs)), key=lambda i: legs[i])
        cards.append(_card("⏱", "Corners cost time",
                           f"Ring {k + 1} took longest ({legs[k]:.1f} s). Changing direction means stopping one way and "
                           "speeding up the other: two jobs for the same tipping. Racing drones fly smooth curves "
                           "instead of sharp corners.",
                           "Start turning before you reach the ring, not after it.", "21-trajectories",
                           f"Ring {k + 1} took longest ({legs[k]:.1f} s). To turn, it has to stop going one way first."))
    return cards[n % len(cards)] if cards else _card("🏁", "Finished!", "Every ring, in order.", "Go for ★★★.")


def crash_card(kind: str, speed_m_s: float, down_m_s: float) -> dict:
    """After a crash in Play: what the numbers say about it."""
    if kind == "splash":
        return _card("💦", "Drones and water don't mix",
                     "Motors and batteries short-circuit in water, and a wet drone can't push itself back out. "
                     "Real pilots plan their flights so a sudden landing would happen on land.",
                     "Fly a little higher over the lake, and keep an eye on the battery.", "",
                     "Water breaks drones: the motors and battery short out.")
    if down_m_s > 2.0 and down_m_s > speed_m_s:
        return _card("⬇", "Too fast into the ground",
                     f"It came down at {down_m_s:.1f} m/s. Landing legs survive about 2.5 m/s. Going down, a drone has "
                     "to slow its propellers to sink and speed them up again to stop: that takes time and height.",
                     "Come down slowly near the ground, or press L: landing goes down gently by itself.", "",
                     f"It came down at {down_m_s:.1f} m/s. Landing legs only survive about 2.5 m/s.")
    d = stop_distance_m(speed_m_s)
    return _card("💥", f"It hit at {speed_m_s:.1f} m/s",
                 f"To stop from {speed_m_s:.1f} m/s it needs {d:.1f} m: it brakes by tipping back, at most "
                 f"{TILT_LIMIT_DEG:.0f}°. So by the time something is {d:.1f} m away, it's already too late to stop.",
                 "Slow down near things (key 1 = 🐢 Cine speed), or let go sooner.", "21-trajectories",
                 f"From {speed_m_s:.1f} m/s it needs {d:.1f} m to stop. By then it was too late.")


def code_card(result: dict, level_title: str) -> dict:
    """After a coded flight: about programs."""
    b, par, best = result["blocks"], result["par"], result["best_blocks"]
    if not result["finished"]:
        miss = result.get("missed_ring")
        where = f"ring {miss}" if miss else "the pad"
        return _card("🐞", "A bug! (every programmer gets them)",
                     f"The program ran to the end, but the drone missed {where}. Computers do exactly what the "
                     "program says, not what we meant. Finding the step that went wrong is called debugging.",
                     "Watch which block lights up when it goes off course, and fix that block.", "",
                     f"The drone missed {where}. Computers do exactly what the program says, not what we meant.")
    if b > best and result.get("repeat") is False and best < par:
        return _card("🔁", "Loops: say it once, do it many times",
                     f"Your program works with {b} blocks. Some of them repeat the same thing; a 🔁 Repeat can do it "
                     f"with {best}. Autopilots fly survey patterns over fields the same way: one line, repeated.",
                     "Put the blocks that repeat inside a 🔁 Repeat.", "17-survey",
                     f"{b} blocks works, but some say the same thing again. A 🔁 Repeat can do it in {best}.")
    if b > best:
        return _card("✂", "Shorter programs are easier to check",
                     f"{b} blocks works; {best} is possible. Fewer blocks = fewer places for a mistake to hide.",
                     "Can two moves become one? (forward 3 + forward 3 = forward 6)", "",
                     f"{b} blocks works; {best} is possible. Fewer blocks, fewer places for a bug to hide.")
    return _card("🧠", "That's how autopilots fly missions",
                 f"{level_title} in {b} blocks: as short as it gets! A real autopilot mission is the same idea: a "
                 "list of steps (take off, go to a point, turn, land), each done before the next one starts.",
                 "Try the next level, or open the 🔧 Engineer view's Mission tab to see a real mission.", "09-exp-missions",
                 f"{b} blocks: as short as it gets! Real autopilots fly missions as a list of steps, just like this.")
