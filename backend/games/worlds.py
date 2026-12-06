"""🗺 The Play world map: the games in order, as worlds of levels, each level worth up to 3 ⭐.

Like a platform game's map: World 1 teaches flying, and stars open the next worlds. Nothing new is stored here:
the stars come from the files the games already keep (race best times, chase best %, trail chapter stars,
delivery best), so a star can only be earned by flying, never by the autopilot (none of those files count its laps).

A world opens when your stars add up to its `need`, or as soon as one of its levels has a star (a world you've
played never locks again). The Adventure trail's chapters also keep their own order (finish one to open the next).

🪪 Licences group the worlds like real pilot training: Student pilot (Flight school), Pilot (Ring racing + Chase),
Drone engineer (Code + Fix the drone), Autopilot designer (Adventure trail + Deliveries). A licence is earned when
every level of its worlds has at least one ⭐, and each one points the grown-up to a stage of the 🧭 learning path.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..autonomy import tracking
from . import chase, coding, delivery, race, repair, trail, wallet

DELIVERY_STARS = (1, 3, 5)  # parcels delivered in one go for ⭐, ⭐⭐, ⭐⭐⭐


@dataclass(frozen=True)
class Level:
    id: str  # "<kind>:<what>": race:zig_zag, chase:car, trail:gate_road, delivery:jobs
    icon: str
    title: str
    start: dict  # the WebSocket command that starts it ({"cmd": ..., args})


@dataclass(frozen=True)
class World:
    id: str
    icon: str
    title: str
    need: int  # ⭐ in total to open it
    levels: tuple[Level, ...]


def _race(track: str, icon: str, title: str) -> Level:
    return Level(f"race:{track}", icon, title, {"cmd": "race", "track": track})


def _chase(kind: str, title: str) -> Level:
    return Level(f"chase:{kind}", tracking.KINDS[kind].icon, title, {"cmd": "chase", "action": "start", "kind": kind})


WORLDS: tuple[World, ...] = (
    World("school", "🏫", "Flight school", 0, (
        _race("flight_school", "🏫", "Flight school"),
        _race("first_flight", "⭕", "First flight"),
        _race("up_and_down", "↕", "Up and down"),
    )),
    World("rings", "🏁", "Ring racing", 4, (
        _race("zig_zag", "〰", "Zig-zag"),
        _race("square_loop", "🔲", "Square loop"),
        _race("figure_eight", "♾", "Figure eight"),
    )),
    World("code", "🧩", "Code the drone", 8, tuple(
        Level(f"code:{c.id}", c.icon, c.title, {"cmd": "code", "action": "start", "level": c.id}) for c in coding.LEVELS
    )),
    World("fix", "🔧", "Fix the drone", 12, tuple(
        Level(f"fix:{f.id}", f.icon, f.title, {"cmd": "fix", "action": "start", "level": f.id}) for f in repair.LEVELS
    )),
    World("chase", "🎯", "Chase", 17, (
        _chase("walker", "Follow the walker"),
        _chase("bike", "Follow the cyclist"),
        _chase("car", "Follow the red car"),
    )),
    World("trail", "🗺", "Adventure trail", 22, tuple(
        Level(f"trail:{c.id}", c.icon, f"{k + 1}. {c.title}", {"cmd": "trail", "action": "start", "chapter": k + 1})
        for k, c in enumerate(trail.CHAPTERS)
    )),
    World("delivery", "📦", "Deliveries", 30, (
        Level("delivery:jobs", "📦", "Parcel pilot", {"cmd": "delivery", "action": "start"}),
    )),
)


@dataclass(frozen=True)
class Licence:
    id: str
    icon: str
    title: str
    worlds: tuple[str, ...]
    stage: str  # the 🧭 learning-path stage it opens for the grown-up (learn_path.STAGES id)
    blurb: str


LICENCES: tuple[Licence, ...] = (
    Licence("student", "🥉", "Student pilot", ("school",), "flying",
            "Can take off, fly through rings, and land on a pad."),
    Licence("pilot", "🥈", "Pilot", ("rings", "chase"), "knowing",
            "Flies fast and accurately, and can keep a moving target in the camera."),
    Licence("engineer", "🥇", "Drone engineer", ("code", "fix"), "control",
            "Programs missions and tunes a flight controller until it flies right."),
    Licence("designer", "🎓", "Autopilot designer", ("trail", "delivery"), "autonomy",
            "Navigates by map and compass, in wind and fog, and plans deliveries around no-fly zones."),
)


def _level_state(lv: Level, best: dict) -> dict:
    """Stars, the best result and how to earn the next star, in words."""
    kind, what = lv.id.split(":", 1)
    locked = False
    if kind == "race":
        t = best["race"].get(what)
        n = race.stars_for(what, t)
        two, three = race.TRACKS[what]["stars_s"]
        how = f"Finish for ⭐, under {two} s for ⭐⭐, under {three} s for ⭐⭐⭐."
        best_txt = f"Best {t:.1f} s" if t is not None else "Not finished yet"
    elif kind == "chase":
        pct = best["chase"].get(what)
        n = sum(pct >= s for s in chase.STAR_PCT) if pct is not None else 0
        a, b, c = (f"{s:g} %" for s in chase.STAR_PCT)
        how = f"Keep it in the camera's picture: {a} of the round for ⭐, {b} for ⭐⭐, {c} for ⭐⭐⭐."
        best_txt = f"Best {pct:.0f} % in view" if pct is not None else "Not played yet"
    elif kind == "trail":
        prog = best["trail"]
        k = trail.CHAPTER_IDS.index(what)
        n = int(prog["stars"].get(what, 0))
        locked = k + 1 > prog["unlocked"]
        ch = trail.CHAPTERS[k]
        how = f"⭐ for finishing, ⭐ for no crash (or no-fly zone), ⭐ for no 🆘 help and under {ch.par_s():.0f} s."
        bt = prog["best_s"].get(what)
        best_txt = (f"Best {bt:.0f} s" if bt is not None else "Not finished yet") if not locked else "Finish the chapter before it first"
    elif kind == "code":
        n = best["code"].get(what, 0)
        c = coding.BY_ID[what]
        how = f"Fly it with a program: finish for ⭐, {c.par} blocks or fewer for ⭐⭐, {c.best} for ⭐⭐⭐."
        best_txt = f"Best {'⭐' * n}" if n else "Not solved yet"
    elif kind == "fix":
        n = best["fix"].get(what, 0)
        how = "Fix it on the 1st test flight for ⭐⭐⭐, within 3 for ⭐⭐, later for ⭐."
        best_txt = f"Best {'⭐' * n}" if n else "Not fixed yet"
    else:  # delivery
        got = int(best["delivery"].get("delivered", 0) or 0)
        n = sum(got >= s for s in DELIVERY_STARS)
        a, b, c = DELIVERY_STARS
        how = f"Parcels delivered in one go: {a} for ⭐, {b} for ⭐⭐, {c} for ⭐⭐⭐."
        best_txt = f"Best {got} delivered (score {best['delivery'].get('score', 0)})" if got else "Not played yet"
    return {"id": lv.id, "icon": lv.icon, "title": lv.title, "start": lv.start, "stars": int(n), "how": how,
            "best": best_txt, "locked": locked}


def _bests() -> dict:
    """Every game's saved results, read once (small JSON files)."""
    return {"race": race.load_best_times(), "chase": chase.load_best(), "trail": trail.load_progress(),
            "delivery": delivery._load_best(), "code": coding.load_best(), "fix": repair.load_best()}


def total_stars() -> int:
    b = _bests()
    return sum(_level_state(lv, b)["stars"] for w in WORLDS for lv in w.levels)


def board() -> dict:
    """The world map: worlds in order, each with its levels' stars and whether it's open, plus the totals."""
    b = _bests()
    worlds = [(w, [_level_state(lv, b) for lv in w.levels]) for w in WORLDS]
    total = sum(lv["stars"] for _, lvs in worlds for lv in lvs)
    out = []
    for i, (w, lvs) in enumerate(worlds):
        got = sum(lv["stars"] for lv in lvs)
        is_open = total >= w.need or got > 0
        out.append({"id": w.id, "number": i + 1, "icon": w.icon, "title": w.title, "need": w.need, "open": is_open,
                    "stars": got, "max": 3 * len(lvs), "levels": lvs})
    nxt = next((w for w in out if not w["open"]), None)
    return {"worlds": out, "stars": total, "max": sum(w["max"] for w in out), "licences": licences(out),
            "next_world": {"title": nxt["title"], "need": nxt["need"], "number": nxt["number"]} if nxt else None,
            "coins": wallet.coins(), "star_coins": wallet.STAR_COINS}


def licences(worlds: list[dict] | None = None) -> list[dict]:
    """Each licence: earned (every level of its worlds has a ⭐), progress, and the learning-path stage it points to."""
    from .. import learn_path

    worlds = worlds if worlds is not None else board()["worlds"]
    by_id = {w["id"]: w for w in worlds}
    stages = {s.id: (i + 1, s) for i, s in enumerate(learn_path.STAGES)}
    out = []
    for lic in LICENCES:
        lvs = [lv for w in lic.worlds for lv in by_id[w]["levels"]]
        got = sum(lv["stars"] > 0 for lv in lvs)
        num, st = stages[lic.stage]
        out.append({"id": lic.id, "icon": lic.icon, "title": lic.title, "blurb": lic.blurb, "earned": got == len(lvs),
                    "levels": got, "of": len(lvs), "worlds": [by_id[w]["title"] for w in lic.worlds],
                    "stage": {"id": st.id, "number": num, "icon": st.icon, "title": st.title}})
    return out


def open_worlds(total: int) -> list[str]:
    """Titles of the worlds the star total alone opens (for the "🔓 World 3 is open!" moment)."""
    return [f"World {i + 1} · {w.icon} {w.title}" for i, w in enumerate(WORLDS) if total >= w.need]
