"""🧩 Code the drone, 🔧 fix the drone, 💡 why cards, 🪪 licences: in the live sim."""

import json

import pytest

from backend.autonomy.live import MissionSim
from backend.games import chase, coding, delivery, race, repair, trail, why, worlds
from backend.sim.config import get_preset


@pytest.fixture(autouse=True)
def tmp_files(tmp_path, monkeypatch):
    monkeypatch.setattr(race, "BEST_TIMES_FILE", tmp_path / "race.json")
    monkeypatch.setattr(chase, "BEST_FILE", tmp_path / "chase.json")
    monkeypatch.setattr(trail, "PROGRESS_FILE", tmp_path / "trail.json")
    monkeypatch.setattr(delivery, "BEST_FILE", tmp_path / "delivery.json")
    monkeypatch.setattr(coding, "BEST_FILE", tmp_path / "code.json")
    monkeypatch.setattr(repair, "BEST_FILE", tmp_path / "fix.json")


def B(kind, n=None, body=None):
    b = {"kind": kind}
    if n is not None:
        b["n"] = n
    if body is not None:
        b["body"] = body
    return b


SOLUTIONS = {  # the shortest program for each level (its ⭐⭐⭐)
    "straight": [B("takeoff"), B("forward", 9), B("land")],
    "corner": [B("takeoff"), B("forward", 6), B("turn_left", 90), B("forward", 6), B("land")],
    "over": [B("takeoff"), B("forward", 4), B("up", 2), B("forward", 4), B("down", 2), B("forward", 3), B("land")],
    "square": [B("takeoff"), B("repeat", 4, [B("forward", 4), B("turn_left", 90)]), B("land")],
    "stairs": [B("takeoff"), B("repeat", 3, [B("forward", 3), B("up", 1)]), B("land")],
}


def run_until(rt, done, max_s):
    for _ in range(int(max_s / 0.02)):
        rt.advance(0.02)
        if done():
            return True
    return False


def test_program_checks_and_counts():
    prog = coding.check_program(SOLUTIONS["square"])
    assert coding.count_blocks(prog) == 5 and coding.uses_repeat(prog)
    steps = coding.unroll(prog)
    assert len(steps) == 1 + 8 + 1 and steps[1][0] == (1, 0) and steps[2][0] == (1, 1)
    for bad, words in [([], "empty"), ([B("jump")], "Unknown"), ([B("forward", 99)], "use 1 to 20"),
                       ([B("repeat", 3, [])], "needs blocks"), ([B("forward")] * 41, "more than 40")]:
        with pytest.raises(coding.ProgramError, match=words):
            coding.check_program(bad)
    assert coding.stars_for(coding.BY_ID["square"], True, 10) == 2 and coding.stars_for(coding.BY_ID["square"], True, 5) == 3
    assert coding.stars_for(coding.BY_ID["square"], False, 5) == 0


@pytest.mark.parametrize("level", list(SOLUTIONS))
def test_every_code_level_is_solved_by_its_short_program(level):
    rt = MissionSim(get_preset("basic"))
    rt.command("code", action="start", level=level)
    rt.command("code", action="run", program=SOLUTIONS[level])
    assert run_until(rt, lambda: rt.code.result is not None, 90), rt.code.run.message
    res = rt.code.result
    assert res["finished"], (res, rt.race.next_ring)
    assert res["stars"] == 3
    assert coding.load_best()[level] == 3
    assert rt.why and rt.why["icon"] == "🧠"
    assert race.load_best_times() == {}  # a program's lap is never a race best time


def test_a_buggy_program_gets_a_bug_card():
    rt = MissionSim(get_preset("basic"))
    rt.command("code", action="start", level="straight")
    rt.command("code", action="run", program=[B("forward", 9), B("land")])  # forgot to take off
    assert run_until(rt, lambda: rt.code.result is not None, 5)
    assert rt.code.run.status == "error" and "take off first" in rt.code.run.message
    assert rt.why["icon"] == "🐞" and rt.code.result["stars"] == 0
    rt.command("code", action="run", program=[B("takeoff"), B("forward", 7), B("land")])  # both rings, lands short of the pad
    assert run_until(rt, lambda: rt.code.result is not None, 40)
    assert not rt.code.result["finished"] and rt.code.result["missed_ring"] is None  # rings ok, missed the pad
    assert "missed the pad" in rt.why["text"]


def test_long_program_gets_the_loop_card():
    rt = MissionSim(get_preset("basic"))
    rt.command("code", action="start", level="stairs")
    prog = [B("takeoff")] + [B("forward", 3), B("up", 1)] * 3 + [B("land")]
    rt.command("code", action="run", program=prog)
    assert run_until(rt, lambda: rt.code.result is not None, 90)
    assert rt.code.result["finished"] and rt.code.result["stars"] == 2
    assert rt.why["icon"] == "🔁"


GOOD = {"wobbly": 8.0, "lazy": 1.0, "windy": 1.0, "heavy": 1.5}
WRONG_WAY = {"wobbly": 2.0, "lazy": 2.5, "windy": None, "heavy": 2.0}  # past the sweet spot: fails the other way


def fly_test(rt):
    rt.command("fix", action="test")
    assert run_until(rt, lambda: rt.repair.result is not None, 30)
    return rt.repair.result


@pytest.mark.parametrize("level", list(GOOD))
def test_each_broken_drone_fails_then_its_fix_passes(level):
    rt = MissionSim(get_preset("basic"))
    rt.command("fix", action="start", level=level)
    r = fly_test(rt)
    assert not r["passed"] and r["way"] == ("down" if level == "wobbly" else "up"), r
    assert r["tries"] == 0  # testing the broken drone to see the problem is free
    if WRONG_WAY[level] is not None:
        rt.command("fix", action="set", value=WRONG_WAY[level])
        r = fly_test(rt)
        assert not r["passed"] and r["way"] == ("up" if level == "wobbly" else "down"), r
    rt.command("fix", action="set", value=GOOD[level])
    r = fly_test(rt)
    assert r["passed"], r
    assert r["stars"] == (3 if WRONG_WAY[level] is None else 2)
    assert repair.load_best()[level] == r["stars"]
    assert r["graph"]["v"] and len(r["graph"]["t"]) == len(r["graph"]["v"])


def test_the_broken_controller_survives_a_reset_and_ends_with_the_level():
    rt = MissionSim(get_preset("basic"))
    rt.command("fix", action="start", level="windy")
    assert rt.sim.controller.vel_pids[0].ki == 0.0 and rt.env.wind_speed_m_s == 8.0
    rt.reset()
    assert rt.sim.controller.vel_pids[0].ki == 0.0
    rt.command("race", track="first_flight")  # another scene: the level, its wind and its controller go
    assert rt.repair is None and rt.env.wind_speed_m_s == 0.0 and rt.sim.controller.vel_pids[0].ki > 0


def test_why_cards_from_real_numbers():
    assert why.stop_distance_m(4.0) == pytest.approx(16 / (2 * why.BRAKE_M_S2))
    c = why.race_card(0, 5.0, 20.0, [0.3, 0.5], [3.0, 6.0, 12.0], 0.9)
    assert c["icon"] == "🛑" and "2.7 m" in c["text"]
    assert {why.race_card(k, 5.0, 20.0, [0.3], [3.0, 6.0, 12.0], 0.9)["icon"] for k in range(4)} == {"🛑", "↗", "🎯", "⏱"}
    assert why.crash_card("splash", 1, 0)["icon"] == "💦"
    assert why.crash_card("crash", 0.5, 3.0)["icon"] == "⬇"
    assert why.crash_card("crash", 4.0, 0.0)["title"].startswith("It hit at 4.0")


def test_a_hand_flown_race_gives_a_why_card():
    from backend.tests.test_race import fly_track

    rt = MissionSim(get_preset("basic"))
    rt.load_race("first_flight")
    fly_track(rt)
    assert rt.race.finish_s is not None and rt.why is not None and rt.why["n"] == 1


def test_licences_follow_the_worlds(tmp_path):
    lic = {x["id"]: x for x in worlds.licences()}
    assert not lic["student"]["earned"] and lic["student"]["of"] == 3 and lic["student"]["stage"]["number"] == 1
    race.BEST_TIMES_FILE.write_text(json.dumps({"flight_school": 30.0, "first_flight": 20.0, "up_and_down": 30.0}))
    lic = {x["id"]: x for x in worlds.licences()}
    assert lic["student"]["earned"] and not lic["pilot"]["earned"]
    coding.save_best("straight", 3)
    repair._save_best("lazy", 2)
    b = worlds.board()
    assert b["stars"] == 4 + 3 + 2 and len(b["worlds"]) == 7 and b["max"] == 3 * (3 + 3 + 5 + 4 + 3 + 8 + 1)
    assert next(w for w in b["worlds"] if w["id"] == "code")["open"]  # has a star
    from backend.games import wallet

    assert wallet.new_licences(["student"]) == ["student"] and wallet.new_licences(["student"]) == []


def test_why_cards_have_a_short_version_for_kids():
    cards = [why.race_card(k, 5.0, 20.0, [0.3], [3.0, 6.0, 12.0], 0.9) for k in range(4)]
    cards += [why.crash_card(*a) for a in [("splash", 1, 0), ("crash", 0.5, 3.0), ("crash", 4.0, 0.0)]]
    res = {"blocks": 9, "par": 10, "best_blocks": 5, "finished": True, "repeat": False}
    cards += [why.code_card(res, "Square"), why.code_card({**res, "finished": False, "missed_ring": 2}, "Square")]
    for c in cards:
        assert len(c["short"].split()) <= 25 and len(c["short"]) < len(c["text"]), c


def test_saves_can_go_to_another_folder(tmp_path):
    import subprocess
    import sys

    out = subprocess.run([sys.executable, "-c", "from backend.games import race, wallet; print(race.BEST_TIMES_FILE.parent, wallet.WALLET_FILE.parent)"],
                         capture_output=True, text=True, env={"DRONELAB_SAVE_DIR": str(tmp_path), "PATH": ""}, check=True)
    assert out.stdout.split() == [str(tmp_path)] * 2
