"""🗺 Adventure trail (backend/games/trail.py): the route is flyable, the chapters link up, the rules are judged on the
true state, checkpoints catch crashes, "fly me there" is locked and 🆘 Help costs a star."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from backend.autonomy.live import TRAIL_LOCKED, MissionSim
from backend.games import trail as T
from backend.sim.config import get_preset


@pytest.fixture(autouse=True)
def progress_file(tmp_path, monkeypatch):
    f = tmp_path / "trail_progress.json"
    monkeypatch.setattr(T, "PROGRESS_FILE", f)
    return f


def run(rt: MissionSim, seconds: float) -> None:
    for _ in range(int(round(seconds / 0.05))):
        rt.advance(0.05)  # advance() catches up at most 0.1 s per call


def goto(rt: MissionSim, x: float, y: float, z: float, max_s: float = 120.0) -> None:
    rt.command("target", x_m=x, y_m=y, alt_m=z)
    t = 0.0
    while t < max_s and math.dist(rt.state.pos_m, (x, y, z)) > 0.6:
        run(rt, 0.5)
        t += 0.5


def fly_steps(rt: MissionSim) -> None:
    """A careful bot pilot: lines up on each gate and flies straight through, pops balloons from above."""
    if rt.state.on_ground:
        rt.command("takeoff", alt_m=3)
        run(rt, 4)
    for s in rt.trail.chapter.steps:
        if s.kind == "gate":
            goto(rt, *(s.xyz - 6 * s.normal))
            goto(rt, *(s.xyz + 3 * s.normal))
        elif s.kind == "balloon":
            goto(rt, s.x_m, s.y_m, max(s.z_m, 12.0))
            goto(rt, s.x_m, s.y_m, s.z_m)
        elif s.kind == "land":
            goto(rt, s.x_m, s.y_m, 12.0)
            goto(rt, s.x_m, s.y_m, 2.0)
            rt.command("land")
            run(rt, 6)
        else:
            goto(rt, *s.help_point(), 20.0)


def fake(x, y, z, vx=0.0, vy=0.0, on_ground=False):
    """A stand-in for the true state, for the game logic alone."""
    return SimpleNamespace(pos_m=np.array([x, y, z], float), vel_m_s=np.array([vx, vy, 0.0]), on_ground=on_ground,
                           euler_rad=lambda: (0.0, 0.0, 0.0))


def test_route_is_clear_and_chapters_link_up():
    assert T.check_route() == []
    for ch in T.CHAPTERS:
        for s in ch.steps:  # every checkpoint has a clear spot to put the drone down, close by
            x, y = T.clear_spot(s.x_m, s.y_m)
            assert T._clear(x, y) and math.hypot(x - s.x_m, y - s.y_m) < 25, (ch.id, s.label)
    for prev, nxt in zip(T.CHAPTERS, T.CHAPTERS[1:]):  # one journey: each chapter starts where the last one ended
        end = prev.steps[-1]
        assert math.hypot(nxt.start[0] - end.x_m, nxt.start[1] - end.y_m) < 15, nxt.id
    assert 1200 < sum(c.route_m() for c in T.CHAPTERS) < 1700


def test_gate_counts_only_through_the_middle_the_right_way():
    g = T.Step("gate", "G", "", 0.0, 0.0, 5.0, 0.0)  # flown through eastward
    assert g.gate_hit(np.array([-0.5, 1.0, 5.0]), np.array([0.5, 1.0, 5.0])) == pytest.approx(1.0)
    assert g.gate_hit(np.array([0.5, 0.0, 5.0]), np.array([-0.5, 0.0, 5.0])) is None  # backwards
    assert g.gate_hit(np.array([-0.5, 0.0, 9.0]), np.array([0.5, 0.0, 9.0])) is None  # over the top


def test_hidden_balloon_appears_only_when_close():
    tr = T.Trail()
    tr.progress["unlocked"] = 2
    tr.begin(1)  # compass legs
    assert all(s["x_m"] is None for s in tr.info()["chapter"]["steps"][:2])  # never sent before it's found
    s = tr.step
    tr.update(fake(*tr.chapter.start[:2], 5.0), 0.002, True)  # take off
    tr.update(fake(*tr.chapter.start[:2], 5.0), 0.002, True)
    assert tr.snapshot()["step"]["target"] is None and tr.snapshot()["step"]["leg"]["bearing_deg"] == 350.0
    tr.update(fake(s.x_m + 30, s.y_m, 7.0), 0.002, True)
    assert tr.snapshot()["step"]["target"] is not None and tr.run.leg_miss_m == [30.0]
    tr.update(fake(s.x_m, s.y_m, s.z_m), 0.002, True)  # pop
    assert tr.step_i == 1 and tr.events[-1][1] == "pop"


def test_no_fly_zone_entry_is_a_mistake():
    tr = T.Trail()
    tr.progress["unlocked"] = 5
    tr.begin(4)  # village detour
    name, zx, zy, zr = next(z for z in tr.zones if z[0] == "Upton Green")
    for x in np.linspace(zx + zr + 20, zx, 60):  # fly straight into the village centre
        tr.update(fake(x, zy, 20.0), 0.02, True)
    assert tr.run.zone_entries == 1 and tr.snapshot()["zone"] == "Upton Green"
    assert tr.stars()[1]["got"] is False  # not a clean flight


def test_locked_chapters_and_progress_file(progress_file):
    tr = T.Trail()
    with pytest.raises(ValueError):
        tr.begin(2)
    progress_file.write_text(json.dumps({"unlocked": 3, "stars": {"gate_road": 2, "nope": 3}}))
    p = T.load_progress()
    assert p["unlocked"] == 3 and p["stars"] == {"gate_road": 2}


def test_live_chapter_one_flown_to_the_end(progress_file):
    rt = MissionSim(get_preset("basic"))
    msg = rt.command("trail", action="start")
    assert "Chapter 1" in msg and rt.openworld and rt.state.on_ground
    with pytest.raises(ValueError, match="fly it yourself"):
        rt.command("travel", x_m=100.0, y_m=0.0)  # 🔒 no "fly me there" on the trail
    assert rt.command("goto_point", x_m=5.0, y_m=0.0) == TRAIL_LOCKED
    fly_steps(rt)
    tr = rt.trail
    assert tr.phase == "debrief" and tr.run.crashes == 0
    assert [s["got"] for s in tr.debrief["stars"]] == [True, True, True]
    assert len(tr.run.gate_miss_m) == 8 and max(tr.run.gate_miss_m) < 1.0
    saved = json.loads(progress_file.read_text())
    assert saved["unlocked"] == 2 and saved["stars"]["gate_road"] == 3
    # carry on in the air: chapter 2 starts right here, not back on the ground
    assert "Chapter 2" in rt.command("trail", action="next")
    assert not rt.state.on_ground and rt.trail.chapter.id == "compass_legs"


def test_crash_goes_back_to_the_last_checkpoint():
    rt = MissionSim(get_preset("basic"))
    rt.command("trail", action="start")
    rt.command("takeoff", alt_m=3)
    run(rt, 4)
    g = rt.trail.chapter.steps[0]
    goto(rt, *(g.xyz - 6 * g.normal))
    goto(rt, *(g.xyz + 3 * g.normal))
    assert rt.trail.step_i == 1 and rt.trail.checkpoint_label == "Gate 1"
    rt.state.pos_m[:] = (130.0, 213.0, 5.0)  # into the Windmill
    run(rt, 1.0)
    assert rt.trail.phase == "crashed" and rt.trail.run.crashes == 1
    run(rt, 2.5)
    assert rt.trail.phase == "flying" and rt.state.on_ground
    x, y, _ = rt.trail.respawn_pose
    assert math.hypot(rt.state.pos_m[0] - x, rt.state.pos_m[1] - y) < 0.1 and math.hypot(x - g.x_m, y - g.y_m) < 10
    assert any("Back at Gate 1" in n for n in rt.notices) and any("Windmill" in n for n in rt.notices)
    assert rt.trail.step_i == 1  # the gate already flown still counts


def test_help_flies_there_but_costs_the_third_star():
    rt = MissionSim(get_preset("basic"))
    rt.command("trail", action="start")
    assert rt.command("trail", action="help").startswith("🆘")
    assert rt.travel is not None and rt.trail.run.help_used
    run(rt, 30)
    g = rt.trail.chapter.steps[0]
    assert math.hypot(rt.state.pos_m[0] - g.x_m, rt.state.pos_m[1] - (g.y_m + 8)) < 1.0  # just before Gate 1
    assert rt.trail.stars()[2]["got"] is False


def test_wind_chapter_sets_the_wind_and_quitting_calms_it(progress_file):
    progress_file.write_text(json.dumps({"unlocked": 4}))
    rt = MissionSim(get_preset("basic"))
    rt.command("trail", action="start", chapter=4)
    assert rt.trail.chapter.id == "windy_valley"
    assert rt.env.wind_speed_m_s == pytest.approx(7.0)
    assert rt.env.wind_direction_deg == pytest.approx(0.0)  # from the west = blowing toward the east
    rt.command("trail", action="quit")
    assert rt.trail is None and rt.env.wind_speed_m_s == 0.0
    rt.command("trail", action="start", chapter=4)
    rt.command("race", track="first_flight")  # another scene ends the trail too
    assert rt.trail is None and rt.env.wind_speed_m_s == 0.0


def test_trail_voice_phrases():
    from backend.voice.commands import VoiceError, check, quick_parse
    assert quick_parse("adventure") == [{"action": "trail", "do": "start"}]
    assert quick_parse("next chapter") == [{"action": "trail", "do": "next"}]
    assert quick_parse("help me") == [{"action": "trail", "do": "help"}]
    ctx = {"flying": False, "wingmen": 0, "trail": False, "scene": "x", "course": None, "race": None}
    with pytest.raises(VoiceError):
        check({"action": "trail", "do": "next"}, ctx)
    assert check({"action": "trail", "do": "next"}, {**ctx, "trail": True})["do"] == "next"
