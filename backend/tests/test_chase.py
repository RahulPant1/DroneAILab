"""🎯 Chase (games/chase.py + autonomy/tracking.py): the target keeps to the roads, the camera sees it (unless something
is in the way), the Kalman filter learns its speed and keeps predicting, the follow autopilot keeps up when it's told
the speed, and the game scores what the camera actually saw."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from backend.autonomy import openworld as W
from backend.autonomy import tracking as T
from backend.autonomy.live import MissionSim
from backend.autonomy.world import Box
from backend.games import chase as C
from backend.sim.config import get_preset


@pytest.fixture(autouse=True)
def best_file(tmp_path, monkeypatch):
    f = tmp_path / "chase_best.json"
    monkeypatch.setattr(C, "BEST_FILE", f)
    return f


def run(rt: MissionSim, seconds: float) -> None:
    for _ in range(int(round(seconds / 0.05))):
        rt.advance(0.05)


def fake(x, y, z, yaw=0.0, on_ground=False):
    return SimpleNamespace(pos_m=np.array([x, y, z], float), vel_m_s=np.zeros(3), on_ground=on_ground,
                           euler_rad=lambda: (0.0, 0.0, yaw))


@pytest.mark.parametrize("kind", ["walker", "car"])
def test_the_target_keeps_to_the_roads_and_turns_at_crossroads(kind):
    m = T.RoadMover(kind, seed=1)
    worst, far = 0.0, 0.0
    for _ in range(int(400 / 0.05)):
        m.step(0.05)
        x, y = m.pos
        worst = max(worst, float(W.road_distance(np.array([x]), np.array([y]))[0]))
        far = max(far, math.hypot(x, y))
    assert worst < m.kind.lane_m + 0.6  # in its lane, never off the road
    if kind == "car":
        assert len(m.turns) >= 4 and any(t != "straight" for t in m.turns)
        assert far < T.HOME_BIAS_M + 2 * W.ROAD_SPACING_M  # it heads back toward home: it stays round here


def test_camera_sees_the_car_and_finds_where_it_is_unless_a_tree_is_in_the_way():
    m = T.RoadMover("car", seed=1)
    for _ in range(100):
        m.step(0.05)
    p = m.pos
    back = -m.vel / np.linalg.norm(m.vel)
    cam = np.array([*(p + 14 * back), 12.0])
    yaw, pitch = T.aim(cam, p, 0.75)
    view = T.look(cam, yaw, pitch, [], m.box())
    d = T.detect(view["rgb"])
    assert d is not None and d["pixels"] > 30
    g = T.geolocate(d["u"], d["v"], cam, yaw, pitch, 0.75)
    assert math.hypot(g[0] - p[0], g[1] - p[1]) < 1.0
    # a 12 m tree half-way between them hides it
    mid = (cam[:2] + p) / 2
    tree = Box(mid[0] - 1.5, mid[0] + 1.5, mid[1] - 1.5, mid[1] + 1.5, 12.0)
    assert T.detect(T.look(cam, yaw, pitch, [tree], m.box())["rgb"]) is None
    # nothing red in the countryside on its own
    assert T.detect(T.look(cam, yaw, pitch, T.scene_boxes(*cam[:2]), None)["rgb"]) is None


def test_tracker_learns_the_speed_keeps_predicting_and_gives_up():
    rng = np.random.default_rng(0)
    trk = T.Tracker()
    v = np.array([6.0, -2.0])
    for k in range(40):  # 4 s of sightings, 0.5 m noise
        t = 0.1 * k
        trk.update(t, np.array([10.0, 5.0]) + v * t + rng.normal(0, 0.5, 2), 0.5)
    assert np.allclose(trk.velocity, v, atol=0.5) and trk.state(3.9) == "tracking"
    assert trk.update(4.0, (500.0, 500.0), 0.5) is False  # a wild sighting is not believed
    t = 6.0  # hidden for 2 s: it keeps going at the speed it learned
    trk.predict_to(t)
    assert trk.state(t) == "coasting"
    assert np.linalg.norm(trk.position(t) - (np.array([10.0, 5.0]) + v * t)) < 1.5
    assert trk.state(3.9 + T.LOST_AFTER_S + 0.1) == "lost" and trk.note_lost(8.1) and not trk.note_lost(8.2)


def test_follow_with_speed_keeps_up_with_the_car_position_only_does_not():
    out = {}
    for method in ("ff", "chase"):
        rt = MissionSim(get_preset("basic"))
        rt.command("chase", action="start", kind="car", method=method)
        assert rt.openworld and rt.chase.phase == "intro"
        rt.command("takeoff", alt_m=8)
        run(rt, 5)
        assert rt.chase.phase == "on"  # it set off when the drone took off
        rt.command("chase", action="follow")
        run(rt, 40)
        ch = rt.chase
        assert ch.phase == "on" and ch.used_autopilot
        out[method] = (100 * ch.in_view_s / ch.time_s, float(np.mean(ch.dist_err[-150:])), ch.track_err)
    pct, err, trk = out["ff"]
    assert pct > 80 and err < 4.0 and np.mean(trk) < 1.5
    assert out["chase"][0] < pct - 20 and out["chase"][1] > 20  # 3 m/s can't keep up with 8 m/s


def test_sticks_take_the_controls_back_and_spotlight_turns_the_nose():
    rt = MissionSim(get_preset("basic"))
    rt.command("chase", action="start", kind="walker")
    rt.command("takeoff", alt_m=8)
    run(rt, 6)
    rt.command("chase", action="follow")
    run(rt, 3)
    rt.command("sticks", forward=1.0)
    assert rt.chase.mode == "you" and any("controls" in n for n in rt.notices)
    rt.command("sticks", forward=0.0)
    rt.command("target", x_m=float(rt.state.pos_m[0]), y_m=float(rt.state.pos_m[1]), alt_m=8.0)
    run(rt, 4)  # 🔦 spotlight: hovering, the nose follows the walker
    tr = rt.chase.tracker
    assert tr.state(rt.state.time_s) == "tracking"
    p = tr.position(rt.state.time_s)
    want = math.atan2(p[1] - rt.state.pos_m[1], p[0] - rt.state.pos_m[0])
    yaw = float(rt.state.euler_rad()[2])
    assert abs((yaw - want + math.pi) % (2 * math.pi) - math.pi) < math.radians(15)


def test_round_scores_what_the_camera_saw_and_saves_the_best(best_file):
    ch = C.Chase("walker", seed=1, round_s=6.0)
    ch.step(fake(0, 0, 0, on_ground=True), np.zeros(3), 0.0, False, 0.02, 0.0)
    assert ch.phase == "intro"  # waits for take-off
    t = 0.0
    while ch.phase != "done":  # hover over the road behind the walker, looking at it
        t += 0.02
        p = ch.mover.pos
        cam = np.array([p[0], p[1] - 9.0, 8.0])
        yaw = math.atan2(9.0, 0.0)
        ch.step(fake(*cam, yaw=yaw), cam, yaw, True, 0.02, t)
    db = ch.debrief
    assert db["reason"] == "time" and db["pct"] > 85 and db["stars"] == 3 and db["counts"]
    assert json.loads(best_file.read_text())["walker"] == db["pct"]
    # an autopilot round never counts
    ch2 = C.Chase("walker", seed=1, round_s=1.0)
    ch2.step(fake(0, 0, 5), np.array([0, 0, 5.0]), 0.0, True, 0.02, 0.0)
    ch2.set_mode("follow")
    for k in range(60):
        ch2.step(fake(0, 0, 5), np.array([0, 0, 5.0]), 0.0, True, 0.02, 0.02 * (k + 1))
    assert ch2.debrief["counts"] is False and ch2.debrief["stars"] == 0


def test_too_close_to_a_person_is_a_mistake():
    ch = C.Chase("walker", seed=1)
    ch.step(fake(0, 0, 5), np.array([0, 0, 5.0]), 0.0, True, 0.02, 0.0)
    for k in range(20):
        x, y = ch.mover.pos
        ch.step(fake(x + 2.0, y, 3.0), np.array([x + 2.0, y, 3.0]), 0.0, True, 0.02, 0.02 * (k + 1))
    assert ch.too_close_n == 1  # counted once per visit, not every step
    assert any(e[1] == "close" for e in ch.events)


def test_crash_ends_the_chase_and_other_scenes_end_it(best_file):
    rt = MissionSim(get_preset("basic"))
    rt.command("chase", action="start", kind="car")
    rt.command("takeoff", alt_m=5)
    run(rt, 4)
    rt.state.pos_m[:] = (130.0, 213.0, 5.0)  # into the Windmill
    run(rt, 0.5)
    assert rt.chase.phase == "done" and rt.chase.debrief["reason"] == "crash" and not best_file.exists()
    rt.command("race", track="first_flight")
    assert rt.chase is None
    rt.command("chase", action="start", kind="bike")
    rt.command("trail", action="start")
    assert rt.chase is None and rt.trail is not None
    with pytest.raises(ValueError):
        rt.command("chase", action="follow")


def test_chase_voice_phrases():
    from backend.voice.commands import VoiceError, check, quick_parse, to_messages
    assert quick_parse("chase the bike") == [{"action": "chase", "do": "start", "target": "bike"}]
    assert quick_parse("follow it") == [{"action": "chase", "do": "follow"}]
    assert quick_parse("i ll fly") == [{"action": "chase", "do": "you"}]
    ctx = {"flying": True, "wingmen": 0, "chase": False, "scene": "x", "course": None, "race": None}
    with pytest.raises(VoiceError):
        check({"action": "chase", "do": "follow"}, ctx)
    a = check({"action": "chase", "do": "start", "target": "walker"}, ctx)
    assert to_messages(a, None) == [{"cmd": "chase", "action": "start", "kind": "walker"}]


def test_lab_experiment_compares_the_two_ways():
    from backend.experiments import get_experiment
    r = get_experiment("target_tracking").run({"target": "walker", "method": "ff", "duration_s": 30, "sensors": "off"}, seed=2)
    m = r.metrics
    assert m["in_view_pct"] > 70 and m["base_in_view_pct"] > 50  # a walker is slow enough for both
    assert len(r.telemetry["dist_m"]) == len(r.telemetry["t_s"]) > 200
    assert {p["id"] for p in r.plots} == {"map", "distance", "tracker"}
    json.dumps(r.to_dict())
