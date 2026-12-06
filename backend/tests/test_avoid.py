"""🧠 Sense-and-avoid while travelling (autonomy/avoid.py): no map, a forward depth camera. The ground is never an
obstacle, what it sees is remembered as 1 m cubes, it goes round thin things and over wide ones, it slows down in fog,
it won't move in the dark without its light, and flying blind ends in a crash."""

import json
import math

import numpy as np
import pytest

from backend.autonomy import avoid as A
from backend.autonomy.live import MissionSim
from backend.autonomy.world import Box
from backend.sim.config import get_preset
from backend.vision import conditions as weathermod

MAST_TRIP = (-300.0, 180.0)  # the Radio Mast (60 m tall, 1.6 m wide) stands right on the straight line


def trip(mode: str, goal=MAST_TRIP, weather: dict | None = None, limit_s: float = 120.0) -> tuple[MissionSim, str]:
    rt = MissionSim(get_preset("basic"), seed=1)
    rt.load_openworld(True)
    rt.cruise_m_s = 8.0
    if weather:
        rt.set_weather(**weather)
    rt.command("travel", x_m=goal[0], y_m=goal[1], mode=mode)
    tr = rt.travel
    rt.peak_m_s = 0.0
    while rt.state.time_s < limit_s:
        rt.advance(0.05)
        rt.peak_m_s = max(rt.peak_m_s, float(np.hypot(*rt.state.vel_m_s[:2])))
        if any(n.startswith(("💥", "💦")) for n in rt.notices):
            return rt, "crashed"
        if rt.travel is None:
            return rt, "arrived" if tr.phase == "arrived" else "stopped"
    return rt, "timeout"


def test_the_ground_is_not_an_obstacle_and_far_things_are_not_seen():
    rng = np.random.default_rng(0)
    cam = np.array([0.0, 0.0, 15.0])
    d, _ = A.depth_view(cam, 0.0, [], rng)  # flat open ground, looking level
    assert len(A.depth_points(d, cam, 0.0)) == 0  # no phantom obstacles from the ground (or the noise)
    wall = Box(20.0, 21.0, -10.0, 10.0, 30.0)
    d, _ = A.depth_view(cam, 0.0, [wall], rng)
    pts = A.depth_points(d, cam, 0.0)
    err = np.abs(pts[:, 0] - 20.0)  # the wall, where it really is (stereo error at 20 m: σ 0.8 m)
    assert len(pts) > 100 and np.median(err) < 0.8 and err.max() < 4 * A.STEREO_SIGMA_K * 30.0 ** 2
    far = Box(50.0, 51.0, -10.0, 10.0, 30.0)
    assert len(A.depth_points(A.depth_view(cam, 0.0, [far], rng)[0], cam, 0.0)) == 0  # beyond its 30 m reach
    # fog cuts how far it sees, night without the light sees nothing
    assert A.sensor_range_m(weathermod.Conditions("day", 40.0, "none", False)) < 20.0
    assert A.sensor_range_m(weathermod.Conditions("night", None, "none", False)) == 0.0
    assert A.sensor_range_m(weathermod.Conditions("night", None, "none", True)) == 10.0


def test_memory_keeps_what_it_saw_twice_and_measures_the_way_ahead():
    m = A.Memory()
    post = np.array([[10.2, 0.3, 15.0], [10.4, 0.1, 16.0]])
    m.add(post, 0.0)
    assert len(m.points()) == 0  # one sighting could be noise
    m.add(post, 0.1)
    assert len(m.points()) == 2
    assert m.free_along(np.zeros(2), 15.0, 0.0) == pytest.approx(10.5, abs=0.6)
    assert m.free_along(np.zeros(2), 15.0, math.pi / 2) == math.inf  # nothing that way
    assert m.free_along(np.zeros(2), 30.0, 0.0) == math.inf  # well above it
    width, top = m.blocking(np.zeros(2), 0.0, 10.0)
    assert width <= 2.0 and top == pytest.approx(17.0)  # the top of its highest cube
    m.add(np.zeros((0, 3)), 0.1 + A.MEMORY_S + 1.0)
    assert len(m.points()) == 0  # forgotten after a while


def test_eyes_only_goes_round_the_mast_blind_hits_it_map_flies_round_it():
    rt, out = trip("sense")
    assert out == "arrived"
    tr_events = [n for n in rt.notices if "going round" in n]
    assert tr_events, rt.notices[-10:]
    assert math.hypot(rt.state.pos_m[0] - MAST_TRIP[0], rt.state.pos_m[1] - MAST_TRIP[1]) < 1.5
    _, out = trip("blind")
    assert out == "crashed"
    rt, out = trip("map")
    assert out == "arrived"


def test_fog_slows_it_down_and_the_dark_stops_it():
    clear_rt, out = trip("sense", goal=(-120.0, 0.0))
    assert out == "arrived"
    fog_rt, out = trip("sense", goal=(-120.0, 0.0), weather={"fog_m": 40.0})
    assert out == "arrived" and clear_rt.peak_m_s > 7.5  # sees 30 m: full speed
    assert fog_rt.peak_m_s < clear_rt.peak_m_s - 1.5  # sees 13 m: slow enough to stop within what it can see
    rt, out = trip("sense", goal=(-120.0, 0.0), weather={"light": "night", "led": False}, limit_s=25.0)
    assert rt.travel is not None and rt.travel.reach_m == 0.0
    assert out == "timeout" and math.hypot(*rt.state.pos_m[:2]) < 3.0  # climbed, then waited: it can't see


def test_travel_mode_command_snapshot_and_voice():
    rt = MissionSim(get_preset("basic"))
    assert "eyes only" in rt.command("travel_mode", mode="sense")
    rt.load_openworld(True)
    rt.command("travel", x_m=50.0, y_m=0.0)
    assert isinstance(rt.travel, A.SenseTraveller)
    for _ in range(80):
        rt.advance(0.05)
    snap = rt.snapshot()
    assert snap["travel_mode"] == "sense" and snap["travel"]["sense"]["mode"] == "sense"
    json.dumps(snap)
    with pytest.raises(ValueError):
        rt.command("travel_mode", mode="psychic")
    from backend.voice.commands import quick_parse
    assert quick_parse("eyes only") == [{"action": "travel_mode", "mode": "sense"}]
    assert quick_parse("use the map") == [{"action": "travel_mode", "mode": "map"}]


def test_lab_experiment_eyes_vs_blind():
    from backend.experiments import get_experiment
    E = get_experiment("sense_and_avoid")
    r = E.run({"scenario": "water_tower", "mode": "sense", "weather": "clear", "speed_m_s": 8.0}, seed=1)
    m = r.metrics
    assert m["outcome"] == "arrived" and m["n_round"] >= 1 and m["min_clearance_m"] > 2.0 and m["seen_cubes"] > 20
    assert {p["id"] for p in r.plots} == {"map", "alt", "clear", "film"}
    json.dumps(r.to_dict())
    r = E.run({"scenario": "water_tower", "mode": "blind", "weather": "clear", "speed_m_s": 8.0}, seed=1)
    assert r.metrics["outcome"] == "crashed"
