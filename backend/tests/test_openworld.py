"""🌍 The open world (backend/autonomy/openworld.py) and sport-mode cruising (pilot.py)."""

from __future__ import annotations

import math

import numpy as np
from fastapi.testclient import TestClient

from backend.autonomy import openworld as W
from backend.autonomy.live import MissionSim
from backend.sim.config import get_preset
from backend.sim.pilot import MAX_RANGE_M, Sticks


def test_chunks_are_the_same_every_time_and_in_any_order():
    a = W.chunk(3, -2).to_dict()
    W.chunk.cache_clear()
    W.village_houses.cache_clear()
    W.chunk(4, -2)
    assert W.chunk(3, -2).to_dict() == a
    assert W.chunk(0, 0).surface.shape == (W.CELLS, W.CELLS)


def test_home_and_landmarks_are_clear_and_the_lighthouse_island_is_dry():
    assert W.boxes_near(0.0, 0.0, W.HOME_CLEAR_M - 1) == []
    s = W.surface_at(np.array([0.0]), np.array([0.0]))[0]
    assert s == W.GRASS
    for lm in W.LANDMARKS:
        near = [what for _, what in W.boxes_near(lm.x_m, lm.y_m, lm.clear_m - 1)]
        assert set(near) == {lm.name}, (lm.id, near)  # only the landmark itself: no trees or houses on it
    bx, by, _ = W.BIG_LAKE
    assert W.surface_at(np.array([bx]), np.array([by]))[0] != W.WATER
    assert W.surface_at(np.array([bx + 40.0]), np.array([by]))[0] == W.WATER


def test_the_world_has_villages_forests_lakes_and_roads():
    counts = np.zeros(8, int)
    trees = houses = 0
    for c in W.chunks_around(0.0, 0.0, 4):
        counts += np.bincount(c.surface.ravel(), minlength=8)
        trees += len(c.trees)
        houses += len(c.houses)
    share = counts / counts.sum()
    assert share[W.ROAD] > 0.02 and share[W.WATER] > 0.02 and share[W.FOREST] > 0.05
    assert trees > 500 and houses > 20


def test_collider_hits_below_the_top_only():
    c = W.Collider()
    assert c.hit(130.0, 215.0, 5.0) == "the Windmill"
    assert c.hit(130.0, 215.0, 20.0) is None
    assert c.hit(0.0, 0.0, 2.0) is None


def test_api_chunks():
    from backend import api
    cl = TestClient(api.app)
    assert len(cl.get("/api/openworld/chunks?cx=0&cy=0&r=1").json()) == 9
    assert cl.get("/api/openworld/chunks?cx=0&cy=0&r=7").status_code == 400
    assert cl.get("/api/openworld").json()["landmarks"][0]["id"] == "windmill"


def _flying(alt: float = 5.0) -> MissionSim:
    m = MissionSim(get_preset("basic"))
    m.command("openworld", on=True)
    m.command("takeoff", alt_m=alt)
    for _ in range(100):
        m.advance(0.05)
    return m


def test_open_world_lifts_the_range_and_a_course_brings_it_back():
    m = _flying()
    assert m.pilot.max_range_m == W.RANGE_M
    m.command("target", x_m=500.0)
    assert m.pilot.sp.x_m == 500.0
    m.command("race", track="first_flight")
    assert not m.openworld and m.pilot.max_range_m == MAX_RANGE_M


def test_flying_into_the_windmill_crashes():
    m = _flying()
    m.command("cruise", speed_m_s=8)
    m.command("target", yaw_rad=math.atan2(215.0, 130.0))
    for _ in range(60):
        m.advance(0.05)
    m.sim.state.pos_m[:2] = (110.0, 182.0)  # put it just short of the windmill, nose pointing at it
    m.pilot.sp.x_m, m.pilot.sp.y_m = 110.0, 182.0
    m.pilot.set_sticks(Sticks(forward=1))
    for _ in range(200):
        m.advance(0.05)
        if not m.pilot.sp.armed:
            break
    assert not m.pilot.sp.armed
    assert "Windmill" in m.pilot.message


def test_landing_on_water_is_a_splash():
    m = _flying(3.0)
    bx, by, _ = W.BIG_LAKE
    m.sim.state.pos_m[:2] = (bx + 40.0, by)
    m.pilot.sp.x_m, m.pilot.sp.y_m = bx + 40.0, by
    m.command("land")
    for _ in range(300):
        m.advance(0.05)
    assert "Splash" in m.pilot.message
    assert m.snapshot()["ground"] == "water"


def test_sport_mode_flies_at_the_asked_speed_and_stops():
    m = _flying()
    assert "8 m/s" in m.command("cruise", speed_m_s=8)
    m.pilot.set_sticks(Sticks(forward=1))
    for _ in range(200):
        m.advance(0.05)
    assert math.hypot(*m.state.vel_m_s[:2]) == __import__("pytest").approx(8.0, abs=0.4)
    m.pilot.set_sticks(Sticks())
    for _ in range(200):
        m.advance(0.05)
    assert math.hypot(*m.state.vel_m_s[:2]) < 0.1
    assert abs(m.state.pos_m[2] - 5.0) < 0.3
