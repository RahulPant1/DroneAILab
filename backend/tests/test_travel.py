"""🚁 Travel in the open world (backend/autonomy/travel.py) and 🪙 coins."""

from __future__ import annotations

import math

from backend.autonomy import openworld as W
from backend.autonomy import travel as T
from backend.autonomy.live import MissionSim
from backend.sim.config import get_preset


def test_plan_flies_over_houses_and_round_the_mast():
    p = T.plan((0.0, 0.0), (130.0, 205.0), W.boxes_near)
    assert p.tallest and p.cruise_alt_m >= p.tallest_m + T.CLEARANCE_M - 1e-9
    m = T.plan((0.0, 0.0), (-250.0, 140.0), W.boxes_near)
    assert "the Radio Mast" in m.detours and m.cruise_alt_m <= T.MAX_CRUISE_M
    beside = T.plan((0.0, 0.0), (-250.0, 150.0), W.boxes_near)  # asked for the mast itself: it stops beside it
    assert math.dist(beside.route[-1], (-250.0, 150.0)) > T.DETOUR_M


def _fly(goal, label, from_ground=True):
    m = MissionSim(get_preset("basic"))
    m.command("openworld", on=True)
    m.command("cruise", speed_m_s=8)
    assert "Flying to" in m.command("travel", x_m=goal[0], y_m=goal[1], label=label)
    for _ in range(2000):
        m.advance(0.05)
        if m.travel is None:
            break
    return m


def test_travel_arrives_without_hitting_anything():
    m = _fly((-250.0, 140.0), "the mast")
    assert m.travel is None and m.pilot.sp.armed and "Arrived" in m.pilot.message
    assert math.dist(m.state.pos_m[:2], (-250.0, 140.0)) < 0.8


def test_a_trip_to_a_landmark_collects_its_star():
    m = _fly((130.0, 215.0), "the Windmill")
    assert "star_windmill" in m.coins_got and m.coin_score >= W.STAR_VALUE


def test_any_key_takes_over_and_long_clicks_travel():
    m = MissionSim(get_preset("basic"))
    m.command("openworld", on=True)
    m.command("takeoff", alt_m=3)
    for _ in range(60):
        m.advance(0.05)
    assert "Flying to" in m.command("goto_point", x_m=200.0, y_m=0.0)
    assert m.travel is not None
    m.command("sticks", forward=1.0)
    assert m.travel is None and m.pilot.mode == "hover"
