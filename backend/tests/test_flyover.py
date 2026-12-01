"""🧗 Going over things: the 3D lidar, the height map, the energy model, and go-to outside the walls."""

import math

import numpy as np
import pytest

from backend.autonomy import flyover as F
from backend.autonomy.explore import FLY_ALT_M, run_goto
from backend.autonomy.live import MissionSim
from backend.autonomy.world import Box
from backend.sim.config import get_preset


def test_cast3d_sees_over_low_and_into_tall_boxes():
    wall = Box(3.0, 3.2, -5, 5, 4.0)
    az = np.zeros(3)
    el = np.radians([0.0, 30.0, 60.0])
    r = F.cast3d([wall], 0.0, 0.0, 1.5, az, el)
    assert r[0] == pytest.approx(3.0, abs=1e-6)  # level beam hits the face
    assert r[1] == pytest.approx(3.0 / math.cos(math.radians(30)), abs=1e-6)  # still below the top (1.5 + 1.73 < 4)
    assert r[2] == F.RANGE_M  # goes over the top
    down = F.cast3d([], 0.0, 0.0, 1.5, np.zeros(1), np.radians([-30.0]))
    assert down[0] == pytest.approx(3.0, abs=1e-6)  # reaches the ground


def test_height_map_learns_the_top_only_when_a_beam_passes_above():
    hm = F.HeightMap(-1.0, -6.0, 40, 60, 0.2)
    wall = Box(3.0, 3.2, -5, 5, 4.0)
    az, el = F.ring_directions()
    r = F.cast3d([wall], 0.0, 0.0, 1.5, az, el)
    ground = np.where(np.sin(el) < 0, 1.5 / np.maximum(-np.sin(el), 1e-9), np.inf)
    hm.integrate(0.0, 0.0, 1.5, az, el, r, ground)
    i, j = int((3.1 + 1.0) / 0.2), int((0.0 + 6.0) / 0.2)
    assert 3.5 < hm.top[i, j] <= 4.0 and hm.pass_z[i, j] > hm.top[i, j]  # top known
    need = hm.need_alt(FLY_ALT_M, 0.45)
    assert need[i, j] >= hm.top[i, j] + F.CLEAR_ABOVE_M - 1e-9
    # a wall taller than any beam can reach over: top unknown -> can't go over
    hm2 = F.HeightMap(-1.0, -6.0, 40, 60, 0.2)
    tall = Box(3.0, 3.2, -5, 5, 40.0)
    hm2.integrate(0.0, 0.0, 1.5, az, el, F.cast3d([tall], 0.0, 0.0, 1.5, az, el), ground)
    assert not np.isfinite(hm2.need_alt(FLY_ALT_M, 0.45)[i, j])


def test_energy_climbing_costs_more_than_level():
    e = F.Energy(mass_kg=1.0, hover_w=120.0, cruise_m_s=1.5)
    assert e.climb_j_m > 1.5 * e.level_j_m  # 1 m up ~ 1.75 m level for this drone
    assert e.route_j(10, 0, 0) == pytest.approx(800.0)


def test_planner_goes_over_a_short_wall_but_around_when_the_detour_is_short():
    need = np.full((30, 30), FLY_ALT_M)
    need[15, :] = 4.8  # a wall you can climb over...
    e = F.Energy()
    cells, _ = F.plan_over(need.copy(), (5, 15), (25, 15), 0.4, e)
    assert any(need[c] > 4 for c in cells)  # ...and no way around: over it
    need[15, 12:18] = FLY_ALT_M  # a gap right on the way
    cells, _ = F.plan_over(need.copy(), (5, 15), (25, 15), 0.4, e)
    assert all(need[c] <= FLY_ALT_M for c in cells)
    assert F.plan_over(need.copy(), (5, 15), (25, 15), 0.4, e, allow_climb=False) is not None


def test_altitude_profile_stays_up_between_close_climbs():
    pts = [(float(x), 0.0) for x in range(10)]
    needs = [1.5, 5, 1.5, 1.5, 5, 1.5, 1.5, 1.5, 1.5, 1.5]
    alts = F.altitude_profile(pts, needs, 1.5)
    assert alts[2] == alts[3] == 5  # 3 m between the two walls: stays up
    assert alts[-1] == 1.5


@pytest.mark.parametrize("mode,expect", [("flat", "unreachable"), ("over", "arrived"), ("3d", "arrived")])
def test_goto_outside_the_building(mode, expect):
    r, ex = run_goto("rooms", (24.0, 6.0), mode, 8.0, max_s=90)
    assert ex.phase == expect, [e["message"] for e in ex.events]
    assert ex.min_clear_m > 0.1  # never touched anything
    if mode != "flat":
        assert max(r.telemetry["z_m"]) > 4.0  # it went over the 4 m walls
        assert math.dist(r.telemetry_xy_end if hasattr(r, "telemetry_xy_end") else (r.telemetry["x_m"][-1], r.telemetry["y_m"][-1]), (24.0, 6.0)) < 0.6
    if mode == "3d":
        assert ex.route_info["climbed"] and ex.route_info["route"]["energy_j"] >= 0


def test_3d_goes_around_through_a_door_when_that_is_cheaper():
    r, ex = run_goto("rooms", (13.0, 3.0), "3d", max_s=60)
    assert ex.phase == "arrived" and max(r.telemetry["z_m"]) < 3.0


def test_live_goto_outside_and_flat_refused():
    rt = MissionSim(get_preset("basic"))
    rt.command("explore", world="rooms")
    with pytest.raises(ValueError):
        rt.start_goto(24.0, 6.0, "flat")
    assert "3D lidar" in rt.command("goto_point", x_m=24.0, y_m=6.0, mode="3d")
    for _ in range(int(45 / 0.05)):
        rt.advance(0.05)
        if rt.explore_phase in ("arrived", "crashed", "unreachable"):
            break
    assert rt.explore_phase == "arrived", rt.notices[-3:]
    snap = rt.snapshot()["explore"]
    assert snap["route"]["climbed"]
