"""🔁 Loop closure (backend/vision/places.py): map tiles, place matching, the pose graph, and a flight."""

from __future__ import annotations

import math

import numpy as np
import pytest

from backend.sim.frames import quat_from_euler
from backend.vision import places as P
from backend.vision.flow import camera_rotation, surface_fn
from backend.vision.render import render


def _tile(x, y, h, yaw, tilt, cell, rng):
    R = camera_rotation(quat_from_euler(tilt, -tilt, yaw))
    img = render(P.PLACE_CAMERA, (x, y, h), R, rng=rng, ground_fn=surface_fn("openworld", 0.0))["rgb"].mean(axis=2)
    rng_m = h / -R[2, 2]
    return P.ortho_tile(img, R, rng_m, cell)[0]


def test_a_place_is_recognised_from_another_heading_and_height_and_others_are_not():
    rng = np.random.default_rng(0)
    cell = P.tile_cell_m(5.0)
    stored = _tile(20.0, 10.0, 5.0, 0.3, 0.0, cell, rng)
    d, q = P.match(stored, _tile(21.2, 9.4, 6.0, 2.8, 0.06, cell, rng), cell)  # turned 145°, 1 m higher, tilted
    assert q >= P.QUALITY_LOOP
    np.testing.assert_allclose(d, [1.2, -0.6], atol=0.06)
    assert P.match(stored, _tile(35.0, 10.0, 5.0, 1.0, 0.0, cell, rng), cell)[1] < P.QUALITY_LOOP  # 15 m away


def test_pose_graph_matches_dense_least_squares():
    rng = np.random.default_rng(1)
    n, first = 60, 5
    odo = rng.normal(size=(n, 2))
    odo[0] = 0
    pos = np.cumsum(odo, axis=0)
    loops = [(59, 2, rng.normal(size=2)), (40, 10, rng.normal(size=2)), (55, 41, rng.normal(size=2))]
    fast = P.solve_pose_graph(odo, pos, loops, first)
    rows, rhs = [], []
    for i in range(first, n):
        w = 1 / (P.ODO_SIGMA_PER_M * np.hypot(*odo[i]) + 0.01)
        r = np.zeros(n)
        r[i], r[i - 1] = w, -w
        rows.append(r)
        rhs.append(w * odo[i])
    for a, b, d in loops:
        w = 1 / P.LOOP_SIGMA_M
        r = np.zeros(n)
        r[a], r[b] = w, -w
        rows.append(r)
        rhs.append(w * d)
    A, B = np.array(rows), np.array(rhs)
    sol = np.linalg.lstsq(A[:, first:], B - A[:, :first] @ pos[:first], rcond=None)[0]
    np.testing.assert_allclose(fast[first:], sol, atol=1e-9)
    np.testing.assert_array_equal(fast[:first], pos[:first])  # before the recognised place: untouched


def test_a_loop_stretches_a_short_chain_back():
    odo = np.array([[0, 0]] + [[0.9, 0]] * 10, float)  # odometry says 0.9 m per hop; the loop says 10 m in all
    out = P.solve_pose_graph(odo, np.cumsum(odo, axis=0), [(10, 0, np.array([10.0, 0.0]))])
    assert out[10, 0] == pytest.approx(10.0, abs=0.2)
    assert np.all(np.diff(out[:, 0]) > 0.95)  # the correction is spread over every hop


def test_one_lap_without_gps_comes_home_corrected():
    from backend.experiments.loop_closure import _fly
    p = {"loop": "small", "laps": 1, "speed_m_s": 5.0, "height_m": 5.0}
    with_lc, lc = _fly(p, 0, True)
    without, _ = _fly(p, 0, False)
    assert lc.closures and lc.closures[0].ago_m > 150  # it recognised the start
    assert with_lc.telemetry["est_err_m"][-1] < 0.3
    assert without.telemetry["est_err_m"][-1] > 2 * with_lc.telemetry["est_err_m"][-1]


def test_live_loop_switch():
    from backend.autonomy.live import MissionSim
    from backend.sim.config import get_preset
    m = MissionSim(get_preset("basic"))
    assert m.snapshot()["loop"] is None
    m.command("flow", method="flow")
    assert m.snapshot()["loop"]["places"] == 0
    assert "off" in m.command("loop", on=False)
    assert m.snapshot()["loop"] is None
    m.command("loop", on=True)
    assert m.loop_closer is not None and not math.isnan(m.loop_closer.path_m)
