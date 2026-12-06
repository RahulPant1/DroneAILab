"""🎛 MPC vs the PID cascade (backend/autonomy/mpc.py, Lab 27): the condensed model equals stepping the model, the
QP solver respects the tilt disc and finds the optimum, and at 8 m/s corners the MPC with preview follows far
better than the cascade and than itself without preview."""

import math

import numpy as np
import pytest

from backend.autonomy import mpc as M


def test_condensed_model_matches_stepping():
    c = M.condense(12)
    A, B, E = M.axis_model()
    rng = np.random.default_rng(0)
    s0, u, d = rng.normal(size=4), rng.normal(size=12), rng.normal(size=12)
    s, ps, vs = s0.copy(), [], []
    for k in range(12):
        s = A @ s + B * u[k] + E * d[k]
        ps.append(s[0])
        vs.append(s[1])
    assert np.allclose(c.Pp @ s0 + c.Gp @ u + c.Ep @ d, ps)
    assert np.allclose(c.Pv @ s0 + c.Gv @ u + c.Ev @ d, vs)


def test_solver_keeps_the_limit_and_is_optimal():
    c = M.condense(20)
    rng = np.random.default_rng(1)
    g = rng.normal(scale=200.0, size=(20, 3))  # big gradients: the unconstrained answer breaks the limit
    U, it = M.solve(c, g, 5.0, -4.0, 5.0)
    assert it > 0
    assert np.linalg.norm(U[:, :2], axis=1).max() <= 5.0 + 1e-9 and U[:, 2].min() >= -4.0 - 1e-9
    cost = lambda V: 0.5 * np.sum(V * (c.H @ V)) + np.sum(g * V)  # noqa: E731
    for _ in range(50):  # no feasible point nearby is better
        V = U + rng.normal(scale=0.05, size=U.shape)
        V[:, :2] = M.project_xy(V[:, :2], 5.0)
        V[:, 2] = np.clip(V[:, 2], -4.0, 5.0)
        assert cost(V) >= cost(U) - 1e-3 * abs(cost(U))
    small = rng.normal(scale=0.01, size=(20, 3))
    U2, it2 = M.solve(c, small, 5.0, -4.0, 5.0)
    assert it2 == 0 and np.allclose(U2, -c.H_inv @ small)


def test_reference_turns_sharp_corners():
    ref = M.Reference(M.course_points("square"), 5.0, 1.0)
    p, v = ref.at([0.0, 1.0 + 30 / 5 - 0.01, 1.0 + 30 / 5 + 0.01, 100.0])
    assert np.allclose(v[0], 0) and np.allclose(v[3], 0)
    assert v[1][0] == pytest.approx(5.0) and v[2][1] == pytest.approx(5.0)
    assert np.allclose(p[3], ref.points[-1])


@pytest.fixture(scope="module")
def square8():
    out = {}
    for c in M.CONTROLLERS:
        r, ref, f = M.fly("square", c, 8.0)
        out[c] = M.numbers(r, ref, f)
    return out


def test_mpc_with_preview_wins_at_corners(square8):
    pid, blind, mpc = square8["pid"], square8["mpc_blind"], square8["mpc"]
    assert mpc["track_err_mean_m"] < 0.5 < 4.0 < pid["track_err_mean_m"]
    assert mpc["path_err_max_m"] < 0.6 * pid["path_err_max_m"]
    assert mpc["path_err_max_m"] < 0.5 * blind["path_err_max_m"]  # preview is what saves the corners
    assert mpc["max_tilt_deg"] <= math.degrees(M.TILT_LIMIT_RAD) + 1.0
    assert mpc["alt_err_max_m"] < 0.3 and mpc["limit_active_pct"] > 5


def test_lab_27():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["mpc_corners"].run({"controller": "mpc", "course": "hairpin", "speed_m_s": 6}, seed=0)
    assert {p["id"] for p in r.plots} == {"map", "error", "tilt", "speed", "solver"}
    assert r.metrics["path_err_max_m"] < 1.0
    assert len(r.telemetry["solve_ms"]) == len(r.telemetry["t_s"])
