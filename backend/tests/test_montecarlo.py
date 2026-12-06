"""🎲 Monte Carlo robustness (backend/sim/montecarlo.py, Lab 24): the statistics are right, the worlds are
reproducible, parallel = serial, and a bigger safety margin passes more often."""

import pytest

from backend.sim import montecarlo as MC


def test_wilson_interval():
    lo, hi = MC.wilson(58, 60)
    assert lo == pytest.approx(0.886, abs=0.005) and hi == pytest.approx(0.991, abs=0.005)
    assert MC.wilson(0, 10)[0] == 0.0 and MC.wilson(10, 10)[1] == 1.0
    w40 = MC.wilson(20, 40)
    w160 = MC.wilson(80, 160)
    assert (w160[1] - w160[0]) == pytest.approx((w40[1] - w40[0]) / 2, rel=0.08)  # 4x the runs: half as wide


def test_spearman():
    assert MC.spearman([1, 2, 3, 4], [10, 20, 30, 400]) == pytest.approx(1.0)
    assert MC.spearman([1, 2, 3, 4], [4, 3, 2, 1]) == pytest.approx(-1.0)
    assert MC.spearman([1, 1, 1], [1, 2, 3]) == 0.0


def test_worlds_are_reproducible_and_inside_their_ranges():
    assert MC.draw("medium", 3, 5) == MC.draw("medium", 3, 5)
    assert MC.draw("medium", 3, 5) != MC.draw("medium", 3, 6)
    for i in range(30):
        f = MC.draw("small", 0, i)
        for k, (_, _, rng) in MC.FACTORS.items():
            lo, hi = rng(MC.SPREADS["small"])
            assert lo <= f[k] <= hi


def test_parallel_equals_serial_and_margin_helps():
    serial = MC.run_study("slalom", 4, "medium", 1.5, seed=0, workers=1)
    parallel = MC.run_study("slalom", 4, "medium", 1.5, seed=0, workers=2)
    assert [r["min_clear_m"] for r in serial] == [r["min_clear_m"] for r in parallel]
    tight = MC.run_study("slalom", 12, "medium", 1.5, seed=0, workers=1, margin_m=0.4)
    roomy = MC.run_study("slalom", 12, "medium", 1.5, seed=0, workers=1, margin_m=1.0)
    assert sum(r["passed"] for r in roomy) > sum(r["passed"] for r in tight)
    top = MC.sensitivity(tight + roomy)[0]
    assert top["factor"] in ("gps_drift_m", "noise_x") and top["rho"] < -0.3
