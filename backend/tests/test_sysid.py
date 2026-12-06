"""🚁 System identification (backend/sim/sysid.py, Lab 26): the fit finds the real drone's numbers from a test
flight's log, the model predicts data it never saw, and retuning from the identified numbers fixes the heavy
build's hover sag and the big-props build's overshoot."""

import pytest

from backend.sim import sysid as SI


@pytest.fixture(scope="module")
def heavy():
    real = SI.real_config("heavy")
    log, _ = SI.fly_log(real, SI.spec(), "chirp", 1.0, seed=0)
    return real, log, SI.identify(log)


def test_identifies_the_heavy_build(heavy):
    real, _, ident = heavy
    true = SI.truth(real)
    for key, tol in (("b_roll", 0.1), ("tau_s", 0.2), ("t_over_m", 0.03), ("hover_pct", 0.03),
                     ("c1_over_m", 0.25), ("c2_over_m", 0.25)):
        assert ident[key] == pytest.approx(true[key], rel=tol), key
    assert ident["check_vaf"] > 0.95  # predicts the half it wasn't fitted on


def test_retune_fixes_the_hover_sag(heavy):
    real, log, ident = heavy
    log2, _ = SI.fly_log(real, SI.retuned(SI.spec(), ident), "chirp", 1.0, seed=0)
    before, after = SI.step_response(log), SI.step_response(log2)
    assert before["hover_sag_m"] > 0.5 and abs(after["hover_sag_m"]) < 0.1
    assert after["alt_step_err_m"] < before["alt_step_err_m"]


def test_slow_motors_are_found_and_the_retune_stops_the_overshoot():
    real = SI.real_config("big_props")
    log, _ = SI.fly_log(real, SI.spec(), "doublet", 1.0, seed=0)
    ident = SI.identify(log)
    assert ident["tau_s"] > 2 * SI.truth(SI.spec())["tau_s"]
    tuned = SI.retuned(SI.spec(), ident)
    assert tuned.gains.att_kp < SI.spec().gains.att_kp
    log2, _ = SI.fly_log(real, tuned, "doublet", 1.0, seed=0)
    assert SI.step_response(log)["overshoot_deg"] > 1.0 > 3 * SI.step_response(log2)["overshoot_deg"]


def test_lab_26():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["system_id"].run({"build": "draggy", "excite": "doublet"}, seed=0)
    m = r.metrics
    assert m["c1_over_m_err_pct"] == pytest.approx(0, abs=25) and m["top_speed_25deg_m_s"] < 8
    assert {p["id"] for p in r.plots} == {"fit", "roll", "alt", "drag"}
    assert r.scenario["ardupilot"]["MOT_THST_HOVER"] == pytest.approx(0.5, abs=0.02)
