"""🛡 GPS spoofing detection (backend/sim/spoofing.py, Lab 25): the hooks change nothing when unused, a careful
drag fools the filter's own checks but not the flow cross-check, a hasty drag trips the innovation monitor, the
gates give in to a jump after 10 s, and quiet flights don't false-alarm."""

import numpy as np
import pytest

from backend.sim import spoofing as S
from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.physics import State
from backend.sim.runner import run_headless
from backend.sim.sensors import SensorConfig


def test_hooks_change_nothing_when_unused():
    cfg = get_preset("basic")
    sp = Setpoint(armed=True, alt_m=5.0, position_control=True)
    sens = SensorConfig(enabled=True, estimator="ekf")
    a = run_headless(cfg, sp, 3.0, seed=4, initial_state=State.hovering(cfg, 5.0), sensors=sens)
    seen = []

    def hook(sim):
        if sim.estimator.on_gps is None:
            sim.estimator.on_gps = lambda *args: seen.append(1)

    b = run_headless(cfg, sp, 3.0, seed=4, initial_state=State.hovering(cfg, 5.0), sensors=sens, before_step=hook)
    assert a.telemetry["x_est_m"] == b.telemetry["x_est_m"] and len(seen) > 20


def test_spoofer_offsets():
    careful, hasty, jump = S.Spoofer("drag", 0.5), S.Spoofer("hasty", 0.5), S.Spoofer("jump", 0)
    assert np.all(careful.offset(S.ATTACK_START_S - 1)[0] == 0)
    p, v = careful.offset(S.ATTACK_START_S + 4.0)
    assert v[0] == pytest.approx(0.2) and p[0] == pytest.approx(0.4)
    assert hasty.offset(S.ATTACK_START_S + 4.0)[1][0] == pytest.approx(0.5)
    assert jump.offset(S.ATTACK_START_S + 0.1)[0][0] == S.JUMP_M


@pytest.mark.parametrize("detector, caught", [("gates", False), ("monitor", False), ("flow", True)])
def test_careful_drag(detector, caught):
    r, g, _ = S.fly("drag", 0.5, detector, "good", seed=0)
    n = S.numbers(r, g, "drag")
    assert n["alarm"] == caught
    if caught:
        assert n["detect_after_s"] < 12 and n["dragged_max_m"] < 4
    else:
        assert n["dragged_max_m"] > 20 and n["thought_max_m"] < 1.0  # led far away, believing it never moved


def test_hasty_drag_trips_the_monitor_and_the_gates_give_in_to_a_jump():
    r, g, _ = S.fly("hasty", 1.0, "monitor", "good", seed=0)
    n = S.numbers(r, g, "hasty")
    assert n["alarm"] and n["detect_after_s"] < 4 and "NIS" in n["why"] and n["landed"]
    r, g, _ = S.fly("jump", 0, "gates", "good", seed=0)
    n = S.numbers(r, g, "jump")
    assert not n["alarm"] and n["gps_rejected"] > 50 and n["end_off_m"] > 10


@pytest.mark.parametrize("detector", ["monitor", "flow"])
def test_no_false_alarms_on_quiet_flights_with_a_poor_gps(detector):
    for seed in range(3):
        r, g, _ = S.fly("none", 0, detector, "poor", seed=seed)
        assert g.alarm_s is None, (seed, g.why)


def test_lab_25():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["gps_spoofing"].run({"attack": "jump", "detector": "flow"}, seed=1)
    assert r.metrics["alarm"] and r.metrics["dragged_max_m"] < 4
    assert {p["id"] for p in r.plots} == {"map", "dragged", "detector"}
