"""🧭 Sensor calibration (sim/calibration.py, Lab 22, sitl/compass_cal.py): the fits find the distortion, coverage
and fitness checks refuse what ArduPilot would refuse, a bad compass makes the drone circle, and (opt-in, real
SITL) ArduPilot's own calibration agrees with ours.

real SITL when asked:  DRONELAB_SITL=1 .venv/bin/pytest -q backend/tests/test_calibration.py
"""

import json
import math
import os

import numpy as np
import pytest

from backend.sim import calibration as C
from backend.sim.config import get_preset
from backend.sim.frames import quat_from_euler
from backend.sim.sensors import SensorConfig
from backend.sitl import launch


def readings(mount="near_wires", dance="full", seed=0):
    rng = np.random.default_rng(seed)
    err = C.MOUNTS[mount][1]
    return err, np.array([C.measure(q, err, rng) for q in C.dance(dance, rng)])


def worst_heading_error_deg(err, cal) -> float:
    worst = 0.0
    for yaw in np.linspace(-math.pi, math.pi, 72):
        for roll, pitch in ((0.0, 0.0), (0.35, 0.0), (0.0, -0.35)):
            q = quat_from_euler(roll, pitch, yaw)
            h = C.heading_rad(cal.apply(C.measure(q, err, None)), roll, pitch)
            worst = max(worst, abs(C.wrap(h - yaw)))
    return math.degrees(worst)


def test_a_perfect_compass_gives_the_true_heading_at_any_tilt():
    for roll, pitch, yaw in [(0.0, 0.0, 0.3), (0.3, -0.2, 2.0), (-0.4, 0.1, -2.5)]:
        q = quat_from_euler(roll, pitch, yaw)
        assert abs(C.wrap(C.heading_rad(C.body_field(q), roll, pitch) - yaw)) < 1e-9


def test_ellipsoid_fit_finds_hard_and_soft_iron_sphere_fit_only_the_offset():
    err, P = readings()
    assert worst_heading_error_deg(err, C.MagCal()) > 90  # under the battery, uncalibrated: useless
    ell = C.calibrate_compass(P, "ellipsoid")
    assert ell.ok and ell.fitness_mG < 6 and ell.coverage > 0.85
    assert np.allclose(-ell.ardupilot_params()["COMPASS_OFS_X"], err.offset_mG[0], atol=5)
    assert worst_heading_error_deg(err, ell) < 1.0
    sph = C.calibrate_compass(P, "sphere")
    assert not sph.ok and "limit" in sph.why  # the squash is left: ArduPilot's fitness check refuses it
    assert worst_heading_error_deg(err, sph) > 8


def test_spinning_it_flat_is_not_enough():
    _, P = readings(dance="flat")
    for method in ("sphere", "ellipsoid"):
        cal = C.calibrate_compass(P, method)
        assert not cal.ok and cal.coverage < 0.5


def test_compassmot_and_accelerometer_six_positions():
    rng = np.random.default_rng(1)
    k, pct = C.compassmot(C.MOUNTS["near_wires"][1], rng)
    assert np.allclose(k, C.MOUNTS["near_wires"][1].motor_mG_per_A, atol=0.3) and pct > C.INTERFERENCE_BAD_PCT
    assert C.compassmot(C.MOUNTS["clean"][1], rng)[1] < C.INTERFERENCE_OK_PCT
    cal = C.six_pose(C.ACCEL_FRESH, rng)
    b, s = C.accel_residual(C.ACCEL_FRESH, cal)
    assert np.all(np.abs(b) < 0.05) and np.all(np.abs(s - 1) < 0.005)
    assert cal["params"]["INS_ACCSCAL_X"] == pytest.approx(1 / C.ACCEL_FRESH.scale[0], abs=0.005)
    assert C.level_error_deg(np.array(C.ACCEL_FRESH.bias_m_s2)) > 2.0


def test_sensors_unchanged_without_the_calibration_hooks():
    from backend.sim.runner import run_headless
    from backend.sim.control import Setpoint
    sp = Setpoint(armed=True, alt_m=3.0, position_control=True)
    a = run_headless(get_preset("basic"), sp, 3.0, seed=4, sensors=SensorConfig(enabled=True, estimator="ekf"))
    def hooks(sim):  # a perfect, calibrated compass via the hook must change nothing
        if sim.sensors.compass_fn is None:
            from backend.sim.frames import quat_to_euler
            sim.sensors.compass_fn = lambda truth: quat_to_euler(truth.quat)[2]
            sim.sensors.accel_error = (np.zeros(3), np.ones(3))
    b = run_headless(get_preset("basic"), sp, 3.0, seed=4, sensors=SensorConfig(enabled=True, estimator="ekf"), before_step=hooks)
    assert a.telemetry["x_m"] == b.telemetry["x_m"] and a.telemetry["z_est_m"] == b.telemetry["z_est_m"]


def test_lab_bad_compass_circles_good_calibration_holds():
    from backend.experiments import get_experiment
    E = get_experiment("sensor_calibration")
    base = dict(mount="near_wires", dance="full", method="ellipsoid_mot", setup="ekf")
    good = E.run(base, seed=1)
    assert good.metrics["cal_saved"] and good.metrics["hold_max_m"] < 0.6 and good.metrics["compass_err_max_deg"] < 12
    assert {p["id"] for p in good.plots} == {"cloud", "heading", "map", "height"}
    assert good.scenario["ardupilot_params"]["COMPASS_MOTCT"] == 2
    json.dumps(good.to_dict())
    bad = E.run({**base, "method": "none"}, seed=1)
    assert bad.metrics["compass_err_max_deg"] > 90 and bad.metrics["hold_max_m"] > 5 * good.metrics["hold_max_m"]
    nomot = E.run({**base, "method": "ellipsoid"}, seed=1)
    assert nomot.metrics["compass_err_max_deg"] > 15  # the motor current's field, only once it's flying


@pytest.mark.skipif(os.environ.get("DRONELAB_SITL") != "1", reason="real SITL: set DRONELAB_SITL=1")
@pytest.mark.skipif(not launch.is_built(), reason="ArduCopter SITL not built (scripts/sitl_setup.sh)")
def test_real_ardupilot_calibration_agrees_with_ours():
    from backend.sitl import compass_cal as CC
    r = CC.calibrate("full", speedup=4.0, say=lambda _t: None)
    assert r["report"] and r["report"]["cal_status"] == 4
    truth = CC._truth()
    for a in "XYZ":
        assert abs(r["params"][f"COMPASS_OFS_{a}"] - truth[f"COMPASS_OFS_{a}"]) < 5
    dl = CC.dronelab_fit(r["raw"])
    for a in "XYZ":
        assert abs(dl["ellipsoid"][f"COMPASS_OFS_{a}"] - truth[f"COMPASS_OFS_{a}"]) < 8
