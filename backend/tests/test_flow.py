"""👁 Visual odometry (backend/vision/flow.py): phase correlation, the tilt geometry, and flying with no GPS."""

from __future__ import annotations

import math

import numpy as np
import pytest

from backend.experiments.visual_odometry import WIND
from backend.sim.config import get_preset
from backend.sim.control import Setpoint
from backend.sim.frames import quat_from_euler
from backend.sim.physics import State
from backend.sim.runner import run_headless
from backend.sim.sensors import SensorConfig
from backend.vision import flow as F
from backend.vision.render import render

LEVEL = F.camera_rotation([1.0, 0.0, 0.0, 0.0])


def _img(pos, R=LEVEL, surface="grass", rng=None):
    return render(F.FLOW_CAMERA, pos, R, rng=rng, ground_fn=F.surface_fn(surface, 0.0))["rgb"].mean(axis=2)


def test_phase_correlation_finds_sub_pixel_shifts_and_rejects_carpet():
    rng = np.random.default_rng(0)
    f, h = F.FLOW_CAMERA.focal_px, 3.0
    a = _img((0, 0, h), rng=rng)
    for dx in (0.02, 0.07, 0.15):
        du, dv, q = F.phase_correlate(a, _img((dx, 0.0, h), rng=rng))
        assert dv == pytest.approx(dx * f / h, abs=0.12)  # east = down the picture (top of the picture = nose = east)
        assert abs(du) < 0.12 and q > 20
    c = _img((0, 0, h), surface="carpet", rng=rng)
    assert F.phase_correlate(c, _img((0.05, 0, h), surface="carpet", rng=rng))[2] < F.QUALITY_MIN


def test_tilting_alone_measures_no_movement():
    R2 = F.camera_rotation(quat_from_euler(math.radians(4), math.radians(-3), 0.0))
    a, b = _img((0, 0, 3.0)), _img((0, 0, 3.0), R2)
    du, dv, _ = F.phase_correlate(a, b)
    assert math.hypot(du, dv) > 4  # the picture slid a lot...
    d = F.displacement(F.Frame(a, LEVEL, 3.0, np.zeros(3), 0), F.Frame(b, R2, 3.0 / R2[2, 2] * -1, np.zeros(3), 0.05),
                       du, dv, F.FLOW_CAMERA.focal_px)
    assert np.hypot(*d) < 0.01  # ...but the drone didn't move


def _hover_err(method: str, surface: str = "grass", seconds: float = 15.0) -> float:
    nav = F.FlowNav(method, surface, seed=0)

    def before(sim) -> None:
        sim.sensors.gps_ok = False
        nav.before_step(sim)

    cfg = get_preset("basic")
    r = run_headless(cfg, Setpoint(armed=True, alt_m=3.0, position_control=True), seconds, 0,
                     initial_state=State.hovering(cfg, 3.0), env=WIND, sensors=SensorConfig(enabled=True, estimator="ekf"),
                     before_step=before)
    T = r.telemetry
    return float(np.hypot(T["x_est_m"][-1] - T["x_m"][-1], T["y_est_m"][-1] - T["y_m"][-1]))


def test_no_gps_hover_flow_and_keyframe_beat_dead_reckoning():
    none = _hover_err("none")
    assert none > 1.0
    assert _hover_err("flow") < 0.3
    assert _hover_err("keyframe") < 0.1  # needs the attitude Jacobian: without it the tilt estimate runs away


def test_live_camera_navigation_keeps_flying_without_gps():
    from backend.autonomy.live import MissionSim
    m = MissionSim(get_preset("basic"))
    m.command("gps", outage=True)
    assert "on" in m.command("flow", method="flow")
    assert m.sim.estimator.kind == "ekf"
    assert "Taking off" in m.command("takeoff", alt_m=3)
    for _ in range(200):
        m.advance(0.05)
    s = m.snapshot()
    assert s["flow"]["ok"] and not s["failsafe"]
    assert math.dist(s["est_pos_m"][:2], s["pos_m"][:2]) < 0.5
    m.command("flow", method="off")
    assert m.snapshot()["flow"] is None
