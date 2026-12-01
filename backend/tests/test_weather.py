"""🌦 Night, fog and rain (backend/vision/conditions.py): cameras, lidar, and what they do to optical flow."""

from __future__ import annotations

import numpy as np
import pytest

from backend.vision import conditions as C


def test_conditions_are_checked():
    assert C.CLEAR.clear and not C.Conditions("night").clear
    with pytest.raises(ValueError):
        C.Conditions("noon")
    with pytest.raises(ValueError):
        C.Conditions(fog_m=1.0)


def test_night_turns_the_gain_up_and_the_light_helps_low_down():
    rng = np.random.default_rng(0)
    img = 0.4 + 0.1 * rng.random((32, 32))
    _, g_day = C.camera(img, 3.0, C.Conditions(fog_m=2000.0), rng)
    _, g_night = C.camera(img, 3.0, C.Conditions("night"), rng)
    _, g_led_low = C.camera(img, 2.0, C.Conditions("night", led=True), rng)
    _, g_led_high = C.camera(img, 10.0, C.Conditions("night", led=True), rng)
    assert g_day < 1.3 and g_night > 40
    assert g_led_low < 3 < g_led_high  # inverse square: the light reaches 2 m, not 10 m


def test_fog_washes_out_contrast_with_distance():
    rng = np.random.default_rng(1)
    img = np.tile(np.array([0.2, 0.8]), (32, 16))
    near, _ = C.camera(img, 2.0, C.Conditions(fog_m=20.0), rng)
    far, _ = C.camera(img, 15.0, C.Conditions(fog_m=20.0), rng)
    assert near.std() > 2 * far.std()


def test_lidar_in_fog_and_rain():
    rng = np.random.default_rng(2)
    r = np.full(1000, 6.0)
    assert (C.lidar(r, 8.0, C.Conditions(fog_m=12.0), rng) == 8.0).all()  # 6 m is beyond a third of 12 m
    rained = C.lidar(r, 8.0, C.Conditions(rain="heavy"), rng)
    assert 0.05 < (rained == 8.0).mean() < 0.2 and 0.02 < (rained < 3).mean() < 0.12


def test_optical_flow_needs_light_at_night():
    from backend.experiments.weather_sensors import _fly
    dark, nav_dark, _ = _fly(C.Conditions("night"), 3.0, 0, False)
    lit, nav_lit, _ = _fly(C.Conditions("night", led=True), 3.0, 0, False)
    assert nav_dark.stats()["used_pct"] < 10 and nav_lit.stats()["used_pct"] > 90
    assert lit.telemetry["est_err_m"][-1] < 0.5 < dark.telemetry["est_err_m"][-1]


def test_live_weather_reaches_the_sensors():
    from backend.autonomy.live import MissionSim
    from backend.sim.config import get_preset
    m = MissionSim(get_preset("basic"))
    m.command("flow", method="flow")
    assert "night" in m.command("weather", light="night", led=True)
    assert m.flow_nav.conditions.light == "night" and m.snapshot()["weather"]["led"] is True
    with pytest.raises(ValueError):
        m.command("weather", rain="sideways")
