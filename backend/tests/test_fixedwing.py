"""✈ Fixed-wing and VTOL (backend/sim/fixedwing.py, Lab 30): the wing's numbers follow the textbook formulas,
steady level flight needs thrust = drag, the glide matches L/D, pulling up without power stalls repeatedly, the
quadplane transitions both ways and lands on its spot, and the wing is far cheaper than hovering."""

import math

import numpy as np
import pytest

from backend.sim import fixedwing as FW


def test_wing_numbers():
    af = FW.AIRFRAMES["plane"]
    cl_max = af.cl0 + af.cl_alpha * math.radians(af.alpha_stall_deg)
    assert af.stall_speed() == pytest.approx(math.sqrt(2 * af.mass_kg * 9.81 / (1.225 * af.wing_area_m2 * cl_max)))
    assert af.stall_speed(math.radians(60)) == pytest.approx(af.stall_speed() * math.sqrt(2))  # load factor 2
    ld, v = af.best_glide()
    cl = 2 * af.mass_kg * 9.81 / (1.225 * v * v * af.wing_area_m2)
    assert cl / af.cd(cl, 0.0) == pytest.approx(ld, rel=1e-6)
    assert af.cl(math.radians(af.alpha_stall_deg) + 0.2) < cl_max  # past the stall, lift falls


def test_level_cruise_thrust_equals_drag():
    tel, ev = FW.fly("plane", "circuit", 16.0, 0.0)
    straight = (tel["t_s"] > 10) & (np.abs(tel["roll_deg"]) < 1.0)
    af = FW.AIRFRAMES["plane"]
    v = float(np.median(tel["airspeed_m_s"][straight]))
    cl = 2 * af.mass_kg * 9.81 / (1.225 * v * v * af.wing_area_m2)
    drag = 0.5 * 1.225 * v * v * af.wing_area_m2 * af.cd(cl, 0.0)
    assert v == pytest.approx(16.0, abs=0.5)
    assert np.median(tel["throttle_pct"][straight]) / 100 * af.thrust_static_n * (1 - v / af.prop_pitch_speed_m_s) \
        == pytest.approx(drag, rel=0.15)
    assert np.abs(tel["z_m"][straight] - 60).max() < 3.0 and ev["stalls"] == 0


def test_glide_and_stall():
    af = FW.AIRFRAMES["plane"]
    _, glide = FW.fly("plane", "glide", 16.0, 0.0)
    _, stall = FW.fly("plane", "stall", 16.0, 0.0)
    ratio = (glide["touchdown_xy"][0] - 80.0) / 80.0  # motor off at 5 s, 80 m on
    assert af.best_glide()[0] * 0.95 < ratio < af.best_glide()[0] * 1.2 and glide["stalls"] == 0
    assert stall["stalls"] >= 5 and stall["touchdown_xy"][0] < 0.7 * glide["touchdown_xy"][0]
    assert stall["touchdown_v_m_s"] > 2 * glide["touchdown_v_m_s"]


@pytest.mark.parametrize("wind", [0.0, 10.0])
def test_quadplane_trip(wind):
    tel, ev = FW.fly("quadplane", "trip", 16.0, wind)
    assert ev["transition_s"] is not None and ev["back_transition_s"] is not None
    assert math.dist(ev["touchdown_xy"], (0.0, 120.0)) < 3.0 and ev["touchdown_v_m_s"] < 1.0
    wing = tel["phase"] == FW.PHASES.index("wing")
    assert np.all(tel["lift_n"][wing][-50:] < 1.0)  # lift motors off on the wing
    assert ev["stalls"] == 0


def test_plane_beats_hovering():
    from backend.experiments.fixed_wing import hover_power_w
    tel, ev = FW.fly("plane", "trip", 16.0, 0.0)
    xy = np.column_stack([tel["x_m"], tel["y_m"]])
    km = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))) / 1000
    hover_wh_per_km = hover_power_w(2.0) * (1000 / 12.0) / 3600
    assert ev["energy_wh"] / km < hover_wh_per_km / 5
    assert ev["touchdown_v_m_s"] < 1.5


def test_lab_30():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["fixed_wing"].run({"aircraft": "quadplane", "mission": "trip"}, seed=0)
    assert {p["id"] for p in r.plots} == {"map", "flight", "wing", "power"}
    assert r.metrics["lift_motor_wh"] > 0.5 * r.metrics["energy_wh"]
    assert r.metrics["multirotor_wh_estimate"] > r.metrics["energy_wh"]
