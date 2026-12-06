"""🛰 Optical flow on ArduCopter SITL (backend/sitl/flow_flight.py): the leg / heading maths on made-up flights, and
(opt-in, real SITL, ~2 minutes) no-GPS flights where a wrong FLOW_FXSCALER shrinks only the sideways legs.

when asked:  DRONELAB_SITL=1 .venv/bin/pytest -q backend/tests/test_flow_sitl.py
"""

import math
import os

import numpy as np
import pytest

from backend.sitl import flow_flight as FF
from backend.sitl import launch


def fake_rows(scale_e: float = 1.0, turn_deg: float = 0.0) -> list[tuple]:
    """A perfect 10 m square, flown with the east-west legs scaled and the whole thing turned."""
    rows, t = [], 0.0
    c, s = math.cos(math.radians(turn_deg)), math.sin(math.radians(turn_deg))

    def real(e, n):
        e *= scale_e
        return c * e - s * n, s * e + c * n

    for _ in range(20):
        rows.append((t, "hover", 0.0, 0.0, 3.0, 0.0, 0.0, 3.0, 0.0, 0.0))
        t += 0.1
    corners = [(10.0, 0.0), (10.0, 10.0), (0.0, 10.0), (0.0, 0.0)]
    pos = (0.0, 0.0)
    for tgt in corners:
        for k in range(1, 21):  # the estimate walks to the corner
            e = pos[0] + (tgt[0] - pos[0]) * k / 20
            n = pos[1] + (tgt[1] - pos[1]) * k / 20
            rows.append((t, "square", *real(e, n), 3.0, e, n, 3.0, *tgt))
            t += 0.1
        pos = tgt
    for _ in range(10):
        rows.append((t, "end", *real(0.0, 0.0), 3.0, 0.0, 0.0, 3.0, 0.0, 0.0))
        t += 0.1
    return rows


def test_legs_find_a_scale_error_and_a_heading_error():
    m = FF.measure(fake_rows())["square"]
    assert m["east_leg_m"] == pytest.approx(10.0) and m["north_leg_m"] == pytest.approx(10.0)
    assert m["heading_err_deg"] == pytest.approx(0.0, abs=0.01) and m["err_final_m"] == pytest.approx(0.0, abs=0.01)
    m = FF.measure(fake_rows(scale_e=1 / 1.2))["square"]
    assert m["east_leg_m"] == pytest.approx(8.33, abs=0.01) and m["north_leg_m"] == pytest.approx(10.0)
    assert m["err_final_m"] < 0.01  # a closed loop hides a scale error
    m = FF.measure(fake_rows(turn_deg=-12.8))["square"]
    assert m["heading_err_deg"] == pytest.approx(-12.8, abs=0.01) and m["east_leg_m"] == pytest.approx(10.0)
    assert len(m["corners_real"]) == 5


def test_wind_matches_lab_16():
    # Lab 16: toward 30° in ENU (from east, anticlockwise) = toward bearing 60° = from bearing 240°
    from backend.experiments.visual_odometry import WIND
    toward_bearing = (90.0 - WIND.wind_direction_deg) % 360
    assert FF.WIND["SIM_WIND_DIR"] == (toward_bearing + 180.0) % 360 and FF.WIND["SIM_WIND_SPD"] == WIND.wind_speed_m_s


@pytest.mark.skipif(os.environ.get("DRONELAB_SITL") != "1", reason="real SITL flight: set DRONELAB_SITL=1")
@pytest.mark.skipif(not launch.is_built(), reason="ArduCopter SITL not built (scripts/sitl_setup.sh)")
def test_real_ardupilot_flies_on_optical_flow_and_fxscaler_shrinks_the_sideways_legs(monkeypatch):
    monkeypatch.setattr(FF, "HOVER_S", 15.0)
    monkeypatch.setattr(FF, "LAPS", 1)
    out = {}
    for key in ("default", "fxscaler"):
        rec = FF.fly({**FF.FLOW, **FF.WIND, **FF.VARIANTS[key][1]}, speedup=4.0, say=lambda _t: None)
        out[key] = FF.measure(rec["rows"])
        assert rec["declination_deg"] is not None and abs(rec["declination_deg"] - 12.8) < 1.0  # origin -> declination
    d, fx = out["default"], out["fxscaler"]
    assert d["hover"]["err_final_m"] < 1.0 and d["hover"]["off_final_m"] < 1.0  # holds a spot with no GPS
    assert abs(d["square"]["heading_err_deg"]) < 6.0 and 9.0 < d["square"]["east_leg_m"] < 11.0
    assert d["square"]["err_final_m"] < 3.0
    assert fx["square"]["east_leg_m"] < d["square"]["east_leg_m"] - 1.0  # 20 % too much sideways flow
    assert abs(fx["square"]["north_leg_m"] - d["square"]["north_leg_m"]) < 1.0  # forward legs unchanged
    assert np.isfinite(fx["square"]["err_final_m"])
