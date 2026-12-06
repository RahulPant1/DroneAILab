"""📜 Onboard Lua scripts (backend/sitl/lua/*.lua, sitl/lua_scripts.py): the scripts match the harness, their
messages fit a MAVLink STATUSTEXT, and (opt-in, real SITL, ~2 minutes) they do their job on ArduCopter.

real SITL when asked:  DRONELAB_SITL=1 .venv/bin/pytest -q backend/tests/test_lua_scripts.py
"""

import os
import re

import pytest

from backend.sitl import launch
from backend.sitl import lua_scripts as L

STATUSTEXT_MAX = 50


def lua(name: str) -> str:
    return (L.LUA_DIR / f"{name}.lua").read_text()


def test_every_script_exists_and_returns_its_update_function():
    for name in L.SCRIPTS:
        src = lua(name)
        assert re.search(r"^return update, \d+", src, re.M), name
        assert "function update()" in src


def test_settings_match_the_harness():
    src = lua("keep_out")
    n = float(re.search(r"CENTRE_N, CENTRE_E = ([-\d.]+), ([-\d.]+)", src).group(1))
    e = float(re.search(r"CENTRE_N, CENTRE_E = ([-\d.]+), ([-\d.]+)", src).group(2))
    r = float(re.search(r"RADIUS_M = ([\d.]+)", src).group(1))
    assert (e, n, r) == L.ZONE
    src = lua("figure_eight")
    assert float(re.search(r"SIZE_M = ([\d.]+)", src).group(1)) == L.EIGHT[0]
    assert float(re.search(r"LAP_S = ([\d.]+)", src).group(1)) == L.EIGHT[1]
    assert int(re.search(r"LAPS = (\d+)", src).group(1)) == L.EIGHT[2]


def test_messages_fit_in_a_statustext():
    # each format string, with every %... filled by a 4-character number (metres, seconds, volts), must fit in 50
    for name in L.SCRIPTS:
        for fmt in re.findall(r'send_text\(\d+,\s*(?:string\.format\()?"([^"]*)"', lua(name)):
            filled = re.sub(r"%[-\d.]*[a-z]", "1234", fmt)
            assert len(filled) <= STATUSTEXT_MAX, (name, fmt)


def test_install_puts_exactly_those_scripts_in_place(tmp_path, monkeypatch):
    monkeypatch.setattr(launch, "RUN_DIR", tmp_path)
    d = L.install(("keep_out",))
    assert [p.name for p in d.glob("*.lua")] == ["keep_out.lua"]
    L.install(())
    assert not list(d.glob("*.lua"))


@pytest.mark.skipif(os.environ.get("DRONELAB_SITL") != "1", reason="real SITL: set DRONELAB_SITL=1")
@pytest.mark.skipif(not launch.is_built(), reason="ArduCopter SITL not built (scripts/sitl_setup.sh)")
def test_real_ardupilot_runs_the_scripts():
    try:
        k = L.fly_keep_out(True)
        assert not k["entered"] and "BRAKE" in k["modes"] and "RTL" in k["modes"] and k["end_from_home_m"] < 3
        e = L.fly_figure_eight(True)
        assert e["done"] and e["behind_mean_m"] < 1.5 and 27 < e["width_m"] < 34
        b = L.fly_battery_home("script")
        assert b["went_home_at_pct"] is not None and not b["ran_flat"] and b["landed_pct"] >= 5
    finally:
        L.install(())
