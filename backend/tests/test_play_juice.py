"""🎮 Play-mode game features: the Flight school pad finish, instant retry after a crash, ✨ effect events."""

import numpy as np
import pytest

from backend.autonomy import live
from backend.autonomy.live import MissionSim
from backend.games import race as race_mod
from backend.games.race import Race
from backend.sim.config import get_preset


@pytest.fixture(autouse=True)
def tmp_best_file(tmp_path, monkeypatch):
    monkeypatch.setattr(race_mod, "BEST_TIMES_FILE", tmp_path / "race_best.json")


def run(rt: MissionSim, seconds: float) -> None:
    for _ in range(int(round(seconds / 0.05))):
        rt.advance(0.05)


def fx_kinds(rt: MissionSim) -> list[str]:
    return [e[1] for e in rt.snapshot()["fx"]]


def test_flight_school_finishes_only_by_landing_on_the_pad(tmp_path):
    r = Race("flight_school", best_file=tmp_path / "b.json")
    P = lambda *v: np.array(v, dtype=float)  # noqa: E731
    r.update(P(0, 0, 0), P(0, 0, 0.5), 0.0, True)
    for i, ring in enumerate(r.rings):
        r.update(ring.centre - P(0.2, 0, 0), ring.centre + P(0.2, 0, 0), 1.0 + i, True)
    assert r.status(5)["land"] and not r.status(5)["finished"]
    r.update(P(10, 0, 0.5), P(10, 0, 0.05), 8.0, False)  # landed, but not on the pad
    assert not r.status(8)["finished"]
    px, py = r.pad
    r.update(P(px, py, 0.5), P(px + 0.5, py, 0.05), 9.0, False)
    st = r.status(9)
    assert st["finished"] and not st["land"] and st["time_s"] == 9.0


def crash_into_the_block(rt: MissionSim) -> None:
    """Around the block: a 4 m tall box from x 4 to 6. Take off, fly into it at 2 m."""
    rt.command("course", scenario="around_block")
    rt.command("takeoff", alt_m=2.0)
    run(rt, 3.0)
    rt.command("target", x_m=8.0, y_m=1.0, alt_m=2.0)
    for _ in range(400):
        rt.advance(0.05)
        if not rt.pilot.sp.armed:
            return
    raise AssertionError("it never hit the block")


def test_play_puts_you_back_at_a_safe_spot_after_a_crash():
    rt = MissionSim(get_preset("basic"))
    rt.command("auto_retry", on=True)
    crash_into_the_block(rt)
    snap = rt.snapshot()
    assert "crash" in fx_kinds(rt) and snap["retry_in_s"] is not None
    run(rt, live.RETRY_AFTER_S + 0.2)
    x, y, z = rt.state.pos_m
    assert rt.snapshot()["retry_in_s"] is None and "respawn" in fx_kinds(rt)
    assert z < 0.3 and x < 4.0 - 0.6  # on the ground, before the block (where it had flown safely)
    assert any("Back at a safe spot" in n for n in rt.notices)
    rt.command("takeoff", alt_m=2.0)  # and it flies again
    run(rt, 3.0)
    assert rt.state.pos_m[2] > 1.5


def test_engineer_mode_keeps_the_crash_to_look_at():
    rt = MissionSim(get_preset("basic"))  # auto_retry is off unless Play turns it on
    crash_into_the_block(rt)
    run(rt, 4.0)
    assert rt.snapshot()["retry_in_s"] is None and "respawn" not in fx_kinds(rt)
    assert rt.state.pos_m[0] > 3.0  # still lying where it fell


def test_rings_and_the_finish_send_effect_events():
    rt = MissionSim(get_preset("basic"))
    rt.load_race("first_flight")
    rt.command("takeoff", alt_m=2.0)
    run(rt, 3.0)
    rt.command("target", x_m=10.5, y_m=0.0, alt_m=2.0)
    run(rt, 15.0)
    kinds = fx_kinds(rt)
    assert kinds.count("ring") == 3 and kinds[-1] in ("finish", "best")
    numbers = [e[0] for e in rt.snapshot()["fx"]]
    assert numbers == sorted(set(numbers))  # each event has its own, growing number
    ring1 = rt.snapshot()["fx"][0]
    assert ring1[2:5] == [3.0, 0.0, 2.0]  # the burst is at the ring
