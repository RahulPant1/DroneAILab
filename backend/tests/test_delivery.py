"""📦 The delivery game (backend/games/delivery.py): pads, jobs, the pre-flight check, payload and a full job."""

from __future__ import annotations

import math

import pytest

from backend.autonomy import openworld as W
from backend.autonomy.live import MissionSim
from backend.games import delivery as D
from backend.sim.config import get_preset


@pytest.fixture(autouse=True)
def _no_best_file(tmp_path, monkeypatch):
    monkeypatch.setattr(D, "BEST_FILE", tmp_path / "best.json")


def test_pads_are_on_clear_ground_outside_the_no_fly_zones():
    ps = D.places()
    assert ps[0].id == "depot" and len(ps) >= 8
    for p in ps[1:]:
        assert not any(b.distance_2d(p.x_m, p.y_m) < 1.0 for b, _ in W.boxes_near(p.x_m, p.y_m, 2.0)), p.name
        for name, zx, zy, zr in D.zones():
            assert math.hypot(p.x_m - zx, p.y_m - zy) > zr, (p.name, name)


def test_heavy_jobs_fail_the_check_and_declining_them_scores():
    d = D.Delivery(seed=0)
    while not d.offer.heavy:
        d.decline()
    assert any(c["id"] == "payload" and c["status"] == "fail" for c in d.precheck(100.0))
    before = d.score
    d.decline()
    assert d.score == before + 10


def test_energy_estimate_grows_with_payload_and_is_less_when_faster():
    legs = [(300.0, 0.0), (300.0, 0.3)]
    light = D.estimate_energy_wh([(300.0, 0.0), (300.0, 0.0)], 1.0, 152.0, 8.0, 0.0)
    heavy = D.estimate_energy_wh(legs, 1.0, 152.0, 8.0, 0.0)
    slow = D.estimate_energy_wh(legs, 1.0, 152.0, 4.0, 0.0)
    assert heavy > light and slow > heavy  # a multirotor pays hover power all the time: a slow trip costs more


def test_payload_makes_the_drone_heavier():
    m = MissionSim(get_preset("basic"))
    m.sim.physics.set_payload(0.3)
    assert m.sim.physics.mass_kg == pytest.approx(1.3)
    m.sim.physics.set_payload(0.0)
    assert m.sim.physics.mass_kg == pytest.approx(1.0)


def test_a_full_delivery_from_the_depot():
    m = MissionSim(get_preset("basic"))
    m.command("delivery", action="start")
    d = m.delivery
    while d.offer.pickup.id != "depot" or d.offer.heavy:
        m.command("delivery", action="decline")
    m.command("delivery", action="accept")
    m.command("cruise", speed_m_s=8)
    m.command("takeoff", alt_m=1.5)  # hover low over the depot pad: the parcel is loaded
    for _ in range(120):
        m.advance(0.05)
    assert d.phase == "to_dropoff" and m.sim.physics.payload_kg == d.job.weight_kg
    t = d.target()
    m.command("travel", x_m=t.x_m, y_m=t.y_m, label=t.name)
    for _ in range(3000):
        m.advance(0.05)
        if m.travel is None:
            break
    m.command("target", alt_m=1.2)
    for _ in range(120):
        m.advance(0.05)
    assert d.delivered == 1 and d.score > 0 and d.house_passes == 0 and d.zone_entries == 0
    assert m.sim.physics.payload_kg == 0.0 and d.offer is not None  # dropped, and the next job is on offer
