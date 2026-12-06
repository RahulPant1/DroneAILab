"""🆔 Remote ID + deconfliction (backend/link/remoteid.py, backend/autonomy/airspace.py, Lab 29): the 25-byte
messages round-trip with the standard's encodings, strategic deconfliction separates the filed plans, Remote ID
avoidance handles a drone without a plan, and nothing handles an invisible one."""

import math

import pytest

from backend.autonomy import airspace as A
from backend.link import remoteid as RID


def test_location_bytes_follow_the_standard():
    loc = RID.Location(-35.3632621, 149.1652374, alt_geo_m=584.0, alt_baro_m=None, height_m=62.0, track_deg=183.0,
                       speed_m_s=12.25, vspeed_m_s=-1.5, status=2, time_s_of_hour=1234.5)
    b = loc.encode()
    assert len(b) == 25 and b[0] == 0x12  # type 1, protocol version 2
    assert b[1] == (2 << 4) | (1 << 1)  # airborne, height above take-off, track >= 180
    assert b[2] == 3 and b[3] == 49 and b[4] == 0xFD  # 183 - 180; 12.25 / 0.25; -1.5 / 0.5 as int8
    assert int.from_bytes(b[5:9], "little", signed=True) == -353632621
    assert int.from_bytes(b[13:15], "little") == 0  # unknown pressure altitude
    assert int.from_bytes(b[17:19], "little") == (62 + 1000) * 2
    assert int.from_bytes(b[21:23], "little") == 12345
    back = RID.Location.decode(b)
    assert back.lat_deg == pytest.approx(-35.3632621, abs=1e-7) and back.track_deg == 183
    assert back.speed_m_s == 12.25 and back.height_m == 62.0 and back.alt_baro_m is None


def test_fast_speeds_use_the_multiplier():
    assert RID.enc_speed(70.0) == (8, 1) and RID.dec_speed(8, 1) == pytest.approx(69.75)  # 63.75 + 8 x 0.75
    assert RID.enc_speed(63.5) == (254, 0)
    assert RID.dec_speed(*RID.enc_speed(None)) is None


def test_other_messages_and_pack_round_trip():
    msgs = [RID.BasicID("ZZZZ8DL000001"), RID.SelfID("survey flight"), RID.OperatorID("SIM-OP-0001"),
            RID.System(-35.36, 149.16, operator_alt_geo_m=580.0, area_radius_m=150.0, timestamp_s=123456789)]
    for m in msgs:
        b = m.encode()
        assert len(b) == 25
        assert RID.decode(b)[0] == type(m).decode(b)
    assert RID.decode(msgs[0].encode())[0].uas_id == "ZZZZ8DL000001"
    packed = RID.pack([m.encode() for m in msgs])
    assert packed[0] == 0xF2 and packed[2] == 4 and len(packed) == 3 + 4 * 25
    assert [type(m).__name__ for m in RID.decode(packed)] == ["BasicID", "SelfID", "OperatorID", "System"]
    x, y = RID.to_xy(*RID.to_latlon(120.0, -340.0))
    assert x == pytest.approx(120.0, abs=0.01) and y == pytest.approx(-340.0, abs=0.01)


def test_strategic_deconfliction_separates_the_plans():
    plans = A.make_plans(10, seed=3)
    accepted, stats = A.deconflict(plans)
    assert stats["plan_conflicts"] > 0
    flying = [p for p in accepted if math.isfinite(p.start_s)]
    assert all(not A.plans_conflict(p, q) for i, p in enumerate(flying) for q in flying[i + 1:])


@pytest.mark.parametrize("seed", [0, 1])
def test_each_layer_catches_what_it_can(seed):
    def los(dec, rogue):
        return A.run(8, dec, rogue, "wifi", seed=seed)[3]

    assert los("strategic", "none").los_events == 0
    unfiled = los("strategic", "no_plan")
    assert unfiled.los_events >= 1 and unfiled.closest_m < A.LOS_H_M
    heard = los("both", "no_plan")
    assert heard.los_events == 0 and heard.manoeuvres >= 1
    assert los("both", "dark").los_events >= 1  # invisible: nothing to hear


def test_lab_29():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["airspace"].run({"rogue": "no_plan", "deconfliction": "both"}, seed=0)
    assert r.metrics["los_events"] == 0
    assert {p["id"] for p in r.plots} == {"map", "separation", "heights", "plans"}
    assert r.scenario["remote_id_example"]["decoded"]["status"] == 2
