"""📡 Radio link + MAVLink by hand (backend/link/): our bytes match pymavlink's exactly (plain and signed), the
parser survives junk and damage, the radio model behaves like a radio, and Lab 23's stories come out right."""

import numpy as np
import pytest

from backend.link import flight as F
from backend.link import mavlink_raw as M
from backend.link import radio as R

mav = pytest.importorskip("pymavlink.dialects.v20.ardupilotmega")
KEY = bytes(range(32))

SAMPLES = {
    "HEARTBEAT": dict(type=2, autopilot=3, base_mode=0x59, custom_mode=6, system_status=4, mavlink_version=3),
    "SYS_STATUS": dict(onboard_control_sensors_present=1, onboard_control_sensors_enabled=2,
                       onboard_control_sensors_health=3, load=500, voltage_battery=12000, current_battery=-1,
                       battery_remaining=80, drop_rate_comm=0, errors_comm=7, errors_count1=0, errors_count2=0,
                       errors_count3=0, errors_count4=0),
    "ATTITUDE": dict(time_boot_ms=1234, roll=0.1, pitch=-0.2, yaw=1.5, rollspeed=0.0, pitchspeed=0.01, yawspeed=-0.3),
    "GLOBAL_POSITION_INT": dict(time_boot_ms=99, lat=-353632610, lon=1491652300, alt=614000, relative_alt=30000,
                                vx=120, vy=-5, vz=0, hdg=9000),
    "VFR_HUD": dict(airspeed=0.0, groundspeed=12.0, alt=30.0, climb=0.0, heading=90, throttle=45),
    "COMMAND_LONG": dict(target_system=1, target_component=1, command=21, confirmation=0, param1=0.0, param2=0.0,
                         param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0),
    "COMMAND_ACK": dict(command=21, result=0, progress=0, result_param2=0, target_system=255, target_component=190),
    "RADIO_STATUS": dict(rssi=150, remrssi=140, txbuf=90, noise=40, remnoise=38, rxerrors=2, fixed=1),
}


def _theirs(name: str, fields: dict, seq: int = 7, key: bytes | None = None, ts: int = 0, link_id: int = 0) -> bytes:
    m = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    m.seq = seq
    if key:
        m.signing.secret_key, m.signing.sign_outgoing = key, True
        m.signing.link_id, m.signing.timestamp = link_id, ts
    return getattr(m, name.lower() + "_encode")(**fields).pack(m)


@pytest.mark.parametrize("name", list(SAMPLES))
def test_every_message_is_byte_for_byte_what_pymavlink_sends(name):
    assert M.encode(name, SAMPLES[name], 7) == _theirs(name, SAMPLES[name])
    assert M.MESSAGES[M.IDS[name]][3] == getattr(mav, f"MAVLink_{name.lower()}_message").crc_extra


def test_signed_packets_match_and_pymavlink_checks_our_signature():
    ts = 29_000_000_000_123
    ours = M.encode("HEARTBEAT", SAMPLES["HEARTBEAT"], 0, key=KEY, link_id=3, timestamp=ts)
    assert ours == _theirs("HEARTBEAT", SAMPLES["HEARTBEAT"], 0, KEY, ts, 3)
    good = mav.MAVLink(None)
    good.signing.secret_key = KEY
    assert good.parse_buffer(ours)[0].get_type() == "HEARTBEAT"
    wrong = mav.MAVLink(None)
    wrong.signing.secret_key = bytes(32)
    with pytest.raises(mav.MAVError):
        wrong.parse_buffer(ours)


def test_parser_reads_pymavlink_bytes_through_junk_and_damage():
    stream = b"\x00junk\xfd" + _theirs("ATTITUDE", SAMPLES["ATTITUDE"], 1)
    bad = bytearray(_theirs("VFR_HUD", SAMPLES["VFR_HUD"], 2))
    bad[14] ^= 0x10  # one wrong bit in the payload
    stream += bytes(bad) + _theirs("GLOBAL_POSITION_INT", SAMPLES["GLOBAL_POSITION_INT"], 3)
    p = M.Parser()
    got = []
    for i in range(0, len(stream), 5):  # arrives in small pieces, as from a serial port
        got += p.feed(stream[i:i + 5])
    assert [x.name for x in got] == ["ATTITUDE", "GLOBAL_POSITION_INT"]
    assert got[0].fields["yawspeed"] == pytest.approx(-0.3) and got[1].fields["lat"] == -353632610
    assert got[1].seq == 3 and p.bad_crc >= 1 and p.junk_bytes >= 5
    signed = M.encode("COMMAND_LONG", SAMPLES["COMMAND_LONG"], 0, key=KEY, timestamp=5)
    assert M.Parser(KEY).feed(signed)[0].sig_ok is True
    assert M.Parser(bytes(32)).feed(signed)[0].sig_ok is False


def test_radio_fades_with_distance_like_a_radio():
    r = R.RADIOS["sik433"]
    assert R.rssi_dbm(r, 1000) - R.rssi_dbm(r, 2000) == pytest.approx(6.02, abs=0.01)  # double the distance: -6 dB
    assert R.packet_loss(r, 500, 40) < 1e-6 and R.packet_loss(r, 6000, 40) > 0.9
    assert R.packet_loss(r, 2800, 200) > R.packet_loss(r, 2800, 20)  # long packets lose more
    ranges = {k: R.range_m(v) for k, v in R.RADIOS.items()}
    assert ranges["wifi"] < 500 < ranges["sik433"] < ranges["lora"]


def test_a_full_link_queues_then_drops():
    rad = R.RADIOS["lora"]
    link = R.Link(rad, np.random.default_rng(0))
    pkt = bytes(40)
    arrived = []
    for k in range(500):  # 2000 B/s into a ~450 B/s link
        t = k * 0.02
        link.send(pkt, t)
        arrived += link.step(t, 100.0)
    assert link.dropped > 0
    assert max(lat for _, lat in arrived) > 1.0  # news a second (or more) late


def test_lab_stories():
    base = F.fly("sik433", "normal", 1500, True, False, False, seed=1)
    assert base.outcome == "home" and base.max_dist_m > 1499 and base.failsafe_at_m is None
    far = F.fly("wifi", "normal", 800, True, False, False, seed=1)
    assert far.failsafe_at_m is not None and 250 < far.failsafe_at_m < 500 and far.outcome == "home"
    blind = F.fly("wifi", "normal", 800, False, False, False, seed=1)
    assert blind.max_dist_m > 799 and max(r[5] for r in blind.rows) > 30  # the map was 30 s+ out of date
    hijack = F.fly("sik433", "normal", 1500, True, False, True, seed=1)
    assert hijack.stranger == "obeyed" and hijack.outcome == "landed"
    safe = F.fly("sik433", "normal", 1500, True, True, True, seed=1)
    assert safe.stranger == "rejected" and safe.outcome == "home"
    slow = F.fly("lora", "normal", 1500, True, False, False, seed=1)
    assert slow.down["buffer_dropped"] > 1000 and slow.gcs["latency_mean_ms"] > 1000
    ok = F.fly("lora", "minimal", 1500, True, False, False, seed=1)
    assert ok.down["buffer_dropped"] == 0


def test_lab_23_runs():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["radio_link"].run({"scenario": "stranger"}, seed=2)
    assert r.metrics["stranger"] == "obeyed" and r.metrics["outcome"] == "landed"
    assert any("Turn on message signing" in t["text"] for t in r.try_next)
    assert any("[start] FD" in s for s in r.summary)


@pytest.mark.skipif(__import__("os").environ.get("DRONELAB_SITL") != "1", reason="real SITL: set DRONELAB_SITL=1")
def test_real_ardupilot_gcs_failsafe_and_signing():
    from backend.sitl import launch
    from backend.sitl import link_check as LC
    if not launch.is_built():
        pytest.skip("ArduCopter SITL not built (scripts/sitl_setup.sh)")
    fs = LC.gcs_failsafe(True, say=lambda _t: None)
    assert fs["rtl"] and fs["rtl_after_s"] <= LC.FS_TIMEOUT_S + 1.5 and fs["mode_after_link_back"] == "RTL"
    sig = LC.signing(say=lambda _t: None)
    assert sig["no_signing"]["obeyed"]
    assert not sig["signing_unsigned"]["obeyed"] and sig["signing_unsigned"]["ack"] is None
    assert sig["signing_signed"]["obeyed"]
