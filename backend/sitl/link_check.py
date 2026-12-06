"""📡 The radio link on real ArduPilot (SITL): the GCS failsafe and MAVLink signing, as Lab 23 shows them.

1. GCS failsafe: our ground station sends a HEARTBEAT once a second (ArduPilot only counts heartbeats, RC overrides
   and MANUAL_CONTROL from MAV_GCS_SYSID as "the GCS is there"). The drone hovers 60 m out; we stop the heartbeats
   and time how long until it switches to RTL, with FS_GCS_ENABLE 1 (RTL) and 0 (off). Then the heartbeats come
   back: does it stay in RTL?
2. Signing: a stranger connects on a second port (SERIAL2, like a second radio) as system 66 and sends
   COMMAND_LONG MAV_CMD_NAV_LAND. First with no signing (ArduPilot obeys anyone), then after SETUP_SIGNING gave
   the autopilot a 32-byte key: the unsigned command is ignored (no COMMAND_ACK, no mode change), while the same
   command signed with the key is obeyed. ArduPilot always accepts unsigned packets on SERIAL0 (the USB port,
   assumed private): signing protects the radios.

    python -m backend.sitl.link_check            # both, prints the results
    python -m backend.sitl.link_check --write    # also docs/results/link-check.md + .json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import threading
import time
from pathlib import Path

from . import launch
from .fly import Flight, latlon_to_ne

RESULTS = Path(__file__).resolve().parents[2] / "docs" / "results"
OUT_M = 60.0
ALT_M = 20.0
FS_TIMEOUT_S = 5.0
KEY = hashlib.sha256(b"dronelab demo passphrase").digest()  # how MAVProxy/QGC turn a passphrase into the key
MAV_CMD_NAV_LAND = 21


class Heartbeats:
    """The ground station's 1 Hz HEARTBEAT (in autopilot time: faster in wall time when SITL runs sped up)."""

    def __init__(self, f: Flight, speedup: float):
        self.f, self.period = f, 1.0 / speedup
        self.on = threading.Event()
        self.on.set()
        self.stop_all = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        mav = self.f.mav
        while not self.stop_all.wait(self.period):
            if self.on.is_set():
                try:
                    self.f.send(self.f.m.mav.heartbeat_send, mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                except OSError:
                    return

    def close(self) -> None:
        self.stop_all.set()
        self.thread.join(timeout=2)


def _from_home_m(f: Flight) -> float:
    with f.lock:
        if f.home is None:
            return math.nan
        n, e = latlon_to_ne(f.pos["lat"], f.pos["lon"], *f.home)
    return math.hypot(n, e)


def _wait(f: Flight, cond, autopilot_s: float, speedup: float) -> bool:
    """Wait until cond() or `autopilot_s` of autopilot time have passed."""
    t0, deadline = f.t_s, time.monotonic() + autopilot_s / speedup + 30.0
    while time.monotonic() < deadline and f.t_s - t0 < autopilot_s:
        if cond():
            return True
        time.sleep(0.05)
    return bool(cond())


def _landed(f: Flight) -> bool:
    return not f.armed and f.pos["rel_alt_m"] < 1.0


def gcs_failsafe(enabled: bool, speedup: float = 4.0, say=print) -> dict:
    """Hover OUT_M north, stop the heartbeats, see what ArduPilot does."""
    sitl = launch.start(speedup=speedup, extra_params={"FS_GCS_ENABLE": 1 if enabled else 0,
                                                       "FS_GCS_TIMEOUT": FS_TIMEOUT_S})
    f = hb = None
    try:
        f = Flight(sitl.url, log=say, timeout_scale=max(1.0, 1.0 / speedup))
        hb = Heartbeats(f, speedup)
        f.wait_for_home()
        f.set_mode("GUIDED")
        f.arm_when_ready()
        f.takeoff(ALT_M)
        f.fly_to_local(0.0, OUT_M, ALT_M)
        out_m = _from_home_m(f)
        hb.on.clear()
        t_cut = f.t_s
        say(f"Heartbeats stopped at {out_m:.0f} m from home")
        rtl = _wait(f, lambda: f.mode == "RTL", 15.0, speedup)
        res = {"enabled": enabled, "out_m": round(out_m, 1), "rtl": rtl, "messages": []}
        if rtl:
            res["rtl_after_s"] = round(f.t_s - t_cut, 1)
            res["rtl_at_m"] = round(_from_home_m(f), 1)
            time.sleep(3.0 / speedup)
            hb.on.set()  # the link comes back
            _wait(f, lambda: False, 4.0, speedup)
            res["mode_after_link_back"] = f.mode
            _wait(f, lambda: _landed(f), 120.0, speedup)
            res["landed_from_home_m"] = round(_from_home_m(f), 1)
        else:
            res["mode_after_15s"] = f.mode
            res["still_at_m"] = round(_from_home_m(f), 1)
        res["messages"] = [m for _, m in f.text_log if "ailsafe" in m or "GCS" in m][:5]
        return res
    finally:
        if hb:
            hb.close()
        if f:
            f.close()
        sitl.stop()


def _stranger_land(stranger, f: Flight, signed: bool, speedup: float) -> dict:
    """The second link sends LAND; did ArduPilot answer it and change mode?"""
    from pymavlink import mavutil
    if signed:
        ts = int((time.time() - 1420070400) * 100_000)
        stranger.setup_signing(KEY, sign_outgoing=True, initial_timestamp=ts)
    stranger.mav.command_long_send(1, 1, MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
    ack, t_end = None, time.monotonic() + 4.0 / speedup + 1.0
    while time.monotonic() < t_end:
        msg = stranger.recv_match(blocking=True, timeout=0.2)
        if msg is not None and msg.get_type() == "COMMAND_ACK" and msg.command == MAV_CMD_NAV_LAND:
            ack = int(msg.result)
    obeyed = f.mode == "LAND"
    return {"signed": signed, "ack": None if ack is None else ("accepted" if ack == mavutil.mavlink.MAV_RESULT_ACCEPTED
                                                                else f"result {ack}"),
            "mode": f.mode, "obeyed": obeyed}


def signing(speedup: float = 1.0, say=print) -> dict:
    """Unsigned LAND from a stranger before and after signing; then the same command signed with the key.
    Speedup 1: signing timestamps come from the wall clock and ArduPilot compares them with its GPS time."""
    from pymavlink import mavutil
    sitl = launch.start(speedup=speedup, companion_port=True)
    f = hb = stranger = None
    res: dict = {}
    try:
        f = Flight(sitl.url, log=say)
        hb = Heartbeats(f, speedup)
        stranger = mavutil.mavlink_connection(sitl.companion_url, source_system=66, source_component=1)
        if stranger.wait_heartbeat(timeout=30) is None:
            raise TimeoutError("no heartbeat on the second port")
        f.wait_for_home()

        def up() -> None:
            f.set_mode("GUIDED")
            f.arm_when_ready()
            f.takeoff(10.0)

        up()
        res["no_signing"] = _stranger_land(stranger, f, False, speedup)
        say(f"No signing: stranger's LAND -> {res['no_signing']}")
        _wait(f, lambda: _landed(f), 90.0, speedup)

        ts = int((time.time() - 1420070400) * 100_000)
        f.send(f.m.mav.setup_signing_send, 1, 1, KEY, ts)  # only accepted while disarmed
        f.m.setup_signing(KEY, sign_outgoing=True, allow_unsigned_callback=lambda *_: True, initial_timestamp=ts)
        _wait(f, lambda: False, 2.0, speedup)
        up()
        res["signing_unsigned"] = _stranger_land(stranger, f, False, speedup)
        say(f"Signing on: stranger's unsigned LAND -> {res['signing_unsigned']}")
        res["signing_signed"] = _stranger_land(stranger, f, True, speedup)
        say(f"Signing on: LAND signed with the key -> {res['signing_signed']}")
        _wait(f, lambda: _landed(f), 90.0, speedup)
        f.send(f.m.mav.setup_signing_send, 1, 1, bytes(32), 0)  # all zeros = signing off again
        res["messages"] = [m for _, m in f.text_log if "igning" in m][:5]
        return res
    finally:
        if stranger:
            stranger.close()
        if hb:
            hb.close()
        if f:
            f.close()
        sitl.stop()


def write_results(fs_on: dict, fs_off: dict, sig: dict) -> None:
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "link-check.json").write_text(json.dumps({"fs_on": fs_on, "fs_off": fs_off, "signing": sig}, indent=1))

    def act(r: dict) -> str:
        return (f"RTL after {r['rtl_after_s']} s (heartbeats back: still {r['mode_after_link_back']}); "
                f"landed {r['landed_from_home_m']} m from home") if r["rtl"] else \
            f"nothing: still {r['mode_after_15s']} at {r['still_at_m']} m after 15 s"

    def sg(r: dict) -> str:
        return f"{'obeyed' if r['obeyed'] else 'ignored'} (reply: {r['ack'] or 'none'}, mode {r['mode']})"

    md = f"""# The radio link on ArduCopter 4.7.3 SITL

Generated by `python -m backend.sitl.link_check --write`. DroneLab's model of this is Lab 23 (lesson 45).

## GCS failsafe
The ground station sends a HEARTBEAT once a second. Hovering {OUT_M:.0f} m from home, the heartbeats stop
(`FS_GCS_TIMEOUT` = {FS_TIMEOUT_S:.0f} s).

| `FS_GCS_ENABLE` | What ArduPilot did |
|---|---|
| 1 (RTL) | {act(fs_on)} |
| 0 (off) | {act(fs_off)} |

## Message signing
A stranger on a second port (SERIAL2, as a second radio would be), system id 66, sends `COMMAND_LONG` LAND.

| | Stranger's LAND |
|---|---|
| no signing | {sg(sig['no_signing'])} |
| signing on, unsigned | {sg(sig['signing_unsigned'])} |
| signing on, signed with the key | {sg(sig['signing_signed'])} |

ArduPilot always accepts unsigned packets on SERIAL0 (USB, assumed private), and a few radio messages
(RADIO_STATUS) on any port. The key is set with `SETUP_SIGNING`, only while disarmed.
"""
    (RESULTS / "link-check.md").write_text(md)
    print(f"Wrote {RESULTS / 'link-check.md'}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    say = lambda t: print(t, flush=True)  # noqa: E731
    fs_on = gcs_failsafe(True, say=say)
    print("FS_GCS_ENABLE 1:", fs_on, flush=True)
    fs_off = gcs_failsafe(False, say=say)
    print("FS_GCS_ENABLE 0:", fs_off, flush=True)
    sig = signing(say=say)
    print("signing:", sig, flush=True)
    if a.write:
        write_results(fs_on, fs_off, sig)
    return 0


if __name__ == "__main__":
    sys.exit(main())
