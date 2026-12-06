"""Optical flow on real ArduCopter (SITL): no GPS at all, a downward flow sensor + rangefinder, EKF3 fusing flow.

The same two flights as DroneLab's Lab 16 (visual odometry), so the two can be compared:
  hover   hold one spot for 60 s at 3 m in a 2 m/s wind (Lab 16: 2 m/s toward 30°, gusts 0.5 m/s)
  square  two laps of a 10 m square at 1.5 m/s, then hold at the start

ArduPilot setup (fresh SITL per variant; these need a reboot):
  SIM_FLOW_ENABLE = 1, FLOW_TYPE = 10       SITL's simulated flow sensor (PX4Flow-like, 10 Hz, noise SIM_FLOW_RND)
  RNGFND1_TYPE = 1 (analog, pin 0)          a downward rangefinder (flow needs the height to turn rad/s into m/s)
  SIM_GPS1_ENABLE = 0, GPS1_TYPE = 0        no GPS at all
  EK3_SRC1_POSXY = 0, EK3_SRC1_VELXY = 5    EKF3: no position source, horizontal velocity from optical flow
  EK3_SRC1_VELZ = 0                         (ArduPilot's own flow autotest settings)

The EKF origin is set by message (SET_GPS_GLOBAL_ORIGIN, as Mission Planner's "Set EKF origin here") once EKF3 has
started: with no GPS, that is the only way ArduPilot learns where on Earth it is, and so its magnetic declination
(COMPASS_DEC, auto = 12.8° at SITL's home in Canberra).

Variants:
  default   ArduPilot's defaults (flow noise SIM_FLOW_RND = 0.05), origin set
  no_origin the origin is never set: no declination, so its "north" is magnetic north, 12.8° off true north
  fxscaler  FLOW_FXSCALER = +200: the sensor's X axis reads 20 % too much (a lens whose focal length is off).
            X-axis flow comes from moving SIDEWAYS; the nose is held north, so east-west legs are the ones affected.
  noisy     SIM_FLOW_RND = 0.3: a poor sensor over a dull floor

Truth = SIM_STATE (where the simulator really has the drone), estimate = LOCAL_POSITION_NED (what EKF3 believes).

    .venv/bin/python -m backend.sitl.flow_flight              # about 3 minutes at --speedup 4
    .venv/bin/python -m backend.sitl.flow_flight --write      # also docs/results/flow-compare.{md,json}
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Callable

import numpy as np

RESULTS = Path(__file__).resolve().parents[2] / "docs" / "results"
FLOW = {
    "SIM_FLOW_ENABLE": 1, "FLOW_TYPE": 10,
    "RNGFND1_TYPE": 1, "RNGFND1_MIN": 0, "RNGFND1_MAX": 40.0, "RNGFND1_SCALING": 12.12, "RNGFND1_PIN": 0,
    "SIM_GPS1_ENABLE": 0, "GPS1_TYPE": 0,
    "EK3_SRC1_POSXY": 0, "EK3_SRC1_VELXY": 5, "EK3_SRC1_VELZ": 0,
}
# Lab 16's wind is 2 m/s blowing TOWARD 30° (ENU, from east) = toward bearing 60° = coming FROM bearing 240°
WIND = {"SIM_WIND_SPD": 2.0, "SIM_WIND_DIR": 240.0, "SIM_WIND_TURB": 0.5}
VARIANTS = {
    "default": ("Defaults (flow noise 0.05), EKF origin set", {}),
    "no_origin": ("EKF origin never set (no magnetic declination)", {}),
    "fxscaler": ("FLOW_FXSCALER = +200 (X axis reads 20 % too much)", {"FLOW_FXSCALER": 200}),
    "noisy": ("Noisy flow sensor (SIM_FLOW_RND = 0.3)", {"SIM_FLOW_RND": 0.3}),
}
HEIGHT_M = 3.0
HOVER_S = 60.0
SQUARE_M = 10.0
SPEED_M_S = 1.5
LAPS = 2
END_HOLD_S = 6.0
SAMPLE_S = 0.1
# position + yaw (nose held north), no velocity / acceleration / yaw rate
POS_YAW_MASK = 0b0000_1001_1111_1000


class _Recorder:
    """Truth (SIM_STATE) vs estimate (LOCAL_POSITION_NED) at 10 Hz of autopilot time, in ENU metres from the take-off spot."""

    def __init__(self, f):
        from .fly import latlon_to_ne

        self.f, self.ne = f, latlon_to_ne
        self.origin: tuple[float, float, float] | None = None
        self.rows: list[tuple] = []  # (t, phase, truth e, n, u, est e, n, u, target e, n)
        self._next = 0.0

    def set_origin(self) -> None:
        with self.f.lock:
            t = self.f.truth3d
        if t is None:
            raise RuntimeError("No SIM_STATE (truth) from SITL")
        self.origin = (t["lat"], t["lon"], t["alt_amsl_m"])

    def sample(self, phase: str, target: tuple[float, float]) -> None:
        f = self.f
        with f.lock:
            t, est, ts = f.truth3d, f.lpn, f.t_s
        if t is None or est is None or self.origin is None or ts < self._next:
            return
        self._next = ts + SAMPLE_S
        n, e = self.ne(t["lat"], t["lon"], self.origin[0], self.origin[1])
        u = t["alt_amsl_m"] - self.origin[2]
        self.rows.append((round(ts, 2), phase, e, n, u, est[1], est[0], -est[2], target[0], target[1]))


def _flight_class():
    from .fly import Flight

    class FlowFlight(Flight):
        """Flight + the EKF's local position (LOCAL_POSITION_NED): without GPS there is no lat/lon to read."""

        lpn: tuple[float, float, float] | None = None

        def _handle(self, msg) -> None:
            super()._handle(msg)
            if msg.get_type() == "LOCAL_POSITION_NED":
                with self.lock:
                    self.lpn = (msg.x, msg.y, msg.z)

    return FlowFlight


def _goto(f, rec: _Recorder, phase: str, e: float, n: float, tol_m: float = 0.3, timeout_s: float = 60.0) -> None:
    """Fly to (east, north) at HEIGHT_M with the nose north, until the EKF says it's there (it flies on its estimate)."""
    deadline = f.t_s + timeout_s
    while True:
        f.send(f.m.mav.set_position_target_local_ned_send, 0, f.m.target_system, f.m.target_component,
               f.mav.MAV_FRAME_LOCAL_NED, POS_YAW_MASK, n, e, -HEIGHT_M, 0, 0, 0, 0, 0, 0, 0.0, 0)
        rec.sample(phase, (e, n))
        with f.lock:
            est = f.lpn
        if est is not None and math.hypot(est[1] - e, est[0] - n) < tol_m:
            return
        if f.t_s > deadline:
            raise TimeoutError(f"Didn't reach ({e:.0f}, {n:.0f}) on the estimate")
        f.sleep(0.02)


def _hold(f, rec: _Recorder, phase: str, e: float, n: float, seconds: float) -> None:
    end = f.t_s + seconds
    while f.t_s < end:
        f.send(f.m.mav.set_position_target_local_ned_send, 0, f.m.target_system, f.m.target_component,
               f.mav.MAV_FRAME_LOCAL_NED, POS_YAW_MASK, n, e, -HEIGHT_M, 0, 0, 0, 0, 0, 0, 0.0, 0)
        rec.sample(phase, (e, n))
        f.sleep(0.02)


def set_origin(f, timeout_s: float = 20.0) -> None:
    """Tell EKF3 where on Earth it is (SITL's home), once it has started (relative aiding); repeat until "origin set"."""
    from .launch import HOME

    lat, lon, alt = HOME[:3]
    f.wait_until("EKF3 relative aiding", lambda: any("relative aiding" in m for m in f.report.messages), 90)
    deadline = time.monotonic() + timeout_s
    while not any("origin set" in m for m in f.report.messages):
        if time.monotonic() > deadline:
            raise TimeoutError("EKF3 never accepted the origin")
        f.send(f.m.mav.set_gps_global_origin_send, f.m.target_system, int(lat * 1e7), int(lon * 1e7), int(alt * 1000), 0)
        f.sleep(0.5)


def fly(params: dict[str, float], speedup: float = 4.0, say: Callable[[str], None] = print, origin: bool = True) -> dict:
    """One SITL boot: take off on flow, hover, fly the square, land. Returns the recorded rows."""
    from . import launch

    sitl = launch.start(speedup=speedup, extra_params=params)
    try:
        f = _flight_class()(sitl.url, log=lambda _t: None, timeout_scale=max(1.0, 1.0 / speedup))
        try:
            f.request_rate(108, 20)  # SIM_STATE (truth)
            f.request_rate(32, 20)  # LOCAL_POSITION_NED (estimate)
            f.wait_until("EKF fusing optical flow", lambda: any("fusing optical flow" in m for m in f.report.messages), 90)
            if origin:
                set_origin(f)
            f.wait_until("local position", lambda: f.lpn is not None and f.truth3d is not None, 30)
            f.set_param("WP_SPD", SPEED_M_S)  # 4.7: m/s (was WPNAV_SPEED in cm/s)
            f.set_mode("GUIDED")
            rec = _Recorder(f)
            rec.set_origin()
            f.arm_when_ready(90)
            f.takeoff(HEIGHT_M)
            _goto(f, rec, "climb", 0.0, 0.0, tol_m=0.3)
            say(f"  hovering {HOVER_S:.0f} s...")
            _hold(f, rec, "hover", 0.0, 0.0, HOVER_S)
            say(f"  {LAPS} laps of a {SQUARE_M:.0f} m square...")
            corners = [(SQUARE_M, 0.0), (SQUARE_M, SQUARE_M), (0.0, SQUARE_M), (0.0, 0.0)] * LAPS
            for e, n in corners:
                _goto(f, rec, "square", e, n)
            _hold(f, rec, "end", 0.0, 0.0, END_HOLD_S)
            f.set_mode("LAND")
            f.wait_until("landed", lambda: not f.armed, 90)
            f.send(f.m.mav.param_request_read_send, f.m.target_system, f.m.target_component, b"COMPASS_DEC", -1)
            f.sleep(1.0)
            dec = f.params.get("COMPASS_DEC")
            texts = [m for m in f.report.messages if "EKF" in m or "flow" in m.lower()]
        finally:
            f.close()
    finally:
        sitl.stop()
    return {"rows": rec.rows, "texts": texts[-12:], "declination_deg": None if dec is None else round(math.degrees(dec), 1)}


def measure(rows: list[tuple]) -> dict:
    """The same numbers as Lab 16: estimate error (est vs truth), how far it really is from where it should be."""
    a = np.array([r[2:] for r in rows], float)
    phase = np.array([r[1] for r in rows])
    t = np.array([r[0] for r in rows])
    truth, est, target = a[:, 0:2], a[:, 3:5], a[:, 6:8]
    err = np.hypot(*(est - truth).T)
    off = np.hypot(*(truth - target).T)
    out: dict = {}
    h = phase == "hover"
    if h.any():
        out["hover"] = {"err_final_m": round(float(err[h][-1]), 2), "err_max_m": round(float(err[h].max()), 2),
                        "off_final_m": round(float(off[h][-1]), 2), "off_max_m": round(float(off[h].max()), 2),
                        "height_rms_m": round(float(np.sqrt(np.mean((a[h, 2] - HEIGHT_M) ** 2))), 2)}
    s = (phase == "square") | (phase == "end")
    if s.any():
        tr = truth[s]
        flown = float(np.sum(np.hypot(*np.diff(tr, axis=0).T)))
        sq = phase == "square"
        out["square"] = {"err_final_m": round(float(err[s][-1]), 2), "err_max_m": round(float(err[s].max()), 2),
                         "off_final_m": round(float(off[s][-1]), 2), "flown_m": round(flown, 1),
                         "drift_pct": round(100.0 * float(err[s][-1]) / max(flown, 1e-6), 2),
                         **legs(phase, truth, target),
                         "time_s": round(float(t[sq][-1] - t[sq][0]), 1)}
    return out


def legs(phase: np.ndarray, truth: np.ndarray, target: np.ndarray) -> dict:
    """Where the drone REALLY was each time its estimate reached a corner -> the real length of the east-west and
    north-south legs, and how far the real legs are turned from the planned ones (a heading error)."""
    idx = np.flatnonzero((phase == "square") | (phase == "end"))
    marks = [int(idx[0]) - 1] if idx[0] > 0 else []
    marks += [int(i) - 1 for i in idx[1:] if np.any(target[i] != target[i - 1])]  # the row before the target moved on
    sq = np.flatnonzero(phase == "square")
    if len(sq) and (not marks or marks[-1] != int(sq[-1])):
        marks.append(int(sq[-1]))  # home again (the end hold has the same target as the last leg)
    pts = truth[marks]
    tg = target[marks]
    ew, ns, turn = [], [], []
    for k in range(1, len(pts)):
        plan = tg[k] - tg[k - 1]
        real = pts[k] - pts[k - 1]
        if np.hypot(*plan) < 1.0:
            continue
        (ew if abs(plan[0]) > abs(plan[1]) else ns).append(float(np.hypot(*real)))
        d = math.atan2(real[1], real[0]) - math.atan2(plan[1], plan[0])
        turn.append(math.degrees((d + math.pi) % (2 * math.pi) - math.pi))
    return {"east_leg_m": round(float(np.mean(ew)), 2) if ew else None,
            "north_leg_m": round(float(np.mean(ns)), 2) if ns else None,
            "heading_err_deg": round(float(np.mean(turn)), 1) if turn else None,
            "corners_real": [[round(float(x), 2), round(float(y), 2)] for x, y in pts]}


def dronelab_numbers(seed: int = 1) -> dict:
    """DroneLab's own flow navigation (Lab 16, grass, 3 m, the 'flow' method) on the same two flights."""
    from backend.experiments import get_experiment

    E = get_experiment("visual_odometry")
    out = {}
    for flight in ("hover", "square"):
        m = E.run({"method": "flow", "surface": "grass", "height_m": HEIGHT_M, "flight": flight}, seed=seed).metrics
        out[flight] = {k: m[k] for k in ("err_final_m", "err_max_m", "off_final_m", "drift_pct", "flown_m")}
    return out


def compare(speedup: float = 4.0, variants=tuple(VARIANTS), say: Callable[[str], None] = print) -> dict:
    out: dict = {"flow": FLOW, "wind": WIND, "runs": {}}
    for key in variants:
        name, extra = VARIANTS[key]
        say(f"{name}: flying...")
        t0 = time.monotonic()
        rec = fly({**FLOW, **WIND, **extra}, speedup, say, origin=key != "no_origin")
        res = measure(rec["rows"])
        res["declination_deg"] = rec["declination_deg"]
        res["params"] = extra
        res["autopilot"] = rec["texts"]
        res["rows"] = [[round(v, 2) if isinstance(v, float) else v for v in r] for r in rec["rows"][::10]]  # 1 Hz
        out["runs"][key] = res
        h, s = res.get("hover", {}), res.get("square", {})
        say(f"  ({time.monotonic() - t0:.0f} s) hover: thinks it's {h.get('err_final_m')} m from where it is, really "
            f"{h.get('off_final_m')} m from the spot; square: error {s.get('err_final_m')} m after {s.get('flown_m')} m "
            f"({s.get('drift_pct')} %), real legs {s.get('east_leg_m')} m E-W, {s.get('north_leg_m')} m N-S, turned {s.get('heading_err_deg')}°")
    say("DroneLab (Lab 16, flow, grass)...")
    out["dronelab"] = dronelab_numbers()
    return out


def write_results(res: dict) -> Path:
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "flow-compare.json").write_text(json.dumps(res, separators=(",", ":")))
    runs, dl = res["runs"], res["dronelab"]
    md = [
        "# Optical flow with no GPS: ArduCopter 4.7.3 SITL vs DroneLab",
        "",
        "No GPS at all. A downward optical-flow sensor and a rangefinder; the EKF turns 'how fast the ground slides "
        "past' × 'how high' into velocity, and adds it up into a position. The same flights as DroneLab's Lab 16: hover "
        f"60 s at {HEIGHT_M:.0f} m in a 2 m/s wind, then two laps of a {SQUARE_M:.0f} m square at {SPEED_M_S} m/s. "
        "Generated by `python -m backend.sitl.flow_flight --write`.",
        "",
        "ArduPilot settings: `SIM_FLOW_ENABLE` 1, `FLOW_TYPE` 10, `RNGFND1_TYPE` 1, `SIM_GPS1_ENABLE` 0, `GPS1_TYPE` 0, "
        "`EK3_SRC1_POSXY` 0, `EK3_SRC1_VELXY` 5 (optical flow), `EK3_SRC1_VELZ` 0; wind `SIM_WIND_SPD` 2, "
        "`SIM_WIND_DIR` 240, `SIM_WIND_TURB` 0.5.",
        "",
        "| | Hover: estimate error after 60 s | Hover: really this far from the spot | Square: estimate error at the end "
        "| Drift (% of distance) | Real legs of the 10 m square (E-W / N-S) | Real legs turned by |",
        "|---|---|---|---|---|---|---|",
    ]
    for key, r in runs.items():
        h, s = r.get("hover", {}), r.get("square", {})
        md.append(f"| ArduPilot: {VARIANTS[key][0]} | {h.get('err_final_m')} m | {h.get('off_final_m')} m | "
                  f"{s.get('err_final_m')} m | {s.get('drift_pct')} % | {s.get('east_leg_m')} / {s.get('north_leg_m')} m | "
                  f"{s.get('heading_err_deg')}° |")
    md.append(f"| DroneLab Lab 16 (flow, grass) | {dl['hover']['err_final_m']} m | {dl['hover']['off_final_m']} m | "
              f"{dl['square']['err_final_m']} m | {dl['square']['drift_pct']} % | — | — |")
    d = runs.get("default", {}).get("square", {})
    no = runs.get("no_origin", {}).get("square", {})
    fx = runs.get("fxscaler", {}).get("square", {})
    md += [
        "",
        "- *Estimate error* = how far the EKF's position is from where the simulator really has the drone. With no "
        "GPS nothing ever corrects it: it's dead reckoning on measured velocity, so it grows with the distance flown.",
        "- *Real legs*: where the drone really was each time its estimate reached a corner. *Turned by* = the angle "
        "between the real legs and the planned ones (negative = clockwise).",
    ]
    if d and no:
        md.append(f"- **EKF origin never set**: the real legs are turned by {no.get('heading_err_deg')}° (with the "
                  f"origin: {d.get('heading_err_deg')}°). With no GPS ArduPilot doesn't know where on Earth it is, so "
                  f"it can't look up the magnetic declination (here {runs['default'].get('declination_deg')}°, "
                  "SITL's home is in Canberra): its compass 'north' is magnetic north. Setting the EKF origin (Mission "
                  "Planner: right-click, 'Set EKF Origin Here') fixes it: COMPASS_AUTODEC fills COMPASS_DEC in.")
    if d and fx:
        md.append(f"- **FLOW_FXSCALER = +200**: the sensor's X axis (sideways motion; the nose is held north) reads 20 % "
                  f"too much, so when it thinks it has gone 10 m east it has really gone {fx.get('east_leg_m')} m "
                  f"(default {d.get('east_leg_m')} m; north-south legs {fx.get('north_leg_m')} m, unchanged). The square "
                  "shrinks east-west, but it still comes back to the start: the same scale error on the way out and "
                  "back cancels. A closed loop hides a scale error; ArduPilot's in-flight flow calibration (RC option "
                  "158) fits FLOW_FXSCALER / FLOW_FYSCALER against the gyro to find it.")
    md += [
        "- Holding a spot for a minute, both stay within about half a metre. Round the square ArduPilot's estimate "
        f"ends {d.get('err_final_m') if d else '?'} m off ({d.get('drift_pct') if d else '?'} % of the distance), "
        f"DroneLab's {dl['square']['err_final_m']} m ({dl['square']['drift_pct']} %). Not the same sensor or filter: "
        "DroneLab's flow is a 64 × 64 camera picture matched by phase correlation (lesson 33) into its own small EKF, "
        "and its simulated compass has no declination to get wrong; ArduPilot's SITL sensor is a flow rate plus "
        "noise at 10 Hz into EKF3, whose heading was still 2-4° off here. Either way the error only grows (0.5-2 % of "
        "the distance is 5-20 m per kilometre): flow is good for holding a spot without GPS, not for long trips.",
    ]
    (RESULTS / "flow-compare.md").write_text("\n".join(md) + "\n")
    return RESULTS / "flow-compare.md"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speedup", type=float, default=4.0)
    ap.add_argument("--variant", action="append", choices=sorted(VARIANTS), help="only these (default: all)")
    ap.add_argument("--write", action="store_true", help="save docs/results/flow-compare.md and .json")
    args = ap.parse_args(argv)
    res = compare(args.speedup, tuple(args.variant or VARIANTS))
    if args.write:
        print(f"Wrote {write_results(res)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
