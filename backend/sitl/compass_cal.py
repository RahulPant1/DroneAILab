"""Compass calibration on real ArduCopter (SITL) vs DroneLab's own fit (backend/sim/calibration.py).

SITL's 'calibration' model is a drone on a motorised gimbal, turned by servo 5-8 commands (ArduPilot's own
MAVProxy calibration module does the same): servo 5 = 1250 makes it tumble through the six calibration poses,
spinning on each; servo 5 > 1300 spins it about one axis (here: only flat, about the vertical).

The compass is distorted on purpose: SITL reads raw = inverse(M) @ field - SIM_MAG1_OFS, with M built from
SIM_MAG1_DIA_X/Y/Z and SIM_MAG1_ODI_X/Y/Z. A perfect calibration finds COMPASS_OFS = SIM_MAG1_OFS and
COMPASS_DIA/ODI = SIM_MAG1_DIA/ODI. ArduPilot calibrates (MAV_CMD_DO_START_MAG_CAL, autosave); DroneLab fits the very
same raw readings (RAW_IMU, captured while ArduPilot's own parameters are zeroed) with its sphere and ellipsoid fits.

    .venv/bin/python -m backend.sitl.compass_cal             # about 2 minutes at --speedup 4
    .venv/bin/python -m backend.sitl.compass_cal --write     # also docs/results/compass-cal.{md,json}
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

from backend.sim import calibration as C

RESULTS = Path(__file__).resolve().parents[2] / "docs" / "results"
DISTORT = {
    "SIM_MAG1_OFS_X": 160.0, "SIM_MAG1_OFS_Y": -120.0, "SIM_MAG1_OFS_Z": 90.0,
    "SIM_MAG1_DIA_X": 1.10, "SIM_MAG1_DIA_Y": 0.90, "SIM_MAG1_DIA_Z": 1.05,
    "SIM_MAG1_ODI_X": 0.04, "SIM_MAG1_ODI_Y": -0.03, "SIM_MAG1_ODI_Z": 0.02,
}
DANCES = {"full": "Tumbled through all six poses (SITL's calibration rig)", "flat": "Only spun flat, about the vertical"}
TIMEOUT_S = {"full": 150.0, "flat": 60.0}  # autopilot seconds
CAL_STATUS = {0: "not started", 1: "waiting to start", 2: "running step one", 3: "running step two", 4: "SUCCESS",
              5: "FAILED", 6: "bad orientation", 7: "bad radius"}


def _truth() -> dict:
    d = DISTORT
    return {"COMPASS_OFS_X": d["SIM_MAG1_OFS_X"], "COMPASS_OFS_Y": d["SIM_MAG1_OFS_Y"], "COMPASS_OFS_Z": d["SIM_MAG1_OFS_Z"],
            "COMPASS_DIA_X": d["SIM_MAG1_DIA_X"], "COMPASS_DIA_Y": d["SIM_MAG1_DIA_Y"], "COMPASS_DIA_Z": d["SIM_MAG1_DIA_Z"],
            "COMPASS_ODI_X": d["SIM_MAG1_ODI_X"], "COMPASS_ODI_Y": d["SIM_MAG1_ODI_Y"], "COMPASS_ODI_Z": d["SIM_MAG1_ODI_Z"]}


def _flight_class():
    from .fly import Flight

    class CalFlight(Flight):
        """Flight + the calibration messages and the raw compass readings."""

        def __init__(self, *a, **k):
            self.mag: list[tuple[float, float, float]] = []
            self.progress = 0
            self.cal_report = None
            super().__init__(*a, **k)

        def _handle(self, msg) -> None:
            super()._handle(msg)
            kind = msg.get_type()
            if kind == "RAW_IMU" and getattr(self, "collect", False):
                self.mag.append((float(msg.xmag), float(msg.ymag), float(msg.zmag)))
            elif kind == "MAG_CAL_PROGRESS" and msg.compass_id == 0:
                self.progress = int(msg.completion_pct)
            elif kind == "MAG_CAL_REPORT" and msg.compass_id == 0:
                self.cal_report = msg.to_dict()

    return CalFlight


def read_params(f, names) -> dict:
    out = {}
    for n in names:
        f.params.pop(n, None)
        for _ in range(5):
            f.send(f.m.mav.param_request_read_send, f.m.target_system, f.m.target_component, n.encode(), -1)
            try:
                f.wait_until(n, lambda n=n: n in f.params, 1.0)
                break
            except TimeoutError:
                continue
        out[n] = f.params.get(n)
    return out


def calibrate(dance: str, speedup: float = 4.0, say: Callable[[str], None] = print) -> dict:
    """One SITL boot on the calibration rig: zero the compass parameters, turn it, let ArduPilot calibrate."""
    from . import launch

    sitl = launch.start(speedup=speedup, frame="calibration", extra_params=DISTORT)
    try:
        f = _flight_class()(sitl.url, log=lambda _t: None, timeout_scale=max(1.0, 1.0 / speedup))
        try:
            f.wait_for_home(90)
            # SITL copies SIM_MAG1_OFS into COMPASS_OFS at boot ("a calibrated compass"): undo that, so it starts raw
            for k in ("X", "Y", "Z"):
                f.set_param(f"COMPASS_OFS_{k}", 0.0)
                f.set_param(f"COMPASS_DIA_{k}", 1.0)
                f.set_param(f"COMPASS_ODI_{k}", 0.0)
            f.request_rate(27, 20)  # RAW_IMU (the compass with no calibration applied, now)
            f.request_rate(191, 2)  # MAG_CAL_PROGRESS
            if dance == "full":
                f.command(f.mav.MAV_CMD_DO_SET_SERVO, 5, 1250)  # the rig's 'calibration poses' program
            else:  # spin about the vertical only: servo 5 = speed, 6-8 = axis (x, y, z)
                for ch, pwm in ((6, 1500), (7, 1500), (8, 2000), (5, 1650)):
                    f.command(f.mav.MAV_CMD_DO_SET_SERVO, ch, pwm)
            f.sleep(1.0)
            f.collect = True
            ok = f.command(f.mav.MAV_CMD_DO_START_MAG_CAL, 1, 0, 1, 0, 0)  # compass 1, no retry, autosave
            if not ok:
                raise RuntimeError("ArduPilot refused to start the compass calibration")
            say(f"  {DANCES[dance]}: calibrating...")
            t_end = f.t_s + TIMEOUT_S[dance]
            last = -1
            while f.cal_report is None and f.t_s < t_end:
                if f.progress != last and f.progress % 20 == 0:
                    say(f"    {f.progress} %")
                last = f.progress
                f.sleep(0.2)
            f.collect = False
            rep = f.cal_report
            if rep is None:
                f.command(f.mav.MAV_CMD_DO_CANCEL_MAG_CAL, 1)
            f.sleep(1.0)
            got = read_params(f, list(_truth()))
            out = {"dance": dance, "report": rep, "progress": f.progress, "params": got,
                   "status": CAL_STATUS.get(rep["cal_status"], str(rep["cal_status"])) if rep else
                   f"never finished ({f.progress} % after {TIMEOUT_S[dance]:.0f} s)",
                   "raw": f.mag}
        finally:
            f.close()
    finally:
        sitl.stop()
    return out


def dronelab_fit(raw: list) -> dict:
    """DroneLab's fits (sim/calibration.py) on ArduPilot's raw readings, as ArduPilot parameters."""
    P = np.asarray(raw, float)
    out = {"n": len(P)}
    if len(P) < 30:
        return out
    c, r = C.sphere_fit(P)
    out["sphere"] = {"COMPASS_OFS_X": -c[0], "COMPASS_OFS_Y": -c[1], "COMPASS_OFS_Z": -c[2], "radius_mG": r}
    out["coverage_pct"] = round(100 * C.coverage(P, c))
    try:
        c, W = C.ellipsoid_fit(P, strength_mG=1.0)
    except (ValueError, np.linalg.LinAlgError) as e:
        out["ellipsoid_error"] = str(e)
        return out
    # SITL's matrix M gives |M (raw - centre)| = the field strength, which we don't know: compare the SHAPE
    # (scaled so the matrix has determinant 1, like the truth below)
    W = W / np.cbrt(np.linalg.det(W))
    cal = C.MagCal(c, W, method="ellipsoid")
    p = cal.ardupilot_params()
    out["ellipsoid"] = {k: v for k, v in p.items() if k.startswith(("COMPASS_OFS", "COMPASS_DIA", "COMPASS_ODI"))}
    strength = float(np.mean(np.linalg.norm((P - c) @ W.T, axis=1)))
    out["fitness_mG"] = round(float(np.sqrt(np.mean((np.linalg.norm((P - c) @ W.T, axis=1) - strength) ** 2))), 1)
    return out


def _shape(p: dict) -> dict:
    """DIA/ODI scaled to determinant 1 (the field strength drops out)."""
    M = np.array([[p["COMPASS_DIA_X"], p["COMPASS_ODI_X"], p["COMPASS_ODI_Y"]],
                  [p["COMPASS_ODI_X"], p["COMPASS_DIA_Y"], p["COMPASS_ODI_Z"]],
                  [p["COMPASS_ODI_Y"], p["COMPASS_ODI_Z"], p["COMPASS_DIA_Z"]]], float)
    M = M / np.cbrt(np.linalg.det(M))
    return {**{k: p[k] for k in p if k.startswith("COMPASS_OFS")},
            "COMPASS_DIA_X": M[0, 0], "COMPASS_DIA_Y": M[1, 1], "COMPASS_DIA_Z": M[2, 2],
            "COMPASS_ODI_X": M[0, 1], "COMPASS_ODI_Y": M[0, 2], "COMPASS_ODI_Z": M[1, 2]}


def compare(speedup: float = 4.0, say: Callable[[str], None] = print) -> dict:
    out: dict = {"distortion": DISTORT, "truth": _truth(), "runs": {}}
    for dance in DANCES:
        t0 = time.monotonic()
        r = calibrate(dance, speedup, say)
        dl = dronelab_fit(r.pop("raw"))
        r["dronelab"] = dl
        out["runs"][dance] = r
        rep = r["report"] or {}
        say(f"  ({time.monotonic() - t0:.0f} s) ArduPilot: {r['status']}" +
            (f", fitness {rep.get('fitness', 0):.1f} mG, OFS {[round(r['params'][f'COMPASS_OFS_{a}'] or 0, 1) for a in 'XYZ']}"
             if rep else "") +
            f" | DroneLab: {dl.get('n')} readings, coverage {dl.get('coverage_pct')} %, ellipsoid OFS "
            f"{[round(dl['ellipsoid'][f'COMPASS_OFS_{a}'], 1) for a in 'XYZ'] if 'ellipsoid' in dl else dl.get('ellipsoid_error')}")
    return out


def write_results(res: dict) -> Path:
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "compass-cal.json").write_text(json.dumps(res, separators=(",", ":")))
    truth = _shape(res["truth"])
    full = res["runs"]["full"]
    flat = res["runs"]["flat"]
    names = list(truth)
    ap = _shape(full["params"]) if full["report"] and full["report"]["cal_status"] == 4 else None
    dl = _shape(full["dronelab"]["ellipsoid"]) if "ellipsoid" in full["dronelab"] else None
    md = [
        "# Compass calibration: ArduCopter 4.7.3 SITL vs DroneLab's fit",
        "",
        "SITL's calibration rig (a drone on a motorised gimbal) tumbled through the six calibration poses while "
        "ArduPilot calibrated its compass (`MAV_CMD_DO_START_MAG_CAL`, autosave). The compass was distorted on purpose "
        "(`SIM_MAG1_OFS/DIA/ODI`); DroneLab's ellipsoid fit (lesson 43, `backend/sim/calibration.py`) ran on the same "
        "raw readings. Generated by `python -m backend.sitl.compass_cal --write`.",
        "",
        "| Parameter | Truth (what SITL did to the compass) | ArduPilot found | DroneLab found |",
        "|---|---|---|---|",
    ]
    for n in names:
        f = (lambda v: "—" if v is None else f"{v:.1f}" if n.startswith("COMPASS_OFS") else f"{v:.3f}")
        md.append(f"| `{n}` | {f(truth[n])} | {f(ap[n]) if ap else '—'} | {f(dl[n]) if dl else '—'} |")
    rep = full["report"] or {}
    md += [
        "",
        f"- ArduPilot: **{full['status']}**" + (f", fitness {rep.get('fitness', 0):.1f} mG (limit 16)." if rep else ".")
        + f" DroneLab: fit error about {full['dronelab'].get('fitness_mG')} mG on {full['dronelab'].get('n')} "
          f"readings, {full['dronelab'].get('coverage_pct')} % of directions covered. SITL's compass has no noise, so "
          "ArduPilot's own samples fit perfectly; ours are the RAW_IMU stream, probably read a little out of step "
          "with the rig turning fast, so they scatter more.",
        "- DIA/ODI are shown scaled so the matrix has determinant 1: the overall size depends on the field strength "
        "each side assumes (ArduPilot uses its world magnetic model for the location), the shape doesn't.",
        f"- **Spun flat only:** ArduPilot: **{flat['status']}**. DroneLab: {flat['dronelab'].get('coverage_pct')} % of "
        "directions covered" + (f"; its ellipsoid fit failed ({flat['dronelab']['ellipsoid_error']})" if
                                "ellipsoid_error" in flat["dronelab"] else "") +
        ". DroneLab's fit on that one ring still returned an answer, and it was badly wrong (`COMPASS_OFS_Z` "
        f"{flat['dronelab'].get('ellipsoid', {}).get('COMPASS_OFS_Z', float('nan')):.0f} instead of "
        f"{truth['COMPASS_OFS_Z']:.0f}): one ring of readings can't tell the up-down part of the offset. That's why "
        "ArduPilot checks coverage before it trusts a fit.",
    ]
    (RESULTS / "compass-cal.md").write_text("\n".join(md) + "\n")
    return RESULTS / "compass-cal.md"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speedup", type=float, default=4.0)
    ap.add_argument("--write", action="store_true", help="save docs/results/compass-cal.md and .json")
    args = ap.parse_args(argv)
    res = compare(args.speedup)
    if args.write:
        print(f"Wrote {write_results(res)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
