"""Onboard Lua scripts on real ArduCopter (SITL): flown with and without each script.

ArduPilot runs Lua scripts ON the flight controller (SCR_ENABLE = 1, scripts in the SD card's APM/scripts folder;
in SITL, ./scripts next to where it runs). That's how people add their own behaviour without changing the
firmware. Ours are in backend/sitl/lua/:

  keep_out.lua      a no-fly circle ArduPilot's fence doesn't know about: brake, then go home
  figure_eight.lua  a figure eight by itself in GUIDED (position + velocity feed-forward; SCR_USER2 = 1: position only)
  battery_home.lua  come home when the battery only just covers the trip back (or the cells sag)

    .venv/bin/python -m backend.sitl.lua_scripts            # about 6 minutes at --speedup 4
    .venv/bin/python -m backend.sitl.lua_scripts --write    # also docs/results/lua-scripts.{md,json}
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from pathlib import Path
from typing import Callable

import numpy as np

LUA_DIR = Path(__file__).resolve().parent / "lua"
RESULTS = Path(__file__).resolve().parents[2] / "docs" / "results"
SCRIPTS = ("keep_out", "figure_eight", "battery_home")
ZONE = (40.0, 0.0, 12.0)  # keep_out.lua: east, north, radius (must match the script's settings)
EIGHT = (15.0, 30.0, 2)  # figure_eight.lua: size, lap time, laps
ALT_M = 10.0


def install(names: tuple[str, ...]) -> Path:
    """Put exactly these scripts in SITL's scripts folder (removing any others)."""
    from .launch import RUN_DIR

    d = RUN_DIR / "scripts"
    d.mkdir(parents=True, exist_ok=True)
    for p in d.glob("*.lua"):
        p.unlink()
    for n in names:
        shutil.copy(LUA_DIR / f"{n}.lua", d / f"{n}.lua")
    return d


def _session(scripts: tuple[str, ...], extra: dict | None, speedup: float):
    from . import launch
    from .fly import Flight

    install(scripts)
    sitl = launch.start(speedup=speedup, extra_params={"SCR_ENABLE": 1, **(extra or {})})
    try:
        f = Flight(sitl.url, log=lambda _t: None, timeout_scale=max(1.0, 1.0 / speedup))
    except Exception:
        sitl.stop()
        raise
    return sitl, f


def _up(f) -> None:
    f.request_rate(108, 10)  # SIM_STATE truth
    f.wait_for_home(90)
    f.wait_until("EKF position", lambda: f.ekf_ok, 90)
    f.set_mode("GUIDED")
    f.arm_when_ready()
    f.takeoff(ALT_M)


def _truth(f) -> tuple[float, float, float] | None:
    with f.lock:
        t = f.truth_enu3()
    return None if t is None else t[:3]


def _until(f, cond, limit_s: float, every=None) -> None:
    end = f.t_s + limit_s
    while f.t_s < end and not cond():
        if every:
            every()
        f.sleep(0.05)


def fly_keep_out(with_script: bool, speedup: float = 4.0) -> dict:
    """Fly straight east through the zone at the default speed."""
    sitl, f = _session(("keep_out",) if with_script else (), None, speedup)
    path: list = []
    try:
        _up(f)
        f.send_position_target(80.0, 0.0, ALT_M)

        def rec():
            p = _truth(f)
            if p:
                path.append(p)

        _until(f, lambda: (not f.armed) or (len(path) > 5 and abs(path[-1][0] - 80.0) < 1.0), 120, rec)
        if f.armed and f.mode == "GUIDED":
            f.set_mode("LAND")
            _until(f, lambda: not f.armed, 60)
        modes = [m for _, m in f.mode_log]
        msgs = [m for m in f.report.messages if "No-fly" in m or "keep_out" in m]
    finally:
        f.close()
        sitl.stop()
    P = np.array(path)
    d = np.hypot(P[:, 0] - ZONE[0], P[:, 1] - ZONE[1])
    return {"script": with_script, "closest_to_centre_m": round(float(d.min()), 1), "radius_m": ZONE[2],
            "entered": bool(d.min() < ZONE[2]), "modes": modes, "messages": msgs,
            "end_from_home_m": round(float(math.hypot(*P[-1, :2])), 1)}


def fly_figure_eight(feedforward: bool, speedup: float = 4.0) -> dict:
    size, lap_s, laps = EIGHT
    sitl, f = _session(("figure_eight",), {"SCR_USER2": 0 if feedforward else 1}, speedup)
    path: list = []
    try:
        _up(f)
        start = _truth(f)
        f.set_param("SCR_USER1", 1)
        t0 = f.t_s

        def rec():
            p = _truth(f)
            if p:
                path.append((f.t_s - t0, *p))

        _until(f, lambda: any("laps done" in m for m in f.report.messages), laps * lap_s + 60, rec)
        done = any("laps done" in m for m in f.report.messages)
        f.set_mode("LAND")
        _until(f, lambda: not f.armed, 60)
    finally:
        f.close()
        sitl.stop()
    P = np.array(path)
    ph = np.linspace(0, 2 * math.pi, 2000)
    curve = np.column_stack([start[0] + size * np.sin(ph), start[1] + size * np.sin(ph) * np.cos(ph)])
    err = np.array([np.min(np.hypot(curve[:, 0] - x, curve[:, 1] - y)) for _, x, y, _ in P])
    # where the script's target was at each moment (the same speed-up as the script: rate = full x min(1, t/10))
    full = 2 * math.pi / lap_s
    t = P[:, 0]
    ph = full * np.where(t <= 10.0, t * t / 20.0, 5.0 + (t - 10.0))
    ph = np.minimum(ph, laps * 2 * math.pi)
    tx, ty = start[0] + size * np.sin(ph), start[1] + size * np.sin(ph) * np.cos(ph)
    behind = np.hypot(P[:, 1] - tx, P[:, 2] - ty)
    lap = (t > 10.0) & (ph < laps * 2 * math.pi)  # after the speed-up, before the end
    return {"feedforward": feedforward, "done": done, "time_s": round(float(P[-1, 0]), 1),
            "path_err_mean_m": round(float(err[lap].mean()), 2), "path_err_max_m": round(float(err[lap].max()), 2),
            "behind_mean_m": round(float(behind[lap].mean()), 2), "behind_max_m": round(float(behind[lap].max()), 2),
            "width_m": round(float(P[:, 1].max() - P[:, 1].min()), 1),
            "path": [[round(float(x - start[0]), 2), round(float(y - start[1]), 2)] for _, x, y, _ in P[::10]]}


BATTERY = {"SIM_BATT_VOLTAGE": 16.8, "SIM_BATT_CAP_AH": 1.0, "BATT_CAPACITY": 1000, "WP_SPD": 8.0}
FAR_N_M = 350.0


def fly_battery_home(mode: str, speedup: float = 4.0) -> dict:
    """Fly 350 m north and hover there. mode: 'script' | 'fixed' (ArduPilot's own failsafe at 25 % left) | 'none'."""
    extra = dict(BATTERY)
    if mode == "fixed":
        extra.update({"BATT_LOW_MAH": 250, "BATT_FS_LOW_ACT": 2})  # RTL at 250 mAh left
    sitl, f = _session(("battery_home",) if mode == "script" else (), extra, speedup)
    log: list = []
    try:
        _up(f)
        f.send_position_target(0.0, FAR_N_M, 30.0)
        t0 = f.t_s

        def rec():
            p = _truth(f)
            if p:
                log.append((f.t_s - t0, p[0], p[1], p[2], f.battery_pct, f.battery_v, f.mode))

        _until(f, lambda: not f.armed or (f.battery_pct is not None and f.battery_pct <= 0), 900, rec)
        msgs = [m for m in f.report.messages if "attery" in m]
        if f.armed:
            f.set_mode("LAND")
            _until(f, lambda: not f.armed, 120)
    finally:
        f.close()
        sitl.stop()
    L = log
    home_at = next((r for r in L if r[6] in ("RTL", "LAND") or (r[6] == "GUIDED" and False)), None)
    end = L[-1]
    return {"mode": mode, "went_home_at_pct": home_at[4] if home_at else None,
            "went_home_from_m": round(math.hypot(home_at[1], home_at[2]), 0) if home_at else None,
            "landed_pct": end[4], "landed_from_home_m": round(math.hypot(end[1], end[2]), 0),
            "ran_flat": bool(math.hypot(end[1], end[2]) > 5.0),  # came down somewhere other than home
            "flight_s": round(end[0], 0), "messages": msgs[-4:],
            "track": [[round(r[0], 1), round(math.hypot(r[1], r[2]), 1), r[4]] for r in L[::20]]}


def run_all(speedup: float = 4.0, say: Callable[[str], None] = print) -> dict:
    out: dict = {"keep_out": {}, "figure_eight": {}, "battery_home": {}}
    for s in (False, True):
        t0 = time.monotonic()
        r = fly_keep_out(s, speedup)
        out["keep_out"]["with" if s else "without"] = r
        say(f"keep_out {'with' if s else 'without'} the script ({time.monotonic() - t0:.0f} s): closest "
            f"{r['closest_to_centre_m']} m from the centre (radius {r['radius_m']}), modes {r['modes']}")
    for ff in (True, False):
        t0 = time.monotonic()
        r = fly_figure_eight(ff, speedup)
        out["figure_eight"]["ff" if ff else "position_only"] = r
        say(f"figure_eight {'pos+vel' if ff else 'position only'} ({time.monotonic() - t0:.0f} s): done {r['done']}, "
            f"off the shape {r['path_err_mean_m']} m, behind the moving target {r['behind_mean_m']} m on average "
            f"(max {r['behind_max_m']})")
    for m in ("none", "fixed", "script"):
        t0 = time.monotonic()
        r = fly_battery_home(m, speedup)
        out["battery_home"][m] = r
        say(f"battery_home {m} ({time.monotonic() - t0:.0f} s): went home at {r['went_home_at_pct']} % from "
            f"{r['went_home_from_m']} m; came down {r['landed_from_home_m']} m from home with {r['landed_pct']} %"
            f"{' (battery flat before home)' if r['ran_flat'] else ''}")
    return out


def write_results(res: dict) -> Path:
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "lua-scripts.json").write_text(json.dumps(res, separators=(",", ":")))
    k, e, b = res["keep_out"], res["figure_eight"], res["battery_home"]
    md = [
        "# Onboard Lua scripts on ArduCopter 4.7.3 SITL",
        "",
        "Scripts run on the flight controller itself (`SCR_ENABLE` = 1). Each was flown with and without its script. "
        "The scripts are in `backend/sitl/lua/`; generated by `python -m backend.sitl.lua_scripts --write`.",
        "",
        f"## keep_out.lua: a no-fly circle (radius {ZONE[2]:.0f} m, {ZONE[0]:.0f} m east of home)",
        "Told to fly 80 m east, straight through it.",
        "",
        "| | Closest to the centre | Went in? | Modes |",
        "|---|---|---|---|",
    ]
    for key in ("without", "with"):
        r = k[key]
        md.append(f"| {key} the script | {r['closest_to_centre_m']} m | {'yes' if r['entered'] else 'no'} | "
                  f"{' → '.join(r['modes'])} |")
    md += ["", f"## figure_eight.lua: two laps of a {EIGHT[0] * 2:.0f} m figure eight, {EIGHT[1]:.0f} s a lap", "",
           "| | Finished | Off the shape (mean / max) | Behind the moving target (mean / max) |", "|---|---|---|---|"]
    for key, name in (("ff", "position + velocity (feed-forward)"), ("position_only", "position only")):
        r = e[key]
        md.append(f"| {name} | {'yes' if r['done'] else 'no'} | {r['path_err_mean_m']} / {r['path_err_max_m']} m | "
                  f"{r['behind_mean_m']} / {r['behind_max_m']} m |")
    md += ["", f"## battery_home.lua: fly {FAR_N_M:.0f} m north at 30 m and hover (1000 mAh battery)", "",
           "| | Went home at | Battery at the end | Came down | Got home? |", "|---|---|---|---|---|"]
    names = {"none": "no failsafe", "fixed": "ArduPilot's failsafe (RTL at 250 mAh left)", "script": "battery_home.lua"}
    for key in ("none", "fixed", "script"):
        r = b[key]
        went = f"{r['went_home_at_pct']} % ({r['went_home_from_m']:.0f} m out)" if r["went_home_at_pct"] is not None else "never"
        md.append(f"| {names[key]} | {went} | {r['landed_pct']} % | {r['landed_from_home_m']:.0f} m from home | "
                  f"{'no: battery flat on the way' if r['ran_flat'] else 'yes'} |")
    (RESULTS / "lua-scripts.md").write_text("\n".join(md) + "\n")
    return RESULTS / "lua-scripts.md"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speedup", type=float, default=4.0)
    ap.add_argument("--only", choices=SCRIPTS)
    ap.add_argument("--write", action="store_true", help="save docs/results/lua-scripts.md and .json")
    args = ap.parse_args(argv)
    try:
        if args.only:
            fn = {"keep_out": lambda: fly_keep_out(True, args.speedup),
                  "figure_eight": lambda: fly_figure_eight(True, args.speedup),
                  "battery_home": lambda: fly_battery_home("script", args.speedup)}[args.only]
            r = fn()
            r.pop("path", None), r.pop("track", None)
            print(r)
            return 0
        res = run_all(args.speedup)
    finally:
        install(())  # leave SITL's scripts folder empty for everything else
    if args.write:
        print(f"Wrote {write_results(res)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
