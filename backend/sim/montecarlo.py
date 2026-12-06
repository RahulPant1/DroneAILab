"""🎲 Robustness by Monte Carlo: fly the same mission many times, each time with the world a little different, and
count how often it goes wrong.

One flight that works proves little: the wind, the payload, worn motors and noisy sensors are never the same twice.
So engineers fly hundreds of simulated missions with those drawn at random (within believable ranges), and ask:
  - how often does it pass? (with an uncertainty: 58 passes in 60 is not "97 % for sure")
  - what do the failures have in common? (which factor matters most: the sensitivity)
  - which exact run was worst? (its seed replays it, so you can look at it closely)

Each run is independent, so they run in parallel: at most 3 worker processes (this laptop has 4 CPUs and little RAM).
"""

from __future__ import annotations

import dataclasses
import math
import os
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context

import numpy as np

MAX_WORKERS = 3
MIN_CLEAR_M = 0.2  # a pass must never come closer than this to an obstacle (after the drone's own size)
SPREADS = {"small": 0.5, "medium": 1.0, "large": 2.0}

# factor -> (label, unit, how it's drawn at spread s: uniform between lo(s) and hi(s))
FACTORS = {
    "wind_m_s": ("wind", "m/s", lambda s: (0.0, 3.0 * s)),
    "payload_kg": ("payload the controller doesn't know about", "kg", lambda s: (0.0, 0.15 * s)),
    "thrust_loss_pct": ("weaker motors", "%", lambda s: (0.0, 10.0 * s)),
    "motor_lag_x": ("slower motors (time constant ×)", "×", lambda s: (1.0, 1.0 + 1.0 * s)),
    "noise_x": ("sensor noise ×", "×", lambda s: (0.5, 0.5 + 1.0 * s)),
    "gps_drift_m": ("GPS drift", "m", lambda s: (0.0, 0.6 * s)),
}


def draw(spread: str, seed: int, i: int) -> dict:
    """Run i's world: every factor drawn from its range, plus the wind direction. Same (seed, i) -> same world."""
    rng = np.random.default_rng([seed, i])
    s = SPREADS[spread]
    out = {k: float(rng.uniform(*f[2](s))) for k, f in FACTORS.items()}
    out["wind_dir_deg"] = float(rng.uniform(0, 360))
    return out


def fly_one(mission_id: str, speed_m_s: float, factors: dict, seed: int, i: int, margin_m: float = 0.4) -> dict:
    """One mission in that world. Returns the factors, the outcome and a thinned path (every 0.5 s)."""
    from backend.autonomy import mission as Mi
    from backend.sim.config import get_preset
    from backend.sim.environment import EnvConfig
    from backend.sim.sensors import SensorConfig

    base = get_preset("basic")
    cfg = dataclasses.replace(base, motor_max_thrust_n=base.motor_max_thrust_n * (1 - factors["thrust_loss_pct"] / 100),
                              motor_time_constant_s=base.motor_time_constant_s * factors["motor_lag_x"])
    env = EnvConfig(wind_speed_m_s=factors["wind_m_s"], wind_direction_deg=factors["wind_dir_deg"],
                    gust_std_m_s=0.3 * factors["wind_m_s"], unmodeled_payload_kg=factors["payload_kg"])
    sensors = SensorConfig(enabled=True, noise_scale=factors["noise_x"], gps_drift_m=factors["gps_drift_m"],
                           estimator="ekf")
    run_seed = int(np.random.default_rng([seed, i, 7]).integers(2**31))
    r, _, _ = Mi.run_mission(Mi.scenario_mission(mission_id, cruise_speed_m_s=speed_m_s), "astar", cfg, env,
                             run_seed, sensors=sensors, margin_m=margin_m)
    m = r.metrics
    t = np.asarray(r.telemetry["t_s"])
    step = max(1, int(round(0.5 / max(t[1] - t[0], 1e-3)))) if len(t) > 1 else 1
    x = np.asarray(r.telemetry["x_m"])[::step]
    y = np.asarray(r.telemetry["y_m"])[::step]
    clear = m["min_clearance_m"] if m["min_clearance_m"] is not None else 5.0
    crashed = m["collisions"] > 0
    why = ("crashed" if crashed else "didn't finish" if not m["completed"]
           else f"closer than {MIN_CLEAR_M} m" if clear < MIN_CLEAR_M else "")
    return {"i": i, "run_seed": run_seed, "factors": factors, "passed": why == "", "why": why,
            "min_clear_m": round(float(clear), 3), "xtrack_max_m": round(float(m["cross_track_max_m"] or 0.0), 3),
            "time_s": m["mission_time_s"], "path": [[round(float(a), 2), round(float(b), 2)] for a, b in zip(x, y)]}


def _job(args):
    return fly_one(*args)


def run_study(mission_id: str, n: int, spread: str, speed_m_s: float, seed: int = 0, workers: int | None = None,
              margin_m: float = 0.4) -> list[dict]:
    """Fly n missions (in parallel, ≤ MAX_WORKERS processes). Results in run order.
    margin_m: the planner's gap from obstacles (0.4 m = DroneLab's usual)."""
    jobs = [(mission_id, speed_m_s, draw(spread, seed, i), seed, i, margin_m) for i in range(n)]
    w = min(MAX_WORKERS, max(1, (os.cpu_count() or 2) - 1)) if workers is None else max(1, min(workers, MAX_WORKERS))
    if w == 1 or n < 4:
        return [_job(j) for j in jobs]
    # "spawn": fresh worker processes (forking a threaded web server is unsafe); they import only what they need
    with ProcessPoolExecutor(max_workers=w, mp_context=get_context("spawn")) as ex:
        return list(ex.map(_job, jobs, chunksize=max(1, n // (4 * w))))


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """95 % interval for a pass rate from k passes in n runs (Wilson score: honest even near 0 % or 100 %)."""
    if n == 0:
        return 0.0, 1.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def _ranks(a: np.ndarray) -> np.ndarray:
    order = np.argsort(a, kind="mergesort")
    r = np.empty(len(a))
    r[order] = np.arange(len(a))
    for v in np.unique(a):  # ties share their average rank
        m = a == v
        if m.sum() > 1:
            r[m] = r[m].mean()
    return r


def spearman(a, b) -> float:
    """Rank correlation: +1 = when a goes up, b always goes up; 0 = no pattern. Robust to outliers and curves."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if len(a) < 3 or np.ptp(a) == 0 or np.ptp(b) == 0:
        return 0.0
    return float(np.corrcoef(_ranks(a), _ranks(b))[0, 1])


def sensitivity(runs: list[dict]) -> list[dict]:
    """Per factor: rank correlation with the closest approach (negative = more of it, closer to obstacles), and the
    pass rate in the third of runs with the least of it vs the third with the most. Most important first."""
    clear = [r["min_clear_m"] for r in runs]
    out = []
    for k, (label, unit, _) in FACTORS.items():
        v = np.array([r["factors"][k] for r in runs])
        order = np.argsort(v)
        third = max(1, len(v) // 3)
        low, high = order[:third], order[-third:]
        out.append({"factor": k, "label": label, "unit": unit, "rho": round(spearman(v, clear), 2),
                    "pass_low_pct": round(100 * np.mean([runs[j]["passed"] for j in low]), 0),
                    "pass_high_pct": round(100 * np.mean([runs[j]["passed"] for j in high]), 0)})
    return sorted(out, key=lambda d: -abs(d["rho"]))
