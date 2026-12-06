"""⏱ Flight-controller timing: the main loop, a task scheduler, and what happens when the CPU runs out of time.

A flight controller is one small processor doing everything: read the IMU, run the estimator and the control
loops, drive the motors (the "fast loop", 400 times a second on ArduCopter), and in between: GPS, compass,
barometer, battery, radio control input, telemetry to the ground station, logging to the SD card...

This module simulates that CPU, microsecond by microsecond, and flies the drone with its control loop run
exactly when (and as late as) that CPU manages to run it.

  The loop      Each loop starts when the IMU has a new sample (every 1/loop_hz s). The fast loop runs first
                and the motors get their new commands when it ends: the delay from sample to motors is the
                LATENCY. Then the scheduler fills the rest of the period with whichever slower tasks are due.
                If it overruns, the next loop starts late (a "long loop") and uses the newest IMU sample.
  Schedulers    naive    : run every task that is due, in order, whatever the time. A slow task delays the loop.
                budget   : ArduPilot's AP_Scheduler: each task declares the most time it may take; a task only runs
                           if that fits in what is left of this period, otherwise it waits ("slips") for a later
                           loop. Important tasks are first in the table, so it's the unimportant ones that slip.
                threads  : budget + slow I/O (writing the log to the SD card) in its own low-priority thread, as
                           ArduPilot does: the main loop only copies the log data into a buffer.
  Loads         normal   : about half the F4's time.
                sd_stall : now and then the SD card takes 5-15 ms to accept a write (real cards do this).
                busy     : a companion computer and two ground stations flood MAVLink, plus an optical-flow sensor:
                           more work than the F4 can do in 2.5 ms.
  CPUs          f4       : STM32F4 at 168 MHz (older boards). h7: STM32H7 at 480 MHz, about 2.8x faster here.

The flight: hold 5 m in attitude mode while the roll is asked to step ±20° (the controller, tuned for 250 Hz in
DroneLab, gets the measured time since its last run, as ArduPilot's does).
"""

from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np

from backend.sim.config import DroneConfig, get_preset
from backend.sim.control import CascadedController, Setpoint
from backend.sim.physics import QuadcopterPhysics, State

CPUS = {"f4": ("STM32F4, 168 MHz", 1.0), "h7": ("STM32H7, 480 MHz", 0.36)}
SCHEDULERS = {"naive": "naive (run everything due)", "budget": "time budget (ArduPilot's AP_Scheduler)",
              "threads": "time budget + SD card in its own thread"}
LOADS = {"normal": "normal", "sd_stall": "a slow SD card (stalls 5-15 ms now and then)",
         "busy": "busy: MAVLink flood + optical flow (over 100 % of an F4)"}
LOOP_RATES_HZ = (50, 100, 200, 400)
PHYS_DT_S = 0.00025  # 4 kHz physics: fine enough to place each loop where the CPU really ran it
DURATION_S = 8.0
ALT_M = 5.0
STEP_DEG = 20.0
STEP_EVERY_S = 1.0
FIRST_STEP_S = 1.0
LONG_LOOP_FACTOR = 1.2  # ArduPilot counts a loop as "long" when it took > 1.2 x the period (PM.NLon)
TELEMETRY_DT_S = 0.005
TUNES = {"gentle": ("DroneLab's own tune", {}), "sharp": ("a sharp, racing-style tune", {"rate_kp": 60.0, "att_kp": 14.0})}
RATE_WINDOW_S = 0.5

FAST_LOOP_US = 900.0  # IMU read + EKF + attitude/position control + motor output, on an F4


@dataclass
class Task:
    """One entry in the scheduler table: name, how often, the most time it promises to take, what it usually takes."""

    name: str
    rate_hz: float
    max_us: float
    cost_us: float
    label: str
    busy_x: float = 1.0  # cost multiplier under the 'busy' load
    io: bool = False  # slow I/O that a thread can take off the main loop


TASKS = (  # in priority order, most important first (like ArduCopter's table)
    Task("rc_in", 100, 130, 60, "radio control input"),
    Task("nav", 100, 150, 90, "position + waypoint control"),
    Task("gps", 50, 200, 110, "GPS"),
    Task("flow", 100, 300, 0, "optical flow", busy_x=0.0),  # only exists under 'busy' (cost set there)
    Task("baro", 10, 100, 60, "barometer"),
    Task("compass", 10, 100, 70, "compass"),
    Task("battery", 10, 120, 50, "battery monitor"),
    Task("gcs_in", 400, 180, 60, "MAVLink in", busy_x=6.0),
    Task("gcs_out", 400, 550, 150, "MAVLink out (telemetry)", busy_x=6.0),
    Task("logging", 50, 300, 90, "logging (SD card)", io=True),
    Task("terrain", 20, 1400, 0, "terrain + obstacle database", busy_x=0.0),  # only under 'busy'
)
BUSY_FAST_X = 1.2  # the EKF fusing optical flow too
BUSY_ONLY_US = {"flow": 220.0, "terrain": 1100.0}  # what the tasks that exist only under 'busy' take
SD_STALL_EVERY_S = 1.7  # on average
SD_STALL_MS = (5.0, 15.0)


@dataclass
class Timeline:
    """What the simulated CPU did."""

    loop_hz: int
    sample_s: list[float] = field(default_factory=list)  # IMU sample each fast loop used
    start_s: list[float] = field(default_factory=list)
    output_s: list[float] = field(default_factory=list)  # motors updated
    end_s: list[float] = field(default_factory=list)  # all tasks of this loop done
    runs: dict[str, list[tuple[float, float]]] = field(default_factory=dict)  # task -> (start, end) of each run
    slips: dict[str, int] = field(default_factory=dict)  # task -> times it was due but didn't fit
    busy_us: float = 0.0
    stalls: list[tuple[float, float]] = field(default_factory=list)  # (time, ms) SD stalls in the main loop
    missed_samples: int = 0


def simulate_cpu(loop_hz: int, cpu: str, load: str, scheduler: str, duration_s: float = DURATION_S,
                 seed: int = 0) -> Timeline:
    """Run the CPU for duration_s: the fast loop + scheduler, with random task times."""
    if cpu not in CPUS or load not in LOADS or scheduler not in SCHEDULERS:
        raise ValueError("unknown cpu, load or scheduler")
    busy = load == "busy"
    rng = np.random.default_rng(seed)
    scale = CPUS[cpu][1]
    period = 1.0 / loop_hz
    tl = Timeline(loop_hz, runs={t.name: [] for t in TASKS}, slips={t.name: 0 for t in TASKS})
    last_tick = {t.name: -10**9 for t in TASKS}
    interval = {t.name: max(1, round(loop_hz / t.rate_hz)) for t in TASKS}
    next_stall = rng.exponential(SD_STALL_EVERY_S)
    t, t_next, tick = 0.0, 0.0, 0
    while t < duration_s:
        if t <= t_next:
            start = sample = t_next
        else:  # late: the newest IMU sample, the ones in between are lost to this loop
            sample = math.floor(t / period) * period
            tl.missed_samples += int(round((sample - t_next) / period))
            start = t
        fast = FAST_LOOP_US * (BUSY_FAST_X if busy else 1.0) * scale * rng.uniform(0.9, 1.15) * 1e-6
        t = start + fast
        tl.sample_s.append(sample)
        tl.start_s.append(start)
        tl.output_s.append(t)
        budget_end = sample + period
        for task in TASKS:
            base = BUSY_ONLY_US.get(task.name, task.cost_us * task.busy_x) if busy else task.cost_us
            if base <= 0.0 or tick - last_tick[task.name] < interval[task.name]:
                continue
            promise = max(task.max_us, 1.3 * base) * scale * 1e-6  # a promise that covers its usual worst
            if scheduler != "naive" and promise > budget_end - t:
                tl.slips[task.name] += 1
                continue
            cost = base * scale * rng.uniform(0.7, 1.3) * 1e-6
            if task.io and scheduler == "threads":
                cost = 15e-6 * scale  # only copies into the log buffer; the IO thread writes the card later
            elif task.io and load == "sd_stall" and t >= next_stall:
                stall = rng.uniform(*SD_STALL_MS) * 1e-3
                cost += stall
                tl.stalls.append((t, stall * 1e3))
                next_stall = t + rng.exponential(SD_STALL_EVERY_S)
            last_tick[task.name] = tick
            tl.runs[task.name].append((t, t + cost))
            t += cost
        tl.end_s.append(t)
        tl.busy_us += (t - start) * 1e6
        tick += 1
        t_next = sample + period
    return tl


def roll_target_rad(t: float) -> float:
    """±20° steps every second after the first."""
    if t < FIRST_STEP_S:
        return 0.0
    k = int((t - FIRST_STEP_S) / STEP_EVERY_S)
    return math.radians(STEP_DEG) * (1 if k % 2 == 0 else -1)


def fly(tl: Timeline, cfg: DroneConfig | None = None) -> dict[str, np.ndarray]:
    """Fly the timeline: the controller runs at each loop's sample (with the state then), motors change at its
    output time. Physics at 4 kHz, no sensor noise (the truth is the estimate: this is about timing only)."""
    cfg = cfg or get_preset("basic")
    phys = QuadcopterPhysics(cfg)
    ctrl = CascadedController(cfg)
    state = State.hovering(cfg, ALT_M)
    hover = float(np.sqrt(cfg.mass_kg * 9.81 / 4.0 / phys.kt) / phys.max_speed_rad_s) ** 2 * 100.0
    motors = np.full(4, hover)
    pending: list[tuple[float, np.ndarray]] = []
    k, last_sample = 0, None
    n_loops = len(tl.sample_s)
    every = int(round(TELEMETRY_DT_S / PHYS_DT_S))
    out = {key: [] for key in ("t_s", "roll_deg", "roll_sp_deg", "z_m", "p_deg_s", "motor1_pct")}
    t_end = min(DURATION_S, tl.end_s[-1])
    steps = int(t_end / PHYS_DT_S)
    for i in range(steps):
        t = i * PHYS_DT_S
        while k < n_loops and tl.sample_s[k] <= t + 1e-12:
            dt = PHYS_DT_S * 2 if last_sample is None else max(tl.sample_s[k] - last_sample, 1e-4)
            last_sample = tl.sample_s[k]
            sp = Setpoint(armed=True, alt_m=ALT_M, roll_rad=roll_target_rad(tl.sample_s[k]))
            state.time_s = t
            pending.append((tl.output_s[k], ctrl.update(state.copy(), sp, dt)))
            k += 1
        while pending and pending[0][0] <= t + 1e-12:
            motors = pending.pop(0)[1]
        phys.step(state, motors, PHYS_DT_S)
        if i % every == 0:
            r, _, _ = state.euler_rad()
            out["t_s"].append(t)
            out["roll_deg"].append(math.degrees(r))
            out["roll_sp_deg"].append(math.degrees(roll_target_rad(t)))
            out["z_m"].append(float(state.pos_m[2]))
            out["p_deg_s"].append(math.degrees(float(state.rate_rad_s[0])))
            out["motor1_pct"].append(float(motors[0]))
    return {key: np.array(v) for key, v in out.items()}


def timing_numbers(tl: Timeline) -> dict:
    period = 1.0 / tl.loop_hz
    s = np.array(tl.sample_s)
    gaps = np.diff(np.array(tl.start_s))
    lat = (np.array(tl.output_s) - s) * 1e3
    dur = float(tl.end_s[-1] - tl.start_s[0]) or 1.0
    out = {
        "loop_hz_wanted": tl.loop_hz,
        "loop_hz_actual": round(len(s) / dur, 1),
        "jitter_us": round(float(np.std(gaps)) * 1e6, 0),
        "worst_gap_ms": round(float(gaps.max()) * 1e3, 2),
        "long_loops": int((gaps > LONG_LOOP_FACTOR * period).sum()),
        "long_loops_pct": round(100.0 * float((gaps > LONG_LOOP_FACTOR * period).mean()), 1),
        "latency_ms_mean": round(float(lat.mean()), 2),
        "latency_ms_max": round(float(lat.max()), 2),
        "cpu_load_pct": round(100.0 * tl.busy_us * 1e-6 / dur, 0),
        "missed_samples": tl.missed_samples,
        "sd_stalls_in_loop": len(tl.stalls),
    }
    for task in TASKS:
        n = len(tl.runs[task.name])
        out[f"{task.name}_hz"] = round(n / dur, 1)
        out[f"{task.name}_slips"] = tl.slips[task.name]
    return out


def flight_numbers(f: dict[str, np.ndarray]) -> dict:
    t = f["t_s"]
    after = t >= FIRST_STEP_S
    err = f["roll_deg"] - f["roll_sp_deg"]
    over = []
    for k in range(int((t[-1] - FIRST_STEP_S) / STEP_EVERY_S)):
        a = FIRST_STEP_S + k * STEP_EVERY_S
        m = (t >= a) & (t < a + STEP_EVERY_S)
        sign = 1 if k % 2 == 0 else -1
        over.append(max(0.0, float((sign * f["roll_deg"][m]).max()) - STEP_DEG))
    settled = after & (((t - FIRST_STEP_S) % STEP_EVERY_S) > 0.5)  # the second half of each step
    return {
        "roll_err_rms_deg": round(float(np.sqrt(np.mean(err[after] ** 2))), 2),
        "overshoot_deg": round(max(over) if over else 0.0, 2),
        "wobble_deg": round(float(np.sqrt(np.mean(err[settled] ** 2))), 2),
        "alt_err_max_m": round(float(np.abs(f["z_m"] - ALT_M).max()), 2),
        "crashed": bool(f["z_m"].min() < 0.2 or not np.isfinite(f["roll_deg"]).all()
                        or np.abs(f["roll_deg"]).max() > 80),
    }


def per_window(runs: list[tuple[float, float]], t: np.ndarray, window_s: float = RATE_WINDOW_S) -> np.ndarray:
    """How many times per second something finished, over the last window_s, at each time t."""
    x = np.sort(np.array([e for _, e in runs]))
    return (np.searchsorted(x, t, side="right") - np.searchsorted(x, t - window_s, side="right")) / window_s


def worst_gap_series(tl: Timeline, t: np.ndarray) -> np.ndarray:
    """At each chart time: the longest gap between loop starts in the chart interval ending there (ms)."""
    starts = np.array(tl.start_s)
    gaps = np.diff(starts, prepend=starts[0]) * 1e3
    idx = np.searchsorted(t, starts, side="left").clip(0, len(t) - 1)
    out = np.zeros(len(t))
    np.maximum.at(out, idx, gaps)
    return out


def tuned_config(tune: str) -> DroneConfig:
    base = get_preset("basic")
    return base.with_changes(gains=dataclasses.replace(base.gains, **TUNES[tune][1]))


def run(loop_hz: int = 400, cpu: str = "f4", load: str = "normal", scheduler: str = "budget", tune: str = "gentle",
        seed: int = 0) -> tuple[Timeline, dict, dict, dict]:
    tl = simulate_cpu(loop_hz, cpu, load, scheduler, seed=seed)
    f = fly(tl, tuned_config(tune))
    return tl, f, timing_numbers(tl), flight_numbers(f)


TASK_COLOURS = {"fast": (255, 255, 255), "rc_in": (255, 209, 102), "nav": (6, 214, 160), "gps": (17, 138, 178),
                "flow": (131, 56, 236), "baro": (160, 160, 160), "compass": (200, 120, 60), "battery": (120, 200, 60),
                "gcs_in": (255, 140, 200), "gcs_out": (239, 71, 111), "logging": (60, 200, 255),
                "terrain": (255, 120, 0)}
GANTT_ROW_PX = 9


def gantt(tl: Timeline, t0: float, span_s: float = 0.02, width_px: int = 640) -> np.ndarray:
    """A picture of what the CPU did from t0 for span_s: one row per job (fast loop on top, then the task table),
    a bar where it ran. Thin grey ticks along the top = when the IMU had a new sample; a red tick = a loop that
    started late."""
    names = ["fast"] + [t.name for t in TASKS]
    w = width_px
    us_per_px = span_s * 1e6 / width_px
    h = 6 + GANTT_ROW_PX * len(names)
    img = np.full((h, w, 3), 16, np.uint8)
    for r in range(len(names)):
        if r % 2:
            img[6 + r * GANTT_ROW_PX:6 + (r + 1) * GANTT_ROW_PX] = 24

    def px(x: float) -> int:
        return int((x - t0) * 1e6 / us_per_px)

    period = 1.0 / tl.loop_hz
    k0 = math.ceil(t0 / period)
    for k in range(k0, k0 + int(span_s / period) + 1):
        x = px(k * period)
        if 0 <= x < w:
            img[:5, x] = 140
    jobs = {"fast": list(zip(tl.start_s, tl.output_s))} | tl.runs
    late = [s for s, smp in zip(tl.start_s, tl.sample_s) if s - smp > 1e-6]
    for s in late:
        x = px(s)
        if 0 <= x < w:
            img[:5, max(0, x - 1):x + 2] = (239, 71, 111)
    for r, name in enumerate(names):
        y0 = 6 + r * GANTT_ROW_PX + 1
        for a, b in jobs.get(name, []):
            if b < t0 or a > t0 + span_s:
                continue
            xa, xb = max(0, px(a)), min(w, max(px(a) + 1, px(b)))
            img[y0:y0 + GANTT_ROW_PX - 3, xa:xb] = TASK_COLOURS[name]
    return img


def worst_moment(tl: Timeline) -> float:
    """The start of the longest gap between loops (or 2 s in, if all were on time)."""
    starts = np.array(tl.start_s)
    gaps = np.diff(starts)
    period = 1.0 / tl.loop_hz
    if gaps.max() <= LONG_LOOP_FACTOR * period:
        return 2.0
    return float(starts[int(np.argmax(gaps))] - 2 * period)
