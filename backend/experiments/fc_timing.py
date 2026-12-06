"""Experiment 28: Flight-controller timing. One small processor runs the 400 Hz fast loop (IMU, estimator,
control, motors) and a table of slower tasks. What happens to the loop, the tasks and the flight when the loop rate
drops, the SD card stalls, or there is more work than time?"""

from __future__ import annotations

import base64

import numpy as np

from backend.sim import fc_timing as F
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

LOADS = {"normal": ("normal work (F4)", "f4", "normal"), "sd_stall": ("slow SD card (stalls 5-15 ms)", "f4", "sd_stall"),
         "busy": ("busy: MAVLink flood + optical flow + terrain (F4)", "f4", "busy"),
         "busy_h7": ("the same busy load on a faster H7 board", "h7", "busy")}
SHOWN_TASKS = ("gcs_out", "logging", "gps", "terrain")


def run(params: dict, seed: int) -> RunResult:
    p = params
    hz = int(p["loop_hz"])
    _, cpu, load = LOADS[p["load"]]
    tl, f, tn, fn = F.run(hz, cpu, load, p["scheduler"], p["tune"], seed=seed)
    t = f["t_s"]
    period_ms = 1000.0 / hz
    tel = {"t_s": t, "roll_deg": f["roll_deg"], "roll_sp_deg": f["roll_sp_deg"],
           "gap_ms": F.worst_gap_series(tl, t), "period_ms": np.full(len(t), period_ms),
           "long_ms": np.full(len(t), F.LONG_LOOP_FACTOR * period_ms)}
    for name in SHOWN_TASKS:
        tel[f"{name}_hz"] = F.per_window(tl.runs[name], t)
    k = slice(None, None, 2)  # 100 Hz for the charts (gap_ms: the worst of each pair)
    gap = tel["gap_ms"]
    tel["gap_ms"] = np.maximum(gap, np.roll(gap, -1))
    telemetry = {name: [round(float(v), 3) for v in vals[k]] for name, vals in tel.items()}
    m = tn | fn
    frames = []
    span = 0.02 if hz >= 200 else 0.06
    worst = F.worst_moment(tl)
    moments = (("The worst moment", worst),) if worst != 2.0 else (("A typical moment", 2.0 - 0.2 / hz),)
    for title, t0 in moments:
        img = F.gantt(tl, t0, span_s=span)
        frames.append({"w": img.shape[1], "h": img.shape[0], "colormap": "rgb",
                       "image": base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii"),
                       "caption": f"{title} ({t0:.3f} s on, {span * 1000:.0f} ms shown). " + gantt_key()})
    res = RunResult(run_type="fc_timing", config=F.tuned_config(p["tune"]).to_dict(), env={}, seed=seed,
                    scenario={"board": F.CPUS[cpu][0], "load": LOADS[p["load"]][0],
                              "scheduler": F.SCHEDULERS[p["scheduler"]], "tune": F.TUNES[p["tune"]][0],
                              "tasks": [{"name": tk.name, "label": tk.label, "rate_hz": tk.rate_hz,
                                         "achieved_hz": tn[f"{tk.name}_hz"], "slips": tn[f"{tk.name}_slips"]}
                                        for tk in F.TASKS]},
                    telemetry=telemetry, metrics=m)
    res.summary = summarise(p, m, tl)
    res.try_next = suggestions(p, m)
    res.plots = plots_to_dicts(
        Plot("cpu", f"What the CPU did ({span * 1000:.0f} ms)", "",
             "Each row is one job: the fast loop on top, then the scheduler's task table in priority order. Grey "
             "ticks: a new IMU sample (the loop should start right there). Red tick: a loop that started late. "
             "Shown: the longest gap between loops (or a typical moment, if none was late).",
             (), kind="images", extra={"frames": frames}),
        Plot("loop", "Time between loops", "ms",
             f"The longest gap between two fast loops in each 10 ms. It should sit on {period_ms:.1f} ms (dotted); "
             f"above the dashed line ArduPilot counts a 'long loop'.",
             (Series("gap_ms", "gap (ms)"), Series("period_ms", "period (ms)", style="points"),
              Series("long_ms", "long loop (ms)", style="dashed"))),
        Plot("tasks", "How often the slower tasks really ran", "times per second",
             "Telemetry out (wants 400/s, or one per loop), logging (50/s), GPS (50/s), terrain (20/s, only with "
             "the busy load), counted over the last 0.5 s.",
             tuple(Series(f"{n}_hz", next(tk.label for tk in F.TASKS if tk.name == n)) for n in SHOWN_TASKS)),
        Plot("roll", "The flight: roll steps of ±20°", "degrees",
             "Asked (dashed) and flown. A slow loop or a late one adds delay: the drone overshoots and wobbles.",
             (Series("roll_sp_deg", "asked (°)", style="dashed"), Series("roll_deg", "flown (°)"))),
    )
    return res


def gantt_key() -> str:
    names = {"fast": "fast loop: white"} | {tk.name: f"{tk.label}: {c}" for tk, c in zip(F.TASKS, (
        "yellow", "green", "blue", "purple", "grey", "brown", "light green", "pink", "red", "light blue", "orange"))}
    return "Rows from the top: " + "; ".join(names.values()) + "."


def summarise(p: dict, m: dict, tl) -> list[str]:
    hz = int(p["loop_hz"])
    out = [f"Board: {LOADS[p['load']][0]}; scheduler: {F.SCHEDULERS[p['scheduler']]}; {hz} Hz loop; "
           f"{F.TUNES[p['tune']][0]}."]
    out.append(f"CPU busy {m['cpu_load_pct']:.0f} % of the time. The fast loop ran {m['loop_hz_actual']:.0f} times a "
               f"second; {m['long_loops_pct']:.1f} % of loops were long (worst gap {m['worst_gap_ms']:.1f} ms, "
               f"wanted {1000 / hz:.1f}). IMU sample to motors: {m['latency_ms_mean']:.2f} ms on average, "
               f"{m['latency_ms_max']:.2f} ms at worst.")
    if m["missed_samples"]:
        out.append(f"{m['missed_samples']} IMU samples were never used: the loop was still busy when they arrived.")
    if m["sd_stalls_in_loop"]:
        out.append(f"The SD card stalled the main loop {m['sd_stalls_in_loop']} times. A time budget can't help: the "
                   "logger promised to be quick and then wasn't. Only moving the writing to its own thread does.")
    slipped = [tk for tk in F.TASKS if m[f"{tk.name}_slips"] > 0]
    if slipped:
        out.append("Tasks that had to wait (they didn't fit in what was left of the loop): "
                   + ", ".join(f"{tk.label} {m[tk.name + '_hz']:.0f}/{tk.rate_hz:.0f} per s" for tk in slipped) + ".")
        if any(m[f"{tk.name}_hz"] == 0 for tk in slipped):
            out.append("A task that never fits never runs at all (starved): ArduPilot warns about it. The fix is "
                       "to split it into smaller pieces or give it its own thread.")
    out.append(f"Flight: overshoot {m['overshoot_deg']:.1f}°, wobble after each step {m['wobble_deg']:.2f}° (rms)"
               + (". 💥 It lost control." if m["crashed"] else "."))
    if hz <= 100 and p["tune"] == "sharp":
        out.append("A sharp tune reacts fast, so the delay of a slow loop matters: that's why racing flight "
                   "controllers run their rate loop at 2-8 kHz.")
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["load"] == "normal":
        out.append(try_next("A slow SD card.", load="sd_stall"))
        out.append(try_next("Too much work: a busy F4.", load="busy"))
    if p["load"] == "sd_stall" and p["scheduler"] != "threads":
        out.append(try_next("Move the SD card writes to a thread.", scheduler="threads"))
    if p["load"] == "busy":
        if p["scheduler"] == "naive":
            out.append(try_next("Use a time budget (ArduPilot's scheduler).", scheduler="budget"))
        else:
            out.append(try_next("Without the time budget.", scheduler="naive"))
        out.append(try_next("A faster board (H7).", load="busy_h7"))
    if int(p["loop_hz"]) >= 200:
        out.append(try_next("A slow 50 Hz loop with a sharp tune.", loop_hz=50, tune="sharp"))
    elif p["tune"] == "gentle":
        out.append(try_next("The same slow loop with a sharp tune.", tune="sharp"))
    else:
        out.append(try_next("Back to 400 Hz.", loop_hz=400))
    return out[:4]


EXPERIMENT = Experiment(
    id="fc_timing",
    number=28,
    title="Flight-controller timing: loops, a scheduler, a late loop",
    objective="One processor runs the 400 Hz control loop and every other job. Watch the loop, the tasks and the "
              "flight when the loop is slow, the SD card stalls, or there is more work than time.",
    concept=(
        "A flight controller's fast loop starts on every new IMU sample: read, estimate, control, motors. The time "
        "from sample to motors is the delay; control hates delay.",
        "In the time left over, a scheduler runs slower tasks (GPS, telemetry, logging) from a table. ArduPilot only "
        "starts a task if its promised time fits, so the fast loop stays on time.",
        "When there's more work than time, something has to give: the unimportant tasks slow down, or the loop is "
        "late. Slow I/O like an SD card goes in its own thread.",
    ),
    params=(
        Param("loop_hz", "Main loop rate", "Hz", 400, "How often the fast loop runs.", min=50, max=400, step=50),
        Param("tune", "Tune", "", "gentle", "How sharply the controller reacts.",
              options=tuple((k, v[0]) for k, v in F.TUNES.items())),
        Param("load", "Board + load", "", "normal", "What else the processor has to do.",
              options=tuple((k, v[0]) for k, v in LOADS.items())),
        Param("scheduler", "Scheduler", "", "budget", "How the slower tasks are fitted in.",
              options=tuple(F.SCHEDULERS.items())),
    ),
    key_metrics=(
        Metric("loop_hz_actual", "Fast loop really ran", "Hz", 0),
        Metric("long_loops_pct", "Long loops", "%", 1),
        Metric("gcs_out_hz", "Telemetry sent", "per s", 0),
        Metric("wobble_deg", "Wobble after a step", "°", 2),
    ),
    learn_slug="50-flight-controller-timing",
    runner=run,
)
