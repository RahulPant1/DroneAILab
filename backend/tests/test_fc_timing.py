"""⏱ Flight-controller timing (backend/sim/fc_timing.py, Lab 28): a normal load keeps the 400 Hz loop exact; too
much work makes a naive scheduler late while ArduPilot's time budget keeps the loop and lets low-priority tasks slip;
SD stalls beat the budget but not a thread; a sharp tune wobbles on a slow loop."""

import pytest

from backend.sim import fc_timing as F


def test_normal_load_is_on_time():
    tn = F.timing_numbers(F.simulate_cpu(400, "f4", "normal", "budget"))
    assert tn["loop_hz_actual"] == pytest.approx(400, abs=1) and tn["long_loops"] == 0
    assert tn["latency_ms_max"] < 1.2 and 30 < tn["cpu_load_pct"] < 70
    assert tn["gcs_out_hz"] == pytest.approx(400, abs=1) and tn["gps_hz"] == pytest.approx(50, abs=1)


def test_too_much_work_naive_vs_budget_vs_faster_board():
    naive = F.timing_numbers(F.simulate_cpu(400, "f4", "busy", "naive"))
    budget = F.timing_numbers(F.simulate_cpu(400, "f4", "busy", "budget"))
    h7 = F.timing_numbers(F.simulate_cpu(400, "h7", "busy", "naive"))
    assert naive["long_loops_pct"] > 5 and naive["missed_samples"] > 10 and naive["latency_ms_mean"] > 1.5
    assert budget["long_loops"] == 0 and budget["latency_ms_max"] < 1.5
    assert budget["gcs_out_hz"] < 100 and budget["terrain_hz"] == 0  # the unimportant ones slip; one starves
    assert budget["nav_hz"] == pytest.approx(100, abs=1)  # the important ones don't
    assert h7["long_loops"] == 0 and h7["terrain_hz"] == pytest.approx(20, abs=1)


def test_sd_stalls_need_a_thread():
    budget = F.timing_numbers(F.simulate_cpu(400, "f4", "sd_stall", "budget"))
    threads = F.timing_numbers(F.simulate_cpu(400, "f4", "sd_stall", "threads"))
    assert budget["sd_stalls_in_loop"] > 0 and budget["worst_gap_ms"] > 5
    assert threads["sd_stalls_in_loop"] == 0 and threads["long_loops"] == 0


def test_slow_loop_hurts_a_sharp_tune():
    fast = F.flight_numbers(F.fly(F.simulate_cpu(400, "f4", "normal", "budget"), F.tuned_config("sharp")))
    slow = F.flight_numbers(F.fly(F.simulate_cpu(50, "f4", "normal", "budget"), F.tuned_config("sharp")))
    assert slow["wobble_deg"] > 3 * fast["wobble_deg"] and slow["overshoot_deg"] > fast["overshoot_deg"] + 2
    assert not fast["crashed"] and fast["alt_err_max_m"] < 0.2


def test_lab_28():
    from backend.experiments import EXPERIMENTS
    r = EXPERIMENTS["fc_timing"].run({"load": "busy", "scheduler": "naive"}, seed=0)
    assert {p["id"] for p in r.plots} == {"cpu", "loop", "tasks", "roll"}
    assert r.metrics["long_loops_pct"] > 5
    frame = next(p for p in r.plots if p["id"] == "cpu")["extra"]["frames"][0]
    assert frame["w"] * frame["h"] * 3 * 4 / 3 <= len(frame["image"]) + 4
