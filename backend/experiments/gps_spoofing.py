"""Experiment 25: GPS spoofing, and noticing it (defensive). The drone holds a spot 10 m up; 20 s in, a simulated
spoofer takes over its GPS and moves the fix: a sudden jump, a careful slow drag, or a hasty one. Three ways to
notice: the EKF's own gates, an innovation monitor, and a cross-check with an optical-flow camera."""

from __future__ import annotations

import numpy as np

from backend.sim import spoofing as S

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

ATTACKS = {"none": "no attack (false-alarm check)", "jump": f"a sudden jump ({S.JUMP_M:.0f} m)",
           "drag": "a careful drag (speeds up gently)", "hasty": "a hasty drag (speeds up fast)"}
DETECTORS = {"gates": "EKF gates only (as standard)", "monitor": "innovation monitor (NIS over 2 s)",
             "flow": "cross-check with an optical-flow camera"}
LIMITS = {"monitor": ("mon_stat", S.MON_LIMIT, "NIS (2 s mean)"), "flow": ("flow_stat", S.FLOW_VEL_LIMIT_M_S, "m/s"),
          "gates": ("gps_ratio", 1.0, "test ratio")}


def run(params: dict, seed: int):
    p = params
    r, guard, _ = S.fly(p["attack"], float(p["speed_m_s"]), p["detector"], p["gps"], seed)
    n = S.numbers(r, guard, p["attack"])
    T = r.telemetry
    x, y = np.asarray(T["x_m"]), np.asarray(T["y_m"])
    xe, ye = np.asarray(T["x_est_m"]), np.asarray(T["y_est_m"])
    fake = np.asarray(T["fake_x_m"])
    alive = np.asarray(T["alarm"]) < 0.5
    gx = x + fake  # the GPS fix (without its noise), until the drone stops listening
    T["off_m"] = [round(float(v), 3) for v in np.hypot(x, y)]
    T["thought_off_m"] = [round(float(v), 3) for v in np.hypot(xe, ye)]
    ch, limit, unit = LIMITS[p["detector"]]
    T["limit"] = [limit] * len(x)
    r.metrics.update(n)
    r.metrics["detector_stat_max_before"] = round(float(np.max(np.asarray(T[ch])[np.asarray(T["t_s"]) < S.ATTACK_START_S])), 2)
    r.scenario = {**r.scenario, "attack": ATTACKS[p["attack"]], "detector": DETECTORS[p["detector"]]}
    r.summary = summarise(p, n)
    r.try_next = suggestions(p, n)
    r.plots = plots_to_dicts(
        Plot("map", "Where it was, where it thought it was, what the GPS said", "",
             "Solid: the drone's real path. Yellow: where its filter thought it was. Red dashed: the (spoofed) GPS "
             "position. A good spoof keeps yellow on the hold point while the real drone is led away.",
             (Series("x_m", "x (m)"), Series("y_m", "y (m)")), kind="map",
             extra={"obstacles": [], "waypoints": [[0.0, 0.0]], "planned_route": [], "safety_zone_m": 0.0,
                    "estimate": [[round(float(v), 3) for v in xe], [round(float(v), 3) for v in ye]],
                    "estimate_alt": [[round(float(v), 3) for v in gx[alive]], [round(float(v), 3) for v in y[alive]]],
                    "estimate_label": "where it thought it was", "estimate_alt_label": "what the GPS said"}),
        Plot("dragged", "How far from the hold point", "metres",
             f"Solid: really. Dashed: what the drone believed. Dotted: how far the spoofer has moved the fix (from "
             f"{S.ATTACK_START_S:.0f} s).",
             (Series("off_m", "really (m)"), Series("thought_off_m", "it believed (m)", style="dashed"),
              Series("fake_x_m", "spoofer's offset (m)", style="points"))),
        Plot("detector", f"The detector: {DETECTORS[p['detector']]}", unit,
             "Above the dashed line for 1 s (after the first 10 s) = alarm: it stops using GPS. "
             + ("With the flow camera it keeps holding the spot on flow; without one it lands where it is."
                if p["detector"] != "gates" else "The gates only reject single readings; after 10 s of rejections "
                                                 "the EKF trusts the GPS again (in case IT is the one that's wrong)."),
             (Series(ch, "statistic"), Series("limit", "limit", style="dashed"))),
    )
    return r


def summarise(p: dict, n: dict) -> list[str]:
    out = []
    if p["attack"] == "none":
        out.append("No attack: a check for false alarms. " + ("❌ FALSE ALARM: " + n["why"] if n["alarm"]
                                                              else "✅ No alarm: the detector stayed quiet."))
        return out
    out.append(f"Attack from {S.ATTACK_START_S:.0f} s: {ATTACKS[p['attack']]}"
               + (f", up to {p['speed_m_s']:.1f} m/s." if p["attack"] != "jump" else "."))
    if n["alarm"]:
        out.append(f"🛡 Noticed after {n['detect_after_s']:.1f} s ({n['why']}), when the drone was really "
                   f"{n['dragged_at_alarm_m']:.1f} m from its spot. It stopped using GPS.")
        out.append(f"It ended {n['end_off_m']:.1f} m from the spot (worst {n['dragged_max_m']:.1f} m)"
                   + (", holding on the flow camera." if p["detector"] == "flow" else
                      ": with no other way to know its position it landed straight down, and the wind moved it."))
    else:
        if n["thought_max_m"] < 3.0:
            out.append(f"❌ Never noticed. The spoofer led the drone {n['dragged_max_m']:.0f} m away, while the drone "
                       f"believed it was within {n['thought_max_m']:.1f} m of its spot.")
        else:
            out.append(f"❌ Fooled: it believed it had been pushed {n['thought_max_m']:.0f} m off its spot and flew "
                       f"'back', really ending {n['end_off_m']:.0f} m away.")
        if p["attack"] == "jump" and n["gps_rejected"]:
            out.append(f"The EKF's gate DID reject the jump ({n['gps_rejected']} readings), but after 10 s of "
                       "disagreement it decided it might be the one that was wrong and jumped to the GPS.")
        if p["attack"] == "drag" and p["detector"] == "monitor":
            out.append("A careful drag never makes the GPS disagree with the IMU: at a steady speed nothing "
                       "accelerates, so the filter has nothing to compare. Only an independent sensor can catch it.")
    return out


def suggestions(p: dict, n: dict) -> list[dict]:
    out = []
    if p["detector"] == "gates":
        out.append(try_next("Watch the innovations (monitor).", detector="monitor"))
    if p["detector"] != "flow":
        out.append(try_next("Cross-check with an optical-flow camera.", detector="flow"))
    if p["attack"] == "hasty" and n["alarm"]:
        out.append(try_next("Now a careful spoofer: speed up gently.", attack="drag"))
    if p["attack"] in ("drag", "hasty") and p["detector"] == "flow":
        out.append(try_next("Does it false-alarm on a normal flight with a poor GPS?", attack="none", gps="poor"))
    if p["attack"] != "jump":
        out.append(try_next("A crude spoofer: the fix jumps.", attack="jump"))
    if p["attack"] != "hasty":
        out.append(try_next("A hasty spoofer.", attack="hasty"))
    return out[:4]


EXPERIMENT = Experiment(
    id="gps_spoofing",
    number=25,
    title="GPS spoofing: notice it, stay safe",
    objective="A simulated spoofer fakes the GPS of a hovering drone. Which checks notice a jump, a hasty drag "
              "and a careful drag, how fast, and how far the drone was led away first?",
    concept=(
        "A spoofer sends fake satellite signals: the GPS reports a position it chooses. A drone holding its spot "
        "follows the fake fix and flies away for real.",
        "The filter compares GPS with what the IMU feels (innovations): it catches jumps and hasty drags, but a "
        "careful drag at a steady speed looks just like real flying.",
        "Only an independent sensor the spoofer can't reach (an optical-flow camera, a second GNSS, vision) "
        "catches a careful spoofer. Then stop using GPS.",
    ),
    params=(
        Param("attack", "Attack", "", "drag", "What the simulated spoofer does, 20 s in.", options=tuple(ATTACKS.items())),
        Param("speed_m_s", "Drag speed", "m/s", 0.5, "How fast the fake position slides away.", min=0.2, max=3.0,
              step=0.1),
        Param("detector", "Detector", "", "gates", "How the drone checks its GPS.", options=tuple(DETECTORS.items())),
        Param("gps", "GPS quality", "", "good", "A poor GPS (more noise and wander) makes false alarms likelier.",
              options=(("good", "good"), ("poor", "poor (noisy, wandering)"))),
    ),
    key_metrics=(
        Metric("detect_after_s", "Noticed after", "s", 1),
        Metric("dragged_at_alarm_m", "Led away when noticed", "m", 1),
        Metric("dragged_max_m", "Led away (worst)", "m", 1),
        Metric("thought_max_m", "It thought it was off by", "m", 1),
    ),
    learn_slug="47-gps-spoofing",
    runner=run,
)
