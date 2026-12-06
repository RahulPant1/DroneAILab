"""Experiment 29: Sharing the sky. Several pilots fly to and from a busy delivery hub. Check their plans against
each other before take-off (strategic deconfliction), let the drones keep apart in flight using what they hear
over Remote ID (tactical), and see what an unfiled, or invisible, drone does to both. Simulation only."""

from __future__ import annotations

import base64
import math

import numpy as np

from backend.autonomy import airspace as A
from backend.link import remoteid as RID
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

DECONFLICTION = {"none": "none: everyone just flies", "strategic": "plans checked before take-off",
                 "both": "plans checked + avoid in flight using Remote ID"}
ROGUES = {"none": "no", "no_plan": "yes: no plan filed, but broadcasts Remote ID",
          "dark": "yes: no plan and no Remote ID (invisible)"}
SHOW_EVERY = 10  # 10 Hz sim -> 1 Hz charts
HEIGHT_LINES = 6
LEVEL_COLOURS = {40.0: (17, 138, 178), 60.0: (6, 214, 160), 80.0: (255, 209, 102), 100.0: (239, 71, 111),
                 120.0: (131, 56, 236)}


def plans_picture(plans: list[A.Plan], t_end: float) -> np.ndarray:
    """One row per pilot (filing order, first at the top): grey = when they wanted to fly, colour = when the plan
    was accepted (colour = altitude level)."""
    w, row = 480, 10
    img = np.full((row * len(plans) + 4, w, 3), 16, np.uint8)

    def px(t: float) -> int:
        return int(np.clip(t / t_end * (w - 1), 0, w - 1))

    for k, p in enumerate(plans):
        y = 2 + k * row
        img[y:y + row - 2, :] = 22 if k % 2 else 16
        wanted_end = p.wanted_start_s + 2 * p.wanted_alt_m / A.CLIMB_M_S + p.length_m / p.speed_m_s
        img[y + 1:y + 3, px(p.wanted_start_s):px(wanted_end) + 1] = 110
        if math.isfinite(p.start_s):
            img[y + 4:y + row - 2, px(p.start_s):px(p.end_s) + 1] = LEVEL_COLOURS.get(p.alt_m, (200, 200, 200))
    return img


def run(params: dict, seed: int) -> RunResult:
    p = params
    plans, rogue, stats, r = A.run(int(p["pilots"]), p["deconfliction"], p["rogue"], p["broadcast"], seed=seed)
    k = slice(None, None, SHOW_EVERY)
    t = r.t[k]
    flying = [q for q in plans if math.isfinite(q.start_s)]
    first = flying[0].pilot
    tel = {"t_s": t, "x_m": r.pos[first][k, 0], "y_m": r.pos[first][k, 1],
           "min_sep_m": np.array([np.nanmin(r.min_sep_series[i:i + SHOW_EVERY]) if np.isfinite(r.min_sep_series[i:i + SHOW_EVERY]).any()
                                  else np.nan for i in range(0, len(r.t), SHOW_EVERY)]),
           "los_m": np.full(len(t), A.LOS_H_M)}
    for q in flying[:HEIGHT_LINES]:
        tel[f"alt_{q.pilot}_m"] = r.pos[q.pilot][k, 2]
    if rogue is not None:
        tel["alt_rogue_m"] = r.pos[rogue.pilot][k, 2]
    telemetry = {name: [None if not np.isfinite(v) else round(float(v), 2) for v in vals] for name, vals in tel.items()}
    in_los = {pid for pair in r.los_pairs for pid in pair}
    many = [{"path": [[round(float(x), 1), round(float(y), 1)] for x, y, z in r.pos[q.pilot][::2 * SHOW_EVERY] if z > 0.5],
             "ok": q.pilot not in in_los} for q in flying[1:]]
    extra = {"obstacles": [], "waypoints": [[0.0, 0.0]], "planned_route": [], "safety_zone_m": 0.0,
             "many": many, "many_label": "the other flights (red: lost separation)",
             "tags": [list(A.OBSERVER_XY)], "tags_label": "someone with a Remote ID phone app"}
    if rogue is not None:
        rp = r.pos[rogue.pilot][k]
        extra |= {"estimate": [[round(float(v), 1) for v in rp[:, 0]], [round(float(v), 1) for v in rp[:, 1]]],
                  "estimate_label": "the drone without a plan"}
    m = stats | {"los_events": r.los_events, "nmac_events": r.nmac_events,
                 "closest_m": round(r.closest_m, 1) if math.isfinite(r.closest_m) else None,
                 "avoid_manoeuvres": r.manoeuvres, "rid_messages": r.rid_sent,
                 "phone_sees_pct": r.observer["visible_pct"], "phone_err_mean_m": r.observer["pos_err_mean_m"],
                 "phone_err_p95_m": r.observer["pos_err_p95_m"], "flights": len(flying)}
    msg = r.first_messages.get(first)
    decoded = RID.decode(msg)[0] if msg else None
    res = RunResult(run_type="airspace", config={}, env={}, seed=seed,
                    scenario={"deconfliction": DECONFLICTION[p["deconfliction"]], "rogue": ROGUES[p["rogue"]],
                              "broadcast": A.BROADCASTS[p["broadcast"]][0],
                              "plans": [{"pilot": q.pilot, "wanted_alt_m": q.wanted_alt_m, "alt_m": q.alt_m,
                                         "wanted_start_s": round(q.wanted_start_s, 1),
                                         "start_s": round(q.start_s, 1) if math.isfinite(q.start_s) else None}
                                        for q in plans],
                              "remote_id_example": {"hex": msg.hex(" ") if msg else None,
                                                    "decoded": decoded.__dict__ if decoded else None}},
                    telemetry=telemetry, metrics=m)
    img = plans_picture(plans, float(r.t[-1]))
    res.summary = summarise(p, m, decoded, msg, first)
    res.try_next = suggestions(p, m)
    plots = [
        Plot("map", "Who flew where", "",
             "The hub is the waypoint in the middle. Solid: the first pilot's flight; thin: everyone else (red if it "
             "lost separation)" + ("; dashed: the drone that never filed a plan." if rogue else "."),
             (Series("x_m", "x (m)"), Series("y_m", "y (m)")), kind="map", extra=extra),
        Plot("separation", "Closest sideways distance at the same height", "metres",
             f"At each moment, the smallest sideways distance between two flying drones less than {A.LOS_V_M:.0f} m "
             f"apart in height. Below the dashed line = a loss of separation.",
             (Series("min_sep_m", "closest (m)"), Series("los_m", "separation minimum (m)", style="dashed"))),
        Plot("heights", "Heights", "metres",
             "The first few flights' heights" + (" and the unfiled drone's (dashed)." if rogue else ".")
             + " A step up or down mid-flight is an avoidance manoeuvre.",
             tuple(Series(f"alt_{q.pilot}_m", f"pilot {q.pilot}") for q in flying[:HEIGHT_LINES])
             + ((Series("alt_rogue_m", "no plan", style="dashed"),) if rogue else ())),
        Plot("plans", "The plans: wanted and accepted", "",
             "One row per pilot, in the order they filed (first at the top). Thin grey: when they wanted to fly. "
             "Thick: what was accepted, coloured by height: blue 40 m, green 60 m, yellow 80 m, red 100 m, "
             "purple 120 m. Across: time.",
             (), kind="images", extra={"frames": [{
                 "w": img.shape[1], "h": img.shape[0], "colormap": "rgb",
                 "image": base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii"),
                 "caption": f"0 to {r.t[-1]:.0f} s. Plans moved: {stats['plans_new_alt']} to another height, "
                            f"{stats['plans_delayed']} later."}]}),
    ]
    res.plots = plots_to_dicts(*plots)
    return res


def summarise(p: dict, m: dict, loc, msg: bytes | None, first: int) -> list[str]:
    out = [f"{m['flights']} flights around the hub; {DECONFLICTION[p['deconfliction']]}; unfiled drone: "
           f"{ROGUES[p['rogue']]}."]
    if p["deconfliction"] != "none":
        out.append(f"Plans: {m['plan_conflicts']} conflicted with an earlier one; {m['plans_new_alt']} moved to "
                   f"another height, {m['plans_delayed']} delayed ({m['delay_total_s']:.0f} s of waiting in total)"
                   + (f", {m['plans_refused']} refused." if m["plans_refused"] else "."))
    def n_of(n: int, one: str, many: str) -> str:
        return f"{n} {one if n == 1 else many}"

    verdict = "✅ Nobody came too close." if m["los_events"] == 0 else (
        f"❌ {n_of(m['los_events'], 'loss', 'losses')} of separation (< {A.LOS_H_M:.0f} m sideways and "
        f"< {A.LOS_V_M:.0f} m in height)"
        + (f", {n_of(m['nmac_events'], 'near mid-air collision', 'near mid-air collisions')} (< {A.NMAC_M:.0f} m)."
           if m["nmac_events"] else "."))
    out.append(verdict + f" Closest: {m['closest_m']} m.")
    if p["deconfliction"] == "both":
        out.append(f"In flight: {n_of(m['avoid_manoeuvres'], 'avoidance manoeuvre', 'avoidance manoeuvres')}, using "
                   f"{m['rid_messages']} Remote ID messages.")
    if p["rogue"] == "dark" and m["los_events"]:
        out.append("The invisible drone: no plan to check against, no broadcast to hear. Nothing in this system can "
                   "see it; only sensors on board (camera, radar) or on the ground could.")
    elif p["rogue"] == "no_plan" and p["deconfliction"] == "strategic" and m["los_events"]:
        out.append("The plans were fine with each other, but a drone that never filed one isn't in the check.")
    out.append(f"The phone app ({A.BROADCASTS[p['broadcast']][0]}) saw the broadcasting drones {m['phone_sees_pct']:.0f} "
               f"% of their flying time, showing them {m['phone_err_mean_m']} m from where they really were on "
               f"average (one message a second, so up to a second old).")
    if loc is not None and msg is not None:
        out.append(f"Pilot {first}'s first Location message, 25 bytes: {msg.hex(' ')}. Decoded: {loc.lat_deg:.6f}, "
                   f"{loc.lon_deg:.6f}, height {loc.height_m:.1f} m, track {loc.track_deg:.0f}°, speed "
                   f"{loc.speed_m_s:.2f} m/s, status {RID.STATUS.get(loc.status, loc.status)}.")
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["deconfliction"] == "none":
        out.append(try_next("Check the plans before take-off.", deconfliction="strategic"))
    if p["deconfliction"] == "strategic" and p["rogue"] == "none":
        out.append(try_next("Add a pilot who doesn't file a plan.", rogue="no_plan"))
    if p["rogue"] == "no_plan" and p["deconfliction"] != "both":
        out.append(try_next("Let the drones avoid each other using Remote ID.", deconfliction="both"))
    if p["deconfliction"] == "both" and p["rogue"] != "dark":
        out.append(try_next("An invisible drone: no plan, no Remote ID.", rogue="dark"))
    if p["deconfliction"] == "both" and p["broadcast"] == "wifi":
        out.append(try_next("Shorter range: Bluetooth 4.", broadcast="bt4"))
    if int(p["pilots"]) < 12:
        out.append(try_next("A busier sky: 12 pilots.", pilots=12))
    return out[:4]


EXPERIMENT = Experiment(
    id="airspace",
    number=29,
    title="Sharing the sky: Remote ID and deconfliction",
    objective="Pilots fly to and from a busy hub. Check their plans against each other, let the drones avoid each "
              "other using Remote ID, and see what an unfiled or invisible drone does.",
    concept=(
        "Remote ID: every drone broadcasts who it is and where it is, once a second, in a 25-byte message anyone "
        "nearby can receive (the law in the US and EU).",
        "Strategic deconfliction: before take-off, each plan is checked against the ones already accepted (first "
        "come, first served) and moved in height or time if they'd meet.",
        "Tactical: in flight, drones predict each other from Remote ID and step aside. Neither layer helps against "
        "a drone that files nothing and broadcasts nothing.",
    ),
    params=(
        Param("pilots", "Pilots", "", 8, "How many flights share the sky.", min=2, max=12, step=1),
        Param("deconfliction", "Deconfliction", "", "strategic", "What keeps them apart.",
              options=tuple(DECONFLICTION.items())),
        Param("rogue", "A drone without a plan", "", "none", "Someone who didn't file.", options=tuple(ROGUES.items())),
        Param("broadcast", "Remote ID radio", "", "wifi", "How far the broadcasts reach.",
              options=tuple((k, v[0]) for k, v in A.BROADCASTS.items())),
    ),
    key_metrics=(
        Metric("los_events", "Losses of separation", "", 0),
        Metric("nmac_events", "Near mid-air collisions", "", 0),
        Metric("delay_total_s", "Waiting caused by the plan check", "s", 0),
        Metric("avoid_manoeuvres", "Avoidance manoeuvres in flight", "", 0),
    ),
    learn_slug="51-remote-id-and-deconfliction",
    runner=run,
)
