"""Experiment 30: Fixed-wing and VTOL. A wing makes lift from forward speed, so a plane only has to push against
drag, about a tenth of its weight. Fly a circuit, a trip with take-off and landing (a hand-launched plane, or a
quadplane that takes off like a multirotor and transitions), a glide, and a stall."""

from __future__ import annotations

import math

import numpy as np

from backend.sim import fixedwing as FW
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

SHOW_EVERY = 2  # 10 Hz log -> 5 Hz charts
MULTIROTOR_SPEED_M_S = 12.0


def hover_power_w(mass_kg: float) -> float:
    """What hovering this mass on the quadplane's four lift rotors costs (momentum theory: T^1.5 / sqrt(2ρA),
    divided by the rotors' figure of merit and the motors' efficiency)."""
    q = FW.AIRFRAMES["quadplane"]
    t = mass_kg * FW.G
    return t**1.5 / math.sqrt(2 * FW.RHO * q.lift_disk_m2) / q.lift_fm / q.lift_motor_eff


def run(params: dict, seed: int) -> RunResult:
    p = params
    af = FW.AIRFRAMES[p["aircraft"]]
    tel, ev = FW.fly(p["aircraft"], p["mission"], float(p["cruise_m_s"]), float(p["wind_m_s"]), seed=seed)
    t = tel["t_s"]
    xy = np.column_stack([tel["x_m"], tel["y_m"]])
    dist = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
    ld, v_glide = af.best_glide()
    wing_s = float(np.sum(np.isin(tel["phase"], [FW.PHASES.index(k) for k in ("wing", "approach", "glide")]))) * 0.1
    lift_wh = float(np.sum(tel["p_lift_w"])) * 0.1 / 3600.0
    m = {"energy_wh": ev["energy_wh"], "duration_s": ev["duration_s"], "distance_m": round(dist, 0),
         "wh_per_km": round(ev["energy_wh"] / max(dist / 1000.0, 1e-3), 2), "lift_motor_wh": round(lift_wh, 2),
         "stall_speed_m_s": round(af.stall_speed(), 1), "stall_speed_45deg_m_s": round(af.stall_speed(math.radians(45)), 1),
         "best_glide_ld": round(ld, 1), "best_glide_speed_m_s": round(v_glide, 1), "stalls": ev["stalls"],
         "touchdown_v_m_s": ev["touchdown_v_m_s"], "transition_s": ev["transition_s"],
         "back_transition_s": ev["back_transition_s"], "max_bank_deg": round(float(np.abs(tel["roll_deg"]).max()), 0),
         "wing_borne_s": round(wing_s, 0), "hover_power_w": round(hover_power_w(af.mass_kg), 0)}
    if p["mission"] in ("trip", "circuit"):
        m["multirotor_wh_estimate"] = round(m["hover_power_w"] * dist / MULTIROTOR_SPEED_M_S / 3600.0, 1)
    if p["mission"] == "trip" and ev["touchdown_xy"]:
        m["landing_miss_m"] = round(math.dist(ev["touchdown_xy"], (0.0, 120.0)), 0)
    if p["mission"] in ("glide", "stall") and ev["touchdown_xy"]:
        off = t >= 5.0
        h0 = float(tel["z_m"][off][0])
        x0 = float(tel["x_m"][off][0])
        m["glide_distance_m"] = round(ev["touchdown_xy"][0] - x0, 0)
        m["glide_ratio"] = round((ev["touchdown_xy"][0] - x0) / h0, 1)
    k = slice(None, None, SHOW_EVERY)
    V = tel["airspeed_m_s"]
    chans = {"t_s": t, "x_m": tel["x_m"], "y_m": tel["y_m"], "z_m": tel["z_m"], "airspeed_m_s": V,
             "groundspeed_m_s": tel["groundspeed_m_s"],
             "alpha_deg": np.where(V > 5.0, tel["alpha_deg"], np.nan), "roll_deg": tel["roll_deg"],
             "stall_deg": np.full(len(t), af.alpha_stall_deg), "p_forward_w": tel["p_forward_w"],
             "p_lift_w": tel["p_lift_w"], "energy_wh": tel["energy_wh"]}
    telemetry = {n: [None if not np.isfinite(v) else round(float(v), 3) for v in vals[k]] for n, vals in chans.items()}
    mission = FW.mission_for(p["mission"])
    wps = [[float(w[0]), float(w[1])] for w in mission.waypoints]
    extra = {"obstacles": [], "waypoints": wps, "planned_route": wps if p["mission"] == "circuit" else [],
             "safety_zone_m": 0.0}
    if p["mission"] == "trip":
        extra["pads"] = [[0.0, 0.0, 6.0], [0.0, 120.0, 6.0]]
    res = RunResult(run_type="fixed_wing", config={"airframe": af.__dict__}, env={"wind_m_s": p["wind_m_s"]}, seed=seed,
                    scenario={"aircraft": af.name, "mission": FW.MISSIONS[p["mission"]],
                              "wind": f"{p['wind_m_s']} m/s from the west"},
                    telemetry=telemetry, metrics=m)
    res.summary = summarise(p, m, af, ev)
    res.try_next = suggestions(p, m)
    res.plots = plots_to_dicts(
        Plot("map", "Ground track", "",
             "Where it flew over the ground. The wind (from the west, the left) drifts the turns: downwind it "
             "covers more ground, so its turns get wider.", (Series("x_m", "x (m)"), Series("y_m", "y (m)")),
             kind="map", extra=extra),
        Plot("flight", "Height and speed", "m · m/s",
             "Height (m), airspeed (the speed through the air: what the wing feels) and ground speed (m/s).",
             (Series("z_m", "height (m)"), Series("airspeed_m_s", "airspeed (m/s)"),
              Series("groundspeed_m_s", "ground speed (m/s)", style="dashed"))),
        Plot("wing", "The wing: angle of attack and bank", "degrees",
             f"Above {af.alpha_stall_deg:.0f}° (dashed) the airflow leaves the top of the wing: a stall. Bank = how "
             "far it leans in a turn. (Angle of attack shown only above 5 m/s.)",
             (Series("alpha_deg", "angle of attack (°)"), Series("stall_deg", "stall (°)", style="dashed"),
              Series("roll_deg", "bank (°)", style="points"))),
        Plot("power", "Power", "watts",
             "Electrical power to the forward motor and to the lift motors (quadplane). Hovering on rotors costs "
             "several times more than flying on the wing.",
             (Series("p_forward_w", "forward motor (W)"), Series("p_lift_w", "lift motors (W)", style="dashed"))),
    )
    return res


def summarise(p: dict, m: dict, af: FW.Airframe, ev: dict) -> list[str]:
    out = [f"{af.name}: {FW.MISSIONS[p['mission']]}, cruising at {p['cruise_m_s']:.0f} m/s, wind {p['wind_m_s']:.0f} m/s "
           "from the west."]
    out.append(f"Its wing: stalls below {m['stall_speed_m_s']} m/s in level flight ({m['stall_speed_45deg_m_s']} m/s "
               f"in a 45° banked turn); best glide {m['best_glide_ld']}:1 at {m['best_glide_speed_m_s']} m/s.")
    if p["mission"] in ("circuit", "trip"):
        out.append(f"Flew {m['distance_m'] / 1000:.2f} km in {m['duration_s']:.0f} s using {m['energy_wh']:.1f} Wh "
                   f"({m['wh_per_km']:.1f} Wh per km). As a multirotor at {MULTIROTOR_SPEED_M_S:.0f} m/s, hovering on "
                   f"its rotors at about {m['hover_power_w']:.0f} W, the same distance would take about "
                   f"{m['multirotor_wh_estimate']:.0f} Wh.")
    if p["aircraft"] == "quadplane" and p["mission"] == "trip":
        out.append(f"Take-off and landing on the lift motors ({m['lift_motor_wh']:.1f} Wh of the "
                   f"{m['energy_wh']:.1f}). Transition to the wing took {ev['transition_s']} s after the climb "
                   f"(airspeed {FW.ARSPD_MIN_M_S:.0f} m/s, then {FW.Q_TRANS_S:.0f} s to hand over); slowing down "
                   f"again took {ev['back_transition_s']} s.")
    if p["mission"] == "trip" and "landing_miss_m" in m:
        out.append(f"Touched down at {m['touchdown_v_m_s']} m/s, {m['landing_miss_m']:.0f} m from the landing spot"
                   + (" (a glider's landing point depends on the wind and its float in the flare)." if p["aircraft"] == "plane"
                      else " (hovering down on the lift motors: right on the spot)."))
    if p["mission"] == "glide":
        out.append(f"Motor off: it glided {m.get('glide_distance_m', 0):.0f} m from {80} m up (a ratio of "
                   f"{m.get('glide_ratio', 0)}:1, a little more than L/D because it also used its speed)."
                   + (" The tailwind carried it further." if p["wind_m_s"] > 0 else ""))
    if p["mission"] == "stall":
        out.append(f"Pulling up to hold height without power: {m['stalls']} stalls. Each time the nose dropped and a "
                   f"wing fell; it came down after {m.get('glide_distance_m', 0):.0f} m (a proper glide goes about twice "
                   f"as far) and hit the ground at {m['touchdown_v_m_s']} m/s.")
    elif m["stalls"]:
        out.append(f"⚠ It stalled {m['stalls']} times.")
    if p["mission"] == "circuit" and p["wind_m_s"] > 0:
        out.append(f"In the wind the turns needed up to {m['max_bank_deg']:.0f}° of bank: downwind the ground speed is "
                   "higher, so the same turn over the ground needs a tighter turn through the air.")
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if p["aircraft"] == "plane" and p["mission"] == "trip":
        out.append(try_next("The same trip as a quadplane (VTOL).", aircraft="quadplane"))
    if p["mission"] != "trip":
        out.append(try_next("A trip with take-off and landing.", mission="trip"))
    if p["mission"] != "glide":
        out.append(try_next("Motor off: how far does it glide?", mission="glide"))
    if p["mission"] == "glide":
        out.append(try_next("Motor off, and the pilot holds height by pulling up.", mission="stall"))
    if p["wind_m_s"] < 8:
        out.append(try_next("A strong wind (10 m/s).", wind_m_s=10))
    if p["cruise_m_s"] < 22:
        out.append(try_next("Faster: 22 m/s. More or less energy per km?", cruise_m_s=22))
    return out[:4]


EXPERIMENT = Experiment(
    id="fixed_wing",
    number=30,
    title="Fixed-wing and VTOL: flying on a wing",
    objective="Fly a plane and a quadplane (VTOL) round a circuit, on a trip with take-off and landing, in a glide "
              "and into a stall, and compare the energy with hovering on rotors.",
    concept=(
        "A wing makes lift from speed: L = ½ρV²·S·CL. CL grows with the angle of attack until about 14°; beyond, "
        "the airflow separates and lift collapses: a stall.",
        "In level flight the motor only fights drag, about a tenth of the weight (L/D ≈ 10): several times less "
        "power than hovering on rotors.",
        "A quadplane hovers on four lift motors to take off and land, then transitions: it speeds up until the wing "
        "carries it, and the lift motors stop.",
    ),
    params=(
        Param("aircraft", "Aircraft", "", "plane", "Which aircraft.",
              options=tuple((k, v.name) for k, v in FW.AIRFRAMES.items())),
        Param("mission", "Mission", "", "trip", "What it flies.", options=tuple(FW.MISSIONS.items())),
        Param("cruise_m_s", "Cruise airspeed", "m/s", 16.0, "Speed through the air.", min=11.0, max=25.0, step=1.0),
        Param("wind_m_s", "Wind (from the west)", "m/s", 0.0, "A steady wind.", min=0.0, max=12.0, step=1.0),
    ),
    key_metrics=(
        Metric("energy_wh", "Energy used", "Wh", 1),
        Metric("wh_per_km", "Energy per km", "Wh/km", 1),
        Metric("stalls", "Stalls", "", 0),
        Metric("touchdown_v_m_s", "Touch-down speed (vertical)", "m/s", 2),
    ),
    learn_slug="52-fixed-wing-and-vtol",
    runner=run,
)
