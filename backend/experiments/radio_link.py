"""Experiment 23: The radio link. The drone flies a mission out and back while it streams real MAVLink bytes to the
ground station over a telemetry radio. Watch the signal fade with distance, packets get lost and damaged, the
map fall behind, the GCS failsafe bring it home, and message signing stop a stranger's 'land' command."""

from __future__ import annotations

import numpy as np

from backend.link import flight as F
from backend.link import mavlink_raw as M
from backend.link import radio as R
from backend.sim.runner import RunResult

from .base import Experiment, Metric, Param, Plot, Series, plots_to_dicts, try_next

STREAM_NAMES = {"minimal": "minimal (1 Hz each)", "low": "low", "normal": "normal (ArduPilot-like)",
                "high": "high (50 Hz attitude)"}
SCENARIOS = {  # scenario -> (label, GCS failsafe, signing, stranger)
    "failsafe": ("GCS failsafe on", True, False, False),
    "no_failsafe": ("GCS failsafe OFF", False, False, False),
    "stranger": ("a stranger sends 'land' (no signing)", True, False, True),
    "signed": ("a stranger sends 'land' (signing on)", True, True, True),
}
OUTCOMES = {"home": "landed at home", "landed": "LANDED OUT IN THE FIELD", "still flying": "still flying at the end"}


def run(params: dict, seed: int) -> RunResult:
    _, fs, sign, stranger = SCENARIOS[params["scenario"]]
    p = {**params, "failsafe": "on" if fs else "off", "signing": "on" if sign else "off",
         "stranger": "yes" if stranger else "no"}
    rad = R.RADIOS[p["radio"]]
    r = F.fly(p["radio"], p["stream"], p["distance_m"], p["failsafe"] == "on", p["signing"] == "on",
              p["stranger"] == "yes", seed)
    rows = np.array(r.rows, dtype=float)
    t = rows[:, 0]
    telemetry = {
        "t_s": t, "distance_m": rows[:, 1], "rssi_dbm": rows[:, 2], "sensitivity_dbm": np.full_like(t, rad.sensitivity_dbm),
        "loss_pct": rows[:, 3], "latency_ms": rows[:, 4], "pos_age_s": rows[:, 5], "gcs_age_s": rows[:, 6],
        "fs_timeout_s": np.full_like(t, F.FS_GCS_TIMEOUT_S), "map_err_m": rows[:, 8],
    }
    telemetry = {k: [round(float(v), 4) for v in a] for k, a in telemetry.items()}
    g, d = r.gcs, r.down
    lost_pct = 100.0 * g["seq_gaps"] / max(1, g["got"] + g["seq_gaps"])
    m = {
        "outcome": r.outcome, "max_dist_m": round(r.max_dist_m, 0),
        "failsafe_at_m": None if r.failsafe_at_m is None else round(r.failsafe_at_m, 0),
        "range_m": round(R.range_m(rad), 0), "loss_pct": round(lost_pct, 2),
        "radio_lost": d["radio_lost"], "buffer_dropped": d["buffer_dropped"], "bad_crc": g["bad_crc"],
        "latency_mean_ms": round(g["latency_mean_ms"], 0), "latency_p95_ms": round(g["latency_p95_ms"], 0),
        "pos_age_max_s": round(float(rows[:, 5].max()), 1),
        "blind_s": round(float((rows[:, 5] > F.GCS_LOST_S).sum() * 0.1), 1),
        "map_err_max_m": round(float(rows[:, 8].max()), 0),
        "load_pct": round(100.0 * d["offered_Bps"] / d["capacity_Bps"], 0), "offered_Bps": round(d["offered_Bps"]),
        "capacity_Bps": round(d["capacity_Bps"]), "stranger": r.stranger, "flight_s": round(float(t[-1]), 0),
    }
    res = RunResult(run_type="radio_link", config={}, env={}, seed=seed,
                    scenario={"radio": rad.name, "stream": STREAM_NAMES[p["stream"]],
                              "events": [[round(a, 1), b] for a, b in r.events[:30]]},
                    telemetry=telemetry, metrics=m,
                    events=[{"t_s": round(a, 2), "kind": "link", "text": b} for a, b in r.events[:30]])
    res.summary = summarise(p, m, r)
    res.try_next = suggestions(p, m)
    res.plots = plots_to_dicts(
        Plot("signal", "Signal strength at the ground station",
             "received power (dBm)",
             "Received power falls 6 dB each time the distance doubles. Below the dashed line (the radio's sensitivity) "
             "most packets are lost.",
             (Series("rssi_dbm", "received power (dBm)"), Series("sensitivity_dbm", "sensitivity (dBm)", style="dashed"))),
        Plot("loss", "Packets lost (last second)", "lost (%)",
             "Found by the ground station from gaps in each packet's sequence number (0-255).",
             (Series("loss_pct", "lost (%)"),)),
        Plot("age", "How old is the news?", "seconds",
             "Solid: how long since the ground station's map got a position. Dashed: how long since the DRONE heard "
             "the ground station. At 5 s (dotted) the GCS failsafe sends it home.",
             (Series("pos_age_s", "GCS: last position (s)"), Series("gcs_age_s", "drone: last GCS heartbeat (s)", style="dashed"),
              Series("fs_timeout_s", "failsafe timeout (s)", style="points"))),
        Plot("map", "Distance, and how wrong the map is", "metres",
             "How far from home, and how far the drone really is from where the ground station's map shows it.",
             (Series("distance_m", "distance from home (m)"), Series("map_err_m", "map error (m)", style="dashed"))),
        Plot("latency", "Latency", "milliseconds",
             "From the drone deciding to send a packet to the ground station reading it: waiting in the radio's "
             "buffer + time on air. If the stream is bigger than the radio can carry, the buffer fills and this climbs.",
             (Series("latency_ms", "latency (ms)"),)),
    )
    return res


def summarise(p: dict, m: dict, r: F.LinkRun) -> list[str]:
    out = [f"Radio: {R.RADIOS[p['radio']].name}. Half its packets are lost beyond about {m['range_m']:.0f} m."]
    out.append(f"Stream: {STREAM_NAMES[p['stream']]} = {m['offered_Bps']} bytes/s; the radio carries about "
               f"{m['capacity_Bps']} bytes/s downwards ({m['load_pct']:.0f} % full).")
    if m["load_pct"] > 100:
        out.append(f"⚠ Too much to send: the buffer overflowed ({m['buffer_dropped']} packets thrown away) and news "
                   f"arrived {m['latency_mean_ms']:.0f} ms late on average. Slow the stream down.")
    out.append(f"Lost on the way: {m['loss_pct']:.1f} % (seen by the ground station from gaps in seq). "
               f"{m['bad_crc']} packets arrived damaged and the checksum (CRC) threw them out.")
    if m["failsafe_at_m"] is not None:
        out.append(f"📡 The drone heard nothing from the ground station for {F.FS_GCS_TIMEOUT_S:.0f} s at "
                   f"{m['failsafe_at_m']:.0f} m: GCS failsafe -> RTL. It never reached the planned {p['distance_m']:.0f} m.")
    elif p["failsafe"] == "off" and m["pos_age_max_s"] > F.FS_GCS_TIMEOUT_S:
        out.append(f"No GCS failsafe: it flew on with nobody watching. The map was up to {m['pos_age_max_s']:.0f} s "
                   f"out of date ({m['map_err_max_m']:.0f} m wrong).")
    out.append(f"The ground station's map was out of date ('link lost') for {m['blind_s']:.0f} s of the "
               f"{m['flight_s']:.0f} s flight.")
    if r.stranger == "obeyed":
        out.append("😈 A stranger's unsigned 'LAND' was obeyed: the drone came down in the field. With no signing, "
                   "anyone with a radio on the same settings can command it.")
    elif r.stranger == "rejected":
        out.append("🔒 The stranger's 'LAND' was ignored: it wasn't signed with the shared key.")
    elif r.stranger == "never arrived":
        out.append("The stranger's 'LAND' never got through (lost on the way).")
    if p["signing"] == "on":
        out.append(f"Signing adds {M.SIGNATURE_LEN} bytes to every packet: more to send for the same news.")
    out.append(f"Outcome: {OUTCOMES[m['outcome']]}.")
    if r.first_heartbeat:
        out.append("The first HEARTBEAT on the wire: " + M.hexdump(r.first_heartbeat))
    return out


def suggestions(p: dict, m: dict) -> list[dict]:
    out = []
    if m["load_pct"] > 100:
        out.append(try_next("Send less: a smaller stream.", stream="minimal" if p["radio"] == "lora" else "low"))
    if p["stranger"] == "no":
        out.append(try_next("A stranger near the drone sends 'land now'.", scenario="stranger"))
    elif p["signing"] == "off":
        out.append(try_next("Turn on message signing.", scenario="signed"))
    if m["failsafe_at_m"] is not None:
        out.append(try_next("Switch the GCS failsafe off: what does the map show?", scenario="no_failsafe"))
    if p["radio"] != "wifi":
        out.append(try_next("Wi-Fi instead: a lot of bandwidth, little range.", radio="wifi", distance_m=600))
    if p["radio"] != "lora":
        out.append(try_next("Long range LoRa: far, but very slow.", radio="lora", stream="normal"))
    if p["stream"] != "high" and p["radio"] == "sik433":
        out.append(try_next("Ask for 50 Hz attitude.", stream="high"))
    return out[:4]


EXPERIMENT = Experiment(
    id="radio_link",
    number=23,
    title="The radio link and MAVLink",
    objective="Fly out and back while the drone talks to the ground station over a radio, byte by byte: "
              "find the range, the lost packets, the delay, the failsafe and why packets are signed.",
    concept=(
        "Radio signal falls 6 dB every time the distance doubles. Below the radio's sensitivity, packets are lost "
        "(and some arrive damaged: MAVLink's checksum throws those away).",
        "A radio carries only so many bytes a second. Ask for more and they queue up (late news), then get thrown away.",
        "No word from the ground station for 5 s -> the GCS failsafe brings it home. Signed packets stop strangers commanding it.",
    ),
    params=(
        Param("radio", "Radio", "", "sik433", "Which telemetry radio.",
              options=tuple((k, v.name) for k, v in R.RADIOS.items())),
        Param("stream", "Telemetry stream", "", "normal", "How much the drone sends each second.",
              options=tuple(STREAM_NAMES.items())),
        Param("distance_m", "Mission distance", "m", 1500.0, "How far out the mission goes before coming back.",
              min=100.0, max=5000.0, step=100.0),
        Param("scenario", "What happens", "", "failsafe",
              "GCS failsafe (FS_GCS_ENABLE: home if the ground station is quiet 5 s); or 25 s in, someone 80 m from "
              "the drone sends LAND, with or without message signing (a shared 32-byte key).",
              options=tuple((k, v[0]) for k, v in SCENARIOS.items())),
    ),
    key_metrics=(
        Metric("max_dist_m", "Furthest out", "m", 0),
        Metric("loss_pct", "Packets lost", "%", 1),
        Metric("latency_p95_ms", "Latency (95 %)", "ms", 0),
        Metric("pos_age_max_s", "Oldest map position", "s", 1),
    ),
    learn_slug="45-radio-link-mavlink",
    runner=run,
)
