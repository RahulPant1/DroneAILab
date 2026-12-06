"""HTTP + WebSocket API for the browser UI.

  GET  /api/health           -> {sim: "ok", llm: "ok" | "offline", model}
  GET  /api/presets          -> drone presets + validation limits
  POST /api/config/validate  -> {valid, problems, derived}
  GET  /api/learn/{slug}     -> a docs/learn/ page as Markdown text
  GET  /api/learn-path       -> the 🧭 learning path: six stages of lessons + Lab experiments
  WS   /ws/sim               -> live simulation (client sends commands, server streams state ~30 Hz)
                               incl. {"cmd": "course", "scenario": id|null} and {"cmd": "mission", "planner", "cruise_speed_m_s"}
                               and {"cmd": "sitl", "action": start|stop|takeoff|goto|hover|square|rtl|land|compare, ...}
                               (real ArduCopter SITL; its state rides along in every frame as "sitl")

  GET  /api/experiments                -> the six Lab experiments (sliders, concept, metrics)
  POST /api/experiments/{id}/run       -> run headless, returns a RunResult
  GET  /api/runs                       -> saved runs (newest first)
  POST /api/runs                       -> save {experiment_id, params, seed, label} (re-runs on the server)
  GET  /api/runs/compare?a=&b=         -> two saved runs + metric differences
  GET  /api/runs/{id}, DELETE /api/runs/{id}
  POST /api/runs/delete-old            -> {keep_newest: N}

  GET  /api/missions/scenarios -> built-in mission courses
  GET  /api/race/tracks       -> rings-race tracks + best times
  GET  /api/play/map          -> 🗺 Play world map: worlds, levels, ⭐ per level, 🪙
  GET  /api/play/shop         -> 🏪 hangar shop;  POST /api/play/shop/buy {item}, /api/play/shop/wear {item}
  GET  /api/builder/parts      -> 🛠 Drone Builder catalogue;  POST /api/builder/design {parts} -> report
  POST /api/builder/params     -> {parts, format: qgc|mp} -> the starting ArduPilot parameter file for that build
                               WS {"cmd": "sitl", "action": "start", "twin_parts": {...}} flies its digital twin on ArduPilot
                               WS {"cmd": "design", "parts": {...}, "drain_speedup": 1} flies it on its battery;
                               WS {"cmd": "battery", "enabled", "cells", "capacity_mah", "drain_speedup"}
  GET  /api/logs               -> ArduPilot flight logs (simulator + uploaded .BIN)
  POST /api/logs/upload        -> raw .BIN body + X-Filename header -> {id}
  GET  /api/logs/{id}/analysis -> 🩺 log doctor: checks, timeline, charts
  POST /api/logs/{id}/explain  -> {question?} -> local-LLM debrief (summary only, numbers checked)
  GET  /api/sitl/faults       -> fault-injection scenarios for the ArduPilot panel ({"cmd": "sitl", "action": "fault", "fault": id})
  POST /api/missions/run       -> {mission: {waypoints, obstacles, cruise_alt_m, cruise_speed_m_s}, planner, wind_speed_m_s, seed}
  GET  /api/site               -> 🌾 the farm map (fields, buildings, no-fly zones, pads, places, geofence)
  POST /api/plan/compile       -> {spec: {tasks, altitude_m, speed_m_s, side_overlap_pct}, battery?} -> route + safety checks
  POST /api/ai/plan            -> {request: "survey the north field...", battery?} -> local-LLM task list, compiled + checked
  POST /api/crop/report        -> {id} -> 🌱 local-LLM farmer's report on a crop-health map (Lab exp. 10 or a live survey)
                               WS {"cmd": "plan", "spec": {...}} flies it (re-checked; refused if any check FAILs);
                               WS {"cmd": "precland", "mode": "vision"|"gps"}, {"cmd": "camera", "enabled"}, {"cmd": "speed", "factor"}

  GET  /api/vision/status      -> 📷 {depth: {available, why, loaded, ...}, photogrammetry: {available, why}}
  POST /api/vision/depth?w=&h= -> raw RGB bytes of your photo -> relative depth picture (Depth Anything V2, CPU)
  GET  /api/voice/status       -> 🎙 {available, detail, loaded}
  POST /api/voice/warmup       -> 🎙 Talk pressed: start loading Whisper + the LLM in the background
  POST /api/voice/transcribe   -> raw audio body (webm/ogg/wav) -> {text, seconds} (offline Whisper, CPU)
                               WS {"cmd": "voice", "text": "..."} runs it (quick phrases at once; else the local LLM picks
                               actions; anything that flies a route waits for "go"; "stop" always wins)
  POST /api/assistant/ask      -> {question, context: [run refs], history} -> grounded answer
  POST /api/assistant/suggest  -> {context: [run refs], goal} -> validated suggestion (never auto-run)
  A run ref is {"saved_id": "..."} or {"experiment_id": "...", "params": {...}, "seed": 0, "label": "..."}.

The LLM is never loaded here: the health check only asks Ollama for its model LIST.
Run with: .venv/bin/uvicorn backend.api:app --host 127.0.0.1 --port 8001  (or ./run.sh)
Lite mode (./run.sh --lite): DRONELAB_FRONTEND_DIST points at the built frontend, and this server also
serves the web page itself, so no Node process is needed while the app runs.
"""

from __future__ import annotations

import asyncio
import atexit
import os
import re
import threading
import time
from pathlib import Path

import httpx
from dotenv import load_dotenv
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .ai import assistant as ai_assistant
from .ai.mission_planner import plan_from_text
from .autonomy.plan import PlanError, compile_plan
from .autonomy.site import FARM
from .sim.battery import BatteryConfig
from .autonomy.mission import PLANNERS, SCENARIOS, MissionError, mission_from_dict, run_mission
from .sim.environment import EnvConfig
from .ai.ollama_client import AIError, AIOffline, OllamaClient
from .experiments import EXPERIMENTS, ExperimentError, get_experiment
from . import learn_path
from .sim import builder, terrain
from .sim.config import GAIN_LIMITS, LIMITS, PRESETS, ConfigError, DroneConfig, get_preset, validate_config
from .autonomy import openworld
from .media import ffmpeg as media_ffmpeg
from .media import frames as media_frames_mod
from .media import recordings as media_rec
from .autonomy.live import MissionSim
from .voice import commands as voice
from .voice import stt
from .vision import depth as vision_depth
from .vision import photogrammetry as vision_sfm
from .games.race import TRACKS, load_best_times
from .games import wallet, worlds
from .logdoctor import preflight
from .logdoctor import store as logstore
from .logdoctor.analyze import analyze as analyze_log
from .logdoctor.explain import explain as explain_log
from .sitl.bridge import BRIDGE
from .storage import RunStore, StorageError, compare

PROJECT_ROOT = Path(__file__).resolve().parent.parent
LEARN_DIR = PROJECT_ROOT / "docs" / "learn"
load_dotenv(PROJECT_ROOT / ".env")

STREAM_HZ = 30.0
HEALTH_CACHE_S = 10.0

app = FastAPI(title="DroneLab", docs_url="/api/docs", openapi_url="/api/openapi.json")
_health_cache: dict = {"at": -1e9, "value": None}
store = RunStore()
_heavy_work = threading.Lock()  # one headless run at a time (laptop-safety rule)
_ai_lock = asyncio.Lock()  # one LLM request at a time
atexit.register(BRIDGE.stop)  # never leave an ArduPilot SITL running after the server stops


def settings() -> dict:
    return {
        "ollama_url": os.environ.get("OLLAMA_URL", "http://localhost:11434").rstrip("/"),
        "model": os.environ.get("DRONELAB_LLM_MODEL", ""),
    }


@app.get("/api/health")
async def health() -> dict:
    """Is the sim up, and is Ollama reachable with our model installed? (Cached for 10 s.)"""
    now = time.monotonic()
    if _health_cache["value"] is not None and now - _health_cache["at"] < HEALTH_CACHE_S:
        return _health_cache["value"]
    cfg = settings()
    llm = "offline"
    try:
        async with httpx.AsyncClient(timeout=1.5) as client:
            resp = await client.get(f"{cfg['ollama_url']}/api/tags")
        names = {m.get("name") for m in resp.json().get("models", [])}
        llm = "ok" if resp.status_code == 200 and cfg["model"] in names else "offline"
    except (httpx.HTTPError, ValueError):
        llm = "offline"
    value = {"sim": "ok", "llm": llm, "model": cfg["model"]}
    _health_cache.update(at=now, value=value)
    return value


@app.get("/api/presets")
def presets() -> dict:
    return {
        "presets": {pid: cfg.to_dict() for pid, cfg in PRESETS.items()},
        "limits": {k: list(v) for k, v in LIMITS.items()},
        "gain_limits": {k: list(v) for k, v in GAIN_LIMITS.items()},
    }


def parse_config(data) -> DroneConfig:
    if not isinstance(data, dict):
        raise ConfigError("Config must be a JSON object.")
    try:
        return DroneConfig.from_dict(data)
    except TypeError as exc:
        raise ConfigError(f"Bad config: {exc}") from None


@app.post("/api/config/validate")
def validate(body: dict) -> dict:
    try:
        cfg = parse_config(body.get("config", body))
    except ConfigError as exc:
        return {"valid": False, "problems": [str(exc)], "derived": None}
    problems = validate_config(cfg)
    return {"valid": not problems, "problems": problems, "derived": None if problems else cfg.to_dict()["derived"]}


@app.get("/api/learn-path")
def get_learn_path() -> dict:
    return learn_path.as_dict()


@app.get("/api/learn/{slug}")
def learn(slug: str) -> dict:
    if not re.fullmatch(r"[0-9]{2}-[a-z0-9-]+", slug):
        raise HTTPException(404, "No such page.")
    path = LEARN_DIR / f"{slug}.md"
    if not path.is_file():
        raise HTTPException(404, "No such page.")
    return {"slug": slug, "markdown": path.read_text(encoding="utf-8")}


# ---- Lab: experiments and saved runs ----


def _run_experiment(experiment_id: str, params, seed) -> dict:
    exp = get_experiment(experiment_id)
    if params is not None and not isinstance(params, dict):
        raise ExperimentError("params must be an object.")
    if not _heavy_work.acquire(timeout=10):
        raise HTTPException(429, "Another run is still going. Try again in a moment.")
    try:
        return exp.run(params, seed if seed is not None else 0)
    finally:
        _heavy_work.release()


@app.get("/api/experiments")
def experiments() -> list[dict]:
    return [e.to_dict() for e in EXPERIMENTS.values()]


@app.post("/api/experiments/{experiment_id}/run")
def run_experiment(experiment_id: str, body: dict | None = None) -> dict:
    body = body or {}
    try:
        return _run_experiment(experiment_id, body.get("params"), body.get("seed")).to_dict()
    except ExperimentError as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/runs")
def list_runs() -> list[dict]:
    return store.list()


@app.post("/api/runs")
def save_run(body: dict) -> dict:
    """Save a run. The server re-runs it from (experiment, params, seed), so saved data is always genuine."""
    try:
        result = _run_experiment(str(body.get("experiment_id")), body.get("params"), body.get("seed"))
        return store.save(result, str(body.get("label") or ""))
    except (ExperimentError, StorageError) as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/runs/compare")
def compare_runs(a: str, b: str) -> dict:
    try:
        return compare(store.get(a), store.get(b))
    except StorageError as exc:
        raise HTTPException(404, str(exc)) from None


@app.post("/api/runs/delete-old")
def delete_old_runs(body: dict) -> dict:
    try:
        return {"deleted": store.delete_old(int(body.get("keep_newest", 20)))}
    except (StorageError, ValueError, TypeError) as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/runs/{run_id}")
def get_run(run_id: str) -> dict:
    try:
        return store.get(run_id)
    except StorageError as exc:
        raise HTTPException(404, str(exc)) from None


@app.delete("/api/runs/{run_id}")
def delete_run(run_id: str) -> dict:
    try:
        store.delete(run_id)
        return {"deleted": run_id}
    except StorageError as exc:
        raise HTTPException(404, str(exc)) from None


# ---- Missions (Phase 4): custom courses; the built-in ones are Lab experiment 7 ----


@app.get("/api/builder/parts")
def builder_parts() -> dict:
    """🛠 Drone Builder catalogue: frames, motors, props, battery options."""
    return builder.catalog()


@app.post("/api/builder/design")
def builder_design(body: dict | None = None) -> dict:
    """Work out a design: mass, T/W, hover throttle and power, flight time, warnings."""
    try:
        d = builder.design((body or {}).get("parts") or {})
    except builder.DesignError as exc:
        raise HTTPException(400, str(exc)) from None
    return {"report": d["report"], "config": d["config"].to_dict(), "battery": d["battery"].to_dict(), "parts": d["parts"]}


@app.post("/api/builder/params")
def builder_params(body: dict | None = None) -> dict:
    """🛠 -> 🛰 The starting ArduPilot parameter file for a design: format "qgc" (QGroundControl) or "mp" (Mission
    Planner / MAVProxy). Returns {filename, text, params: [{name, value, why}]}."""
    from .sim import apparams

    body = body or {}
    try:
        d = builder.design(body.get("parts") or {})
    except builder.DesignError as exc:
        raise HTTPException(400, str(exc)) from None
    fmt = body.get("format", "qgc")
    if fmt not in ("qgc", "mp"):
        raise HTTPException(400, 'format must be "qgc" or "mp".')
    text = apparams.qgc_param_file(d) if fmt == "qgc" else apparams.param_file(d)
    return {"filename": "dronelab.params" if fmt == "qgc" else "dronelab.param", "text": text,
            "params": [{"name": n, "value": v, "why": w} for n, v, w in apparams.params(d)]}


@app.get("/api/logs")
def logs_list() -> dict:
    """ArduPilot flight logs: the simulator's own, and .BIN files you uploaded (newest first)."""
    return {"logs": logstore.list_logs()}


@app.post("/api/logs/upload")
async def logs_upload(request: Request) -> dict:
    """Upload an ArduPilot DataFlash log: the raw file as the body, its name in the X-Filename header."""
    size = int(request.headers.get("content-length") or 0)
    if size > logstore.MAX_UPLOAD_BYTES:
        raise HTTPException(413, f"That log is larger than {logstore.MAX_UPLOAD_BYTES // 2**20} MB.")
    data = await request.body()
    try:
        log_id = logstore.save_upload(request.headers.get("x-filename", "log.bin"), data)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None
    return {"id": log_id}


@app.post("/api/preflight")
async def preflight_check(request: Request) -> dict:
    """✈ Pre-flight check of a parameter file (raw text body: QGroundControl .params or Mission Planner .param).
    Up to 1 MB; it is only read, never stored."""
    body = await request.body()
    if len(body) > 1_000_000:
        raise HTTPException(413, "A parameter file is well under 1 MB.")
    params = preflight.parse_param_text(body.decode("utf-8", errors="replace"))
    if not params:
        raise HTTPException(400, "No parameters found. Save them from QGroundControl (Parameters -> Tools -> Save to "
                                 "file) or Mission Planner (Config -> Full Parameter List -> Save).")
    return preflight.check(params, partial=len(params) < 300)  # a full dump from a board has ~1000


@app.post("/api/preflight/builder")
def preflight_builder(body: dict) -> dict:
    """The pre-flight check on the 🛠 Builder's own starting parameter file (what it sets, and what's left to do)."""
    from .sim import apparams

    try:
        design = builder.design(body.get("parts") or {})
    except builder.DesignError as exc:
        raise HTTPException(400, str(exc)) from None
    return preflight.check({name: float(value) for name, value, _ in apparams.params(design)}, partial=True)


@app.get("/api/logs/{log_id}/analysis")
def logs_analysis(log_id: str) -> dict:
    """The 🩺 log doctor's checks, timeline and charts for one log (cached)."""
    if not _heavy_work.acquire(timeout=10):
        raise HTTPException(429, "Another analysis is still going. Try again in a moment.")
    try:
        return logstore.cached_analysis(log_id, analyze_log)
    except logstore.LogNotFound as exc:
        raise HTTPException(404, str(exc)) from None
    except Exception as exc:  # noqa: BLE001  (a corrupt or unusual log)
        raise HTTPException(422, f"Couldn't read that log: {exc}") from None
    finally:
        _heavy_work.release()


@app.post("/api/logs/{log_id}/explain")
async def logs_explain(log_id: str, body: dict | None = None) -> dict:
    """The local LLM's debrief of a log (it sees the analysis summary only, never the raw log)."""
    try:
        analysis = await asyncio.to_thread(logs_analysis, log_id)
    except HTTPException:
        raise
    question = str((body or {}).get("question") or "")
    return await _with_ai(lambda: explain_log(get_ai_client(), analysis, question))


@app.get("/api/sitl/faults")
def sitl_faults() -> dict:
    """The fault-injection scenarios for the 🛰 ArduPilot panel, plus the last full report (if generated)."""
    from .sitl.faults import FAULTS

    return {"faults": [{"id": f.id, "title": f.title, "injected": f.injected, "expected": f.expected, "kind": f.kind,
                        "frame": f.frame} for f in FAULTS]}


@app.get("/api/race/tracks")
def race_tracks() -> dict:
    """The rings-race tracks, with the best time on each (None = not finished yet)."""
    best = load_best_times()
    return {"tracks": {k: {"title": v["title"], "tip": v["tip"], "rings": len(v["rings"]), "best_s": best.get(k)} for k, v in TRACKS.items() if not v.get("code")}}


@app.get("/api/play/map")
def play_map() -> dict:
    """🗺 The Play world map: worlds of levels with their ⭐ (from the games' saved results), and your 🪙."""
    return worlds.board()


@app.get("/api/play/shop")
def play_shop() -> dict:
    """🏪 The hangar shop: looks for the toy drone, which you own, what it wears, your 🪙."""
    return wallet.shop()


@app.post("/api/play/shop/buy")
def play_shop_buy(body: dict) -> dict:
    try:
        return wallet.buy(str(body.get("item") or ""))
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None


@app.post("/api/play/shop/wear")
def play_shop_wear(body: dict) -> dict:
    try:
        return wallet.wear(str(body.get("item") or ""))
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/missions/scenarios")
def mission_scenarios() -> dict:
    return {
        "planners": list(PLANNERS),
        "scenarios": {
            k: {"title": v["title"], "waypoints": [list(p) for p in v["waypoints"]], "obstacles": [b.to_dict() for b in v["obstacles"]]}
            for k, v in SCENARIOS.items()
        },
    }


@app.post("/api/missions/run")
def run_custom_mission(body: dict) -> dict:
    try:
        mission = mission_from_dict(body.get("mission"))
        wind = float(body.get("wind_speed_m_s") or 0.0)
        if not 0 <= wind <= 15:
            raise MissionError("wind_speed_m_s must be between 0 and 15.")
        env = EnvConfig(wind_speed_m_s=wind, wind_direction_deg=float(body.get("wind_direction_deg") or 90.0)) if wind else None
        if not _heavy_work.acquire(timeout=10):
            raise HTTPException(429, "Another run is still going. Try again in a moment.")
        try:
            result, _, _ = run_mission(mission, str(body.get("planner", "astar")), env=env, seed=int(body.get("seed") or 0))
        finally:
            _heavy_work.release()
        return result.to_dict()
    except (MissionError, ValueError, TypeError) as exc:
        raise HTTPException(400, str(exc)) from None


# ---- 🌾 Farm: flight plans and the AI mission planner ----


def _battery_from(body: dict) -> BatteryConfig | None:
    b = body.get("battery")
    if not isinstance(b, dict):
        return None
    try:
        return BatteryConfig(cells=int(b.get("cells", 3)), capacity_mah=float(b.get("capacity_mah", 3000)))
    except (TypeError, ValueError):
        raise HTTPException(400, "battery needs numbers: cells, capacity_mah.") from None


# ---- 🎬 flight recordings (backend/media/recordings.py) ----


@app.get("/api/media/status")
def media_status() -> dict:
    ok, why = media_ffmpeg.available()
    return {"ffmpeg": ok, "detail": why}


@app.post("/api/recordings")
async def recording_upload(request: Request, title: str = "Flight", scene: str = "") -> dict:
    """The browser's recording of the 3D view (a WebM video) as the body. Then POST .../process with the telemetry."""
    ok, why = media_ffmpeg.available()
    if not ok:
        raise HTTPException(503, why)
    rec_id, path = media_rec.new_recording(title, scene)
    size = 0
    with open(path, "wb") as f:
        async for chunk in request.stream():
            size += len(chunk)
            if size > media_rec.MAX_UPLOAD_BYTES:
                f.close()
                media_rec.delete(rec_id)
                raise HTTPException(413, f"That recording is larger than {media_rec.MAX_UPLOAD_BYTES // 2**20} MB.")
            f.write(chunk)
    if size < 1000:
        media_rec.delete(rec_id)
        raise HTTPException(400, "The recording is empty.")
    return {"id": rec_id}


@app.post("/api/recordings/{rec_id}/process")
def recording_process(rec_id: str, body: dict) -> dict:
    """Telemetry samples [{t, x, y, alt, spd, hdg, bat, scene, mode, info}] and events [{t, text}] -> make the videos."""
    try:
        media_rec.process(rec_id, body.get("samples"), body.get("events"))
        return media_rec.read_meta(rec_id)
    except ValueError as exc:
        raise HTTPException(404, str(exc)) from None


@app.post("/api/media/frames")
def media_frames(body: dict) -> dict:
    """🎞 {title, fps, frames: [JPEG as base64 / data URL]} -> a video in the gallery (made in the background)."""
    ok, why = media_ffmpeg.available()
    if not ok:
        raise HTTPException(503, why)
    try:
        rec_id = media_frames_mod.make_video(str(body.get("title") or "Lab video"), float(body.get("fps", 4)),
                                             list(body.get("frames") or []), str(body.get("scene") or "Lab"))
    except (ValueError, TypeError) as exc:
        raise HTTPException(400, str(exc)) from None
    return {"id": rec_id}


@app.get("/api/recordings")
def recording_list() -> list[dict]:
    return media_rec.list_recordings()


@app.post("/api/recordings/{rec_id}/make")
def recording_make(rec_id: str, body: dict) -> dict:
    """On request: {kind: gif} or {kind: timelapse, speed: 2|4|8|16}."""
    try:
        media_rec.make_extra(rec_id, str(body.get("kind", "")), int(body.get("speed", 4)))
        return media_rec.read_meta(rec_id)
    except (ValueError, TypeError) as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/recordings/{rec_id}/file/{name}")
def recording_file(rec_id: str, name: str, download: bool = False):
    from fastapi.responses import FileResponse

    try:
        f = media_rec.file_path(rec_id, name)
    except ValueError as exc:
        raise HTTPException(404, str(exc)) from None
    title = re.sub(r"[^A-Za-z0-9_-]+", "-", media_rec.read_meta(rec_id)["title"]).strip("-") or "flight"
    return FileResponse(f, filename=f"dronelab-{title}-{name}" if download else None)


@app.delete("/api/recordings/{rec_id}")
def recording_delete(rec_id: str) -> dict:
    try:
        media_rec.delete(rec_id)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None
    return {"ok": True}


@app.get("/api/openworld")
def openworld_info() -> dict:
    """🌍 The open world's sizes, surface names and landmarks."""
    return openworld.info()


@app.get("/api/openworld/chunks")
def openworld_chunks(cx: int, cy: int, r: int = 3) -> list[dict]:
    """🌍 The chunks around chunk (cx, cy): a (2r+1)² square, r at most 6. The same seed always gives the same
    chunks, so the browser can ask for any of them, in any order."""
    if not 0 <= r <= 6 or abs(cx) > 10_000 or abs(cy) > 10_000:
        raise HTTPException(400, "r must be 0-6 and the chunk within 10 000 chunks of home.")
    return [openworld.chunk(cx + i, cy + j).to_dict() for j in range(-r, r + 1) for i in range(-r, r + 1)]


@app.get("/api/terrain")
def terrain_list() -> list[dict]:
    """🏔 Places to fly over: the built-in hills + anything downloaded with backend.terrain_fetch."""
    return terrain.list_terrains()


@app.get("/api/terrain/{terrain_id}/image/{name}")
def terrain_image(terrain_id: str, name: str):
    """One aerial-image tile of a downloaded place (the 3D view stitches them into the ground texture)."""
    from fastapi.responses import FileResponse

    if not re.fullmatch(r"[A-Za-z0-9_-]+", terrain_id) or not re.fullmatch(r"[0-9_]+\.(jpg|png)", name):
        raise HTTPException(400, "Bad name.")
    f = terrain.TERRAIN_DIR / terrain_id / "image" / name
    if not f.is_file():
        raise HTTPException(404, "No such image tile.")
    return FileResponse(f, headers={"Cache-Control": "max-age=86400"})


@app.get("/api/site")
def site() -> dict:
    return FARM.to_dict()


@app.post("/api/plan/compile")
def plan_compile(body: dict) -> dict:
    """Check a task list without flying it (what the 🧭 Mission planner shows before you press Fly)."""
    try:
        return compile_plan(body.get("spec") or {}, FARM, battery=_battery_from(body)).to_dict()
    except PlanError as exc:
        raise HTTPException(400, str(exc)) from None


@app.post("/api/ai/plan")
async def ai_plan(body: dict) -> dict:
    """Plain English -> task list (local LLM) -> compiled plan + safety checks. Never flies anything itself."""
    battery = _battery_from(body)
    return await _with_ai(lambda: plan_from_text(get_ai_client(), str(body.get("request") or ""), FARM, battery))


@app.post("/api/crop/report")
async def crop_report(body: dict) -> dict:
    """The farmer's report for a recent crop-health map (by id: the server keeps the findings, the client doesn't send them)."""
    from .ai.crop_report import write_report
    from .autonomy.cropmap import recall

    m = recall(str(body.get("id") or ""))
    if m is None:
        raise HTTPException(404, "That map is no longer in memory (the server keeps the last 20). Run the survey again.")
    return await _with_ai(lambda: write_report(get_ai_client(), m))


# ---- Assistant (Phase 3) ----


def get_ai_client() -> OllamaClient:
    return OllamaClient.from_env()


async def _resolve_context(refs) -> list[tuple[str | None, dict]]:
    """Turn run references into real RunResults, server-side. The client never supplies run data itself."""
    if not refs:
        return []
    if not isinstance(refs, list) or len(refs) > 2:
        raise HTTPException(400, "Attach at most 2 runs.")
    runs = []
    for ref in refs:
        if not isinstance(ref, dict):
            raise HTTPException(400, "Each attached run must be an object.")
        try:
            if ref.get("saved_id"):
                record = store.get(str(ref["saved_id"]))
                runs.append((str(ref.get("label") or "")[:100] or record["label"], record["result"]))
            elif ref.get("experiment_id"):
                result = await asyncio.to_thread(_run_experiment, str(ref["experiment_id"]), ref.get("params"), ref.get("seed"))
                label = str(ref.get("label") or "") or None
                runs.append((label, result.to_dict()))
            else:
                raise HTTPException(400, "A run reference needs 'saved_id' or 'experiment_id'.")
        except StorageError as exc:
            raise HTTPException(404, str(exc)) from None
        except ExperimentError as exc:
            raise HTTPException(400, str(exc)) from None
    return runs


async def _with_ai(call):
    if _ai_lock.locked():
        raise HTTPException(429, "The assistant is still working on the previous request.")
    async with _ai_lock:
        try:
            return await call()
        except AIOffline as exc:
            _health_cache.update(at=-1e9, value=None)  # re-check health next time
            raise HTTPException(503, f"AI offline: {exc}") from None
        except AIError as exc:
            raise HTTPException(502, str(exc)) from None
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from None


@app.get("/api/vision/status")
def vision_status() -> dict:
    ok, why = vision_sfm.available()
    return {"depth": vision_depth.info(), "photogrammetry": {"available": ok, "why": why}}


@app.post("/api/vision/depth")
async def vision_photo_depth(request: Request, w: int, h: int) -> dict:
    raw = await request.body()

    def work() -> dict:
        if not _heavy_work.acquire(timeout=10):
            raise HTTPException(429, "Another run is still going. Try again in a moment.")
        try:
            return vision_depth.photo_depth(raw, w, h)
        finally:
            _heavy_work.release()

    try:
        return await asyncio.to_thread(work)
    except vision_depth.DepthUnavailable as exc:
        raise HTTPException(503, str(exc)) from None
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None


@app.get("/api/voice/status")
def voice_status() -> dict:
    ok, detail = stt.available()
    return {"available": ok, "detail": detail, "loaded": stt.loaded()}


@app.post("/api/voice/transcribe")
async def voice_transcribe(request: Request) -> dict:
    audio = await request.body()
    try:
        return await asyncio.to_thread(stt.transcribe, audio)
    except stt.VoiceUnavailable as exc:
        raise HTTPException(503, str(exc)) from None
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from None


@app.post("/api/voice/warmup")
async def voice_warmup() -> dict:
    """🎙 Talk was pressed: load Whisper and the local LLM while the user speaks (never at server start)."""
    ok, detail = stt.available()
    if ok:
        asyncio.get_running_loop().run_in_executor(None, _warm_stt)
    if not _ai_lock.locked():
        asyncio.create_task(_warm_ai())
    return {"ok": ok, "detail": detail}


async def _warm_ai() -> None:
    async with _ai_lock:  # a real command arriving meanwhile waits for it instead of loading the model twice
        await voice.warm_up(get_ai_client())


def _warm_stt() -> None:
    try:
        stt.warm()
    except stt.VoiceUnavailable:
        pass


async def voice_command(session: MissionSim, text: str, outbox: list[dict]) -> None:
    """One heard sentence. Quick phrases run at once; AI ones take the AI lock (one at a time)."""
    def run(msg: dict) -> dict | None:
        return handle_message(session, msg)

    try:
        if voice.is_quick(text):
            replies = await voice.handle(session, text, run, get_ai_client, lambda: False)
        elif _ai_lock.locked():
            replies = await voice.handle(session, text, run, get_ai_client, lambda: True)
        else:
            async with _ai_lock:
                replies = await voice.handle(session, text, run, get_ai_client, lambda: False)
    except Exception as exc:  # noqa: BLE001  (never let a voice task die silently)
        replies = [{"type": "voice", "heard": text, "say": f"Something went wrong: {exc}", "source": "error",
                    "pending": False, "actions": []}]
    outbox.extend(replies)


@app.post("/api/assistant/ask")
async def assistant_ask(body: dict) -> dict:
    runs = await _resolve_context(body.get("context"))
    history = body.get("history") if isinstance(body.get("history"), list) else None
    return await _with_ai(lambda: ai_assistant.ask(get_ai_client(), str(body.get("question", "")), runs, history))


@app.post("/api/assistant/suggest")
async def assistant_suggest(body: dict) -> dict:
    runs = await _resolve_context(body.get("context"))
    return await _with_ai(lambda: ai_assistant.suggest(get_ai_client(), runs, str(body.get("goal") or "")))


def handle_message(session: MissionSim, msg) -> dict | None:
    """Apply one client message. Returns a reply for the client, or None."""
    if not isinstance(msg, dict) or not isinstance(msg.get("cmd"), str):
        return {"type": "error", "message": 'Messages look like {"cmd": "takeoff"}.'}
    cmd = msg["cmd"]
    args = {k: v for k, v in msg.items() if k != "cmd"}
    try:
        if cmd == "design":  # 🛠 Drone Builder: fly this design on its own battery
            cfg, text = session.load_design(args.get("parts") or {}, float(args.get("drain_speedup", 1.0)))
            return {"type": "config", "config": cfg.to_dict(), "course": session.course_info(), "race": session.race_info(),
                    "message": text}
        if cmd == "sitl":  # the 🛰 ArduPilot panel (one SITL per server, shared by all tabs)
            return {"type": "info", "message": BRIDGE.handle(args)}
        if cmd in ("reset", "start") and ("config" in args or "preset" in args):
            cfg = get_preset(args["preset"]) if "preset" in args else parse_config(args["config"])
            problems = validate_config(cfg)
            if problems:
                return {"type": "error", "message": " ".join(problems)}
            battery_note = ""
            if session.battery_cfg is not None:  # a builder design's battery doesn't belong to another drone
                session.set_battery(False)
                battery_note = " Battery off (it belonged to the previous design)."
            session.reset(cfg)
            return {"type": "config", "config": cfg.to_dict(), "course": session.course_info(), "race": session.race_info(),
                    "message": f"Reset with '{cfg.name}'.{battery_note}"}
        if cmd == "reset":
            session.reset()
            return {"type": "config", "config": session.config.to_dict(), "course": session.course_info(),
                    "race": session.race_info(), "message": "Reset."}
        text = session.command(cmd, **args)
        if cmd == "terrain":
            return {"type": "course", "course": None, "race": None, "terrain": session.terrain_info(),
                    "openworld": session.openworld_info(), "delivery": None, "trail": None, "message": text}
        level_start = cmd in ("code", "fix") and args.get("action", "start") == "start"  # its rings / an empty field
        if level_start or cmd in ("course", "mission", "race", "plan", "agile", "explore", "openworld", "delivery", "trail", "chase"):
            out = {"type": "course", "course": session.course_info(), "race": session.race_info(),
                   "openworld": session.openworld_info(), "delivery": session.delivery_info(),
                   "trail": session.trail_info(), "message": text}
            if session.terrain is None:
                out["terrain"] = None  # a course / race is on flat ground
            return out
        return {"type": "info", "message": text} if text else None
    except (ConfigError, ValueError, TypeError, KeyError) as exc:
        return {"type": "error", "message": str(exc) if not isinstance(exc, KeyError) else f"Missing {exc}."}


@app.websocket("/ws/sim")
async def ws_sim(ws: WebSocket) -> None:
    """One live simulation per browser tab. It stops when the tab disconnects."""
    await ws.accept()
    session = MissionSim(get_preset("basic"))
    outbox: list[dict] = [{"type": "config", "config": session.config.to_dict(), "course": None, "race": None,
                           "openworld": None, "delivery": None, "trail": None, "message": "Connected."}]

    voice_tasks: set[asyncio.Task] = set()

    async def receive_loop() -> None:
        while True:
            try:
                msg = await ws.receive_json()
            except (ValueError, KeyError):
                outbox.append({"type": "error", "message": "Could not read that message (expected JSON)."})
                continue
            if isinstance(msg, dict) and msg.get("cmd") == "voice":
                voice_tasks.add(t := asyncio.create_task(voice_command(session, str(msg.get("text") or ""), outbox)))
                t.add_done_callback(voice_tasks.discard)
                continue
            reply = handle_message(session, msg)
            if reply:
                outbox.append(reply)

    receiver = asyncio.create_task(receive_loop())
    loop = asyncio.get_running_loop()
    last = loop.time()
    try:
        while not receiver.done():
            await asyncio.sleep(1.0 / STREAM_HZ)
            now = loop.time()
            session.advance(now - last)
            last = now
            while session.notices:
                outbox.append({"type": "info", "message": session.notices.pop(0)})
            while outbox:
                await ws.send_json(outbox.pop(0))
            snap = session.snapshot()
            snap["sitl"] = BRIDGE.status()  # None unless the ArduPilot panel has been used
            await ws.send_json(snap)
    except (WebSocketDisconnect, RuntimeError):
        pass
    finally:
        receiver.cancel()


# ---- Lite mode: serve the pre-built frontend from this server (must be added AFTER all routes) ----


def mount_frontend(target: FastAPI, dist_dir: str | Path) -> bool:
    """Serve the built web page (index.html + assets) at '/'. API and WebSocket routes keep priority
    because they were registered first. Returns False if the folder has no index.html."""
    dist = Path(dist_dir)
    if not (dist / "index.html").is_file():
        return False
    target.mount("/", StaticFiles(directory=dist, html=True), name="frontend")
    return True


if os.environ.get("DRONELAB_FRONTEND_DIST"):
    if not mount_frontend(app, os.environ["DRONELAB_FRONTEND_DIST"]):
        print(f"Warning: no built frontend in {os.environ['DRONELAB_FRONTEND_DIST']} (run: npm --prefix frontend run build)")
