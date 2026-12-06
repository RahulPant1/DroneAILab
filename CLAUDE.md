# DroneLab AI: project memory for Claude Code

**Source of truth:** `docs/PRD.md`. Read it fully before any work.

## Current phase
Phases 0-5 done, plus many extras since (the list, with dates: PROGRESS.md). Latest, all approved 2026-12-06: the software-learning list of 10 (Labs 22-30) is complete; 🎮 Play as a game (controller, 🧭 learning path, instant retry, juice, Flight school, 🗺 world map, 🪙 hangar shop); learning games (💡 why cards, 🔧 Fix the drone, 🧩 Code the drone, 🪪 licences; 7 worlds, 81 ★); simpler screens + health (short why cards, key help only for the first 3 flights, no engineering places in Play's free play, `live/` split into mixins, browser checks in scripts/ui_check.sh). NOT approved: 🔮 guess first, 👁 fly the way the drone sees, music, ghost race, the Roadmap ideas in PRD §Roadmap. ROS 2 declined by the user (2026-11-28): don't install it. Real hardware / certification / commercial: parked in docs/discuss-later.md (NOT approved; simulation only). Other Roadmap items need explicit approval. Update this line at every phase change.

## Machine facts (from Phase 0)
Project at `~/DroneAILab`. Ubuntu 22.04 on WSL2 (mirrored networking). WSL has 9 GB RAM, **swap = 0**, 4 CPUs. Treat RAM as tight.
Shell starts in conda `base`: always call `.venv/bin/...` explicitly. Ports: backend **8001**, frontend **5174** (8000/5173 belong to ClipForge; don't touch it).
LLM: `gemma4:e4b-it-q4_K_M`, sent with `think: false`. Node v23.7.0 (NVM default).

## Non-negotiables (summary of PRD §1, §1a, §8)
- Work only inside `~/DroneAILab/`. Anything outside → stop and ask.
- Ollama: HTTP only. Read-only CLI (`ollama list|ps|show`). Never pull/run/create/rm/serve models.
- Python: project `.venv` only (uv, Python 3.12). Never conda base/system/other envs.
- Node: `npm install` inside `frontend/` only. No `-g`. Don't change the NVM default.
- No sudo/apt, no shell-profile or /etc edits, no Windows-side edits.
- Physics on CPU (NumPy). Never load the LLM on startup. `keep_alive: "2m"`, `num_ctx: 8192`.
- Bind to 127.0.0.1. Check ports before use. Never kill processes you didn't start.
- One phase at a time, and STOP for user approval at each phase end.

## Conventions
SI units, ENU world frame (z up), radians internally / degrees in UI, units in variable names,
plain-English docstrings on physics/control functions.

## Commands
- Setup (Python): `uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r backend/requirements.txt`
- Setup (frontend, Phase 1b): `cd frontend && npm install`
- Run app: `./run.sh` → http://localhost:5174 (Ctrl+C stops everything). `./run.sh --lite` = prebuilt frontend served by uvicorn on the same port, no Node at runtime (~70 MB RAM); rebuilds only when frontend files change.
- Tests: `.venv/bin/pytest -q`
- Frontend check: `cd frontend && npm run build` (tsc + vite build). Node needs NVM loaded in non-interactive shells: `. ~/.nvm/nvm.sh`
- Headless: `.venv/bin/python -m backend.cli hover --alt 2`
- Learning path: `.venv/bin/python -m backend.learn_path --write` regenerates docs/learn/README.md (a test checks it's current).
- Browser checks (Playwright, user-approved 2026-12-06): `scripts/ui_check.sh` = its own server on UI_CHECK_PORT (5179) with the saves in external/ui-check/saves (DRONELAB_SAVE_DIR); 3 screen sizes, page errors, map, licences, code / fix / race / why; screenshots in external/ui-check/shots. `scripts/ui_check.sh soak 15` = frame rate + memory over a long flight. Chromium in external/playwright-browsers; emoji borrow /mnt/c/Windows/Fonts/seguiemj.ttf (read-only link).
- SITL / QGC: `scripts/sitl_setup.sh`, `scripts/sitl.sh`, `scripts/qgc_setup.sh`, `scripts/qgc.sh`; real-flight tests are opt-in: `DRONELAB_SITL=1`.

## Rules learned the hard way
- **Per-subsystem notes (files, key numbers, what was tried and why): `docs/dev-notes.md`.** Read the bullet for the area before changing it, and keep it current.
- Sensors off (`SensorConfig.enabled=False`) = controller sees truth; keep it that way for the Phase 1 tests.
- Avoid drei `<Html>` (React 19 unmount warnings) and drei `Text`/`Environment` (fetch from CDN; the app must work offline).
- Repo is PUBLIC (github.com/RahulPant1/DroneAILab). Commits use the noreply email (repo-local git config); never put the personal email in commits or files. `private/` (gitignored) holds the LinkedIn draft. CI: `.github/workflows/ci.yml` (tests, frontend, ArduCopter build cached + real SITL flights incl. all faults).
- Never load the LLM, Whisper or the depth model in pytest (fake Ollama via httpx.MockTransport). Whisper reads the SHARED HF cache read-only and never downloads (user-approved 2026-11-28).
- A NEW lesson or Lab experiment must be added to a stage in `backend/learn_path.py`.
- Game saves are in data/ (gitignored), paths from `backend/games/saves.py` (DRONELAB_SAVE_DIR overrides). Tests monkeypatch each game's file; conftest sends the wallet to tmp. Never fly test laps against the real data/: use scripts/ui_check.sh.
- Background work in the server: threads or `spawn` workers, never fork (the server is threaded).
- Optional deps have their own files: backend/requirements-{sitl,voice,vision,dev}.txt. ffmpeg is the system one (not installed by us).
