# DroneLab progress

## Phase 0: Environment check (done 2026-11-19)

**Machine:** Ubuntu 22.04 on WSL2 3.0.5 (mirrored networking), 4 CPUs, 9 GB RAM cap, **swap 0**
(the user chose to keep this). RTX 4060 8 GB, with ~1.1 GB already used by ClipForge when it runs. 794 GB disk free.

**Tools reused:** uv 0.8.3 (Python 3.12.11 already downloaded), Node v23.7.0 via NVM 0.39.5, git 2.34.1
(global identity already set), Ollama 0.40.3 at `http://localhost:11434`.

**Decisions:**
| Topic | Choice |
|---|---|
| Project path | `~/DroneAILab` (not `~/projects/dronelab`) |
| Python env | `uv venv --python 3.12 .venv` (no conda env) |
| Ports | backend 8001, frontend 5174 (8000/5173 = ClipForge) |
| LLM | `gemma4:e4b-it-q4_K_M`, `think: false`; fallback `qwen3.5:4b` only if it doesn't fit (ask first) |
| Extra deps approved | `websockets`; frontend `react-dom` + Vite/TypeScript build tools |
| Download caches | shared `~/.cache/uv`, `~/.npm` (not removed on uninstall) |
| `.wslconfig` | unchanged (9 GB, swap 0) |

**Done:** updated the docs to match the machine; created `.env`; created `.venv` (Python 3.12.11)
with the pinned deps in `backend/requirements.txt`; `git init`.

**Verified:** all deps import; uvicorn has WebSocket support; Ollama answers over HTTP and the
model tag exists; `ollama ps` is empty (no model loaded).

**Footprint:** project 83 MB (all of it `.venv`).

## Phase 1a: Headless physics core (done 2026-11-19)

**Built:** `backend/sim/` (`config`, `frames`, `physics`, `control`, `runner`, `metrics`), `backend/cli.py`,
23 tests in `backend/tests/`, lesson `docs/learn/01-thrust-and-hover.md`, `README.md`.

**Acceptance:** all pass (`.venv/bin/pytest` → 23 passed in ~2.3 s).
| Requirement | Result |
|---|---|
| Hover at 2.0 m, ±0.05 m from 5 to 10 s | max error 0.014 m (overshoot 0.8 %, settled at 2.4 s) |
| T/W < 1 never leaves the ground + explains why | yes (rule-based summary) |
| Doubling the mass raises hover % | 0.6 → 1.2 kg: ratio 2.00 |
| Same seed gives identical telemetry | yes |
| Free fall vs ½·g·t² within 1 % | ≤ 0.1 % at 2 s, max abs error 2 cm (from t ≥ 0.25 s; see the test docstring) |
| 20 s headless run < 3 s | ~0.3 s (120 s run: 1.9 s) |

**Footprint:** peak RAM of a run ~39 MB; project 86 MB on disk.

**Design notes:**
- Motor % maps to thrust linearly (speed = max · √%), so hover % = 100 / (T/W).
- The mixer keeps attitude torques when a motor saturates by shifting the collective.
- The altitude PID uses an integral zone (0.3 m) to stop windup on take-off (the overshoot was 8 % without it).
- The controller sees true state for now (no sensors/estimator until Phase 2).

**Known limitations:** no position control yet (Phase 1b); simple ground contact (no tipping, drone is
levelled on touchdown); a 120 s run's JSON is ~1.1 MB. Floats should be rounded before saving runs in Phase 2.

## Phase 1b: Fly it in the browser (done 2026-11-19)

**Built:**
- Backend: position control (`control.py`), `pilot.py` (take-off/hover/land modes + keyboard sticks),
  `RealtimeSim` (wall-clock paced, pause, 30 Hz snapshots) in `runner.py`, `api.py` (FastAPI + `/ws/sim`).
- Frontend (React 19 + Vite 8 + TS 7 + r3f/drei, hand-written): header with Sim/AI status, Drone Studio
  (presets, 5 key params with plain-English help, live T/W, Advanced = more physics + all PID gains),
  a real-scale 3D drone, ENU axes, grid, trail, target marker, ground shadow, camera follow, on-demand rendering
  (~30 fps, none while the tab is hidden), telemetry (position/target/velocity, roll/pitch/yaw in °, motor bars),
  buttons, WASD/RF/QE keys, "fly to x/y/alt", and a lesson viewer.
- `run.sh`: reads `.env` safely, picks free ports, binds 127.0.0.1, and Ctrl+C stops everything it started.
- Lesson `docs/learn/02-roll-pitch-yaw.md`. 17 new tests (40 total).

**Acceptance:**
| Requirement | Result |
|---|---|
| First flight within 2 clicks | 1 click (Take off); the sim auto-connects on page load |
| UI smooth | renders only on new data (~30 fps); telemetry text at 10 Hz |
| Backend < 500 MB RAM | 64 MB |
| Total app < 1.5 GB | ~545 MB (Vite dev server ~480 MB of that) |
| Works with Ollama stopped | sim never calls Ollama; health shows "AI offline" (tested with an unreachable URL) |
| Ctrl+C leaves no processes | verified, both during start-up and after |

**Fixes found while testing:**
- Heavy preset crashed on a 90° turn: yaw now gets only leftover thrust, and tilt torque requests are capped
  to the motors' real authority.
- `run.sh` hung for up to 20 s if Ctrl+C came during start-up: the cleanup handler now exits.
- React 19 unmount warnings from drei `<Html>` labels: replaced with canvas sprites.

**Footprint:** project 347 MB on disk (node_modules 241 MB, .venv 83 MB).

**Not verified by me:** how the page looks and feels in a real browser (I had no browser to look at it).
I tested everything through the Vite proxy with a WebSocket client, plus the type-check and build.

**Known limitations:** the Vite dev server costs ~480 MB RAM; the trail keeps the last ~1500 points;
no live plots yet (Phase 2); a sim restarts when the page reloads or the backend restarts.

## Phase 2: Engineering Lab (done 2026-11-19)

**Built:**
- Sim: `environment.py` (steady wind + seeded gusts, drag uses airspeed, hidden payload), `sensors.py`
  (gyro/accel 250 Hz, altimeter + compass 50 Hz, GPS 10 Hz, optional gyro bias), `estimator.py`
  (complementary filters: Mahony-style tilt, alpha-beta position/altitude). With sensors off the controller sees the truth.
- `backend/experiments/`: 6 experiments, each with an objective, a 3-line concept, 2–4 validated sliders,
  a headless run, plots, a rule-based summary and one-click "try next" ideas.
- `backend/storage.py`: JSON runs + index, 100-run cap, delete-old, compare. Saves re-run on the server (genuine data).
- API: `/api/experiments`, `/api/experiments/{id}/run`, `/api/runs` (list/save/get/delete/delete-old/compare).
- Frontend: Lab tab, History tab (view, compare 2 runs with A solid / B dashed overlays + metric diff, delete),
  uPlot charts with units and a "how to read" line, CSV/JSON export.
- Lessons `docs/learn/03`–`08` (one per experiment). 24 new tests (64 total).

**Acceptance:**
| Requirement | Result |
|---|---|
| Too-high Kp visibly oscillates | Kp 25: 64 % overshoot, 6 target crossings |
| Kd = 0 overshoots more than the default | 104 % vs 0.6 % |
| Wind: measurable drift, controller recovers | 5 m/s: 0.39 m drift, back within 10 cm after 7.3 s (offset 0.5 cm) |
| Noise: visible truth vs estimate gap | yes (altitude, x, roll plots); the estimate removes ~75 % of altimeter noise |
| Save → reload → compare | verified via API, storage tests and end-to-end through run.sh |

**Design changes found while testing (documented in code):**
- Tilt-correction default 1.0 → 0.2: the accelerometer "lies" during accelerations, and at 1.0 the drone wandered 3 m.
- Altitude I-term: replaced the 0.3 m integral zone with a speed gate (|vz| < 0.5 m/s), so Ki can fix a hidden payload.
- PID I-limits are now "max output from the I-term" (independent of Ki).
- Roll/pitch motor split is reported at its peak (averaging hid it).

**Footprint:** backend 72 MB, Vite dev 533 MB, total ~605 MB RAM. Each run takes 0.3–0.7 s CPU and 47–268 KB.
Project 379 MB on disk.

**Not verified by me:** the look of the Lab/History pages and charts in a real browser.

**Known limitations:** the Vite dev server is the biggest RAM user; the estimator is a teaching-grade complementary
filter (not an EKF); live flight (Fly tab) used perfect sensors and no wind (both were added later as toggles).

## Phase 3: Local LLM assistant (done 2026-11-19)

**Built:**
- `backend/ai/ollama_client.py`: HTTP only; per request `keep_alive 2m`, `num_ctx 8192`, `temperature 0.3`,
  `think false`; readable offline/error messages.
- `backend/ai/prompts.py`: system prompts ([Measured]/[Hypothesis], never invent numbers, "I don't know"),
  a telemetry-free compact run summary (≤ 2 runs, trimmed to ≤ 2k tokens), and the experiment catalogue for suggestions.
- `backend/ai/schemas.py`: JSON schema for Ollama `format`, plus pydantic shape check and the same range checks
  as the UI, giving readable rejections.
- `backend/ai/assistant.py`: ask/suggest, a number check that flags numbers not found in the run data,
  LaTeX tidy-up, and a JSONL log (rotates at 5 MB).
- API: `POST /api/assistant/ask`, `POST /api/assistant/suggest`. The run context is rebuilt server-side
  from saved ids or (experiment, params, seed). One LLM request at a time.
- Frontend: Assistant side panel on every tab (shows exactly which runs the AI sees), claim badges,
  unverified-number warnings, a suggestion card with a diff and "Apply & run in Lab" (nothing runs without a click).
- 26 new tests against a fake Ollama (90 total).

**Acceptance (live, real model `gemma4:e4b-it-q4_K_M`):**
| Requirement | Result |
|---|---|
| Malformed / out-of-range AI configs rejected readably | 10 rejection cases tested (bad JSON, wrong shape, unknown experiment/setting, out of range, no-op, too many changes) |
| Answers quote real metrics | "[Measured] overshoot 64.27 % and oscillations 6" (exact run values); 0 unverified numbers in 3 live answers |
| Model unloads after ~2 min idle | unloaded 113 s after the last request (`ollama ps` empty; GPU back to 1.3 GB) |
| App fully usable with Ollama off | tested with an unreachable Ollama: assistant → "AI offline" (503), the Lab still runs |

**Live performance:** first answer 58 s (includes the model load), then 2–17 s. 100 % GPU at num_ctx 8192
(no CPU split, so no need for 4096 or the fallback model). RAM available stayed ≥ 4.7 GB while loaded.

**Known limitations:** the model sometimes suggests a different experiment than the one discussed (it's still
validated and safe); the first answer after idle waits for the model to load; no streaming (the answer appears all at once).

## Extra: `./run.sh --lite` (2026-11-19)
Builds the frontend only when its files changed, then one uvicorn process serves the page, API and WebSocket on
the frontend port (5174). RAM: ~70 MB vs ~280–530 MB in dev mode. Verified: first start builds (2.5 s), later starts
skip the build (0.6 s), a source change triggers a rebuild, live flight and Lab work, Ctrl+C leaves nothing running.

## Phase 4: Basic autonomy (done 2026-11-19)

**Built:**
- `backend/autonomy/`: `world.py` (box obstacles, drone footprint 0.3 m, clearance), `planner.py` (straight,
  A* on a 0.2 m grid with a 0.4 m safety margin + line-of-sight shortcutting, readable "no path" errors),
  `follower.py` (take-off → carrot along the route / potential field → land; collision, stuck and waypoint events),
  `mission.py` (4 scenarios, custom-mission validation, metrics).
- Mission metrics: completed, collisions, waypoints reached, mission time, planned vs flown length,
  cross-track RMS/max, closest approach to obstacles and to each waypoint, A* cells and planning time.
- Lab experiment 7 (scenario, planner, cruise speed, crosswind) with an SVG top-down map (planned vs flown,
  keep-out zones, crash/stuck markers); it works in History compare (A/B paths), export, and the AI assistant.
- API: `GET /api/missions/scenarios`, `POST /api/missions/run` (custom missions). CLI: `mission` with an ASCII map.
- Lesson `docs/learn/09-exp-missions.md`. 30 new tests (120 total).

**Results (each mission 0.2–0.6 s CPU):**
| Scenario | Straight | Potential field | A* |
|---|---|---|---|
| Around the block | collision | completes (0.1 m clearance) | completes (0.39 m) |
| Slalom | collision | stuck | completes |
| Box canyon (U trap) | collision | stuck (local minimum) | completes |
| Square patrol | completes | completes | completes |
Faster flight cuts corners: waypoint miss 0.18 m at 0.8 m/s vs 0.55 m at 3 m/s. A 6 m/s crosswind reduces the slalom clearance 0.38 → 0.25 m.

**Fixes found while testing:** stuck detection wasn't reset per waypoint; fast flights never "reached" a cut corner
(waypoints now count as passed, and the miss is measured); the head-on "around the block" layout trapped the
potential field (made the approach angled); a NaN metric in early-ending runs.

**Not verified by me:** the look of the map in a real browser.

**Limitations:** 2D planning at one cruise altitude (low boxes can be flown over, but there's no climbing over tall
ones); the obstacles are known in advance (no sensing).

## Extra: missions in the live 3D Fly view (done 2026-11-19)
- `backend/autonomy/live.py` `MissionSim`: the live sim plus an optional course. WebSocket commands
  `{"cmd": "course", "scenario": id|null}` and `{"cmd": "mission", "planner", "cruise_speed_m_s"}`.
  The same MissionFollower as the Lab flies it in real time; when it lands, crashes or gets stuck, control
  returns to the user (stuck = hover). Hover / Land / Fly-to take over mid-mission.
- Manual flight on a course: touching a box stops the motors; sideways motion stops at the wall so the drone
  drops beside it (a crude impact model, live view only; Lab metrics are unchanged).
- 3D: obstacles (translucent boxes), keep-out outlines on the ground, waypoint rings at cruise height
  (green done / yellow next), dashed planned route, camera framed on the course when it loads.
- Live outcomes match the Lab matrix for all 12 scenario/planner pairs (tests). A mission costs ~2.5 % of one core.
- Tests: 137 pass (+17 in `test_live_missions.py`). **Not verified by me:** the look in a real browser.

## Extra: wind in the live view (done 2026-11-19)
- WebSocket `{"cmd": "wind", "speed_m_s", "direction_deg", "gust_m_s"}` applies at once, mid-flight
  (`LightweightSim.set_env`); the wind is kept through Reset and new missions. State frames carry `wind_m_s`.
- UI: 🌬 Wind sliders (0–12 m/s, direction in 15° steps, gusts 0–4 m/s, Calm button), a wind arrow above the
  drone (live, including gusts), and a wind line in Telemetry. Settings are re-sent if the connection drops.
- Live check: slalom with A*, crosswind north: min gap 0.38 m (calm), 0.25 m (6 m/s, same as the Lab), 0.09 m (10 m/s).
- Tests: 140 pass (+3). **Not verified by me:** the look in a real browser.

## Extra: sensor noise toggle in the live view (done 2026-11-19)
- WebSocket `{"cmd": "sensors", "enabled", "noise_scale"}` switches noisy sensors + estimator on/off mid-flight
  (`LightweightSim.set_sensors`; a new estimator starts at the true state). Kept through Reset. Off by default,
  so the live view is unchanged unless you tick it. State frames carry `est_pos_m` / `est_quat`.
- The controller flies on the estimate; collision checks use the truth (the mission follower and the buttons were
  moved to the estimate afterwards, see below).
- UI: 📡 Sensor noise checkbox + level (0.5–3×), pink ghost outline at the estimated position/tilt, "estimate off by" line.
- Hover at 2 m, 15 s: wander std 0.15 m (1×) / 0.4 m (3×); estimate error mean 0.16 m / 0.47 m (max 1.1 m at 3×).
  A* still completes the slalom at 3×.
- Tests: 143 pass (+3). **Not verified by me:** the look in a real browser.

## Extra: the mission autopilot navigates on the estimate (done 2026-11-19)
- `MissionFollower.setpoint_for(estimate, t, truth)`: steering, waypoint and stuck decisions use the estimate;
  obstacle contact and ground contact use the truth (the estimator doesn't track ground contact, so using it
  would cut the motors at altitude). With sensors off the two are identical, so Lab results are unchanged.
- "Passed waypoint" now needs the distance to grow by 0.3 m (was 0.05 m): with noise, estimate jitter alone
  was triggering it (patrol at 1x: "missed by 1.27 m" for a waypoint it actually reached).
- Live messages with noise on: "Reached waypoint 1, by its estimate. Really 0.65 m away."
- A* over 5 seeds: patrol lands 5/5 at 0/1/3x; slalom lands 5/5 at 1x (gap 0.23–0.48 m) but **crashes 3/5 at 3x**:
  the estimate error then exceeds the 0.4 m safety margin.
- Tests: 145 pass (+2).

## Extra: the buttons act on the estimate too (done 2026-11-19)
- Take off / Hover here / Land / Fly to / keyboard nudges now use the estimate (`Pilot.update(estimate, dt, truth)`;
  `RealtimeSim.command` passes `sim.estimate`). Only ground contact (landing → motors off) uses the truth.
  With sensors off nothing changes. Now the whole autopilot (controller, buttons, missions) flies on the estimate;
  only physics facts (obstacle contact, ground contact) come from the truth.
- Measured (3 seeds): Fly-to true miss 0.01 m (perfect) / 0.12–0.45 m (1x) / 0.41–0.95 m (3x). Every landing ends
  on the ground with motors off; landing takes 5–6 s instead of 4.5 s (altitude estimate is a bit off).
  The estimate drifts on the ground before take-off (up to ~0.7 m at 3x), so take-off aims at the drifted spot.
- Tests: 146 pass (+1).

## Extra: GPS settle before arming (done 2026-11-19)
- Live view only (`LightweightSim.ground_align`; Lab runs unchanged). With sensor noise on, while the drone is
  disarmed on the ground the estimator knows it is still: position = average of all GPS fixes (and altimeter
  readings) so far, velocity = 0. Take off is refused until 5 s of fixes (50) are averaged; Fly mission waits in a
  "gps" phase. No wait with perfect sensors, when noise is switched on in the air, or after a landing.
- Estimate error at take-off: before, up to ~0.7 m at 3x (drifted filter); now 0.15 m at 3x, 0.05 m at 1x
  (single fix 1.6 m / 0.54 m; error shrinks about 1/sqrt(fixes)). In-flight error is unchanged, so Fly-to
  misses are still 0.15–0.25 m (1x) / 0.45–0.8 m (3x): settling fixes the start, not the flight.
- UI: Take off button shows "🛰 GPS settling 3.2 s"; Telemetry and mission status show it too.
- Tests: 149 pass (+3; three older noisy tests now wait for the settle).

## Extra: GPS noise toggle in the live view (done 2026-11-19)
- `SensorConfig.gps_noise_scale` (default 1.0, so the Lab is unchanged); WS `sensors` takes `gps_noise: true|false`.
  UI: "🛰 GPS noise" checkbox next to the sensor noise level (only GPS goes perfect; other sensors stay noisy).
- Hover at 2 m, 3 seeds: horizontal wander 0.18 → 0.03 m (1x) and 0.50 → 0.10 m (3x) when GPS noise is off;
  estimate error 0.16 → 0.01 m / 0.48 → 0.04 m. Vertical wander unchanged (altimeter). Slalom at 3x: 3/5 crashes
  with GPS noise, 0/5 without. GPS noise is most of the sideways drift.
- Tests: 151 pass (+2).

## Extra: GPS outage toggle + GPS-loss failsafe (done 2026-11-19)
- WS `{"cmd": "gps", "outage": bool, "failsafe": bool}` (live view, matters only with sensor noise on). Outage =
  no fixes (`Sensors.gps_ok`); position comes from dead reckoning on the motion sensors. Kept across resets.
- Failsafe (default on): GPS lost ≥ 1 s while airborne -> hold level + altitude (attitude mode, no position hold),
  like PX4's altitude-mode fallback. A running mission is aborted. When GPS returns, position hold resumes.
  On the ground with no GPS, take-off is refused ("No GPS fix").
- Measured, hover at 2 m, 1x noise, 30 s outage (3 seeds): no failsafe 2.8–29 m true drift (grows with t²);
  failsafe 2.5–4.3 m. At 3x: 35–100 m vs 6.6–18 m. The failsafe still drifts because "level" is level by the
  estimate (small tilt errors). After GPS returns the drone flies back within ~10 s.
- UI: 📵 GPS outage + failsafe checkboxes, Take off shows "📵 No GPS fix", Telemetry "GPS LOST n s" /
  "FAILSAFE", mode shows "failsafe". State frames carry `gps_outage`, `gps_lost_s`, `failsafe`.
- Tests: 155 pass (+4).

## Extra: W/A/S/D tilt the drone in failsafe (done 2026-11-19)
- In the GPS-loss failsafe (attitude mode), W/S = pitch ±8°, A/D = roll ∓8° (`Pilot.tilt_from_sticks`); let go
  and it levels out but keeps coasting, so you counter-steer to stop. R/F and Q/E work as before.
- The x/y target is frozen in failsafe (the 2 m stick leash used to drag it along with the drifting estimate), so
  when GPS returns the drone flies back to it (checked: 27 m away -> 0.37 m after 15 s).
- Tilt lowered 12° -> 8°, plus extra failsafe-only air drag (`FAILSAFE_EXTRA_DRAG_N_S_M = 0.4`, the drone's own is
  0.10; `QuadcopterPhysics.extra_drag_n_s_m`, 0 outside failsafe). A 1.5 s W press + 2 s coast: 7.9 m (12°) ->
  5.3 m (8°) -> 3.3 m (8° + drag); holding W: top speed 7.2 -> 2.7 m/s; it stops by itself within ~6 s.
- Drag slider (0–1 N·s/m, default 0.4) next to the failsafe box; WS `gps` takes `drag_n_s_m`; kept across resets.
  0 = real physics (still coasting > 1 m/s 6 s after letting go).
- Tilt slider (2–20°, default 8°) beside it; WS `gps` takes `tilt_deg`; `Pilot.tilt_from_sticks(max_tilt_rad)`;
  kept across resets.
- Directions checked at headings 0° and 90° (W = nose direction, A = its left). The keys hint under the 3D view
  switches to the tilt meaning in failsafe.
- Tests: 158 pass (+3).

## Next: Roadmap items (PX4/Gazebo, ROS 2, vision, …) only with explicit approval.

## Extra: learner review fixes (done 2026-11-19)
Reviewed the app as a beginner would (a full Fly-view session over the WebSocket, plus the screens and lessons). All flows worked; fixed:
- Failsafe key hint was wrong at drag 0 (always said "slowed by drag"); it now reads the server's `failsafe_drag_n_s_m` /
  `failsafe_tilt_deg` (new snapshot fields) and shows the tilt.
- Telemetry shows "Target (frozen)" in failsafe (the controller isn't flying to it; it returns there when GPS is back).
- Sensor bar split in two rows; failsafe + drag + tilt boxed together; a visible line says why controls are greyed out.
- 📖 Learn links in the Fly view for wind (07), sensors/GPS/failsafe (08) and missions (09).
- Lesson 08 "Try it live" rewritten as numbered steps with "what you should see"; 3 new self-check questions; 1x -> 1×.
- Every lesson has an `## Answers` section; the lesson renderer folds it behind "Show answers".
- Lesson renderer fixes: `###` headings and *italic* used to show raw; escaped `A\*` now works.
- Convention notes: wind "toward, maths angle" vs weather-report "from, compass bearing" (lesson 07); yaw vs compass
  heading and NED (lesson 02).

## Extra: rings race game (done 2026-11-19)
- `backend/games/race.py`: tracks (first_flight, up_and_down, zig_zag, square_loop), upright rings (radius 0.9 m),
  pass = the TRUE centre crosses the ring plane in the arrow direction within the radius, in order. Clock starts at
  take-off (armed), stops at the last ring. Best times in `data/race_best.json` (gitignored); tests use a temp file.
- Live: `MissionSim.load_race` (WS `race` cmd, reply carries `race` info); a race and a course replace each other;
  Reset restarts the race. Snapshot `race` status. `GET /api/race/tracks`.
- UI: 🏁 Race bar (track list with best times, Race again, tip), hoops in 3D (yellow glowing = next, green = done,
  arrow cone, number, pole), start pad, big timer top-right. Lesson 10 "Racing tips" (kid-friendly, with answers).
- Every track is finished by a simple "aim at each ring" autopilot in the tests: 5.2 / 7.1 / 8.1 / 8.8 s.
- Tests: +8 (170).

## Extra: multi-drone formation flight (done 2026-11-20)
- `backend/autonomy/formation.py`: up to 4 wingmen, each its own LightweightSim + Pilot (perfect sensors, own gusts).
  Slots (V / line / column, spacing 1.5–4 m) in the leader's frame, around the position the leader BROADCASTS (its
  estimate). Shape heading = leader's nose; on a mission (autopilot doesn't turn the nose) = direction of travel,
  turning <= 60°/s. Wingmen copy the leader's phase (take off / fly / land).
- Avoidance (one switch): look 1 s ahead when closing > 0.3 m/s (or < 1.2 m now), push away + sidestep + vertical
  dodge 2 m (vs the leader: odd/even split; between wingmen: lower number climbs). Obstacles: if the way to its slot
  is blocked, a wingman breaks formation and follows the leader's trail (queue in current order, 1 m carrot), plus
  a push away from nearby boxes. Collisions (< 0.6 m centre to centre, truth) stop both drones (incl. yours).
- Measured: 24 drone-drone stress cases (backing into a column, shape switches, calm / 6 m/s wind, spacing 1.5–4):
  6 crashes off, 0 on. 24 A* missions (4 courses x 3 shapes x 2/4 wingmen): crashes in 14 off, 1 on (line of 5 in
  box canyon). GPS outage: wingmen follow the leader's drifting estimate (10 m off after 30 s with failsafe).
  CPU: ~170 ms per simulated second with 4 wingmen (~17 % of one core).
- Things that didn't work (kept here so we don't retry them): a trail-following column (wingmen fly through the
  leader when it reverses); 1 m minimum spacing (steady formations sat inside the avoidance zone and kept dodging);
  odd/even vertical dodging between wingmen (same-side wingmen dodged into each other).
- UI: 🛩 Wingmen bar (count, shape, spacing, 🛡 avoid crashes), coloured numbered wingmen in 3D (grey = crashed),
  Telemetry "closest gap". Lesson 11. WS `formation` cmd; snapshot `formation`.
- Tests: +7 (177).


## Phase 5 steps 1–2: ArduPilot SITL (done 2026-11-22, user-approved; steps 3–4 need a separate OK)
- PRD updated: Phase 5 section (footprint exception for `external/`), §7 allows MAVLink only to a SIMULATED
  autopilot on 127.0.0.1. Roadmap line no longer lists multi-drone (done).
- `scripts/sitl_setup.sh` (re-runnable, no sudo/apt; does NOT run ArduPilot's install-prereqs): shallow clone of
  Copter-4.7.3 into `external/ardupilot`, only the SITL submodules (waf, mavlink, lwip, littlefs, DroneCAN x4),
  applies `scripts/patches/ardupilot-sitl-loopback.patch`, `waf configure --board sitl && waf copter -j3`.
  Measured: build ~3 min total on 4 cores, peak ~280 MB RAM for the waf process; `external/` = 965 MB.
- Loopback patch: upstream SITL listens on 0.0.0.0 (TCP 5760/5762/5763 in UARTDriver, UDP 5501 RC input in
  AP_RCProtocol_UDP). Patched both to 127.0.0.1; verified with `ss` mid-flight.
- Python extras (`backend/requirements-sitl.txt`): empy 3.3.4, pexpect, pymavlink, dronecan, lxml, pyserial,
  fastcrc; MAVProxy 1.8.75 with `--no-deps` (its full deps pull opencv, matplotlib, vtk: not needed for the text
  ground station; harmless "No module named 'PIL'" warning).
- `backend/sitl/launch.py`: start/stop arducopter (own process group, free instance, ready = "Waiting for
  connection" in its log; we don't poke the port because SITL takes the first connection as its ground station).
- `backend/sitl/fly.py` (pymavlink): pre-arm wait, GUIDED arm + takeoff 10 m, fly-to 20 m N (ENU -> NED), upload a
  4-WP square mission (MISSION_COUNT / MISSION_REQUEST_INT / MISSION_ITEM_INT), AUTO, RTL, report.
  Measured (speedup 5): armed at ~46 s, fly-to error 0.03 m, corners 0.03 / 1.81 / 1.80 / 0.23 m (WP_RADIUS_M = 2 m,
  it turns early), landed 0.02 m from home. RTL skips its 15 m climb when already near home (RTL cone).
- `scripts/sitl.sh` -> `backend/sitl/ground_station.py`: SITL + MAVProxy in the terminal; verified guided / arm /
  takeoff / fly-to / RTL by piping commands. Ctrl+C quits (MAVProxy's `exit` needs `requireexit`).
- Bugs found and fixed: (1) waiting with recv_match(type=X) dropped position messages, so corner errors were
  measured from a stale position (20 / 28 m); now one reader records acks and "reached" events. (2) MAVProxy forks a
  helper; stopping only the parent left it running: `stop_tree` stops MAVProxy's whole process tree.
- Tests: +3 unit (ENU->NED, lat/lon offsets, square mission) + 1 opt-in real flight (`DRONELAB_SITL=1`, ~1 min).
  180 passed, 1 skipped. Lesson 12 (terminal-based; not linked from the UI yet).

## Phase 5 step 4: ArduPilot in DroneLab's Fly view (done 2026-11-22)
- `fly.Flight` rewritten around a background MAVLink reader thread (state under a lock; acks, "reached" and
  mission-protocol messages recorded by the reader; `cancel` event so a new panel command replaces the old one).
- `backend/sitl/bridge.py` (`BRIDGE`, one per server): start/stop SITL (server's process group, so run.sh's stop
  kills it; plus atexit), actions in a worker thread: take-off, fly-to (relative to ArduPilot's pad), hover
  (GUIDED hold: LOITER would need RC throttle), square mission (AUTO), RTL, land, compare. Status in every WS frame
  (`sitl`): mode, armed, GPS, EKF, ENU pos on its pad (4 m south of DroneLab's), quat (NED->ENU: roll same, pitch
  negated, yaw = 90° - heading), motors from SERVO_OUTPUT_RAW, recent STATUSTEXT.
- Compare: same "fly 10 m north" from a 5 m hover. ArduPilot rise 2.2 s / overshoot 0.19 m / settle 4.0 s / top
  4.5 m/s; DroneLab 2.8 s / 0.10 m / 4.2 s / 3.0 m/s.
- UI: 🛰 ArduPilot panel (SitlPanel.tsx, own uPlot chart), orange drone + pad + trail in Scene.
- Bugs found: take-off right after arming is sometimes refused (retry up to 5x); repeated timestamps made the speed
  NaN (dedupe); demo test flaky at 5x speed (position samples ~10/real s => corner error up to 2 m + 0.5 s of
  flight): run at 3x, limit 3.5 m.
- Verified: whole panel flow over the real WebSocket; `./run.sh --lite` serves the panel; stopping run.sh (Ctrl+C)
  stops SITL; stopping uvicorn alone stops it (atexit). NOT verified in a browser.
- Tests: +6 offline, +1 opt-in real (186 passed, 2 skipped; with DRONELAB_SITL=1 all 11 SITL tests pass, twice).

## Phase 5 step 3: QGroundControl (done 2026-11-22)
- 5.1.5 AppImage (sha256 verified) needs glibc 2.38 / GLIBCXX_3.4.32: Ubuntu 22.04 has 2.35. Deleted.
- 4.4.5 AppImage (glibc 2.35 OK; GitHub publishes no checksum for that old release) unpacked in `external/qgc/`;
  we run the binary directly (its AppRun/start script copies an icon into ~/.icons). It needed libgstgl-1.0,
  libgstvideo-1.0 and libpulse-mainloop-glib: the user ran `sudo apt install libgstreamer-gl1.0-0
  libgstreamer-plugins-base1.0-0 libpulse-mainloop-glib0` (we never run apt).
- `backend/sitl/qgc.py` / `scripts/qgc.sh`: HOME (+XDG dirs) = external/qgc-home, so nothing lands in ~/.config or
  ~/Documents (checked). Before each start: [LinkManager] autoConnectUDP/ZeroConf/Pixhawk/SiKRadio/LibrePilot/RTKGPS
  = false (first guess `[AutoConnectSettings]` was ignored: QGC still listened on 0.0.0.0:14550 and :5353), one TCP
  link to 127.0.0.1 (auto-connect at start), no log auto-upload. Verified: no listening sockets; link ESTAB.
- Join mode: if 127.0.0.1:5762 is listening (the 🛰 panel's SITL), QGC uses it (139 KB of MAVLink received in 35 s
  while DroneLab's bridge held 5760); otherwise it starts its own SITL on 5760. QGC uses ~290 MB RAM.
- Outbound internet: map tiles over HTTP (~40 connections to a CDN) + one HTTPS connection. Documented in lesson
  12; map is blank offline. Not verified visually (the window opens on the Windows desktop).
- Test: +1 (settings writer). `scripts/qgc_setup.sh` re-downloads/unpacks and prints the apt line if libs are missing.

## Showcase + fault-injection lab (2026-11-22, user-approved)
- Privacy before going public: full history scanned (no secrets); the personal email was in all 28 commits, so the
  user chose to rewrite it to the GitHub noreply address (filter-branch, bundle backup first, one force-push with
  lease). Repo-local git config uses the noreply address from now on.
- CI (GitHub Actions): pytest, frontend build, and a job that builds ArduCopter (cached on the setup script + patch
  hash) and runs the real SITL flights + all fault scenarios.
- README rewritten as a front page (architecture SVG, measured results, skills map, honest limits, licence note:
  ArduPilot GPLv3 isn't in the repo; the 2-line patch stays GPLv3). LinkedIn draft in private/ (gitignored).
- Fault lab (`backend/sitl/faults.py`, lesson 13, docs/results/): 11 scenarios on real ArduCopter 4.7.3, default
  params, hold 20 m N of home at 10 m in GUIDED, inject via SIM_*, sample EKF belief + SIMSTATE truth at 5 Hz,
  judge. Safety 8/8 PASS, limitations 3/3 CONFIRMED.
- Things that surprised us (expectations corrected after measuring, all kept honest in the report):
  - 20 m sustained GPS glitch: EKF BELIEVED it (drone truly moved 20.5 m). EK3_GLITCH_RAD (25 m) only rejects
    big/brief jumps; a 100 m jump for 3 s was rejected (0.1 m). Split into "glitch" (safety) and "spoofing"
    (limitation).
  - Geofence: GUIDED silently refuses a destination outside the fence; with defaults AVOID_ENABLE brakes at the
    edge (stopped at 40.6 m for 40 m, RTL only 88 s later). Breach test pushes with velocity commands and turns
    avoidance off; the judge verifies the "fly to" was refused (no movement in the first 2 s).
  - Weak motor at 60 % sinks (hover needs ~59 % throttle): use 80 % (holds within ~1 m).
  - Hexa with a dead motor (default '+' hexa): stays up ~10–20 s, loses heading control, crash check disarms
    (AngErr > 30°). Same at speedup 1, so not a speedup artifact. Documented as a limitation.
  - Quad dead motor: no "Crash" message (it lands upright and bounces): judge on "SIM Hit ground at X m/s".
- Panel: 🧪 Fault injection row (fresh SITL per run, other actions blocked while it runs), report card, and a white
  wire ball at the SITL truth position when it differs from the EKF belief (> 0.5 m).
- Tests: test_faults.py: 6 offline + 11 real (opt-in).

## 🩺 Flight-log doctor (2026-11-22, user-approved "#3")
- `backend/logdoctor/analyze.py`: reads ArduPilot DataFlash logs with pymavlink (0.3 s / ~70 MB RAM for a 4.4 MB
  SITL log, filtering 16 message types), checks vibration, EKF test ratios, GPS, attitude/altitude/position
  tracking (only while armed and > 1 m up), motor balance/saturation, battery, failsafes/errors (decoded from
  ArduPilot 4.7's AP_Logger tables), and belief-vs-truth (SIM vs POS, simulator only). Timeline of modes, events,
  errors and messages (start-up chatter filtered), charts thinned to <= 400 points.
- `explain.py`: local Gemma debrief ("What happened / Most likely cause / What to check next", [Measured] /
  [Hypothesis]) on the compact summary only (~2.7 k chars); numbers checked with the assistant's
  `unverified_numbers`; logged. Measured: ~43 s per debrief, 0 unverified numbers on the GPS-loss and spoofing logs.
  Sent the summary with ensure_ascii=False (the model copied "\u00d7" literally before).
- `store.py`: SITL logs + uploads (`data/logs/`, .BIN only, DataFlash magic bytes checked, <= 100 MB), ids only
  map to files in those two folders (path tricks -> 404); analysis cached per file size+mtime.
- API: GET /api/logs, POST /api/logs/upload (raw body + X-Filename: no python-multipart needed),
  GET /api/logs/{id}/analysis, POST /api/logs/{id}/explain. UI: 🩺 Logs tab; fault cards link to their log
  (SITL's LASTLOG.TXT). SITL logs pruned to the newest 40 (they were 278 MB).
- Comparison recorder: one showcase run had a 2.6 s hole in the telemetry (rise time came out as an impossible
  0.8 s). Not reproducible in 2 instrumented runs (likely a WSL scheduling stall). Now the recorder measures its
  largest gap, retries up to 3x if > 0.3 s, warns in the panel, and the showcase refuses to write a chart from it.
- Geofence real test was flaky: peak distance 44.9–45.0 m vs a 45 m limit. Limit now fence + 10 m (braking at
  4 m/s), with the reason in the code.
- Tests: test_logdoctor.py: 5 offline (synthetic logs, store safety, fake-Ollama debrief) + 1 real (GPS-loss log).

## 📡 Lidar sense-and-avoid, 🔋 battery, 🛠 Drone Builder (2026-11-22, user-approved)
- Lidar (`backend/autonomy/lidar.py`): 72 beams / 8 m / 10 Hz, slab ray casting vs boxes (vectorised), 2 cm noise,
  hits mapped at the ESTIMATED pose into a 0.2 m occupancy grid, inflated by drone radius + margin (0.7 m);
  optimistic A* (unseen = free), straightened by line of sight; SenseFollower replans when the next 4 m is blocked,
  brakes when a beam within ±35° of travel is closer than radius + 0.45 m, gives up (stuck) after 3 s without a path.
  New course "hidden_walls" (second wall out of range and occluded). Results: straight crashes, potential stuck,
  A* 23.9 m / 16.6 s, lidar 25.7 m / 21.8 s with 5 replans and 311 cells. Lidar completes all 5 courses, no
  collisions (~0.5 s CPU per mission). Live: planner + 📡 toggle; map sent only when its version changes (avg frame
  2.3 KB, max 9 KB). Lab map plot draws hits (red) and dropped plans (faint).
- Battery (`backend/sim/battery.py`): LiPo OCV table, exact sag solution, current from shaft power / 0.75 + 4 W
  avionics, motor top speed x V/(3.85 V x cells). Off by default (all old tests unchanged). Measured: 1 kg / 3S
  3000 mAh hover 152 W, 12.4 A, ~12 min to low. Failsafe tuning: at 3.5 V/cell (under load ~12 % left) the trip
  home at 10x drain landed with 0.5 %; 3.6 V/cell -> landed home with 11 %. At 60x/30x drain the failsafe can't
  get home (also the 3 s wait had to be scaled by the drain speed): demo drain capped at 10x.
- Builder (`backend/sim/builder.py`): catalogue of 4 frames, 5 motors, 4 props, 2S–6S packs; momentum-theory hover
  power with figure of merit by prop size (0.45 for 3" .. 0.62 for 15"; a single 0.6 made 5" racers hover 14.5 min,
  unrealistic); the sim's kQ/kT is set so hover burns exactly that power (verified: sim power = estimate for 5
  builds). Flight-time estimate matches a simulated hover to the low point within 20 %. Every build flies a 5 m
  step with ~0.1 m overshoot with the default gains (181 g micro to 3.6 kg heavy-lift).
- UI: 🛠 Build your own (Studio), 🔋 Battery bar + Telemetry battery panel, 📡 lidar rays + red map in 3D.
- Tests: +9 battery/builder, +5 lidar, 2 updated for min mass 0.1 kg, phase-4 matrix gains hidden_walls + lidar.
  226 passed.

## 🌾 Farm surveys, 🎯 precision landing, 🧭 AI mission planner (2026-11-22/23, user-approved: "Take 1 2 and 3")
- Farm site (`site.py`): 3 convex fields, 3 buildings (9/16/8 m), 2 no-fly zones, pads home + pad B, 3 places, 90 m
  geofence, 60 m ceiling. Task plans (`plan.py`) compile to waypoints + an A* route (0.5 m grid; the default 0.2 m grid
  is too small for a 130 m farm) and 6-8 checks. Estimates vs simulated flights: time within ~3-12 %, battery within
  ~1-7 % (hover power measured with a 3 s simulated hover). Fixes on the way: line spacing first spread lines evenly
  (10 % overlap really flew at 50 %: no lesson) -> now exact spacing; follower lands at 1.5 m/s above 5 m (was 0.6:
  25 s from 15 m).
- Survey numbers (north field, 20 m): 4 lines, 36 photos, 0.7 cm/pixel, 142 s, 100 % covered. Gaps only appear with
  0 % side overlap in a gusty 6 m/s crosswind + GPS drift (94.8 / 97.6 / 98.8 %); 10 % overlap was already enough.
- Same survey on ArduCopter 4.7.3 SITL in AUTO: 100 % covered, 34 photos vs 36, 146 s vs 143 s, landed 0.04 m from
  its pad. Gotcha: 4.7 renamed WPNAV_SPEED (cm/s) to WP_SPD (m/s); set_param timed out until fixed.
- Precision landing: first version only improved 1.6 m -> 0.86 m. Logging showed the camera target was right to
  ~0.1 m; the drone wandered because the GPS drift model (first-order Gauss-Markov) jumped ~0.3 m every second. Real
  GPS error wanders smoothly: added a 10 s smoothing stage. Now, 8 seeds, 1.5 m drift: GPS 1.61 m mean (3.57 worst)
  vs camera 0.31 m (0.67); gusty 6 m/s: 1.53 vs 0.56 m (1.12 worst). Detection: lone-pixel noise filter (zero false
  detections on 100 grass frames), edge-touching markers ignored, blind final descent below 2 m (at 1.4 m: no gain).
- AI planner with the real gemma4 e4b (Ollama, HTTP): first try ignored "from 12 m"/"at 25 m" (kept 20 m) and added
  a goto to each field before its survey. Prompt now says altitude covers surveys; the compiler also drops a goto to
  the field right before its survey. After that, 4/4 example requests planned as asked; "school" -> not_on_map (fail),
  horse paddock -> left_out (warn), 150 m -> altitude fail, three fields at 8 m -> battery fail (79 %). ~2 s per plan
  once loaded (first load ~50 s).
- Live: ⏩ time speed-up (1/2/4/8x; 8x survey = ~3 % of a CPU core), photo footprints (sent only when a new photo is
  taken), down-camera picture-in-picture at 5 Hz (12 KB base64 per picture), no-fly warnings when flown by hand.
- Tests: +12 survey/plan, +5 precision landing, +6 mission planner (fake Ollama), +1 wind conversion, +1 opt-in real
  ArduPilot survey; phase-2 test updated for experiments 8-9. UI not verified in a browser.

## 🌱 Crop-health maps (2026-11-23, user-approved: "go ahead with #3 and #1")
- `cropmap.py`: NDVI ground truth per field (crop texture + planted patches: north = dry corner + pest damage, east =
  waterlogged dip, orchard = diseased trees); photos sampled on a 0.25 m grid from the TRUE camera position and pasted
  at their geotag (the estimate); smoothing, NDVI < 0.6, 2 m headland, patches >= 2 m².
- What didn't work: (1) image matching between photos (±3 m search) made placement WORSE (1.4 -> 3.2 m): with slow
  GPS drift neighbouring photos already agree, the error is a map-wide shift. (2) Ground control points (two dark
  panels per field, one global shift): unreliable, panels often blurred out by photo-to-photo jitter, and one shift
  can't fix a drift that changes over a 2-3 minute flight. Removed both; the lesson explains RTK / GCPs instead.
  (3) The "true area" counted soil outside the field; fixed. (4) GCP panels showed up as false patches (moot now).
- Results (4 seeds each, 20 m): every planted patch found in all 24 runs (3 fields x calm/real/windy), 1 false
  alarm. Position error = the GPS error: 0.1-0.4 m perfect GPS, 0.4-2.4 m with 1.5 m drift.
- Real gemma4 farmer's report: ~10 s first call, ~1-2 s after; 0 unverified numbers in 2 reports; causes labelled
  as hypotheses.
- Live: map built in a background thread after a survey plan lands (~0.1-1 s), sent once; 🗺 Field map modal with
  NDVI colours, findings, "show the truth" toggle, 🤖 report. Lab experiment 10.

## ✈ Agile flight: trajectories, a geometric controller, offboard ArduPilot (2026-11-23, user-approved: "go ahead with #1 and #5")
- Open-source check first (licenses verified from the repos/PyPI): minsnap-trajectories (MIT, numpy+scipy) added as a
  test-only dependency (`backend/requirements-dev.txt`) to cross-check our solver: same waypoints + times -> same curve
  to 1e-10 m. RotorPy (MIT; minsnap + SE(3) controller) and mav_trajectory_generation (Apache-2.0) / uav_trajectories
  (MIT) are reading references only (heavy deps / C++ + ROS). mrasl_mav_traj is GPL-3.0: not usable in this Apache
  repo. ArduPilot (GPL-3.0) is read in `external/`, never copied; its Lua `set_target_posvel_circle.lua` is pointed to
  in lesson 22 but NOT run (it would sit in SITL's shared scripts folder and hijack GUIDED flights above 5 m).
- `trajectory.py`: min-snap KKT solve (7th order, snap continuous), x/y/z solved together so "pass through the ring
  along its arrow" is two linear constraints; time = trapezoid guess -> share optimised (fixed total, -2 % lap) ->
  exact time scaling to speed/accel/tilt/thrust limits. `sample_one` fast path (a figure-eight run: ~5 s).
- Controller: Setpoint feedforward fields (None = old behaviour, bit-for-bit); cascade adds vel/acc/drag feedforward
  (agile tilt cap 50°); `GeometricController` (Lee/Mellinger): 3D accel -> exact thrust direction, projected thrust,
  jerk -> body-rate feedforward, same stiffness as the cascade.
- Results (figure eight, calm): lap is set by the plan (30°: 14.7 s for both, waypoints 23.5 s); path error PID-ff
  0.20 m vs geometric 0.03 m (45°: 0.38 vs 0.04 m, lap 11.6 s). Gusty 5 m/s: 0.31 vs 0.20 m (wind isn't in the plan).
- Found: with real sensors the trajectory flights missed 2/8 rings (0.61 m off). Cause = the estimator's accelerometer
  tilt correction ("|f| about g = down") is fooled in long banked turns (attitude error 2.3°, max 4.5°). Tilt
  correction off: 0.1° and 8/8 (0.14 m). Tried a GPS-position-aided tilt correction: worse (GPS noise leaks into
  tilt); not kept. Real fix = fuse GPS velocity (EKF). Exp 11 shows both conditions.
- Scoring bug fixed: rings judged one by one counted the figure eight's last (low, middle) ring on the way out from
  the start; a ring now counts only once the plan is heading for it.
- Live: ✈ Autopilot on any race track (orange planned path). My first live test SAVED the autopilot's lap as a human
  best time in data/race_best.json; removed that entry (the figure_eight track was new, so it was mine) and autopilot
  laps are never saved now.
- ArduPilot offboard (`backend/sitl/offboard.py`): GUIDED SET_POSITION_TARGET_LOCAL_NED with pos+vel+acc at 25 Hz
  (4.7 source checked: acceleration IS used; old docs say it isn't). First 30° runs diverged by metres: ArduPilot's
  input shaper has PSC_NE_JERK = 5 m/s³ and the plan peaks at 8.4. 20° (4.2 m/s³) was fine with defaults.
  `ap_limits` now sets PSC_NE_JERK/PSC_D_JERK = 1.5 x plan peak, ATC_ANGLE_MAX = tilt + 10, WP_ACC = plan accel.
  Figure eight, 30°: ArduPilot pos+vel+acc 8/8, 14.9 s, 0.14 m off the path; positions only 16.0 s, 0.31 m (4 m behind
  schedule); its own AUTO planner 27.6 s, 0.07 m. DroneLab geometric 14.7 s, 0.03 m. docs/results/agile-compare.md.
  Square loop 30° with these limits: 4/4, 6.34 s (DroneLab 6.31 s), 0.10 m mean / 0.26 m worst (defaults: 1/4, 2.3 / 5.2 m).
- Tests: test_agile.py (maths, cross-check, controllers, exp 11, live autopilot) + test_sitl.py (limits/mask unit test,
  opt-in real offboard flight: passed locally). CI installs requirements-dev.txt.

## 🧠 Companion computer, simulation half (2026-11-23, user-approved: "go ahead with #3 sim half")
- `backend/companion/service.py`: a separate process on SITL's SERIAL2 (tcp 5763) with DroneLab's own detect() and
  lidar scan(); sends LANDING_TARGET + OBSTACLE_DISTANCE. Only SimCamera / SimLidar read SITL truth (SIM_STATE).
- Results (ArduCopter 4.7 SITL, truth): told to land 1.8 m off the pad: 1.82 m without, 0.06 m with (310
  LANDING_TARGET). AUTO mission through a 10 m wall: through it without; round it with (closest 2.9 m, but 70 m path /
  35 s: ~20 s of left-right hesitation in front of the wall before BendyRuler took the west end).
- What went wrong first: (1) noise on "no hit" beams made 8 m into 7.99 m everywhere = a ring of walls, the drone
  danced near home; noise now on hits only. (2) Companion heartbeats (sysid 1, comp 191) are forwarded to the GCS link
  and `Flight` read them as "disarmed" (and pymavlink's target_component is 0), so it now accepts component 1 only.
  (3) ArduPilot moved HOME on re-arming; `keep_first_home`. (4) A 2.5 m GPS offset = PLND_XY_DIST_MAX: ignored; used
  1.8 m. (5) With PRX1_TYPE=2 it refuses to arm without lidar data, so "without the companion" = stock params on a
  fresh SITL. (6) At the default 10 m/s WP speed an 8 m lidar is too short to react; the avoid mission uses 3 m/s.
- Parked for later discussion (not approved): docs/discuss-later.md (real telemetry + bench QA, firmware hardening /
  certification, companion hardware half, training / B2B product).

## 🧮 Kalman filter + vibration (2026-11-23, user-approved: "go ahead with #1 EKF and then #2")
- `backend/sim/ekf.py`: error-state EKF (12 states), GPS velocity added to the sensors (own random stream: every
  other reading is unchanged, so old runs are identical). Experiment 12 (seed 0): figure eight 30° complementary 6/8
  rings, tilt error 2.6° -> EKF 8/8, 0.3°. 5 m GPS glitch 5 s: complementary drone 8.9 m off, EKF 0.27 m (rejected
  5.0 s). 3°/s gyro bias: complementary 13.4° tilt error, EKF learnt 2.99°/s. 10 s outage in wind: both drift (EKF
  3.4 m, complementary 4.0 m), EKF's ±2σ 7.5 m. Long glitch (15 s): reset after 10 s, then the correct fixes are
  rejected for another 10 s (drone 5.1 m off): documented, one GPS can't tell.
- ArduPilot replay (`backend/sitl/ekf_replay.py`, docs/results/ekf-compare.md): LOG_REPLAY inputs through our EKF.
  First attempt diverged by hundreds of metres: SITL's first GPS messages (before a fix) are ~144 km off, and after the
  sudden bias the filter was too sure of itself, rejected all GPS and dead-reckoned. Fixes: start after EKF3's origin;
  "lost" rule (GPS vel rejected 5 s -> reset, widen P). Measured: both rejected the glitch 5.0 s; lap: ours 0.07 m,
  EKF3 0.42 m (SITL GPS has no horizontal noise: not a fair win); sudden 2°/s bias: EKF3 0.93 m, never lost; ours
  lost (up to 23-27 m) with slow bias tuning (5e-5 EKF3-like, 2e-4 default), 0.23 m with fast (1e-3). Fast tuning
  makes the sim outage worse (10 s: 6.0 m vs 3.4 m), so the default stays 2e-4.
- Vibration (`backend/logdoctor/spectrum.py`, `backend/sitl/vibration.py`, docs/results/vibration.md): SITL motor
  vibration, batch sampler pre+post filter, FFT peak 192 Hz (52 dB over floor), notch recommendation. lpf20: 0.28
  deg/s left, 12.0 ms delay at 10 Hz; lpf80: 4.34, 2.8 ms; lpf80 + notch: 0.12, 3.1 ms. Attitude tracking in a 10 m
  dash the same for all (~1.1° RMS): default PIDs don't use the saved delay (no retune done). First notch model
  (cookbook peaking cut) gave 12.7° lag at 10 Hz, wrong: rebuilt with bandwidth-set poles (1.3° added).
- Live: filter select (Complementary / Kalman) + ⚡ GPS glitch + 🧮 EKF health line; Logs: gyro spectrum chart. UI not
  checked in a browser (frontend build passes).

## 🗺 Autonomous exploration (2026-11-28, user-approved: "go ahead with #1 exploration adn #2 and #3"; ROS 2 declined)
- `backend/autonomy/explore.py` + Lab experiment 13 + lesson 26. Worlds: building (4 rooms + hall, 16 x 12 m) and fenced
  forest (22 trees, 20 x 20 m), each with an optional walking "person". 42-flight sweep (3 seeds) in
  docs/results/exploration.md: DWA 0 crashes in 24 runs; pursuit crashed 10/12 or got stuck; no-GPS dead reckoning
  crashed 6/6 within ~10 s (3-21 m wrong); SLAM finished 6/6 without movers, 0.08 m mean / 0.14 worst (building),
  0.17 / 0.31 (forest).
- What went wrong first: (1) 1.6 m doors + 0.7 m keep-out = no passage, "done" at 75 %: keep-out 0.5 m, doors 1.8 m.
  (2) DWA ran every control step (250 Hz): 10 Hz now. (3) Scan matching rejected matches on mean score (new rooms
  half-unmapped): now counts beams on mapped walls. (4) Half-cell bias (walls on grid lines; blurred cell field);
  sub-cell splatting tried and reverted (flights worse); per-cell mean hit position + Gaussian distance score fixed it
  (building 0.14 -> 0.08 m, forest 0.38 -> 0.15 m). (5) People walked into a hovering drone: DWA always runs (even with
  no path), moving hits tracked with velocity (cell seen free >= 3 and > 2x hit), 0.6 m margin, escape = most room at
  0.5 s. Remaining: with a person around, finishing can take 200+ s (doorways flicker in the map).
- Lab: the existing map plot draws discovered cells / estimate / numbered goals. Live Fly view (user asked: "yes build
  the live Fly View"): 🗺 Explore bar + ExploreView (map on the floor, path, goal, people, tracked movers + velocity
  arrows), see-through walls. Live run, building + SLAM + person: 88 % in 22 s, ~2x faster than real time, 12 kB state
  frames (map every 0.5 s). Tested over the sim API; NOT checked in a browser (frontend build passes).

## 🎙 Voice commands (2026-11-28, user-approved: "yes go ahead, use the shared cache")
- Found (read-only): Systran/faster-whisper-small in ~/.cache/huggingface/hub (from ClipForge), Qwen3-TTS models
  (too heavy, not used). Handy's Windows model folder (AppData/Roaming/com.pais.handy/models) was empty; a wider
  Windows search was too slow over /mnt/c and was stopped.
- Installed backend/requirements-voice.txt into .venv: faster-whisper 1.2.1 (+ ctranslate2, onnxruntime, ...), and
  av pinned to 15.1.0: av 19 broke decoding (faster-whisper passes `metadata_errors`, removed in av 16+).
  Model load 1.4 s, ~630 MB RSS; unloads after 2 min idle.
- Real Gemma tests across the app: race + autopilot, wingmen, slalom + A*, exploration, wind, farm survey (through
  the farm planner), refusals (moon, flip). Fixed: explore details (dead_reckoning instead of slam, person missed) ->
  word rules; farm request lost the user's words; model sentence kept after a correction; .capitalize() lowercased GPS.
- NOT tested with a real voice / microphone (no audio on this machine); webm/opus decoding tested with a generated
  file. UI not checked in a browser (build passes).

## 🎙 Voice fixes + 🎮 Play mode (2026-11-28, from the user's first real test)
- User said "go left" after take-off: Whisper heard "Go left, left." -> the quick parser missed it (repeated word) -> AI
  (30 s: Gemma cold load) -> "turn left twice" = a 180° spin that looked like nothing. Fixes: repeated words collapsed,
  go/move/fly + direction = move (prompt rule 0 + code hint), duplicate actions dropped, turns say "on the spot",
  warm-up on 🎙 press. Measured: cold warm-up 11 s (prompt prefix cached), then 0.9-1.1 s per AI command.
- User: too many options, small 3D view. New default 🎮 Play mode (full-window 3D, 6 scene cards, big buttons, the
  reply in big text, full-screen button); 🔧 Engineer = the old dashboard. NOT checked in a browser (build passes).
- Second round of feedback: talk -> press -> long spoken reply felt slow; left/right unclear on the drone. Now: the
  browser detects the end of speech (no second press), hands-free option, greedy Whisper, one-word replies for
  instant commands; Play shows a toy drone (eyes, red-left/green-right lights) with a camera behind it. Not checked
  in a browser; latency not measured with a real voice.

## 📍 Click-to-go + sensor feedback (2026-11-28, "yes add those and commit and push" + click-to-go request)
- Bug the user hit: switching the filter to Complementary during a no-GPS exploration crashed the live sim (scan
  matching needs the EKF). Now matching pauses with a message; test added.
- Play shows "🎯 its guess is X m off" with sensor noise on; Engineer sensor/GPS/filter changes are said out loud.
- Click-to-go (Play: click the ground; Engineer: tick 📍): lidar-only navigation to the spot in any scene. Found: the
  building's right-hand door was split by a wall (1.0 m + 0.6 m), so the right rooms were never really entered;
  fixed, plus a clearance costmap for planning. Re-ran the 42-flight sweep: building 99 % in ~15 s (was 90-93 % /
  30 s); pursuit crashes 10/12 -> 4/12; DWA 0/24 -> 1/24 (2 cm deer graze, forest); SLAM building 0.10 m mean.

## 🛠 -> 🛰 Digital twin + starting parameter file (2026-11-28, user-approved: "go ahead with #1 and #2")
- apparams.py + twin.py + Builder buttons + lesson 28 + test_twin.py (2 opt-in real SITL tests; CI SITL job runs them).
- Measured (docs/results/twin.md): default 450/10"/3S build hover throttle 40.5 % vs 42 % predicted; 5" racer 18 % vs
  19 %; radio lost -> RTL 0.8 s, landed 0.2 m from take-off; battery low -> RTL 10.5 s; AUTOTUNE success (roll rate
  P 0.135 -> 0.228; gains are for the simulated airframe, not to copy).
- What went wrong first: absolute model path -> SITL panic; ARMING_CHECK doesn't exist in 4.7 (ARMING_SKIPCHK);
  refCurrent scaled for 45° (example comment) but SIM_Frame uses it as hover power -> 60 % too much current; QGC needs
  types; AUTOTUNE: sporadic RC override expired -> fell out of AltHold; battery failsafe latched -> couldn't re-arm
  (AUTOTUNE now its own boot); HOME moved on re-arm (measure vs launch point).

## 🌳 Scenery + 🏔 terrain + ✈ pre-flight / hardware checks (2026-11-28, user-approved: "go ahead with A and B first then #3")
- A: World.tsx (canvas grass, gradient sky dome, fog, instanced trees > 95 m, far hills, sun shadow following the
  drone; toggle 🌳 Realistic / ▦ Simple, localStorage dronelab.scenery). Offline, no assets.
- B: sim/terrain.py (grid, home mat flattened 3 m -> 6 m blend), physics.ground_height_fn (None = flat, unchanged),
  touch-down > 2.5 m/s away from home = crash; WS `terrain` {id}; built-in "hills"; terrain_fetch.py (AWS Terrain
  Tiles terrarium + EOX Sentinel-2 cloudless 2016 CC BY 4.0, own PNG decoder, --image for your own picture;
  data/terrain/ gitignored). Tested with CMAC (home 585 m AMSL). Fake trees kept off real places; skirt = border
  heights pushed outwards (what the physics uses there).
- #3: logdoctor/preflight.py (param file / log PARM; API /api/preflight, /api/preflight/builder), analyze.py new
  checks compass_motor, motor_yaw, wobble (attitude error RMS above 3 Hz, ANG when faster than ATT), battery_cells,
  fix_first; cache versioned. sitl/hardware_check.py: clean 0 % / 0.01°, SIM_MAG_MOT -> 134 % bad, gains x3.5 ->
  0.49° at 23 Hz bad. Found: 4.7 ATT always 10 Hz (fast = ANG with LOG_BITMASK bit 0); first wobble metric couldn't
  separate (0.22 vs 0.61); SITL battery doesn't sag.

## 🧗 Click-to-go over obstacles (2026-12-01, user-approved: "go ahead with both, 1a and b"; self-learning skipped for now)
- flyover.py + Explorer modes flat/over/3d + live WS + Engineer mode picker + 3D path/lidar cloud in ExploreView + lesson 31 + test_flyover.py (10).
- Measured: building -> 8 m outside: over at 4.8 m, arrived 24 s; door case stays around; forest past fence: over 1.7 kJ vs around 2.3 kJ.
- Found: flat map marked walls free when scanned from above; 2D crash check; margin cells treated as unknown-top walls (sealed every crossing); over/around flip-flop (hysteresis 15 %).
- Not checked in a browser: the click itself (headless synthetic click didn't reach R3F); covered by the live pytest.

## 📷 Real-world vision models (2026-12-01, user-approved: "do Depth Anything + pycolmap")
- New optional deps: pycolmap 4.2.1 (one wheel); onnxruntime 1.32.0 was already there (faster-whisper). Model: onnx-community/depth-anything-v2-small fp32 (99 MB, Apache-2.0, pinned revision) in data/models/ (gitignored). No GPU, no sudo.
- backend/vision/ (render, depth, photogrammetry) + Lab 14 depth_camera + Lab 15 photogrammetry + 📷 your-own-photo panel + lesson 32 + test_vision.py (11).
- Measured: Depth Anything 0.1-0.3 s / frame on CPU, ~320-430 MB. 24 random views: AbsRel 2.6 % / 4.1 % (building / forest) scaled with truth, 6.4 % / 4.8 % scaled from the ground; refused 9 of 24 views, all with something ≤ 2.3 m away. Brake: stopped 1.4 m from the obstacle; a LEVEL camera never braked (calibrates on far ground; said 1.7 m at 0.6 m).
- COLMAP, 50 photos 640×480, 40 m: 50/50 placed, ~31 k points, GPS tags 1.98 m -> placed 0.42 m, heights 0.40 m (bias -0.36 m = mean GPS height error); RTK 0.01 / 0.04 m; self-calibrated focal 456.3 vs 457.0 px; low overlap 50 % / 30 % -> half the area unmapped. ~60 s, 470 MB.
- What went wrong first: thin room walls textured as tree bark; plain trimmed least squares for the ground scale was dragged by walls (-> RANSAC); with no ground in view it still returned a scale (-> "under the ground" check); linear depth colours were mostly dark blue (-> log scale); the all-experiments test allows ≤ 4 params (overlap sliders -> one choice).
- Checked in the browser: both experiments' plots and the photo upload (synthetic picture via DataTransfer).

## 🌍 Open world + 👁 visual odometry (2026-12-01, user-asked: "do visual odometry" + "extend the world view like a video game")
- Why the world felt fixed: Pilot clamped targets to ±200 m, and grass/trees/hills/click plane were drawn around the origin only.
- openworld.py (chunks, landmarks, collider) + live `openworld`/`cruise` + OpenWorld.tsx + NavHud.tsx (compass, minimap, quests, speed, GPS/camera) + lesson 34 + test_openworld.py (9). Lower chase camera (17° down) so the horizon and landmarks stay in view.
- flow.py + EKF fuse_velocity_xy / fuse_position_xy (attitude Jacobian) + live `flow` + FlowView.tsx + Lab 16 + lesson 33 + test_flow.py (4).
- Measured (Lab 16, no GPS, 2 m/s gusts): dead reckoning 95 m after 60 s; flow 0.11 m; keyframe 0.02 m; square 80 m: 0.16 / 0.26 m; 20 m up (baro height) 0.34 m; carpet = dead reckoning (99.9 % rejected); water 28 m (tracks the ripples). Live at 4 m/s, 2 m up: ~1-2 m after 80 m.
- What went wrong first: plain phase correlation + pixel noise -> 78 % frames "low quality" (-> low-pass + PSR); 6 % scale error from the parabola peak fit (-> Foroosh, then Gaussian after the low-pass); grass had no detail below 35 cm (-> blade texture for the flow camera only, Lab 14 numbers unchanged); keyframe VO ran away (tilt error 10° in 1 s -> attitude Jacobian in H); re-key at 14 px lost too much quality (-> 8 px); quests re-targeted every frame (-> locked); far hills showed as a pale streak in the open world's shorter fog (-> hidden there).
- Checked in the browser: open world at ground level, 21 m up, flying 12 m/s, crash into the windmill, quest found, GPS off + flow tracking, folded scene cards. Not checked: the minimap's "turns with you" mode, Engineer-mode layout of the HUD.

## 🔁 Loop closure (2026-12-01, user-asked: "do loop closure")
- places.py (tiles, matching, pose graph, LoopCloser) + Lab 17 + live `loop` + LoopView.tsx + minimap path + 🔁 switches + lesson 35 + test_places.py (5). MapPlot: optional second estimate path + tag legend.
- Measured (Lab 17, no GPS, 5 m up, 5 m/s): end error 200 m loop 1 lap 0.76 -> 0.12 m, 2 laps 1.40 -> 0.07 m, 320 m loop 2.42 -> 0.10 m. Place matching: revisits found to 1-3 cm (turned up to 180°, 1 m higher, tilted), quality 11-35 vs 3-5 for other places.
- What went wrong first: (1) loop closure made lap 2 worse: the map had a 2.8 % scale error (a scaled loop still closes) from a 1.5 % window bias in phase correlation -> two-pass correlation; (2) the Lab's reference asked for 5 m/s instantly (27° lurch, tilt estimate 3° off, 1 m error) -> speed ramp + rounded corners + vel_ff (position control alone caps at 3 m/s, so the drone cut corners and never got home); (3) take-off to 13 m threw the drone 9 m sideways: climbing zooms the picture -> zoom compensation about the point below the drone, re-reference on rangefinder <-> baro switches; (4) 0.4 s freezes: np.linalg.solve multi-threads above ~100×100 and is ~1000× slower here -> tridiagonal + Woodbury (exact to 1e-14).
- Lab 16 numbers after the flow fixes: hover flow 0.14 m, square 0.10 m (0.1 %), keyframe square 0.46 m; 20 m up 0.8-2.1 m depending on the seed (the earlier 0.34 m was a lucky seed).

## 🦆 Friends ±, 🐇 speed modes, 🚁 travel + 🪙 coins (2026-12-01, user-asked)
- Friends: Play card with − / + (0-4); voice "add / remove a friend", "no friends" (relative to the current count).
- Speed: shared SpeedPicker (🐢 Cine 1.5 / 🚶 Normal 4 / 🚀 Fast 8 / ⚡ Sport 12) in every Play scene + Engineer; keys 1-4, + / -; voice "faster / slower / sport mode". Position moves ("go forward 5") still use the controller's 3 m/s.
- Travel: travel.py + live `travel` + long clicks / minimap clicks / Fly-me-there / "go to the windmill" / open-world "come home"; tests test_travel.py (4). Measured: Windmill 243 m in 33 s at 8 m/s, Radio Mast with a detour 44 s, Castle 386 m 48 s, all arriving within 0.5 m.
- Coins: 117 within ~290 m of home + 6 stars; trip to a landmark collects its star.
- What went wrong first: arrival 2 m short then stuck in "cruise" on the short last leg after a detour (remaining distance measured straight, so the speed feedforward pushed past the goal while position control pulled back -> along-route distance, arrival needs < 0.5 m and slow); "Arrived in 0 s" (0.0 or t treats zero as missing); coin rotation laid the coins flat.

## 📦 Delivery missions (2026-12-01, user-asked: "do delivery missions - and keep others in roadmap")
- games/delivery.py + physics payload + live `delivery` + zones in travel + battery RTL via travel + DeliveryPanel + DeliveryLayer + voice + lesson 36 + test_delivery.py (5). Other ideas added to PRD §Roadmap (not approved).
- Measured: hover 152 W empty, 165 W with 0.3 kg (= mass^1.5), 0.6 kg sinks (altitude integral limit ~40 % of mass). Windmill job: estimate 31 % at 8 m/s vs ~18 % used; 59 % estimated at 4 m/s (slower = more energy).
- What went wrong first: village circles 80-110 m (houses string along roads) swallowed landmarks -> 45 m centres + a soft "low over a house" rule; the battery estimate used the 1.5 m/s key speed (travel flies ≥ 4) and the full headwind (104 % for a 371 m trip) -> travel speed, wind/3, recomputed live; the autopilot itself got "low over a house" penalties -> house clearance in travel.plan; delivery replies re-sent the world info as a new object and the 3D world dropped its chunks without refetching -> keep the object, always fetch on (re)start.

## ✨ Drone light show (2026-12-01, user-asked: "do the swarm light show")
- swarm/show.py + Lab 18 swarm_assignment + live `show` + ShowView/ShowPanel (draw pad) + night sky + voice + lesson 37 + test_show.py (9).
- Measured: Hungarian 50×50 in 2 ms; full 4-picture show for 40 drones simulates in 0.4 s. Smart: 0 collisions, never closer than the picture spacing in any move; greedy down to 0.02 m planned (3 / 8 collisions with 20 / 40 drones), random 8 / 14. Lab 18 ❤️→⭐ 30 drones: smart 0 (1.38 m) vs greedy 2 (0.50 m); 50 random: 16 collisions, 533 m vs 166 m flown.
- What went wrong first: a drawn "X" put two spots on the same point (divide by zero -> NaN -> the Hungarian solver got inf - inf) -> nudge coincident spots; the Lab patched the wind as a module global (unsafe beside a live show in another thread) -> Show.wind_scale.

## 🎬 Flight videos + sensor / Lab films (2026-12-01, user-asked: "do the ffmpeg flight recorder first and HUD videos. After that Sensor and Lab videos")
- backend/media (ffmpeg runner, recordings with HUD + DJI-style SRT, frames -> video) + API + recorder.ts + Recordings.tsx (Rec button, 🎬 Videos tab / Play modal) + sensor PiP + ImagesPlot player / save as video + films in Labs 9, 13, 14, 16 + lesson 38 + test_media.py (4).
- System ffmpeg 4.4.2 (libx264, libass, drawtext, DejaVu fonts) used as is; nothing installed.
- Measured: a 6 s 1280×720 clip -> MP4 + HUD + SRT + thumb in 1.4 s; a 10 s open-world flight = 1.7 MB WebM upload.
- What went wrong first: recording the WebGL canvas directly gave EMPTY videos in the open world (fine in the plain field) -> record a 2D copy at ≤ 1280 px (preserveDrawingBuffer); long info messages ran off the HUD -> events wrap, first sentence only, only "exciting" messages; the title repeated the scene name.
- Not checked: in a real (GPU) browser; the headless checks ran on SwiftShader.

## 🌦 Night, fog and rain (2026-12-01, user-asked: "do night, fog and rain")
- vision/conditions.py + hooks in the flow / place / landing cameras and both lidars + live `weather` + Weather.tsx (rain, drone light, picker) + World dusk/night/fog + lighthouse beam + Lab 19 + voice + lesson 39 + test_weather.py (6).
- Measured (Lab 19, no GPS, 40 s): day 0.12 m, dusk 0.10 m, night 41 m (gain x64, 1 % used), night + light 3 m 0.10 m, 10 m 31 m; thick fog at 8 m 1.1 m; heavy rain 2.6 m. Lidar: thick fog reach 4 m, 72 % lost; heavy rain 12 % lost, 5 % false. Exploring in heavy rain + fog: 99 % mapped but 241 brakes (vs 12).
- What went wrong first: dusk ran away although matches were good (EKF told daylight noise) -> flow noise scaled by quality; the weather picker sent every setting from the last render, so quick clicks undid each other -> send only the change, the server merges.
- FOUND A REGRESSION from the delivery commit (cb5e450): OpenWorld's DeliveryLayer read pads.current.children every frame, but the pads group only exists during deliveries -> an error every frame froze the 3D view in the open world (also why "recording the WebGL canvas gave empty videos" there). Fixed (guard).

## 🗺 Adventure trail, Part 1 (2026-12-05, user-approved: "Approved" to the proposal)
- games/trail.py (5 chapters, ~1.4 km Home -> Camp: gate road, compass legs, clues, windy valley, village detour) + live `trail` (checkpoint respawn, travel/goto lock, 🆘 help via travel, chapter wind) + TrailView/TrailHud (panel, intro/debrief/map cards, flashes) + sounds.ts (WebAudio sfx, motor hum, 🔊 toggle; the coin ding now uses it) + navmath.ts + NavHud (no map / no labels per chapter, heading bug for compass legs) + voice phrases + lesson 40 + test_trail.py (10).
- Measured before designing the wind chapter: with GPS a steady crosswind is cancelled (< 1.2 m drift over 220 m, any speed); gusts 3 m/s on 5-8 m/s wind push it 5-8.6 m sideways at 4-12 m/s (sport mode re-centres the target on the drone); 🐢 1.5 m/s holds the line (< 0.1 m); the 25° tilt limit caps progress into a headwind: 8 m/s -> 4.5 m/s over the ground, 12 m/s -> 0.8 m/s. So the chapter teaches gusts + the lean limit, not "crab by hand".
- Bot pilot (position targets, 3 m/s) flies chapters 1-5 in 134 / 118 / 102 / 91 / 75 s sim time (~4 s wall each); par times 181 / 182 / 157 / 132 / 113 s.
- Checked on the running app (./run.sh --lite) over its WebSocket: trail start reply + info, intro -> flying on take-off, click-to-go refused, 🆘 help to just before Gate 1. NOT checked in a browser: no headless browser on this machine (installing one would download outside the project), so the 3D gates/balloons, cards and sounds are unseen; the frontend build (tsc + vite) passes.
- What went wrong first: the route check found a balloon beside a 5.3 m tree (raised to 9 m); the wind debrief counted the 8 m from the chapter start to the gate line as "gust push" (now only the last 30 m before each gate); the clue chapter's road step had a position, which the compass tape would have pointed at (now hidden).

## 🗺 Adventure trail, Part 2 (2026-12-05, approved with Part 1; user: "Commit Part 1. Build Part 2")
- Chapters 6-8, Camp -> Lighthouse Island (~1.9 km in all): 📡 Tall Mast (50 m ceiling message, 3S 3000 mAh battery; debrief % per 10 m climbing vs level), 🌫 Fog Bank (EKF + optical flow + GPS outage + 40 m fog; new `shore` step = over SAND/WATER inside a box; debrief = how far the drone's guess was off, also over water), 🌙 Night Landing (night, 4 gates round the Lighthouse, 💡 light button, 🎯 precision-landing button within 12 m of the island pad; debrief = cm from the middle, by hand or camera, light on/off).
- Chapter.setup applied on begin and undone on the next chapter / quit / another scene; the UI gets it in `info.chapter.setup` (intro chips, panel rows: height + battery, no-GPS camera status, light/precland buttons). Panel distances use the drone's estimate when sensors are on.
- Bug found and fixed: every `self.pilot = Pilot()` in live.py (after precision landing, missions, formation...) dropped the open world's 5 km range back to the 200 m leash; the island is ~270 m from home. Now `_new_pilot()`.
- Par times now add the climb (a 40 m climb at 0.8 m/s made chapter 6's first par impossible). `_measure` uses the real time since its last run (it assumed 50 Hz).
- Bot checks: fog chapter flown on the estimate in 123 s sim, guess up to 1.6 m off; night precision landing lands within cm with the light on AND off (sensors are off in ch8, so the camera alone decides). Loop closure runs in the fog but this straight route never revisits a place, so it doesn't fire.
- Also: with the flow camera on, take-off no longer flashes "GPS-loss failsafe" (below 1 m the camera can't track yet; `FLOW_BLIND_BELOW_M`). Checked on ./run.sh --lite over the WebSocket: ch7 start -> fog 40 m + EKF + flow, take-off, compass leg reported; quit -> all back to clear.
- Tests: test_trail.py 15 (route ~1931 m, ceiling, battery split, shore, fog setup/undo, island precision landing keeps the 5 km range). Not checked in a browser (same reason as Part 1).

## 🎯 Chase a moving target (2026-12-06, user picked "Follow a moving target" from the roadmap list)
- autonomy/tracking.py: RoadMover (walker 1.4 / cyclist 4.5 / car 8 m/s on the road network, turns at crossroads, slows for corners, people pause, cars stop to look), gimbal camera (80×60, rendered from the true pose with trees/houses; render.py gained `box_colours`), colour-blob detector, geolocation from the drone's estimate, constant-velocity Kalman tracker (gate, coasting, lost), follow point (position only vs speed feedforward), safe height along the way.
- games/chase.py + MissionSim `chase`: 2-minute round, score = share of camera frames that saw it, 🔦 Spotlight (nose on target while you fly), 🤖 Follow (no stars), 5 m from people, crash ends it. Frontend: 3D target + tracker ring/prediction/lock line, camera panel with the detector's box, debrief card, 🎯 Chase scene card. Voice phrases. Lab 20, lesson 41, test_chase.py (12).
- Measured (60 s, seed 3): car with feedforward 97 % in view, 0.4 m from its spot; position only 37 %, 113 m behind (the position loop's 3 m/s cap). Walker: both keep up (85-87 %). Tracker error ~0.2-0.4 m with perfect sensors; cyclist + noisy GPS/EKF, position only: 4.4 m.
- What went wrong first: a "predict" method (aim 0.6 s ahead) was dropped: with feedforward the drone is only 0.3 m behind, so leading overshoots; the walker follow hit a tree (safe height only looked at the goal, now along the way: trees are up to 11 m); the follow point looked up boxes at 500 Hz (now 50 Hz + 2 Hz height) and the camera drew every box (now only the view cone): ~15 % of a core at 10 Hz.
- Checked on ./run.sh --lite over the WebSocket: start (open world in the reply), intro until take-off, follow locks on (tracker 0.25 m off), ~4 camera pictures/s, stop. NOT checked in a browser (no headless browser here): the 3D car/walker, camera panel and cards are unseen; frontend build passes.

## 👁 Sense-and-avoid while travelling (2026-12-06, user: "Build Sense-and-avoid while travelling and Optical flow on ArduPilot")
- autonomy/avoid.py: `SenseTraveller` = fly-me-there with no map: forward stereo depth camera (64×48, 30 m, error grows with distance²) -> points above the ground -> 1 m cube memory -> corridor check -> brake / go round thin things / climb over wide ones / peek when the top is out of view / stop and look round. Never faster than it can stop within what it sees (fog, dusk, night slow it or stop it).
- MissionSim `travel_mode` (map | sense), Avoid.tsx (depth picture panel, orange cubes + clear-ahead line in 3D), 🗺 Map / 👁 Eyes only toggle by Fly me there, voice "eyes only" / "use the map". Lab 21 (map vs stereo vs one camera + Depth Anything vs blind), lesson 42, test_avoid.py (6).
- Measured (8 m/s, seed 1): mast, water tower, wheel, forest: blind crashes all four; stereo and mono arrive on all three landmark trips (round the mast 4.4 m away; peek then over the wheel at 31 m); stereo weaves through the forest at 8 m; map arrives everywhere. Fog: top speed ~5 m/s instead of 8; night without the light: won't move.
- Bug found on the way (pre-existing): travel started from the ground never set `pilot.sp.armed`, so the open world's crash check skipped it (a blind trip flew through the mast). Fixed in `_travel_setpoint`.
- Also fixed: noise added before the range cut made phantom obstacles 1-2 m ahead; decisions weren't logged/announced (the round-heading helper set the state itself).

## 🛰 Optical flow on ArduPilot SITL (2026-12-06, same message)
- backend/sitl/flow_flight.py: ArduCopter 4.7.3 with no GPS at all, SITL's flow sensor + analog rangefinder, EKF3 velocity from flow. Lab 16's flights (60 s hover at 3 m in the same 2 m/s wind, two laps of a 10 m square at 1.5 m/s), truth from SIM_STATE vs LOCAL_POSITION_NED. `--write` -> docs/results/flow-compare.md/.json. test_flow_sitl.py (2 fast + 1 real-SITL, added to CI). Lesson 33 gained "The same thing on real ArduPilot".
- Measured: hover 0.1-0.5 m (DroneLab 0.29 m); square end error 1.5 m = 1.9 % (DroneLab 0.38 m, 0.5 %); FLOW_FXSCALER +200 -> east-west legs 8.0 m, north-south 9.7 m (scale errors cancel round a closed loop); SIM_FLOW_RND 0.3 -> 3.5 %.
- Found on the way: the first square came out turned 15°. Without GPS ArduPilot can't know its magnetic declination (12.8° at SITL's Canberra home); sending SET_GPS_GLOBAL_ORIGIN once EKF3 has started fixes it (COMPASS_AUTODEC fills COMPASS_DEC). Kept as the `no_origin` variant. The first try at the origin was ignored (probably because it went out before EKF3 had started; the harness now waits for "relative aiding").

## 🧭 Sensor calibration (2026-12-06, item 1 of the software-learning list the user approved: "Implement all apart from last one")
- sim/calibration.py: compass hard iron / soft iron / motor current, the calibration dance (all six sides, half, flat), sphere and ellipsoid fits with ArduPilot's coverage and fitness checks, compassmot, the 6-position accelerometer calibration; ArduPilot parameter names for each result. `Sensors.compass_fn` / `accel_error` hooks (off = identical numbers, tested).
- Lab 22: under the battery, uncalibrated: compass up to 174° wrong, wanders 3.5 m while turning (complementary filter: flies 31 m away); sphere fit refused (42 mG); flat spin refused (coverage); ellipsoid without compassmot 27° in flight; with it 7° / 0.2 m. Uncalibrated accelerometer: hits the ground in 6 s (no accel-bias states in our EKF: said so in the Lab).
- sitl/compass_cal.py on SITL's calibration rig: ArduPilot found the distortion exactly; DroneLab's fit on the same raw readings within ~3 mG and the same squash; flat spin: ArduPilot stuck at 5 %, our fit on that ring 500 mG off in z. docs/results/compass-cal.md; real-SITL test in CI. Lesson 43, test_calibration.py (6 + 1 opt-in).

## 📜 Onboard Lua scripts (2026-12-06, item 2 of the approved list)
- backend/sitl/lua/: keep_out.lua (a no-fly circle ArduPilot's fence doesn't know: looks ahead by the stopping distance, BRAKE then RTL), figure_eight.lua (GUIDED, SCR_USER1 = 1, position + velocity targets at 20 Hz), battery_home.lua (time left vs time home from ArduPilot's own RTL/land speed parameters, ×1.3, plus a 3.4 V/cell sag check). sitl/lua_scripts.py flies each with and without; docs/results/lua-scripts.md; lesson 44; test_lua_scripts.py (4 + 1 real-SITL, in CI).
- Measured: keep_out without 0.7 m from the centre, with 16.9 m (BRAKE -> RTL); figure eight 0.58 m behind the moving target with feed-forward vs 3.62 m position only; battery: no failsafe flat 350 m out, ArduPilot's 250 mAh failsafe RTL at 25 % and flat 149 m out, the script home from 264 m at 73 % with 15 % left.
- Fixed on the way: look-ahead of 1.5 s entered the zone; messages over 50 characters were cut; the script's clock (adding 0.05 s per call) ran slow (millis() now); battery script first assumed 15 s to land and arrived with 2 %.

## 📡 Radio link + MAVLink (2026-12-06, item 3)
- backend/link/: MAVLink 2 by hand (8 messages, CRC X.25 + CRC_EXTRA, trailing-zero truncation, signing), byte-identical to pymavlink plain and signed, pymavlink verifies our signatures; a telemetry radio model (433 MHz SiK-style 2.9 km, Wi-Fi 290 m, LoRa-style 9.8 km at half the packets lost; bandwidth queue, latency, damaged packets the CRC throws away); a kinematic out-and-back flight streaming real bytes, GCS heartbeats up, FS_GCS failsafe, a stranger's LAND, signing.
- Lab 23 (radio, stream, distance, scenario). Measured: SiK normal stream 55 % full, ~20 ms; 50 Hz attitude 162 % -> 1,320 dropped, 0.47 s late; LoRa normal 589 % -> 79 % lost, 2.7 s late, minimal stream fine; Wi-Fi 600 m: failsafe RTL at 384 m vs map 50 s stale / 269 m wrong without; stranger LAND obeyed (landed 265 m out) unless signed (+32 % bytes).
- sitl/link_check.py on ArduCopter: heartbeats stop -> RTL 4.4 s later, stays RTL when they return; FS_GCS_ENABLE 0 -> nothing; stranger's LAND on SERIAL2 obeyed without signing, ignored with no reply after SETUP_SIGNING, obeyed when signed with the key. docs/results/link-check.md; test_link.py (14 + 1 real-SITL, in CI); lesson 45.
- Found on the way: a stray 0xFD followed by a big "length" froze the parser waiting for 280 bytes: now it rejects unknown incompat flags (as MAVLink's C parser). Lab 22 had 6 settings (the Lab test allows 4): folded to mount, dance, calibration (none/sphere/ellipsoid/ellipsoid + compassmot), filter + accelerometer.

## 🎲 Robustness by Monte Carlo (2026-12-06, item 4)
- sim/montecarlo.py: six random factors (wind + gusts, unknown payload, weaker / slower motors, sensor noise, GPS drift), reproducible per (seed, run), missions flown with the EKF on 3 "spawn" worker processes (~0.3 s a run each); Wilson 95 % interval; Spearman sensitivity + pass rate in the lowest vs highest third. run_mission / plan_route gained `sensors` and `margin_m` (defaults unchanged).
- Lab 24 (mission, safety margin, spread, runs): slalom 40 runs, medium: 42 % pass (28-58 %); GPS drift matters most (77 % vs 8 % pass), then noise; wind/payload/slow motors hardly. Margin 0.8 m: 88 %; 1.2 m (60 runs): 98 %. Patrol, large spread: 95 %. Frontend: time charts can label their x axis (`extra.x_label`), maps draw every run (`extra.many`). Lesson 46, test_montecarlo.py (4).

## 🛡 GPS spoofing detection (2026-12-06, item 5; defensive, simulated)
- sim/spoofing.py: a simulated spoofer on a hovering drone (jump 12 m, hasty drag, careful drag), three detectors (EKF gates only, innovation monitor = 2 s mean NIS, cross-check with an optical-flow velocity), response = stop using GPS (hold on flow, or land level). Hooks: `Sensors.gps_vel_glitch_m_s`, `EKF.on_gps` (unused = identical numbers, tested).
- Lab 25 (attack, drag speed, detector, GPS quality). Measured at 0.5 m/s: gates never notice (jump: rejected for 10 s, then the EKF gives in: 12.6 m off; drags lead it 28-30 m away while it believes it is within 0.2-0.4 m); monitor catches the jump (1.3 s) and the hasty drag (1.6 s) but NOT the careful one; flow catches all three (1.3 / 2.7 / 7.8 s, within 0.9-2.2 m). No false alarms in 8 quiet poor-GPS flights per detector. Lesson 47, test_spoofing.py (9).
- Found on the way: a running mean of normalised innovations false-alarmed (autocorrelated GPS drift); windowed NIS with a chi-squared limit doesn't. After a hasty drag the EKF's velocity was already wrong and it rejected flow as impossible, then ran away (539 m): on the source switch it now resets velocity to flow and widens P, as EKF3 does. Landing on a dead-reckoned estimate wandered 50 m: the no-flow response now lands level without position control.

## 🚁 System identification (2026-12-06, item 6)
- sim/sysid.py: the controller is tuned for the spec drone, the real one differs (heavy +50 % mass, big props: thrust ×1.4 but motors 2.5× slower, draggy ×4). A 35 s test flight at 250 Hz (altitude steps, one 12° roll step, a roll chirp or doublets, a dash + level coast); grey-box fit of motor lag (grid), roll effectiveness + damping (least squares, same low-pass both sides), thrust-to-weight / hover throttle, drag; model checked on the half of the shake it wasn't fitted on; retune; fly again.
- Lab 26 (build, test signal, log quality). Measured: b within 2-5 %, τ 10-12 % (5 ms grid), T/m and hover ≤ 1 %, drag 1-14 %; check VAF 0.98-1.0; damping not identifiable (said so). Heavy: hover sag 0.96 -> 0.01 m, altitude steps 4.1 -> 2.3 m off, overshoot 0.6° -> 0. Big props: floats 0.53 m -> 0, overshoot 1.4° -> 0.1°, but 0.22 -> 0.34 s to 90 % (slow motors cost speed). Draggy: top speed at 25° ~6 m/s. Shaky log (5× noise): drag +37 % / -24 %, the rest fine. Shows MOT_THST_HOVER. Lesson 48, test_sysid.py (4).
- Found on the way: scaling the rate gains by b twice (the controller's inertia already follows its mass); lowering the rate gains for a slow motor made the overshoot worse, softening the attitude loop fixed it.

## 🎛 MPC vs the PID cascade (2026-12-06, item 7)
- autonomy/mpc.py: a linear MPC in NumPy (no new dependencies): per-axis model with the attitude loop's two 0.09 s lags (measured) and drag, a condensed quadratic cost over a 1 s horizon, the tilt limit as a disc, FISTA with warm start when the limit is active, receding horizon at 50 Hz. New control law "accel" (fly the given acceleration; nothing else changes). Reference = a point sliding round sharp corners.
- Lab 27 (course, speed, controller, horizon). Mean lag / widest swing at 8 m/s: square PID 8.3 / 2.3 m, MPC without preview 3.3 / 5.3 m, MPC with preview 0.19 / 1.0 m; zigzag 9.1 / 6.2, 8.2 / 5.2, 0.92 / 0.6; 12 m/s square 13.6 / 11.5 vs 1.2 / 1.6. Horizon 0.25 -> 2.5 s: lag 5.2 -> 0.47 m, flat beyond ~1.5 s, solver 0.2 -> 3.8 ms mean (7.7 ms worst). Frontend: map `many_label`. Lesson 49, test_mpc.py (5).
- Found on the way: FISTA from the projected unconstrained answer often hit 300 iterations; starting from the last plan shifted on fixed it.

## ⏱ Flight-controller timing (2026-12-06, item 8)
- sim/fc_timing.py: a flight controller's CPU simulated microsecond by microsecond: the fast loop at each IMU sample, an ArduCopter-like task table, three schedulers (naive, time budget = AP_Scheduler, budget + SD card in its own thread), three loads (normal, slow SD card, busy = MAVLink flood + flow + terrain), F4 or H7. The drone is flown with its controller run exactly when the CPU ran it (4 kHz physics).
- Lab 28 (loop rate, tune, board + load, scheduler) with a picture of what the CPU did. Measured on the F4 at 400 Hz: normal 48 % busy, on time; busy + naive 99 %, 10 % long loops, 2.1 ms sample-to-motors, 75 samples lost; busy + budget on time, telemetry out 28/400 per s, terrain starved (0 runs); busy on an H7 37 %, all on time; SD stalls 15.7 ms through the budget, none with a thread. Flight: a gentle tune barely notices 50 Hz (wobble 0.43 -> 0.52°); a sharp tune at 50 Hz overshoots 12.5° and wobbles 3.8° (0.37° at 400 Hz). Lesson 50, test_fc_timing.py (5).

## 🆔 Remote ID + deconfliction (2026-12-06, item 9; simulated, nothing transmits)
- link/remoteid.py: the ASTM F3411 broadcast messages (Basic ID, Location, Self-ID, System, Operator ID, message pack) encoded byte by byte. autonomy/airspace.py: pilots flying to and from a busy hub; first-come-first-served plan checks (move height, then time); in-flight avoidance from what each drone hears over Remote ID (real bytes, range + latency); an unfiled drone that broadcasts, or a dark one.
- Lab 29 (pilots, deconfliction, unfiled drone, radio). 10 skies, 8 pilots: no checks 35 losses of separation / 5 near collisions; plans checked 0 / 0 (27 s average wait; 73 s with 12 pilots); an unfiled crossing 10 / 8; + Remote ID avoidance 0 / 0 (closest 40 m Wi-Fi, 29 m Bluetooth 4); a dark drone 10 / 8 whatever the others do. Phone app: 5-6 m behind the truth; Bluetooth 4 heard a third of the time. Lesson 51, test_airspace.py (7).

## ✈ Fixed-wing and VTOL (2026-12-06, item 10, the last of the approved list)
- sim/fixedwing.py: DroneLab's own fixed-wing physics in NumPy (lift/drag from the angle of attack against the air, stall with nose drop and wing drop, coordinated turns, wind), an ArduPlane-like autopilot (L1 guidance, a simplified TECS with stall prevention, minimum ground speed), a quadplane with lift motors, transitions both ways, hand launch and glide-slope landing for the plane.
- Lab 30 (aircraft, mission, cruise speed, wind). Measured: plane stall 7.4 m/s (8.8 in a 45° bank), best glide 11.6:1; 1 km trip and back: plane 1.9 Wh (lands 62 m from the spot at 0.8 m/s), quadplane 9.3 Wh (6.3 of it hovering; lands on the spot), multirotor estimate 13-18 Wh; level flight ~52 W vs ~260 W hovering; 22 m/s costs 1.1 vs 0.8 Wh/km; glide 1,002 m from 80 m (12.4:1); pulling up without power: 27 stalls, down after 481 m, 4.1 m/s impact; 10 m/s wind handled (minimum ground speed). Lesson 52, test_fixedwing.py (7).
- Not done: a 3D plane in the Fly view, and ArduPlane SITL (not approved: disk space).

## 🎮 Play-mode clean-up, game controller, 🧭 learning path (2026-12-06)
- UI sanity test with Playwright (headless Chromium in external/, Windows' emoji font read-only) through every Play scene at 1366/1536/1920 px. Found and fixed: the Adventure trail's 3D layer threw an error every frame whenever no chapter was showing (open world, chase, deliveries: 2,048 errors in one run); exploring re-filled a fixed-size buffer every frame, so the path and 3D point cloud stopped growing (219 warnings). Console now: 2 three.js deprecation notices.
- Play layout: the 14-card right column (4 cards off screen at 1366×768, 2 under the big buttons) -> a grouped 🎬 Scenes picker (Free fly / Games / Explore / Fun) that scrolls and closes on take-off; small toggles in a ⚙ menu with words; labelled Speed group; race timer centred (was under the buttons); one-line titles; no x/y/z axes, no "perfect sensors" line, guess error only from 0.5 m; hint changes once flying; bottom help lifted clear of the Rec corner.
- 🎮 Game controller (Gamepad API, mode 2, proportional, dead zone): checked with a simulated pad: A take off to 2.0 m, 10 % stick = no creep, full forward 3 s = 4.6 m, 60 % sideways = 1.8 m, climb, B lands.
- 🧭 Learning path: all 52 lessons and 30 experiments in six stages (backend/learn_path.py, test: each exactly once, README current), Engineer tab 🧭 Learn with ✔ progress (45 core steps + extras), "Next" button, Lab buttons that open the experiment, a tick at the end of every lesson, the Lab list grouped by stage. docs/learn/README.md for GitHub.
- 1 · Instant retry (Play only): a crash puts the drone back on the ground at a safe spot from 2 s before the crash, 2 s later ("💫 Oops! Back at a safe spot"); open world, terrain and courses; the Adventure trail keeps its own checkpoints; Engineer mode keeps the crash (tested).
- 2 · Juice: ring bursts, coin/star sparkles with "+1"/"+10 ⭐", finish confetti with "FINISHED!"/"NEW BEST!", crash puff + dizzy stars + screen shake, a happy flip on finishing, speed lines above 5 m/s; events travel as `fx` in the snapshot. Background music not added.
- 5 · 🏫 Flight school: first card in the Scenes picker ("start here"): four rings (straight, sideways, up, down) then land on the glowing pad to finish. Checked in the browser: ring burst, finish + new best, retry countdown, shake, respawn, 0 page errors.

## 🗺 World map + 🪙 hangar shop (2026-12-06)
- Play starts at Normal speed (4 m/s), once per page load.
- 3 · World map: the Scenes picker now shows five worlds of levels (Flight school 3, Ring racing 3, Chase 3, Adventure trail 8, Deliveries 1 = 54 ★). Stars come from each game's own saved results (race times with ★★/★★★ times per track, chase %, trail chapter stars, parcels delivered), so only flying earns them, never the autopilot. Worlds open at 4 / 8 / 12 / 18 ★, or as soon as they hold a star. The first level without a star pulses as "Next". Free play (free fly, open world, house, forest, hills, places, light show, friends) stays always open. The race HUD says which star you're on course for and shows the stars at the finish.
- 4 · Hangar shop: a wallet (data/wallet.json) earns 🪙 from open-world coins (+1), landmark stars (+10, once each) and every new ★ (+10). 15 looks to buy in 4 slots (5 paints, 5 hats, 3 trails, 2 glows) plus a free default in each, try-on before buying, with a showroom camera in front of the drone. Looks only: the physics never changes.
- Checked in the browser at 1366/1536/1920: the map fits without scrolling; flight school from the map, 22.9 s = ★★, "+20 coins for 2 new ⭐", party hat bought (60 -> 30 🪙), gold paint "Need 30 more", rainbow trail in flight, 0 page errors. An earlier test lap had written flight_school 31.34 s into data/race_best.json: removed; this run's files were restored afterwards.


## 💡 Why cards, 🔧 Fix the drone, 🧩 Code the drone, 🪪 licences (2026-12-06, ideas 2, 1, 3, 6)
- 💡 Why cards: after a hand-flown race, a crash (Play) or a coded flight, one card with a fact worked out from that flight: stopping distance v²/(2·g·tan 25°) from your top speed, how far you tipped, how far from the ring centres you went, which leg was slowest; 💦 / ⬇ / 💥 for crashes; 🐞 / 🔁 / ✂ / 🧠 for programs. Cards rotate between tries; each links a lesson for grown-ups.
- 🔧 Fix the drone (world 4, 12 ★): four drones with one controller setting wrong. Wobbly (attitude gain 24: shakes; 2: sways slowly), lazy (position gain 0.15: never arrives; 2.5: overshoots), blown away (no wind memory in 8 m/s wind), too heavy (it thinks it weighs 1.0 kg with a 0.5 kg parcel on). Slider, then 🧪 test flight (take off, fly 5 m, hold 8 s, judged on truth), result with ⬆/⬇ hint and a graph. ★★★ if fixed on the first try that moved the slider.
- 🧩 Code the drone (world 3, 8 ★): five ring levels (straight, corner, up and over, square, stairs) built from 12 blocks incl. nested 🔁 repeat; ★★ at par, ★★★ at the shortest program. A program's lap never becomes a race best time.
- 🪪 Licences: Student pilot, Pilot, Drone engineer, Autopilot designer = every level of their worlds with a ★, each tied to a learning-path stage (shown on the 🧭 Learn page too); announced once. The map now has 7 worlds, 81 ★.
- Checked in the browser at 1366/1536/1920: the map fits without scrolling; the square built with the blocks (repeat 4 × [forward 4, turn left]) flew it for ★★★ + the 🧠 card; lazy drone failed broken ("never got there"), passed at 1.0 ("there in 2.4 s, 0.08 m past", ★★★); a first_flight lap gave the "It moves by tipping over (24°)" card; 0 page errors. Fixed on the way: the lesson panel was clipped on the left, clicking a new Repeat's name un-selected it, and code/fix starts didn't send the course to the browser (no rings drawn). Real data files backed up and restored.
- Tests: 619 passed, 27 skipped (16 new in test_lessons.py).

## Simpler screens + keeping it healthy (2026-12-06)
- 💡 Why cards now show two short sentences (≤ 25 words, was ~30-55); the full story and the "try this" line are behind 🤔 Why?.
- ⌨ The key / controller help under the big buttons shows for the first 3 take-offs only, then hides; ⚙ menu → "Key help" brings it back.
- Free play in Play lost the engineering places (CMAC field, the map from survey photos): still in 🔧 Engineer.
- 🧩 / 🔧 levels: the big prompt says what to do there ("Build your program on the left, then press ▶ Run", "Move the slider, then press 🧪 Test flight").
- Game saves go through `backend/games/saves.py`; `DRONELAB_SAVE_DIR` moves them. code_best.json and fix_best.json were missing from .gitignore: added.
- `scripts/ui_check.sh`: the browser checks are now in the repo (own server on port 5179, saves in external/ui-check/saves, so a real player's files are never touched): map at 1366/1536/1920, licences, the square built with blocks (★★★), the lazy drone fixed, a race with its why card, key help, page errors. 34/34 pass.
- `scripts/ui_check.sh soak 15`: 15 minutes of fly-me-there round the open world. Page heap 36 -> 36 MB (saw-tooth 17-61 = garbage collection), server 110 -> 117 MB and flat for the last 8 min, frame rate steady (4.4 -> 4.3 fps in software rendering: the trend matters, not the number), 0 page errors. No leak found.
- `backend/autonomy/live.py` (2,113 lines) -> package `live/`: core.py (590: state, 50 Hz loop, commands, snapshot) + mixins courses / outdoors / racing / adventure / play + consts. Methods moved verbatim (checked by script). One slip caught by the tests: two imports INSIDE methods (`from .flyover`, `from .cropmap`) needed `..` like the top-level ones.
- CLAUDE.md 53 KB -> 5 KB: rules, commands and the phase line stay; the per-subsystem notes moved to docs/dev-notes.md.
- Tests: 621 passed, 27 skipped; browser checks 34/34 on the split code; the real save files unchanged.
