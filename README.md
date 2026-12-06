# DroneLab AI

**A drone-engineering lab that runs on one laptop, offline.** Fly a quadcopter simulator I wrote from scratch, then put the *real* ArduPilot autopilot next to it: same commands, side-by-side charts, and a fault-injection lab that breaks ArduCopter on purpose and checks that its failsafes do the right thing.

[![CI](https://github.com/RahulPant1/DroneAILab/actions/workflows/ci.yml/badge.svg)](https://github.com/RahulPant1/DroneAILab/actions/workflows/ci.yml)
![Python 3.12](https://img.shields.io/badge/python-3.12-blue) ![TypeScript](https://img.shields.io/badge/TypeScript-React%2019%20%2B%20Three.js-blue) ![ArduPilot](https://img.shields.io/badge/ArduCopter-4.7.3%20SITL-orange) ![License](https://img.shields.io/badge/license-Apache%202.0-green)

![Architecture](docs/images/architecture.svg)

## Highlights

**1. My own flight stack, from physics up.** 6-DOF rigid-body physics at 500 Hz (NumPy), a cascaded PID controller (position → velocity → tilt → body rate, 250 Hz), simulated noisy IMU/GPS/barometer/compass with a complementary-filter estimator, wind and gusts, a GPS-loss failsafe, a LiPo battery model (voltage sag, less thrust as it drains, battery failsafe), waypoint missions with A* and potential-field obstacle avoidance, **sense-and-avoid with a simulated lidar** (it maps unknown obstacles and replans), multi-drone formation flight, and a **Drone Builder** that turns real-world parts into flight time and flies the result. All in the browser in 3D.

**2. The real ArduPilot, flying next to it.** ArduCopter 4.7.3 built from source and run in SITL (software-in-the-loop: the same flight code that runs on a real flight controller). DroneLab talks to it over MAVLink: take-off, fly-to, mission upload, return-to-launch, and a live comparison of both autopilots doing the same job. QGroundControl can join the same flight.

![ArduPilot vs DroneLab step response](docs/images/step-compare.svg)

**3. Fault injection on the real autopilot.** 11 scenarios: GPS loss, GPS glitch, GPS spoofing, weak and dead motors (quad and hexa), radio loss, low battery, gusty wind, compass failure, geofence breach. Each run takes off, injects the fault with SITL's `SIM_*` parameters, records every mode change and message, compares where the EKF *believes* the drone is with where it *really* is, and judges the outcome.

| Result | |
|---|---|
| **Safety checks** | **8 / 8 passed**: e.g. radio loss → RTL in 1.1 s and landed 0.0 m from home; GPS loss → EKF failsafe → LAND; geofence → RTL |
| **Known limitations** | **3 / 3 reproduced**: a steady 20 m GPS offset is *believed* (the drone really flies 20 m off course); a quad with a dead motor falls in 1.7 s; a default-tuned hexa survives ~20 s but loses heading control |

Full report with a chart per fault: [docs/results/fault-injection.md](docs/results/fault-injection.md).

**4. A flight-log doctor with a local AI.** Open any ArduPilot `.BIN` log, from the simulator or **uploaded from a real drone**: it runs the checks a flight-test engineer would (vibration, EKF innovation ratios, GPS quality, attitude/altitude/position tracking, motor balance and saturation, battery, failsafes) and a local Gemma model writes a debrief: *what happened, most likely cause, what to check next*. The model sees only the summary, and every number it writes is checked against the data. [Example on a GPS-spoofing flight](docs/results/log-doctor-example.md).

**5. Farm surveys, precision landing and an AI mission planner.** Type *"Survey the north field, then land on pad B"*: a local Gemma model turns it into a task list (only names from the farm map, never coordinates), and code plans a lawnmower survey from the camera footprint and overlap, routes around tall buildings and no-fly zones with A*, and checks altitude, geofence, no-fly zones and battery before you can press Fly. The same plan flies in DroneLab **or uploads to real ArduPilot as an AUTO mission**: both covered 100 % of the field ([comparison](docs/results/survey-compare.md)). The landing uses a simulated down camera that finds the pad's marker: **0.31 m average miss vs 1.61 m on drifting GPS alone** (8 runs). After a survey, the photos are stitched into a **crop-health (NDVI) map**, problem patches are found automatically (every planted patch found in 24 test runs, 1 false alarm) and the local AI writes the farmer's report.

| You say (real local model) | Result |
|---|---|
| "Map the east field from 12 m and hover over the gate for 10 seconds" | ✅ survey at 12 m → hover 10 s → home |
| "Check the orchard at 25 m, then fly over the horse paddock" | ⚠️ paddock left out: no-fly zone |
| "Fly to the school and back" | ❌ not on the map |
| "Survey all three fields at 8 m" | ❌ battery: ~79 % of the pack, too little reserve |

**6. Agile flight: smooth trajectories, two controllers, and offboard control of ArduPilot.** A minimum-snap trajectory through race rings (checked against an independent open-source solver), flown with velocity/acceleration feedforward by the cascaded PID or by a **geometric (SE(3)) controller**, then **streamed to real ArduCopter in GUIDED mode** (position + velocity + acceleration over MAVLink). Figure eight, 8 rings, 30° max tilt, measured on ground truth ([full table](docs/results/agile-compare.md)):

| Who flies it | Lap | Off the planned path |
|---|---|---|
| DroneLab waypoints (no plan) | 23.5 s | 0.08 m |
| DroneLab trajectory + PID feedforward | 14.7 s | 0.20 m |
| DroneLab trajectory + geometric controller | 14.7 s | **0.03 m** |
| ArduCopter 4.7, our trajectory streamed (pos + vel + accel) | 14.9 s | 0.14 m |
| ArduCopter 4.7, its own AUTO planner through the same rings | 27.6 s | 0.07 m |

**Companion computer:** DroneLab's camera and lidar perception also runs as a **separate process** on ArduPilot's second MAVLink port (like a Jetson or Raspberry Pi), sending `LANDING_TARGET` and `OBSTACLE_DISTANCE`. ArduPilot's own precision landing then landed **0.06 m** from the pad instead of 1.82 m, and its BendyRuler planner went **round** a wall it otherwise flew straight through ([results](docs/results/companion.md)).

Found along the way: ArduPilot's GUIDED input shaper has a 5 m/s³ jerk limit (`PSC_NE_JERK`), and a plan above it diverges by metres. And our simple estimator's accelerometer tilt correction is fooled in long banked turns, which led to the Kalman filter below.

**A Kalman filter (EKF), checked against ArduPilot's EKF3 on the same sensor data.** DroneLab's new 12-state error-state EKF fuses GPS velocity, learns the gyro bias and rejects outliers with EKF3's 5-sigma innovation gates. Same flight, same noise (Lab experiment 12): the figure eight goes from 6/8 to **8/8 rings**, and a 5 m GPS glitch moves the drone **0.3 m instead of 8.9 m**. Then real ArduCopter was flown with `LOG_REPLAY = 1` and its raw IMU/GPS/baro/compass inputs were fed through our filter ([results](docs/results/ekf-compare.md)). Both rejected the glitch. A sudden gyro bias showed where EKF3's extra machinery pays: it never got lost, while ours did with the same slow tuning.

**Autonomous exploration: dropped into an unknown place, it maps it alone.** A log-odds lidar map that knows what it hasn't seen, frontier exploration, a **Dynamic Window Approach** local planner that tracks people walking past, and **lidar SLAM** (scan matching into the EKF) for flying without GPS. 42 flights in a building and a forest ([results](docs/results/exploration.md)): DWA had 1 crash in 24 runs (a 2 cm graze by a walking deer), against 4 in 12 for chasing the path. Without GPS, the motion sensors alone were metres off and crashed; **with scan matching, 0.10 m mean error** in the building. **📍 Click the ground** and it finds its own way there, in any scene, without being given a map. Watch it live in the Fly view (🗺 Explore): its map fills in on the floor while it flies. The ideas behind ROS 2's Nav2 and slam_toolbox, in NumPy, with no ROS install.

**Voice commands, everywhere in the app.** Press 🎙 and say *"take off"*, *"go left 3 metres"*, *"race the figure eight with the autopilot"* or *"explore the building without GPS"*. Speech becomes text with an offline Whisper model on the CPU. Fixed phrases run instantly; anything else goes to the local Gemma model, which can only pick actions and names that exist right now. Code checks every number, anything that flies a route waits for *"go"*, and *"stop"* always wins. Nothing leaves the laptop.

**From the simulator to your real drone.** A 🛠 Drone Builder design becomes a **digital twin** on real ArduCopter (a SITL frame model with its mass, thrust margin and battery), plus a **starting parameter file** to load on the real flight controller: frame, battery failsafes, radio-loss and EKF failsafes, geofence, and gyro filters and acceleration limits for the prop size from ArduPilot's own tuning table. Every name, value and type is checked by booting ArduPilot 4.7 and reading it back; several common names changed in 4.7 and would be silently ignored. In the twin, ArduPilot hovered at 40.5 % throttle against the 42 % predicted, came home on radio loss and on low battery, and passed AUTOTUNE ([results](docs/results/twin.md)).

**Real ground, and checks before and after the first flight.** The 3D view now has grass, sky, trees and the sun's shadow (🌳 Realistic / ▦ Simple), and 🏔 **terrain** that is real for the physics too: altitude is measured from home like a barometer, so flying at 10 m toward a 22 m ridge ends on the hillside. A real place can be downloaded once from open elevation and satellite data (`python -m backend.terrain_fetch`) and flown offline. A ✈ **pre-flight check** reads a parameter file (or a log's parameters) for missing calibrations, failsafes, an RTL switch and out-of-date names. The 🩺 log doctor gained real-hardware checks: compass interference from the motors, motors fighting on yaw, wobble and battery sag per cell, with a "fix these first" list. On ArduCopter SITL with each fault built in, a compass next to the power wires read 134 % (❌) and rate gains ×3.5 wobbled 0.49° at 23 Hz (❌), against 0 % and 0.01° clean ([results](docs/results/hardware-checks.md)).

**Real-world vision models, on the laptop's CPU.** Two tools real drone engineers use, graded against the simulator's truth. **Depth Anything V2** (an AI model, Apache-2.0) guesses depth from one camera picture; the drone turns its unit-less guess into metres using the ground in view (its height and tilt are known), and refuses when a wall fills the picture. That happens only close up, so "can't tell" = brake. Its depth pictures came out about 5 % off, the obstacle distance about 0.3 m off. **COLMAP** turns survey photos into a 3D map: 50 photos of the hill valley → **30,809 points in about a minute**, each photo placed **0.42 m** from the truth although its GPS tag was 2 m off, ground heights **0.40 m** off (0.04 m with RTK tags). The map is saved as a terrain you can fly. Lab experiments 14 and 15, plus a depth picture of your own photo.

**🌍 An open world to learn navigation in.** An endless countryside generated from a seed (the same every time): roads, villages, patchwork farms, forests, lakes and six landmarks (a windmill, a lighthouse on an island, a castle, ...). Trees and houses are solid, water is wet, the 200 m leash from home is lifted, and a sport mode flies at up to 12 m/s. A compass tape, a minimap and "find the landmark" quests teach heading, bearing and distance.

**👁 Flying without GPS: visual odometry.** A 64 × 64 downward camera and a rangefinder: phase correlation measures how far the ground slid (to 0.05 pixel), the gyro removes the tilt, and the EKF takes it as a velocity (optical flow, like ArduPilot) or a position against a keyframe. No GPS, a gusty 2 m/s wind, one minute: dead reckoning was **95 m** off, optical flow **0.14 m**, keyframe VO **0.02 m**; 0.1 % drift around an 80 m square. A plain carpet gives it nothing (and it knows); over a lake it confidently tracks the ripples and drifts away with them. Lab 16, and live in the Fly view.

**🔁 Loop closure: "I've been here before!"** Every 1.5 m the drone keeps a little north-up map tile of the ground; back over ground it has seen, it matches the view with the old tile (real revisits score 11-35, different places 3-5), and a pose graph spreads the correction back along its remembered path. No GPS, two laps of a 200 m loop: **1.40 m** off at the end without it, **0.07 m** with it (320 m loop: 2.42 → 0.10 m). Lab 17, and live: watch the remembered path bend into place.

**📦 Delivery missions.** A game in the open world with real drone limits: each job comes with a pre-flight check (payload limit, battery for the whole trip with a 25 % reserve, wind), parcels really add weight to the physics (hover power ∝ mass^1.5: 152 W empty, 165 W with 0.3 kg; at 0.6 kg the autopilot can't hold height and sinks), village centres are no-fly zones, and you shouldn't fly low over houses. 🚁 Fly me there plans round the zones and 15 m over every roof. Also: open-world travel (click the map: safe height, straight there, down), 🪙 coins and ⭐ stars, speed modes.

**✨ Drone light shows.** Up to 50 drones with coloured lights draw hearts, stars, a smiley, any word you type or your own drawing in the night sky. Changing picture safely is an assignment problem: the Hungarian algorithm (least total squared distance) with straight, synchronised minimum-jerk moves never crosses paths (CAPT), while "each spot grabs the nearest drone" does. ❤️ → ⭐ with 30 drones: smart 0 collisions (closest 1.38 m), greedy 2; 50 drones random: 16 collisions. Lab 18.

**🎬 Flight videos.** ⏺ Rec records the 3D view (with the open sensor views painted in) and the telemetry; ffmpeg turns it into an MP4, a HUD video (telemetry bar, scene, events like "Delivered!") and a DJI-style telemetry .SRT; GIFs and timelapses on request. Lab experiments 9, 13, 14 and 16 come with sensor films (landing camera, the map being built, camera + AI depth, the flow camera), and any set of Lab pictures can be saved as a video.

**🌦 Night, fog and rain.** For your eyes and for the sensors: in the dark the cameras turn up their gain and the noise with it, a light under the drone helps but fades with distance squared, fog washes out contrast as e^(-3.9 d / V) and shortens the lidar, rain streaks the cameras and makes the lidar see raindrops. No-GPS hover on optical flow, 40 s: day 0.12 m, night 41 m, night with the light at 3 m 0.10 m, at 10 m 31 m. Lab 19.

**🧰 Drone software from the inside (Labs 22-30).** Compass and accelerometer calibration (ellipsoid fit, compassmot; checked on ArduPilot's calibration rig). Onboard Lua scripts on ArduCopter. MAVLink 2 written byte by byte, a radio-link model, the lost-link failsafe and message signing (on ArduCopter: a stranger's unsigned LAND is obeyed, then ignored once signing is on). Robustness by Monte Carlo (a slalom passes 42 % of the time with a 0.4 m margin, 98 % with 1.2 m; GPS drift matters most). GPS spoofing detection, defensive and simulated: a careful spoofer leads the drone 28 m away while it believes it never moved, and only an optical-flow cross-check catches it. System identification and retuning (hover sag 0.96 → 0.01 m on a heavier build). An MPC that sees corners coming (8 m/s square: 0.19 m behind the reference, against 8.3 m for the PID cascade). A flight controller's CPU and scheduler: on a busy F4, ArduPilot's time budget keeps the 400 Hz loop on time while telemetry slows to 28 messages a second. Remote ID messages and deconfliction: filed plans gave 0 losses of separation, but a drone that files and broadcasts nothing defeats both layers. Fixed-wing and VTOL flight: 1 km and back cost a plane 1.9 Wh and a quadplane 9.3 Wh, against an estimated 13-18 Wh hovering on rotors.

**Motor vibration and the notch filter.** ArduPilot SITL shakes the gyro at each rotor's spin rate. DroneLab's log doctor runs an FFT on the batch-sampler data, finds the peak (192 Hz) and recommends a harmonic notch. Flown again: 80 Hz low-pass + notch leaves **0.12 deg/s** of motor noise with **3.1 ms** of gyro delay, against 0.28 deg/s and 12 ms for ArduPilot's default 20 Hz low-pass ([results](docs/results/vibration.md)).

**7. Tested like flight software.** On every push, GitHub Actions runs the test suite, builds the web app, **compiles ArduCopter and flies it**: a full mission, the DroneLab panel, an offboard trajectory, and all 11 fault scenarios.

**8. A local AI tutor.** Ask questions about any run; a local Gemma model (Ollama, no cloud) answers from that run's measured metrics, labels each claim as measured or hypothesis, and flags any number that isn't in the data. Its suggested experiments are schema-validated and never run without a click.

## What this project demonstrates
| Area | Where |
|---|---|
| Flight dynamics, control (cascaded PID, geometric SE(3) with feedforward), state estimation | [backend/sim/](backend/sim/) |
| Minimum-snap trajectory generation (gates, time allocation, limit fitting) | [backend/autonomy/trajectory.py](backend/autonomy/trajectory.py), [agile.py](backend/autonomy/agile.py) |
| Autonomous exploration: log-odds mapping, frontiers, DWA with moving-obstacle tracking, lidar scan-matching SLAM | [backend/autonomy/explore.py](backend/autonomy/explore.py), [results](docs/results/exploration.md) |
| State estimation: error-state EKF, innovation gates, replay of ArduPilot's EKF3 inputs | [backend/sim/ekf.py](backend/sim/ekf.py), [backend/sitl/ekf_replay.py](backend/sitl/ekf_replay.py), [results](docs/results/ekf-compare.md) |
| Vibration analysis (FFT of batch-sampled gyro), filter delay vs noise, notch recommendation | [backend/logdoctor/spectrum.py](backend/logdoctor/spectrum.py), [backend/sitl/vibration.py](backend/sitl/vibration.py), [results](docs/results/vibration.md) |
| Companion-computer split (perception process -> LANDING_TARGET / OBSTACLE_DISTANCE -> ArduPilot) | [backend/companion/](backend/companion/), [results](docs/results/companion.md) |
| Offboard control of ArduPilot (GUIDED, SET_POSITION_TARGET_LOCAL_NED) | [backend/sitl/offboard.py](backend/sitl/offboard.py), [results](docs/results/agile-compare.md) |
| Path planning (A*, potential fields), lidar sense-and-avoid with replanning, multi-agent avoidance | [backend/autonomy/](backend/autonomy/) |
| Survey planning (camera footprint, overlap, coverage), task plans with safety checks, AI mission planner | [backend/autonomy/survey.py](backend/autonomy/survey.py), [plan.py](backend/autonomy/plan.py), [backend/ai/mission_planner.py](backend/ai/mission_planner.py) |
| Vision-based precision landing (rendering, marker detection, pixel-to-ground geometry) | [backend/autonomy/precland.py](backend/autonomy/precland.py) |
| Multispectral (NDVI) mapping: orthomosaic from geotagged photos, patch detection, AI report | [backend/autonomy/cropmap.py](backend/autonomy/cropmap.py), [backend/ai/crop_report.py](backend/ai/crop_report.py) |
| Battery model, propulsion sizing (momentum theory), flight-time estimation | [backend/sim/battery.py](backend/sim/battery.py), [backend/sim/builder.py](backend/sim/builder.py) |
| ArduPilot SITL, MAVLink (pymavlink), mission protocol, failsafes | [backend/sitl/](backend/sitl/) |
| Fault injection and verification against ground truth | [backend/sitl/faults.py](backend/sitl/faults.py), [results](docs/results/fault-injection.md) |
| Flight-log analysis (DataFlash) + LLM debrief with number checking | [backend/logdoctor/](backend/logdoctor/) |
| Real-time 3D UI (React, Three.js, WebSocket) | [frontend/src/](frontend/src/) |
| Local LLM integration with grounding and validation | [backend/ai/](backend/ai/) |
| CI with hardware-free flight tests | [.github/workflows/ci.yml](.github/workflows/ci.yml) |
| Voice control: offline speech-to-text, fixed phrases + LLM action selection with schema enums, confirmation and stop rules | [backend/voice/](backend/voice/) |
| Click-to-go over obstacles: safe-height climb, or a 3D lidar + height map choosing around/over by energy | [backend/autonomy/flyover.py](backend/autonomy/flyover.py) |
| Terrain (hills, real places) in the physics + realistic 3D scenery | [backend/sim/terrain.py](backend/sim/terrain.py), [backend/terrain_fetch.py](backend/terrain_fetch.py), [frontend/src/World.tsx](frontend/src/World.tsx) |
| Pre-flight parameter check + log-doctor hardware checks (compass/motors, yaw fight, wobble, cells) | [backend/logdoctor/preflight.py](backend/logdoctor/preflight.py), [backend/sitl/hardware_check.py](backend/sitl/hardware_check.py), [results](docs/results/hardware-checks.md) |
| Digital twin + starting ArduPilot parameters from a design (checked against 4.7.3) | [backend/sim/apparams.py](backend/sim/apparams.py), [backend/sitl/twin.py](backend/sitl/twin.py), [results](docs/results/twin.md) |
| Teaching material: 52 lessons with self-checks, in a six-stage learning path | [docs/learn/](docs/learn/README.md) |

---

## Setup (once)
Developed on Ubuntu 22.04 (WSL2), Python 3.12 with [uv](https://docs.astral.sh/uv/), Node 22+.
```bash
git clone https://github.com/RahulPant1/DroneAILab.git && cd DroneAILab
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r backend/requirements.txt
cp .env.example .env
(cd frontend && npm install)
# optional, for Lab 14/15 (CPU only, ~130 MB): real-world vision models
uv pip install --python .venv/bin/python -r backend/requirements-vision.txt
.venv/bin/python -m backend.vision.depth --download
```

## Fly in the browser
```bash
./run.sh          # then open http://localhost:5174. Ctrl+C stops everything.
./run.sh --lite   # low memory: one Python server (~70 MB RAM) serves the built page
```
Click **Take off** (or press T), then hold W/A/S/D or the arrow keys (move), Space/Shift or R/F (up/down), Q/E (turn). One-press keys: T take off, L land, H hover, P pause, Enter = race again.
**🎮 Game controller** (Xbox, PlayStation, most USB/Bluetooth pads): plug it in and press any button. Left stick = up/down + turn, right stick = move (proportional, like a real drone remote in mode 2); A take off, B land, X stop, Y come home, LB/RB slower/faster.

**🧭 Where to start learning:** 🔧 Engineer → **🧭 Learn** puts the 52 lessons and 30 Lab experiments in six stages (how a drone flies → control → knowing where you are → autonomy → the real ArduPilot autopilot → beyond quadcopters), with a ✔ for each lesson you've mastered. Same list on GitHub: [docs/learn/README.md](docs/learn/README.md).

- **Courses in 3D:** pick a course (e.g. Box canyon) to put obstacles and waypoint rings in the world; fly it yourself, or pick a planner and press **▶ Fly mission**.
- **🏁 Rings race:** 6 tracks, a timer and best times (a game, great for kids). **🏫 Flight school** is the first level: four rings, then land on the glowing pad.
- **🗺 World map:** the games are levels in seven worlds (Flight school → Ring racing → Code the drone → Fix the drone → Chase → Adventure trail → Deliveries). Every level earns up to ★★★, and stars open the next world. **🏪 Hangar:** coins from the open world and from new stars buy looks for the drone (paint, hats, trails, lights); looks only, the flying stays real.
- **🧩 Code the drone:** five levels where you build a program from blocks (take off, forward 3, turn left, 🔁 repeat …) and press ▶ Run; fewer blocks = more stars. **🔧 Fix the drone:** four broken drones (wobbly, lazy, blown away, too heavy); move one controller slider, run a test flight, read the graph, try again. **💡 Why cards:** after a race, a crash or a program, one fact worked out from your own flight (e.g. how far it needs to stop from your top speed). **🪪 Licences:** Student pilot, Pilot, Drone engineer, Autopilot designer, each linked to a stage of the 🧭 learning path.
- **Play mode feels like a game:** crash and you're back at a safe spot 2 seconds later; rings burst, coins pop "+1", the drone flips when it finishes and sees stars when it crashes, and speed lines appear when you go fast.
- **🛩 Wingmen:** 1–4 drones fly in a V, line or column with you, each on its own autopilot; **🛡 avoid crashes** makes them dodge and break formation to get past obstacles.
- **Wind** and **📡 sensor noise** (live): a pink ghost shows where the drone *thinks* it is.
- **📡 Lidar** (live) and the **Lidar planner**: 72 laser beams map obstacles the drone doesn't know about; try the *Hidden walls* course.
- **🌾 Hillside farm** course: fields, buildings, no-fly zones and landing pads. **🧭 Mission planner**: say what to do (local AI) or build the task list by hand, check it, fly it (⏩ speeds up time), then open the **🗺 Field map** (crop health + 🤖 farmer's report); **🎯 Land on pad** with the down camera (picture-in-picture), or GPS only to compare.
- **🔋 Battery** and **🛠 Build your own drone** (Drone Studio panel): pick frame, motors, props and battery, see weight, thrust-to-weight and flight time, then fly it on its own battery until the low-battery failsafe brings it home.
- **Lab** tab (grouped by the learning path's stages): thirty guided experiments, from thrust, PID tuning and wind to missions, surveys, precision landing, agile flight, the Kalman filter, exploration, vision, light shows, sensor calibration, the radio link, Monte Carlo robustness, GPS spoofing, system identification, MPC, flight-controller timing, Remote ID and fixed-wing flight, with plots, explanations and "try next" ideas. **History** compares saved runs.
- **🩺 Logs** tab: the flight-log doctor (simulator logs, or upload a real drone's `.BIN`), with a 🤖 local-AI debrief.
- **💬 Assistant:** the local AI tutor (needs [Ollama](https://ollama.com) with a Gemma model; the app works without it).

## Real autopilot: ArduPilot SITL
```bash
./scripts/sitl_setup.sh                    # once: download ArduCopter 4.7.3 + build it (~1 GB in external/, no sudo)
./scripts/sitl.sh                          # fly it from the terminal with MAVProxy (Ctrl+C quits)
.venv/bin/python -m backend.sitl.fly       # scripted flight: take-off, fly-to, square mission, RTL + report
.venv/bin/python -m backend.sitl.faults --all   # the fault-injection lab (~7 min) -> docs/results/
.venv/bin/python -m backend.sitl.plan_flight --write   # the same field survey on DroneLab and ArduPilot -> docs/results/
.venv/bin/python -m backend.sitl.offboard --write      # stream a minimum-snap trajectory to ArduPilot (GUIDED) -> docs/results/
.venv/bin/python -m backend.sitl.companion_flight --write   # perception as a companion process: precision landing + avoidance
.venv/bin/python -m backend.sitl.ekf_replay --write         # our EKF vs ArduPilot's EKF3 on the same logged sensor data
.venv/bin/python -m backend.sitl.vibration --write          # motor vibration: FFT, notch recommendation, three filter setups
.venv/bin/python -m backend.sitl.twin --autotune --write    # your Builder design flown on ArduPilot + its parameter file
.venv/bin/python -m backend.terrain_fetch --lat -35.363261 --lon 149.165230 --name cmac   # a real place to fly over (offline afterwards)
.venv/bin/python -m backend.sitl.hardware_check --write    # do the log doctor's hardware checks catch real faults?
```
In the app: **Fly** tab → **🛰 ArduPilot** → Start. The real autopilot flies an orange drone next to yours (take-off, fly-to, square mission, return home), **📈 Compare** plots the same "fly 10 m north" on both autopilots, **🧪 Fault injection** runs any scenario live, and the 🧭 Mission planner's **Fly on ArduPilot too** uploads a farm plan to it as an AUTO mission.

Map ground station: `./scripts/qgc_setup.sh` once (QGroundControl 4.4.5, ~550 MB in `external/`; it needs `sudo apt install libgstreamer-gl1.0-0 libgstreamer-plugins-base1.0-0 libpulse-mainloop-glib0`), then `./scripts/qgc.sh`. If the 🛰 panel is running, QGroundControl joins the same flight.

Lessons: [12 · ArduPilot SITL](docs/learn/12-ardupilot-sitl.md), [13 · Fault injection](docs/learn/13-fault-injection.md), [14 · Flight logs](docs/learn/14-flight-logs.md), [17 · Surveys](docs/learn/17-survey.md), [18 · Precision landing](docs/learn/18-precision-landing.md), [19 · AI mission planner](docs/learn/19-ai-mission-planner.md), [20 · Crop-health maps](docs/learn/20-crop-health.md), [21 · Agile flight](docs/learn/21-trajectories.md), [22 · Offboard control + open-source to learn from](docs/learn/22-offboard-ardupilot.md), [23 · Companion computer](docs/learn/23-companion-computer.md), [24 · Kalman filter](docs/learn/24-kalman-filter.md), [25 · Vibration and filters](docs/learn/25-vibration-and-filters.md), [26 · Exploration](docs/learn/26-exploration.md), [27 · Voice commands](docs/learn/27-voice-commands.md), [28 · Digital twin and parameters](docs/learn/28-digital-twin.md), [29 · Terrain and scenery](docs/learn/29-terrain-and-scenery.md), [30 · Pre-flight and hardware checks](docs/learn/30-preflight-and-hardware-checks.md), [31 · Over or around](docs/learn/31-flying-over.md), [32 · Real-world vision models](docs/learn/32-real-world-vision.md), [33 · Visual odometry](docs/learn/33-visual-odometry.md), [34 · Open-world navigation](docs/learn/34-open-world-navigation.md), [35 · Loop closure](docs/learn/35-loop-closure.md), [36 · Delivery missions](docs/learn/36-delivery-missions.md), [37 · Light shows](docs/learn/37-light-show.md), [38 · Flight videos](docs/learn/38-flight-videos.md), [39 · Night, fog and rain](docs/learn/39-night-fog-rain.md), [40 · Adventure trail](docs/learn/40-adventure-trail.md), [41 · Following a target](docs/learn/41-following-a-target.md), [42 · Sense and avoid](docs/learn/42-sense-and-avoid.md), [43 · Sensor calibration](docs/learn/43-sensor-calibration.md), [44 · Lua scripts](docs/learn/44-onboard-lua-scripts.md), [45 · Radio link + MAVLink](docs/learn/45-radio-link-mavlink.md), [46 · Monte Carlo robustness](docs/learn/46-monte-carlo-robustness.md), [47 · GPS spoofing](docs/learn/47-gps-spoofing.md), [48 · System identification](docs/learn/48-system-identification.md), [49 · MPC](docs/learn/49-model-predictive-control.md), [50 · Flight-controller timing](docs/learn/50-flight-controller-timing.md), [51 · Remote ID and deconfliction](docs/learn/51-remote-id-and-deconfliction.md), [52 · Fixed-wing and VTOL](docs/learn/52-fixed-wing-and-vtol.md). Ideas for real hardware, waiting for a decision: [docs/discuss-later.md](docs/discuss-later.md). Analyse a log from the terminal: `.venv/bin/python -m backend.logdoctor.analyze path/to/log.BIN`.

## Tests
```bash
.venv/bin/pytest                                                  # ~620 tests, no ArduPilot needed
uv pip install --python .venv/bin/python -r backend/requirements-dev.txt   # optional: the min-snap cross-check
DRONELAB_SITL=1 .venv/bin/pytest -q backend/tests/test_sitl.py backend/tests/test_companion.py backend/tests/test_ekf.py backend/tests/test_vibration.py backend/tests/test_twin.py backend/tests/test_preflight.py backend/tests/test_faults.py backend/tests/test_logdoctor.py   # real ArduCopter flights
(cd frontend && npm run build)                                    # type-check + build
scripts/ui_check.sh                                               # Play in a headless browser (own server + scratch saves)
scripts/ui_check.sh soak 15                                       # 15 min of flying: frame rate + memory trend
```

## Terminal tools
```bash
.venv/bin/python -m backend.cli hover --alt 2     # take off and hover at 2 m, with a text plot
.venv/bin/python -m backend.cli mission --scenario box_canyon --planner astar
.venv/bin/python -m backend.cli presets           # drone presets
.venv/bin/python -m backend.vision.photogrammetry             # simulated survey -> COLMAP -> graded map
.venv/bin/python -m backend.vision.photogrammetry --photos DIR  # your own photos -> point cloud (.ply)
```

## Uninstall
Delete the folder. ArduPilot and QGroundControl live in its `external/` subfolder; the only things left behind are the shared download caches (`~/.cache/uv`, `~/.npm`).

## Project layout
```
backend/sim/        physics, controller, sensors, estimator, battery, drone builder, pilot, real-time runner
backend/autonomy/   missions, planners (A*, potential field, lidar), formation, farm site, surveys, task plans, precision landing, crop maps, trajectories
backend/sitl/       ArduPilot SITL: launch, MAVLink flight, panel bridge, offboard trajectories, fault lab, QGroundControl
backend/ai/         Ollama client, prompts, schema validation, assistant, AI mission planner
backend/logdoctor/  ArduPilot log reader, engineer's checks, LLM debrief
backend/vision/     ray-cast camera, Depth Anything (ONNX), COLMAP photogrammetry, optical flow / VO, loop closure
backend/experiments/ the Lab experiments          backend/games/  rings race
frontend/src/       React + Three.js UI           docs/learn/     52 lessons
backend/companion/  companion-computer process (camera + lidar perception -> MAVLink)
docs/PRD.md         the spec it was built to      PROGRESS.md     build log, measurements, what didn't work
```

## Honest limits
- DroneLab's physics is a clean rigid-body model: no blade-element aerodynamics or motor heating (the battery model adds voltage sag). ArduPilot's SITL physics is also simplified.
- The down camera is a simple rendered picture (flat ground, no lens distortion, blur or changing light), and the survey camera is assumed to be on a gimbal. On ArduPilot the plan lands on GPS (its precision landing needs a beacon or companion computer).
- The fault results are for ArduCopter 4.7.3 with **default** parameters in SITL; a real airframe needs its own tuning and testing.
- Simulation only, by design: there are no interfaces to real drones.

## License
Apache License 2.0, see [LICENSE](LICENSE). ArduPilot (GPLv3) and QGroundControl are downloaded and built locally by the setup scripts and are **not** part of this repository; [scripts/patches/](scripts/patches/) holds a 2-line change to ArduPilot (listen on 127.0.0.1 only), which is under ArduPilot's GPLv3.

Built with [Claude Code](https://claude.com/claude-code) as a pair-programmer: I set the goals, constraints and reviews; the build log in [PROGRESS.md](PROGRESS.md) records the decisions and measurements, including what didn't work.
