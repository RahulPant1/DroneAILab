# 🧭 Learning path

The lessons are numbered in the order they were built. This is the order to **learn** them: six stages,
from how a drone flies to the real autopilot. In the app: 🔧 Engineer → 🧭 Learn (ticks are saved there).

For each step: read the lesson, write down what you expect, run the Lab experiment and compare,
try it in the app, then answer the lesson's self-check without looking. *Extra* steps are fun, not required.

## 1 · 🚁 How a drone flies

You'll be able to explain thrust-to-weight, why tilting moves a drone sideways, and design a drone that hovers at about 50 % throttle.

- [Thrust and hover](01-thrust-and-hover.md): 🔧 Engineer → Fly → watch the motor bars while it takes off
- [Experiment: Thrust and take-off](03-exp-thrust-and-takeoff.md): Lab 1
- [Experiment: Mass vs required thrust](04-exp-mass-and-thrust.md): Lab 2
- [Roll, pitch and yaw](02-roll-pitch-yaw.md): 🔧 Engineer → Fly → fly with W/A/S/D and watch roll and pitch in Telemetry
- [Experiment: Roll, pitch and yaw](05-exp-roll-pitch-yaw.md): Lab 3
- [Batteries and building your own drone](16-battery-and-builder.md): 🔧 Engineer → Fly → 🛠 Build your own drone…
- [Rings race: racing tips](10-rings-race.md): 🎮 Play → 🎬 Scenes → 🏁 Race rings · *extra*
- [The Adventure Trail: learning to navigate, one chapter at a time](40-adventure-trail.md): 🎮 Play → 🎬 Scenes → 🗺 Adventure trail · *extra*
- [Flight videos: telemetry, HUDs and sensor films](38-flight-videos.md): ⏺ Rec, bottom left of the 3D view · *extra*

## 2 · 🎛 Control: making it go where you want

You'll be able to tune a PID controller, read a step response, and explain why a controller that plans ahead wins at speed.

- [Experiment: PID tuning (step response)](06-exp-pid-tuning.md): Lab 4 · 🔧 Engineer → Fly → Drone Studio → Advanced (PID gains)
- [Experiment: Wind](07-exp-wind.md): Lab 5 · 🔧 Engineer → Fly → Wind slider
- [Agile flight: smooth trajectories and controllers that keep up](21-trajectories.md): Lab 11 · 🎮 Play → 🎬 Scenes → ♾️ Figure eight, then the autopilot in 🔧 Fly → Race
- [System identification: measure your drone, then retune](48-system-identification.md): Lab 26
- [Model predictive control: a controller that plans ahead](49-model-predictive-control.md): Lab 27

## 3 · 🧭 Knowing where you are

You'll be able to explain why a drone only guesses its position, and how GPS, compass, camera and the Kalman filter combine.

- [Experiment: Sensor noise (truth vs estimate)](08-exp-sensor-noise.md): Lab 6 · 🔧 Engineer → Fly → Sensors on: watch the see-through ghost drone
- [The Kalman filter (EKF): how autopilots really know where they are](24-kalman-filter.md): Lab 12
- [Calibrating the compass and the accelerometer](43-sensor-calibration.md): Lab 22
- [Vibration and gyro filters: the first thing to fix on a real build](25-vibration-and-filters.md): 🔧 Engineer → 🩺 Logs (gyro spectrum)
- [Real ground: hills, real places, and a world that looks like outside](29-terrain-and-scenery.md): 🎮 Play → 🎬 Scenes → 🏔 Hills: height above home vs above the ground
- [The open world: learning to navigate](34-open-world-navigation.md): 🎮 Play → 🎬 Scenes → 🌍 Open world: turn the GPS off
- [Flying without GPS: visual odometry](33-visual-odometry.md): Lab 16 · 🎮 Play → 🎬 Scenes → 🌍 Open world → 👁 optical flow
- [Loop closure: "I've been here before!"](35-loop-closure.md): Lab 17
- [Night, fog and rain](39-night-fog-rain.md): Lab 19 · 🌦 Weather in the top bar
- [GPS spoofing: noticing a fake GPS, and staying safe](47-gps-spoofing.md): Lab 25

## 4 · 🤖 Autonomy: let it fly itself

You'll be able to plan a route round obstacles, map a room, follow a target and land on a marker, with the drone deciding.

- [Experiment: Missions and obstacle avoidance](09-exp-missions.md): Lab 7 · 🔧 Engineer → Fly → Course + autopilot
- [Sense and avoid: flying without a map](15-sense-and-avoid.md): 🔧 Engineer → Fly → Lidar
- [Autonomous exploration: let the drone map an unknown place by itself](26-exploration.md): Lab 13 · 🎮 Play → 🎬 Scenes → 🏠 A house
- [Over or around? Height, 3D sensing and the energy of climbing](31-flying-over.md): 🔧 Engineer → Fly → Explore → click the ground to send it
- [Sense and avoid: flying with no map](42-sense-and-avoid.md): Lab 21 · 🎮 Play → 🎬 Scenes → 🌍 Open world → Fly me there with 👁 Eyes only
- [Following a moving target: see it, track it, keep up](41-following-a-target.md): Lab 20 · 🎮 Play → 🎬 Scenes → 🎯 Chase
- [Precision landing: finding the pad with a camera](18-precision-landing.md): Lab 9
- [Surveys: mapping a field from the air](17-survey.md): Lab 8
- [Crop-health maps: from photos to "go and look here"](20-crop-health.md): Lab 10
- [Real-world vision models on a laptop: depth from one camera, and photos to a 3D map](32-real-world-vision.md): Lab 14, Lab 15
- [Drone light shows: who goes where?](37-light-show.md): Lab 18 · 🎮 Play → 🎬 Scenes → ✨ Light show
- [Formation flight (multi-drone)](11-formation-flight.md): 🎮 Play → 🎬 Scenes → 🦆 Friends · *extra*
- [Delivery missions: payload, energy and rules](36-delivery-missions.md): 🎮 Play → 🎬 Scenes → 📦 Deliveries · *extra*
- [The AI mission planner: plain English in, a checked flight plan out](19-ai-mission-planner.md): 🔧 Engineer → Fly → Course: farm → 🧭 Mission planner · *extra*
- [Voice commands: talk to the drone](27-voice-commands.md): 🎙 Talk · *extra*

## 5 · 🛰 The real autopilot: ArduPilot

You'll be able to fly ArduPilot's simulator, read a flight log, inject a fault, set parameters, write a Lua script, and understand the radio link and the flight controller's timing: the same software as on a Pixhawk.

- [Real autopilot software: ArduPilot SITL](12-ardupilot-sitl.md): 🔧 Engineer → Fly → 🛰 ArduPilot panel
- [Reading flight logs: the 🩺 log doctor](14-flight-logs.md): 🔧 Engineer → 🩺 Logs
- [Before and after the first real flight: the pre-flight check and the hardware checks](30-preflight-and-hardware-checks.md): 🔧 Engineer → 🩺 Logs → pre-flight check
- [Fault injection: break the real autopilot on purpose](13-fault-injection.md): 🔧 Engineer → Fly → 🛰 ArduPilot panel → faults
- [Fly it a hundred times: robustness by Monte Carlo](46-monte-carlo-robustness.md): Lab 24
- [From the simulator to your real drone: the digital twin and the starting parameter file](28-digital-twin.md): 🔧 Engineer → Fly → 🛠 Build your own drone… → 🛰 Fly its twin
- [Offboard control: your code flies a real autopilot](22-offboard-ardupilot.md)
- [The companion computer: perception next to the autopilot](23-companion-computer.md)
- [Your own code on the flight controller: Lua scripts](44-onboard-lua-scripts.md)
- [The radio link: MAVLink bytes, range, bandwidth and signing](45-radio-link-mavlink.md): Lab 23
- [Flight-controller timing: loops, a scheduler, and a late loop](50-flight-controller-timing.md): Lab 28

## 6 · ✈ Beyond the quadcopter

You'll be able to compare planes, VTOL and multirotors, and explain how many drones share the sky safely.

- [Sharing the sky: Remote ID and deconfliction](51-remote-id-and-deconfliction.md): Lab 29
- [Fixed-wing and VTOL: flying on a wing](52-fixed-wing-and-vtol.md): Lab 30
