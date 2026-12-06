# 43 · Calibrating the compass and the accelerometer

**Big idea:** sensors fresh out of the box are a little wrong, and once they're bolted into a drone they're more wrong. *Calibration* means measuring exactly how wrong, so the flight controller can undo it. It's the first thing you do on every new build: Mission Planner and QGroundControl both have a **Calibrate** button for each sensor.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **22: Calibrate the compass and accelerometer**.

## 1 · Why the compass is wrong
A compass (magnetometer) measures the Earth's magnetic field: about 0.5 gauss (500 mG), pointing north and dipping into the ground. Inside a drone it also feels:

| What | What it does | ArduPilot fixes it with |
|---|---|---|
| 🔩 **Hard iron**: magnetised screws, the battery, the frame | adds a fixed extra field: an **offset** | `COMPASS_OFS_X/Y/Z` |
| 🧲 **Soft iron**: nearby steel that bends the field | stretches it more in some directions: a **squash** | `COMPASS_DIA_*`, `COMPASS_ODI_*` |
| ⚡ **Motor current**: the thick battery wires | a field that grows with the throttle | `COMPASS_MOT_*` (compassmot) |

## 2 · The calibration dance
Whichever way you turn the drone, the Earth's field has the same strength. So if you plot every reading in 3D, they should all lie on a **sphere** centred on zero. The Lab's red dots show what really happens: the sphere is **moved off-centre** (hard iron) and **squashed into an egg shape** (soft iron).

Calibrating = turning the drone through every direction (each of its six sides facing down, spinning on each), then fitting:
- a **sphere** (offsets only), or
- an **ellipsoid** (offsets + squash): the general shape *a x² + b y² + c z² + … = 1*, solved by least squares, then the matrix that turns the ellipsoid back into a sphere.

ArduPilot checks two things before it saves the result:
- **Coverage**: did you turn it on every side? Spun flat on a table, the readings make one ring, and a ring can't tell you how high the sphere's centre is. In the ArduPilot simulator, spinning flat got stuck at 5 % and never finished. DroneLab's fit on that same ring "worked", and was 500 mG wrong in the up-down direction.
- **Fitness**: how far the corrected readings are from a sphere (RMS, in mG). Worse than 16 mG (`COMPASS_CAL_FIT`): refused. Near the power wires, a sphere fit (offsets only) gives 42 mG: refused. The ellipsoid gives 3 mG.

**Compassmot:** props on, drone held down (or tied to something heavy), throttle raised slowly. The field change per amp gives `COMPASS_MOT_*`. ArduPilot reports the **interference** as a % of the Earth's field at full throttle: under 30 % is fine, 30-60 % is borderline, over 60 % means *move the compass* (a GPS mast puts it away from the wires). Ours: 81 % under the battery, 11 % on the mast.

## 3 · What a bad compass does in flight
The drone holds a spot in a 2 m/s wind while turning a full circle, then flies 18 m:

| Calibration (compass under the battery) | Compass wrong by (worst) | Wanders while turning |
|---|---|---|
| none | 174° | 3.5 m (the EKF's heading 47° off) |
| ellipsoid, no compassmot | 27° (only in flight: motor current) | 0.3 m |
| ellipsoid + compassmot | 7° | 0.2 m |
| none, with the simple complementary filter | 180° | **31 m**: it flies away |

Why does a wrong heading make it circle? To fix a position error the drone tilts toward the target. To work out which way to tilt, it uses its heading. If that's 60° off, every correction pushes 60° to the side, so it goes round the target instead of onto it: the famous **"toilet bowl"**. If it's more than 90° off, corrections push it *away*: a fly-away. The Kalman filter (lesson 24) helps by trusting the gyro and rejecting compass readings that disagree too much.

## 4 · The accelerometer: six positions
An accelerometer at rest feels gravity: +9.81 m/s² along whichever axis points up. Each axis has a **bias** (reads a little extra) and a **scale** error (reads a few % too much or too little). Put each axis straight up, then straight down:
- bias = (up reading + down reading) / 2
- scale = (up reading − down reading) / (2 × 9.81)

That's the "place vehicle level / on its left side / nose down…" calibration. Ours finds bias and scale to within 0.02 m/s² and 0.3 %. ArduPilot stores them as `INS_ACCOFFS_*` and `INS_ACCSCAL_*`.

Uncalibrated, a 0.35 m/s² bias makes "level" 2.5° off, and a vertical bias makes the height maths drift. In the Lab the drone **hit the ground within 6 s**. DroneLab's filter has no accelerometer-bias states, so it can't learn the bias in flight. ArduPilot's EKF3 does learn some of it, but ArduPilot won't even arm until you've calibrated ("PreArm: 3D Accel calibration needed").

## Checked on real ArduPilot
`python -m backend.sitl.compass_cal --write` distorts the compass in ArduPilot's simulator (`SIM_MAG1_OFS/DIA/ODI`), then calibrates on SITL's calibration rig, a drone on a motorised gimbal. ArduPilot found the offsets exactly (160, −120, 90 mG). DroneLab's fit on the same raw readings came within 3 mG, and found the same squash. See [docs/results/compass-cal.md](../results/compass-cal.md).

## Self-check
1. Why must every reading lie on a sphere?
2. You calibrated outdoors, then mounted a steel camera bracket next to the compass. What's wrong now, and what do you do?
3. Why doesn't compassmot show up while you calibrate by hand?
4. Your accelerometer reads +10.1 m/s² facing up and −9.5 m/s² facing down. What are the bias and scale?

## Answers
1. The Earth's field has one strength; turning the drone only changes its *direction* as the drone sees it.
2. New soft (and maybe hard) iron: the old calibration no longer fits. Calibrate again, with the bracket on.
3. The motors are off while you turn it by hand, so no current flows. The error only appears with the throttle up, in flight.
4. Bias = (10.1 + (−9.5)) / 2 = 0.3 m/s². Scale = (10.1 − (−9.5)) / (2 × 9.81) = 19.6 / 19.62 ≈ 0.999.
