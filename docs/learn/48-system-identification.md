# 48 · System identification: measure your drone, then retune

**Big idea:** a controller is tuned for one particular drone. The moment you fit a bigger battery, bigger props or a camera gimbal, the drone's numbers change, and the old tuning is a little bit wrong. **System identification** means flying a short test flight, logging everything, and *fitting* a small physical model to the log, so you learn the real drone's numbers. Then you retune from those numbers instead of guessing.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **26: System identification: measure your drone, then retune**.

## 1 · The test flight
The controller is tuned for the spec-sheet drone. The real drone is one of four builds:

- **as spec**: nothing changed (a check that the method finds the right answer)
- **heavy**: bigger battery + camera, +50 % mass
- **big props**: 40 % more thrust, but the motors take 2.5× longer to spin up
- **draggy**: prop guards + a gimbal, 4× the drag

The test flight lasts 35 s and logs at 250 Hz:

1. hover, then two altitude steps (how the height loop copes);
2. one 12° roll step (overshoot and speed);
3. a 14 s **roll shake**: a *chirp* (a sweep from 0.3 to 4 Hz) or *doublets* (quick ± blips);
4. a 3 s dash at 25° pitch, then **coast** level (only drag slows it down).

## 2 · The model, and how it's fitted
Each number comes from its own part of the flight:

| What | Model | How it's fitted |
|---|---|---|
| Motor lag τ | the motors follow the command like a first-order lag | try τ from 10 to 160 ms, keep the one that fits best |
| Roll effectiveness b | roll acceleration = b × (lagged motor difference) − d × roll rate | least squares (a straight-line fit), on the first half of the shake |
| Thrust-to-weight | upward push felt by the accelerometer ÷ throttle | average over the hover and the steps |
| Drag | during the coast, deceleration = c1/m × v + c2/m × v² | least squares on the coast |

Two practical tricks matter:
- **Filter both sides the same way.** The gyro is noisy, and taking its derivative makes that much worse. A 12 Hz low-pass on the roll rate *and* on the motor command keeps them lined up in time.
- **Check on data the model never saw.** Fit on the first half of the shake, then predict the second half. The prediction is restarted from the log every 0.5 s, the way a flight controller's model is used. The score is **VAF** (variance accounted for): 1.0 means a perfect prediction.

## 3 · Results (heavy build, chirp, clean log)

| Number | Identified | True | Error |
|---|---|---|---|
| Roll effectiveness b | 45.9 | 46.8 rad/s² | −2 % |
| Motor lag τ | 35 ms | 40 ms | −12 % (the grid steps 5 ms) |
| Thrust-to-weight | 3.29 | 3.27 m/s² per motor | +0.5 % |
| Hover throttle | 74.6 % | 75.0 % | −0.5 % |
| Drag c1/m | 0.071 | 0.067 1/s | +7 % |
| Drag c2/m | 0.0126 | 0.0133 1/m | −6 % |
| **Model check (unseen half)** | **VAF 0.98** | | |

One number can't be measured: **roll damping** (found 0.20, true 0.12 1/s). It barely changes how the drone moves, so the data can't pin it down. That's normal. A real identification always has some numbers the flight simply doesn't "excite"; you leave those at their spec values.

## 4 · Retune, and fly again
The retune uses three rules:
1. Tell the controller the **real thrust-to-weight**. Its hover-thrust guess and its idea of how heavy the drone is both follow from it.
2. Scale the rate gains by (what the controller expected b to be) ÷ (measured b), so the loop gain stays what it was designed for.
3. If the motors are much slower than spec (τ more than 1.3× spec), soften the attitude loop by √(τ spec / τ): a fast attitude loop on slow motors overshoots.

| Build | Spec tuning | Retuned |
|---|---|---|
| Heavy | sags **0.96 m** in hover, altitude steps off by up to 4.1 m, 0.6° roll overshoot | sags 0.01 m, 2.3 m, no overshoot |
| Big props | floats 0.53 m *up*, **1.4° overshoot** | 0.0 m, 0.1° overshoot, but slower: 0.22 → 0.34 s to reach 90 % |
| Draggy | flies fine (drag doesn't hurt hovering) | same, but now you know its top speed at 25° is only ~6 m/s (vs 16 m/s for the heavy build) |

The big-props row shows a real trade-off: slow motors cost response time, and no tuning gets that back. The draggy row shows that some changes don't need a retune at all; they change what the drone can *do* (speed, range), not how well it holds still.

**A shaky log** (5× the IMU noise, like bad vibration): b, τ and the hover throttle still come out within about 12 %, but the drag goes wrong (+37 % and −24 %). The coast lasts only a few seconds, and drag is a small signal buried in vibration. Fix the vibration (lesson 25) *before* you identify.

## 5 · On a real drone
- **ArduPilot `MOT_THST_HOVER`** is exactly the identified hover throttle (with `MOT_HOVER_LEARN` ArduPilot learns it in flight). The Lab shows the number to set.
- **ArduPilot SYSID mode** (flight mode 25) injects a chirp into one axis for you, while logging at high rate (`SID_AXIS`, `SID_MAGNITUDE`, `SID_F_START_HZ`, `SID_F_STOP_HZ`). People fit the log with tools like MATLAB's System Identification Toolbox or Python.
- **AUTOTUNE** is a quick, automatic cousin: it twitches each axis and adjusts the rate and angle gains directly. Identification gives you the *numbers* (useful for simulation, a digital twin (lesson 28) or a model-based controller); AUTOTUNE gives you *gains*.
- Always identify with the **real payload** on, a full battery, in calm air, and on a drone without bad vibration.

## Self-check
1. Why is the model checked on the second half of the shake instead of the half it was fitted on?
2. The heavy build sagged almost a metre in hover with the spec tuning. Which identified number fixes that, and why?
3. Why can't the flight measure roll damping well, and what should you do about it?

## Answers
1. A model with enough knobs can fit any data it has seen, even noise. Only predicting data it never saw shows whether it has learned the drone.
2. The thrust-to-weight (or hover throttle). The controller's hover-thrust guess was for a lighter drone, so it pushed too little; the altitude loop's integral has to wind up slowly to make up the difference.
3. Damping changes the roll acceleration very little next to the motors' push, so different damping values fit the log almost equally well. Keep the spec value, or design a test flight that excites it (long, slow roll rates).
