# 33 · Flying without GPS: visual odometry

**Big idea:** indoors, under a bridge, or when the GPS is jammed, a drone can still hold its place by watching the ground slide past a small camera underneath it. ArduPilot does this with an optical-flow sensor plus a rangefinder (EKF3 can fly on it with no GPS at all). DroneLab now does it too: Lab 16, and the 👁 camera switch in the Fly view.

## Why it's needed
Without GPS, the EKF only has the accelerometer. Every tiny error in it, or in the tilt, is added up twice (acceleration → speed → position). In Lab 16 the drone thought it was hovering but was **95 m away** after one minute. Real autopilots give up after a second (the GPS-loss failsafe).

## How the camera measures movement
1. **The picture:** 64 × 64 pixels, looking straight down, 20 times a second. That's all it needs (the PMW3901 flow chip has 35 × 35).
2. **How far did it slide?** *Phase correlation*: in the Fourier transform, a slide is a phase change. Keep only the phase, transform back, and a sharp peak sits at the slide, to **0.05 pixel**.
   - The window that fades the picture's edges pulls the answer about 1.5 % short, so it measures twice: the second time with the window moved along by the first answer (ArduPilot calibrates the same thing with `FLOW_FXSCALER`).
   - Climbing *zooms* the picture, which phase correlation can't follow. So the old picture is first zoomed to the new height (from the rangefinder), about the point straight below the drone.
   - Pure phase also boosts the camera's pixel noise, so the finest detail is faded out first (a low-pass).
   - How sharply the peak stands out is the **quality** score. Below 8 the picture is thrown away.
3. **Pixels → metres:** a slide is really an angle. Two things change it: moving sideways, and simply **tilting**. Using the gyro's attitude at both moments removes the tilt. The rangefinder's distance then turns the angle into metres.
4. **Into the EKF**, one of two ways:
   - **Optical flow:** this picture against the previous one gives a **speed**. Tiny speed errors add up slowly (a random walk).
   - **Keyframe VO:** this picture against a **remembered** one gives a **position**. Hovering over the keyframe, nothing adds up at all. It takes a new keyframe after 8 pixels of slide, and only then does error add.

## What it measured (Lab 16, 2 m/s gusty wind, no GPS)
| Run | Error after the flight |
|---|---|
| No camera, hover 60 s | **95 m** |
| Optical flow over grass, hover 60 s | 0.14 m |
| Keyframe VO over grass, hover 60 s | **0.02 m** |
| Optical flow, two laps of a 10 m square (80 m) | 0.10 m (0.1 % of the distance) |
| Keyframe VO, the same square | 0.46 m (257 keyframes) |
| 20 m up (above the 12 m rangefinder: height from the barometer) | 0.8 to 2.1 m (depends on the run) |
| Over a **plain carpet** | as bad as no camera: 99.6 % of pictures failed the quality test, so it *knew* it couldn't see |
| Over a **lake**, ripples drifting at 0.47 m/s | **28 m**, confidently wrong |

- **Water is the trap.** The camera tracked happily (quality 35), but it tracked the *water*. The drone "corrected" for movement that wasn't there, and drifted away with the waves. No quality score can catch it, because the match is real, just of the wrong thing.
- **Faster and lower is harder.** Live, at 4 m/s and only 2 m up, the picture slides 8 pixels per frame, and keyframe VO was 2 m off after 80 m. Climb a little, or slow down.

## A Kalman-filter lesson we hit for real
The first version of keyframe VO ran away: the tilt estimate reached **10° wrong** in one second. Here's why:
- The camera's position measurement was calculated using the *estimated* tilt, so a tilt error moves the measurement too.
- The EKF didn't know that. It saw "the position is off", blamed the tilt, corrected the tilt the wrong way, and made the next measurement worse.

The fix: tell the filter, in its measurement matrix H, how the measurement depends on the attitude error. Then the tilt error stayed at 0.2°. Optical flow is spared, because both of its pictures are 1/20 s apart with the same tilt error, which cancels.

## Try it live
- **🎮 Play → 🌍 Open world:** choose 👁 *optical flow*, press **🛰 GPS** to switch it OFF, take off and fly around.
  - The ghost drone shows where it *thinks* it is.
  - Fly over a road from high up, or over a lake, and watch the camera picture and the ghost.
- **🔧 Engineer:** the 👁 *camera* menu sits next to 📵 GPS outage. With good camera data, the GPS-loss failsafe doesn't kick in: like ArduPilot switching its position source.

## The same thing on real ArduPilot
ArduPilot flies on optical flow too (a sensor like the Matek 3901 or a PX4Flow, plus a downward rangefinder). In SITL: `SIM_FLOW_ENABLE` 1, `FLOW_TYPE` 10, GPS switched off, and EKF3 told to take its horizontal velocity from flow (`EK3_SRC1_VELXY` = 5, no position source). `python -m backend.sitl.flow_flight --write` flies Lab 16's hover and square on it; the results are in [docs/results/flow-compare.md](../results/flow-compare.md).
- **Hovering:** both hold the spot to within about half a metre for a minute.
- **Round the square:** ArduPilot's estimate ended about 1.5 m off (about 2 % of the distance), DroneLab's 0.4 m. The error only grows: nothing ever corrects it.
- **Set the EKF origin!** With no GPS, ArduPilot doesn't know where on Earth it is, so it can't look up the **magnetic declination** (how far magnetic north is from true north: 12.8° where SITL lives, in Canberra). Without it the whole square came out **turned by 15°**. Mission Planner's right-click *"Set EKF Origin Here"* fixes it.
- **`FLOW_FXSCALER` = +200** makes the sensor's sideways axis read 20 % too much: the "10 m" east-west legs really were **8 m**, and the north-south ones stayed 10 m. But it still came back to the start, because the same error on the way out and back cancels. A closed loop hides a scale error. ArduPilot's in-flight flow calibration finds it by comparing the flow with the gyro.

## Honest limits
- The pictures are simulated: no blur, no lighting changes, a perfectly flat floor under each picture.
- The rangefinder sees the roof or a tree top when you fly over one. That's real, but the flow then measures against a closer surface for a moment.
- Real systems add more: they turn the picture to undo yaw, and they use stereo cameras, or many features at once instead of one slide (VIO).

## Self-check
1. Why does dead reckoning on the IMU alone drift so fast?
2. The picture slid 10 pixels. Why isn't that enough to say how far the drone moved?
3. Why does a flow sensor fail over a plain carpet, and why is that *less* dangerous than flying over water?
4. Why does keyframe VO hold a hover better than optical flow?

## Answers
1. Small accelerometer and tilt errors are integrated twice: an error in acceleration becomes a growing speed error, and that becomes an even faster-growing position error.
2. It could be tilt, not movement, and the same slide means more metres the higher you are. You need the attitude (gyro) and the height (rangefinder).
3. The carpet gives no match, so the quality score is low and the measurement is thrown away: the drone knows it's blind. Water gives a good match to the wrong thing, so the drone trusts it.
4. It compares with the same remembered picture, so errors don't add up; flow adds a small error with every picture.
