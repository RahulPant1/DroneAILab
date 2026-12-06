# 49 · Model predictive control: a controller that plans ahead

**Big idea:** the PID cascade that flies DroneLab (lesson 4 onwards) *reacts*. It sees an error, pushes against it, and has no idea what is coming next. **Model predictive control (MPC)** plans instead: every 20 ms it uses a model of the drone to try out a whole second of future commands, picks the best ones that stay within the drone's limits, flies only the first, and then plans again. Racing drones, self-driving cars and rockets landing on ships all use this idea.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **27: MPC vs the PID cascade at fast corners**.

## 1 · The test: a point that turns corners instantly
The reference is the simplest thing a mission can give: a point that slides along straight lines at a constant speed and turns each corner *instantly*. At 8 m/s, a 90° corner would need infinite acceleration. Nobody can follow that exactly, so the question is who copes best.

Three controllers:
- **PID cascade**: told where the point is and how fast it moves (velocity feedforward). It reacts to errors.
- **MPC, no preview**: plans one second ahead with a model of the drone, but assumes the point will keep going straight.
- **MPC with preview**: the same MPC, shown where the point will really be over the next second.

Both MPCs and the cascade share the same tilt limit (50°). (Lab 11 solved a related problem differently: it smoothed the whole path into a trajectory *before* flying. MPC plans *while* flying, a second at a time.)

## 2 · How the MPC works
1. **A model.** For each axis: position changes by velocity, velocity by acceleration plus drag. The acceleration doesn't appear the instant it's asked for: the drone must tilt first. In DroneLab that takes two small lags of 0.09 s each (measured by asking for a step and watching, like lesson 48).
2. **A cost**: add up, over the next second (20 steps of 50 ms): how far from the reference, how different the speed, how big and how jerky the commands.
3. **A limit**: the sideways acceleration can't exceed g·tan(50°) in any direction. That's a disc, not a square: tilting diagonally is no better than tilting straight.
4. **Solve.** The cost is quadratic in the 20 future commands, so without the limit the best answer comes from one precomputed matrix product. If that answer breaks the limit, an iterative solver (FISTA: "projected gradient descent with momentum") walks downhill, pushing each command back into the disc after every step. It starts from last time's plan, shifted on.
5. **Fly the first command only**, and do it all again 20 ms later with fresh measurements. This *receding horizon* makes it feedback: if a gust pushes the drone, the next plan starts from where it really is.

## 3 · Results
Mean distance behind the moving point / widest swing off the lines (metres):

| Course, speed | PID cascade | MPC, no preview | MPC with preview |
|---|---|---|---|
| Square, 8 m/s | 8.3 / 2.3 | 3.3 / 5.3 | **0.19 / 1.0** |
| Zigzag, 8 m/s | 9.1 / 6.2 | 8.2 / 5.2 | **0.92 / 0.6** |
| Hairpin, 8 m/s | 11.7 / 5.2 | 3.1 / 5.3 | **0.17 / 1.0** |
| Square, 12 m/s | 13.6 / 11.5 | 12.2 / 11.9 | **1.2 / 1.6** |

What to notice:
- **The cascade stays metres behind.** It is designed never to add more than 3 m/s on top of the point's speed to catch up (a safety rule for normal flying), and it tilts only 33° at most, because it never plans to use more.
- **A model and the limits without preview are not enough.** The blind MPC uses the full 50° and catches up better on the straights, but every corner surprises it: it swings 5 m wide, *wider* than the cascade.
- **Preview is what wins.** Knowing the corner is coming, the MPC starts turning before it, cutting inside a little, and comes out of it already on the next line.

## 4 · The price: computing time
The solver must finish before the next step (20 ms). On this laptop, on the zigzag at 8 m/s:

| Horizon | Behind the point | Widest swing | Solver: mean / worst |
|---|---|---|---|
| 0.25 s | 5.2 m | 2.5 m | 0.22 / 0.9 ms |
| 0.5 s | 4.1 m | 2.2 m | 0.39 / 1.2 ms |
| 1.0 s | 0.92 m | 0.6 m | 0.43 / 2.3 ms |
| 1.5 s | 0.49 m | 0.7 m | 1.2 / 3.6 ms |
| 2.5 s | 0.47 m | 0.6 m | 3.8 / 7.7 ms |

Once the horizon is longer than the time it takes to turn, looking further doesn't help, but the cost keeps growing. The worst case matters more than the average: a flight controller can't be late *sometimes* (lesson 50 is about timing). On the straights the limit isn't touched and one matrix product does it; the iterations happen at the corners, exactly when it's busiest.

## 5 · On real drones
- **PX4 and ArduPilot** use cascades of PID controllers, plus smooth trajectories in front of them (jerk-limited, like Lab 11). They're simple, cheap to run, and well understood.
- **Racing research drones** (for example at the University of Zurich) often fly MPC on a companion computer, usually a *nonlinear* MPC with the full drone model, solved by tools like acados. (Their 2023 drone that beat champion human pilots used a learned controller instead: reinforcement learning, which is on DroneLab's not-yet-approved list.)
- **MPC needs a good model.** With a wrong model, the plans are wrong. System identification (lesson 48) is the step before.

## Self-check
1. Why does the MPC fly only the first command of its plan?
2. The blind MPC has the same model and limits as the one with preview. Why does it swing wider than the PID cascade at corners?
3. Why does a longer horizon stop helping, and what does it cost?

## Answers
1. The world doesn't follow the plan exactly (wind, model errors). Re-planning every 20 ms from the measured state turns a plan into feedback.
2. It is aggressive (it uses the full 50° to close any gap), but it is surprised by the corner, so it is flying flat out in the wrong direction when the point turns.
3. Once the horizon covers the whole corner, nothing beyond it changes the first command. But the problem grows with every step added, and the worst-case solve time grows faster than the average.
