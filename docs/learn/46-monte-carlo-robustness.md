# 46 · Fly it a hundred times: robustness by Monte Carlo

**Big idea:** one good flight proves very little. Tomorrow the wind will be different, the battery a bit heavier, one motor a bit worn, the GPS a bit off. Engineers find out how *robust* a drone is by flying the same mission hundreds of times in a simulator, each time in a slightly different world, and **counting** how often it goes wrong. This is called **Monte Carlo**, after the casino: you roll the dice on purpose.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **24: Robustness: fly it 100 times**.

## 1 · Rolling the dice
For each run, DroneLab draws six things at random, each within a believable range:

| Factor | "medium" range |
|---|---|
| 🌬 wind (with gusts), from any direction | 0-3 m/s |
| 📦 a payload the controller doesn't know about | 0-0.15 kg |
| ⚙ weaker motors (worn, hot, older battery) | 0-10 % less thrust |
| 🐢 slower motors | up to 2× slower to spin up |
| 📈 sensor noise | 0.5-1.5× normal |
| 🛰 GPS drift (a slow wander) | 0-0.6 m |

Then it flies the mission (A* planner, 1.5 m/s, a Kalman filter on the sensors). A run **passes** if it finishes without ever coming closer than 0.2 m to an obstacle. Runs go 3 at a time on 3 CPU cores: each one is independent of the others.

## 2 · How sure are you?
Say 17 of 40 flights pass: 42 %. But fly another 40 and you might get 15 or 21. The **95 % range** (a *Wilson interval*) says where the true pass rate probably is: here **28-58 %**. To halve that range you need **four times** as many runs. That's why real certification tests fly thousands.

A trap: 20 passes out of 20 does **not** mean "never fails". The 95 % range is still 84-100 %. To claim "fails less than 1 in 1,000", you'd need about 3,000 clean runs.

## 3 · What makes it fail? (sensitivity)
Line up all the runs by one factor (say GPS drift) and see if the failures bunch up at one end. DroneLab measures that with a **rank correlation**: −1 means "more of it always brings it closer to the obstacle", and 0 means "no pattern". On the slalom:

| Factor | Correlation | Passed with the least / the most of it |
|---|---|---|
| GPS drift | −0.56 | 77 % / **8 %** |
| sensor noise | −0.42 | 62 % / 31 % |
| weaker motors | −0.25 | 46 % / 38 % |
| wind, payload, slow motors | about 0 | hardly mattered |

That's the surprise: not the wind, but **navigation**. The drone flies where it *thinks* it is, and its belief can be half a metre off.

## 4 · Fix the right thing
The planner kept 0.4 m from the obstacles, less than the navigation error. Give it more room:

| Safety margin | Passed (40 runs) | 95 % range |
|---|---|---|
| 0.4 m | 42 % | 28-58 % |
| 0.8 m | 88 % | 74-94 % |
| (1.2 m, 60 runs) | 98 % | 91-100 % |

The other fix is better navigation: a better GPS (RTK), or optical flow or a lidar near obstacles. The square patrol, with lots of room, passed 95 % even with the "large" spread.

**The worst run is the most useful one.** Its world is listed (e.g. run 27: gusty 2.9 m/s wind, GPS drift 0.46 m, noise ×1.4). Fly that world again and study it.

## Self-check
1. 10 of 10 runs passed. Is the drone safe?
2. Why do runs that are each different still give a reliable answer when you have many of them?
3. The correlation for wind is 0. Does that mean wind never matters?

## Answers
1. Not proven: the 95 % range is about 72-100 %. Fly many more runs, and harsher worlds.
2. Each run is random, but the *average* of many random runs settles down. The range shrinks like 1/√(number of runs).
3. Only within the range you tried, on this mission. Try the "large" spread: stronger wind may start to matter.
