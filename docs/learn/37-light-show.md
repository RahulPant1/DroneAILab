# 37 · Drone light shows: who goes where?

**Big idea:** a light show is dozens (or thousands) of drones with coloured lights drawing pictures in the night sky. The hard part isn't flying one drone. It's **changing the picture without two drones ever touching**. 🎮 Play → **✨ Light show** lets you build a show, and Lab 18 compares the ways of planning it.

## What you can do
- **Pictures:** ❤️ ⭐ 😀 ⭕ 🌀 🚁, **any word** (up to 8 letters, numbers, ! ? ♥) and **your own drawing** (draw on the pad with the mouse), up to 6 in a row.
- **Size:** 6 to 50 drones.
- **Planning:** **Smart**, **Greedy** or **Random** assignment. Tick "show the plan" to see each drone's straight path.
- **Voice:** "light show" and "stop the show".

## Problem 1: who goes where?
When the heart becomes a star, every drone needs one spot in the star. With 30 drones there are 30! ≈ 2.7 × 10³² ways to choose.
- **Greedy:** each spot, one after another, takes the nearest free drone. It looks sensible, but the last spots get whoever is left, often from the far side, right through everyone else.
- **Smart (the Hungarian algorithm, 1955):** find the matching with the smallest **sum of squared distances**. It does this exactly, in O(n³) steps: 2 ms for 50 drones, not 30! tries.

**The remarkable part.** Fly every drone in a **straight line**, all starting and stopping **together**. Then the smart matching's paths **never cross**, and the drones never come closer than the spots of the pictures themselves (Turpin, Michael & Kumar, "CAPT", 2014).

Why? If two paths crossed, swapping those two drones' spots would make the sum of squared distances smaller. But the smart matching is already the smallest, so no two paths cross.

## Problem 2: moving smoothly, together
- **Minimum-jerk motion:** every move speeds up and slows down smoothly, along the curve 10τ³ − 15τ⁴ + 6τ⁵. All drones take the same time; the longest move peaks at 3 m/s.
- **Each drone's own autopilot** follows its moving target (a PD controller with limited acceleration).
- **The wind pushes it about,** so it is never exactly on its path. That's why real shows keep spots well apart: here at least 1.2 m, while propellers touch at 0.4 m.

## What it measured (Lab 18, ❤️ → ⭐, light breeze)
| | Collisions | Closest two drones | Distance flown in all |
|---|---|---|---|
| Smart, 30 drones | **0** | 1.38 m | 103 m |
| Greedy, 30 drones | 2 | 0.50 m | 137 m |
| Smart, 50 drones | **0** | 0.96 m | 166 m |
| Random, 50 drones | 16 | 0.41 m | 533 m |

In the full show (heart → star → "HI" → smiley), the smart plan never came closer than the pictures' own spacing in any move. Greedy came down to 0.02 m.

## Real shows
- Real show software (the open-source Skybrush, and what Intel and Verge Aero use) does the same: assignment, smooth synchronised moves, then a **check of the whole show in a simulator** for minimum distances before a single drone flies.
- On the night, each drone flies its own pre-planned path, knowing its position from **RTK GPS** (2 cm). The drones don't talk to each other, so a good plan is everything.
- Spare drones go dark: if a word needs fewer drones than you have, the rest wait with their lights off below the picture.

## Honest limits
- The show drones here are simplified: point masses with an acceleration limit and an autopilot, not the full 500 Hz quadcopter model of your own drone (50 of those would be too slow for the live view).
- The plan only checks drones against each other, not against trees or wind gusts that are stronger than expected.

## Self-check
1. Why does greedy assignment cause crossings, even though every single choice is "the nearest"?
2. Why must all drones start and stop each move at the same time for the "no crossings" guarantee?
3. Why squared distances and not plain distances?

## Answers
1. The early choices take the easy drones; the last spots must take whoever is left, often from the other side of the picture, crossing everyone's paths.
2. The guarantee compares where two drones are *at the same moment* along straight lines. If one drone left early or arrived late, it could be somewhere the proof doesn't cover.
3. With squared distances, the swap argument works: two crossing straight paths always have a bigger sum of squares than the swapped pair. With plain distances, ties and near-ties can still leave paths very close.
