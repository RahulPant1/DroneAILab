# 35 · Loop closure: "I've been here before!"

**Big idea:** camera navigation (lesson 33) always drifts a little. Each measurement is relative to a moment ago, so tiny errors add up. But when the drone comes back over ground it has already seen, it can compare **now** with **then**. Nothing in between adds error to that comparison. Recognising a place and using it to fix the drift is **loop closure**, the heart of SLAM (Simultaneous Localisation And Mapping).

## How it works here (`backend/vision/places.py`)
1. **Remember:** every 1.5 m of flight, a wider downward camera (96 × 96 pixels, 90°) takes a picture. The picture becomes a little **north-up map tile**: each tile pixel is a fixed square of ground, worked out from the tilt and the height.
   - It's stored with where the drone *believed* it was.
   - A tile looks the same whichever way the drone was facing, so a match needs no turning: only sliding.
2. **Recognise:** the estimate says "I'm near a place I left at least 30 m of flying ago". So the current picture is turned into a tile at the same scale, and the two tiles are **phase-correlated** (the same maths as optical flow). The slide between them *is* the position difference.
3. **Check:** two fields of wheat look alike (*perceptual aliasing*), so a match must pass three checks:
   - it must be **sharp**: real revisits scored 11 to 35, different places 3 to 5, and the threshold is 9;
   - the correction must be **plausible**: at most 1 m plus 5 % of the distance flown since;
   - **two matches in a row must agree**.
4. **Correct:** a **pose graph**.
   - Every remembered place is a node. Odometry links each node to the next, trusted less for longer hops. The recognised loop adds one strongly trusted link.
   - **Least squares** finds the positions that fit all the links best: the error is spread back along the loop, the remembered path bends into shape, and the drone's estimate jumps to the corrected spot.
   - Because the compass stops the *heading* from drifting, only positions are unknown, and the problem is **linear**: one solve. Real SLAM also corrects headings, which needs an iterative solver (g2o, GTSAM).

## What it measured (Lab 17, no GPS, 2 m/s gusty wind, 5 m up, 5 m/s, the open world's ground)
| Flight | Error at the end, without | With loop closure | First correction |
|---|---|---|---|
| Small loop (200 m), 1 lap | 0.76 m | **0.12 m** | 0.76 m, recognising the start 196 m later |
| Small loop, 2 laps | 1.40 m | **0.07 m** | 0.92 m |
| Big loop (320 m), 2 laps | 2.42 m | **0.10 m** | 1.25 m |

After the first time home, it keeps recognising its old path, about 40 small corrections a lap, "like a walker who knows the path". It turned down 12 to 24 matches per flight that failed a check.

## Things that went wrong first (and what they teach)
- **Loop closure made lap 2 *worse*.** The first version's map had a 2.8 % scale error: the whole loop came out slightly too small. A shrunken (or turned) loop still closes almost perfectly at home, so **no loop closure can see that error**. Lap 2 then matched lap 1's wrong places exactly.
  - The cause was in the optical flow: the window that fades the picture's edges pulled every measurement about 1.5 % short. Measuring twice, with the second window moved along, fixed it (0.3 %).
  - Real flow sensors are calibrated for this: ArduPilot's `FLOW_FXSCALER`.
  - The lesson: loop closure makes a map **consistent**, not **accurate**. Only something with known coordinates (GPS, a surveyed marker, a map) fixes scale and rotation.
- **Take-off to 13 m threw the drone 9 m sideways.** Climbing fast *zooms* the picture, and phase correlation only understands sliding.
  - The fix: the rangefinder gives the height for both pictures, so zoom the old picture to match first, about the point straight below the drone (not the middle of a tilted picture).
  - Even so, a fast climb leaves some error: about 0.3 m at 4 m up, 2.4 m at 20 m.
- **The live view froze for 0.4 s at each closure.** On this laptop, numpy's maths library goes multi-threaded above ~100 × 100 and becomes 1000× slower. The graph is a chain plus a few loop links, so it's now solved as a chain (O(n)) with the loops added through the Woodbury identity: 73 ms for 1500 places.

## Try it
- **🎮 Play → 🌍 Open world:**
  1. Choose 👁 *optical flow*, switch 🛰 GPS OFF, and make sure 🔁 is on.
  2. Fly a big loop at 5 to 10 m up and come back to the home pad.
  3. Watch the yellow remembered path (in 3D and on the minimap) bend into place, and listen for "🔁 I know this place!".
- **🔧 Engineer → Lab 17:** try one lap (it can only correct at the very end), a bigger loop, or flying faster.

## Honest limits
- The tiles assume flat ground: flying over a house roof, the tile is the wrong scale.
- Matching uses one tile at a time with no rotation search, so the compass heading has to be good. Real systems match features (ORB, SuperPoint) and check them with geometry (RANSAC), and they use a place-recognition index (bag of words) instead of "search near where I think I am".
- If the drift is bigger than the search radius, or the tile overlap is too small, it never recognises the place. Then it's simply lost, like a real drone.

## Self-check
1. Why doesn't recognising a place carry the errors of everything flown in between?
2. The drone flew a loop and its map is 3 % too small, but it closed the loop perfectly. How?
3. Why must two matches in a row agree before a loop is accepted?

## Answers
1. It compares the picture now directly with the picture then: one measurement, not thousands added up.
2. A uniformly shrunk (or turned) loop still ends exactly where it started. Loop closure only sees errors that make the loop *not* close.
3. A wrong match (aliasing: two similar fields) would drag the whole map to the wrong place. A coincidence rarely happens twice in a row with the same answer.
