# 39 · Night, fog and rain

**Big idea:** a drone that flies perfectly on a sunny afternoon can be lost at dusk, blind in fog, and confused in the rain. Real operators check the weather before every flight, and real autopilots watch their sensors' health while they fly. DroneLab's 🌦 **Weather** button changes what you see *and* what the drone's sensors measure. **Lab 19** measures the difference.

## What each one does to the sensors (`backend/vision/conditions.py`)
| | Cameras (flow, landing, places) | Lidar |
|---|---|---|
| 🌇 Dusk / 🌙 Night | Less light: the camera turns its **gain** up to keep the picture bright, and the **noise** goes up with it (×4 at dusk, ×64 at night) | Not affected (it brings its own light) |
| 💡 Light under the drone | Adds light that fades with **distance squared**: strong 2 m up, a quarter as strong 4 m up, almost nothing at 10 m | – |
| 🌫 Fog (visibility V) | Contrast fades as **e^(−3.9 d / V)**: at d = V only 2 % is left, so the ground's texture washes out the higher you fly | Reaches only about V / 3 |
| 🌧 Rain | Drops near the lens streak every picture differently | Some beams lost; some hit a drop and report a **false obstacle** close by |

## What Lab 19 measured (no GPS, optical flow only, 40 s, gusty wind)
| Conditions | Position error | Match quality | Camera gain |
|---|---|---|---|
| ☀️ Clear day, 3 m | 0.12 m | 117 | ×1 |
| 🌇 Dusk, 3 m | 0.10 m (works, a bit noisier) | 27 | ×4 |
| 🌙 Night, 3 m | **41 m** (blind: 1 % of pictures used) | 5 | ×64 |
| 🌙 Night + 💡, 3 m | **0.10 m** | 23 | ×5 |
| 🌙 Night + 💡, **10 m** | 31 m (the light can't reach) | 6 | ×33 |
| 🌫 Thick fog (12 m), 8 m up | 1.1 m (washed out but still usable) | 12 | ×1 |
| 🌧 Heavy rain, 3 m | 2.6 m (only 18 % of pictures used) | 6 | ×1 |

**Lidar:** in thick fog it reaches 4 m and loses 72 % of its returns. In heavy rain it loses 12 % and 5 % of beams report a raindrop as an obstacle.

Flying the 🗺 exploration in heavy rain with fog, it still mapped 99 % of the house. The **log-odds map ignores random hits** that never repeat. But it braked **241 times instead of 12**: the fast obstacle-dodging reflex (DWA) reacts to every single beam. *The map filters noise; the reflex doesn't.*

## A Kalman-filter lesson we hit (again)
At dusk the first version failed badly, even though the matches were good: 0.13 px error, quality 27. The EKF was told every flow measurement was as good as in daylight. It over-corrected the tilt, the drone tilted, the next measurement was worse, and it ran away.

**The fix:** trust each measurement according to its quality. A weaker match gets a bigger σ (σ × 60 / quality). ArduPilot does the same: its flow noise setting depends on the flow quality.

## Try it
- 🎮 Play → 🌦: pick 🌙 Night, switch 👁 optical flow on and the 🛰 GPS off, and take off.
  - Watch the flow camera's "gain ×64 (dark: noisy)", and the ghost drone drifting away.
  - Now tick 💡: it holds again. Climb to 10 m: lost again.
- 🌫 Fog in the open world: the landmarks vanish into the haze. Navigate by the compass and minimap instead.
- 🌙 At night the lighthouse beam sweeps round, and the drone's own light makes a pool on the ground.
- Say "make it night", "foggy", "storm", "clear weather", "light on".

## Self-check
1. Why does a camera's picture get *noisier* in the dark, even though it isn't darker?
2. The 💡 light works at 3 m but not at 10 m. Why?
3. Why does a raindrop hit fool the obstacle reflex but not the map?

## Answers
1. The camera brightens a weak signal with gain, and the noise is brightened with it.
2. The light spreads out: at 10 m the same light covers 11× the area of 3 m, so the ground gets about a tenth as much (the inverse-square law).
3. The map adds evidence over many scans (log-odds): a random hit in one place never repeats, so it fades. The reflex acts on the latest scan, so a false obstacle right in front makes it brake at once.
