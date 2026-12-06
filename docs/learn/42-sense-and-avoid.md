# 42 · Sense and avoid: flying with no map

**Big idea:** 🚁 Fly-me-there normally *cheats*: it knows every tree and tower in the world before it sets off, so it picks a safe height and flies straight there. A real drone in a new place has no such map. It has to **see** what's in the way while it flies, and decide what to do in time.

In DroneLab: 🌍 open world → next to **Fly me there** pick **👁 Eyes only** (or say *"eyes only"*; *"use the map"* switches back). Then send it somewhere behind the 📡 Radio Mast, the 🗼 Water Tower or the 🎡 big wheel and watch the panel.

## 1 · Seeing: a depth camera
The drone has a forward **stereo depth camera** (like the Intel RealSense or the two "eyes" on a DJI drone's nose). Two cameras side by side see the same thing from slightly different spots, and the difference tells how far away it is. The panel shows its picture: **bright = near, dark = far** (or nothing it can see).

- It sees about **30 m**. Further away the two pictures are almost the same, so the distance can't be worked out.
- It gets **less sure the further away** something is: about 0.2 m wrong at 10 m, 1.8 m wrong at 30 m (the error grows with the distance *squared*).
- Each pixel becomes a 3D point, placed using where the drone **thinks** it is. Points near the ground are thrown away: the ground isn't an obstacle.

## 2 · Remembering: 1 m cubes
The camera only looks forward, and when the drone turns, the mast leaves the picture. So it **remembers** what it saw as 1 m cubes (the orange cubes in the 3D view):
- A cube counts once it's been seen **twice**: one odd pixel could be noise.
- Cubes are forgotten after **30 s**: the drone's own position drifts, and old memories get wrong.

## 3 · Deciding: brake, go round, or go over
Ten times a second it checks a **corridor** straight to the goal: 4 m wide, 5 m tall, around the drone. How far is it clear?

| What it sees | What it does |
|---|---|
| Nothing within its stopping distance | ✅ fly straight at the goal |
| Something **thin** (less than 8 m wide), like the mast | ↪ go round it: try 20°, 40°, 60°… to one side until that way is clear |
| Something **wide** and it can see the **top** | ⬆ climb 4 m above the top, then come back down |
| Something wide and the top is **out of the picture** | ⬆ climb 8 m to look (peek) |
| No way round and too tall | 🛑 stop, turn to look round, then give up and hand over to you |

**Stopping distance:** at speed *v* with braking *a* = 1.5 m/s², it needs *v² / 2a* to stop, plus a 6 m margin. So it never flies faster than it can stop within what it can see:

| | sees | top speed |
|---|---|---|
| ☀ clear day | 30 m | 8 m/s (the speed you set) |
| 🌆 dusk | 18 m | about 6 m/s |
| 🌫 fog (40 m) | 14 m | about 5 m/s |
| 🌙 night, light off | 0 m | **won't move** |
| 🌙 night, 💡 light on | 10 m | about 3.5 m/s |

## 4 · Map vs eyes (Lab experiment 21)
The Lab flies the same trip four ways: 🗺 **map**, 👁 **stereo eyes**, 📷 **one camera + AI depth** (Depth Anything V2 from lesson 32, scaled by the flat ground in view), and 🙈 **blind** (no map, no eyes):

| Trip | 🗺 map | 👁 stereo | 📷 one camera + AI | 🙈 blind |
|---|---|---|---|---|
| 📡 Radio Mast (60 m tall, 1.6 m wide) | ✅ goes round | ✅ goes round, 4.4 m away | ✅ goes round | 💥 hits it |
| 🗼 Water Tower (24 m, 6 m wide) | ✅ | ✅ goes round | ✅ goes round | 💥 |
| 🎡 Big wheel (26 m tall, 26 m wide) | ✅ over at 32 m | ✅ peeks, then over at 31 m | ✅ peeks, then over | 💥 |
| 🌲 Forest at 8 m (trees 5-11 m) | ✅ climbs to 16 m first | ✅ weaves between trees | | 💥 after 145 m |

The map flies a little shorter and never surprises itself. Eyes only works almost as well **here**, but only because these obstacles are simple boxes and the camera is good. Real sense-and-avoid also has to deal with thin wires (stereo cameras can't see them), glass, moving birds, and sun in the lens.

## Self-check
1. The drone flies at 8 m/s and brakes at 1.5 m/s². How far does it need to stop (without the margin)?
2. Why does it climb over the big wheel but go round the mast?
3. In fog it sees only 14 m. Why does it fly slower instead of just stopping when it sees something?
4. Why does it forget the cubes after 30 s?

## Answers
1. 8² / (2 × 1.5) = 64 / 3 ≈ 21 m. Add the 6 m margin: 27 m, just inside the camera's 30 m.
2. The mast is only 1.6 m wide (a few metres sideways gets past it) but 60 m tall (above the 50 m height limit). The wheel is 26 m wide, but its top (26 m) is easy to fly over.
3. If it kept going at 8 m/s, by the time it saw something 14 m away it would be too late: it needs 27 m. So it slows to a speed it can stop from within 14 m.
4. Where it put them depends on where it *thinks* it is, and that drifts. Old cubes would be in the wrong place, and it might steer round something that isn't there.
