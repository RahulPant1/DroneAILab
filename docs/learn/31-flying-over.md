# 31 · Over or around? Height, 3D sensing and the energy of climbing

**Big idea:** a drone with a flat 2D lidar can't know how tall a wall is: to it every wall goes up forever. So a spot outside a walled place looks unreachable, even though flying over the wall is easy. Real drones solve this in two ways, and DroneLab now has both.

## The three click-to-go modes
In Engineer mode, pick the mode next to **📍 click the ground**. Play mode always uses 🧗 3D.

| Mode | What it does | Like on a real drone |
|---|---|---|
| ↔ **Around only** | flat lidar, at 1.5 m; can't leave a walled place | the old behaviour |
| ⬆ **Over at a safe height** (1a) | climbs where it is to the safe height you set, flies straight, comes down at the spot | ArduPilot's RTL: climb to `RTL_ALT_M`, fly home in a straight line |
| 🧗 **3D lidar** (1b) | measures how tall things are, and picks around or over by **energy** | 3D lidar / depth camera + an elevation map (e.g. OctoMap, elevation_mapping) |

## 1a: the safe height (simple, and only as good as one number)
- It trusts the safe height completely: a real RTL does the same.
- Set it to 8 m in the building (4 m walls) and it arrives.
- Set it to 3 m and it flies straight into the wall's path at 3 m. Here its flat lidar still sees the wall at that height, so it stops in front of it and waits. Not every drone has that lidar, and with no lidar the same mistake is a crash.
- **That's why RTL_ALT must be above the tallest thing around** (lesson 28's parameter file sets 15 m).

## 1b: a 3D lidar and a height map
- **The sensor:** seven rings of 72 beams, tilted −15°, 0°, 10°, 20°, 35°, 50° and 65°. The 0° ring is the same flat lidar as before.
- **The 2.5D height map:** for every 0.2 m cell it keeps two things:
  - the **highest hit**, so the obstacle is at least that tall;
  - the **highest point a beam passed through the cell without hitting anything**.

  If a beam went *above* the highest hit, the top is known. If not, the obstacle might go up forever, so it can only be gone around.
- **Planning:** it searches over the cells. Each cell is flown at the height it needs: nothing there = 1.5 m; an obstacle = its top + 0.8 m, including the safety ring around it. The cost of a step is energy:

```
level      ≈ hover power × time            (1 kg drone: ~80 J per metre at 1.5 m/s)
climb      ≈ hover power × time  +  m·g·Δh / 0.5   (lifting the weight through ~50 % efficient props)
descend    ≈ hover power × time
=> 1 m up costs about as much as 1.5–2 m of level flight
```

It compares the cheapest way **around at 1.5 m** with the cheapest way **using height**, and switches only if the other is at least 15 % cheaper, so it doesn't flip-flop. It also stays up between two climbs less than 4 m apart (coming down 3 m only to climb 3 m again costs more), and climbs *before* moving horizontally, so it never drifts into a wall while still low.

## What it did (headless, `run_goto`, nothing mapped at the start)
| From → to | It chose | Result |
|---|---|---|
| inside the building → 8 m outside (no door out) | over the 4 m wall, up to 4.8 m | arrived in 24 s, never touched anything |
| hall → a room with a door | around, through the door (cheaper than climbing) | arrived, stayed below 3 m |
| forest → past the fence | around at first; over once it had seen the 4 m fence's top (1.7 kJ against 2.3 kJ around) | arrived |
| any of these in ↔ Around only | | "can't get there" |

## Bugs we hit
1. **The flat map forgot the walls.** Scanning from above a 4 m wall, the flat lidar sees nothing, so the map marked the wall "free". Now the flat map only learns at flying height.
2. **The crash check was 2D:** flying over a wall counted as hitting it. Now only things reaching up to the drone's height count.
3. **Every way over looked blocked.** The flat map's *safety margin* cells, next to walls, were treated as walls of unknown height, sealing every crossing. Only the wall cells themselves count now.
4. **Messages flip-flopped** between "over" and "around" when the costs were close (1.1 against 1.3 kJ): fixed with the 15 % hysteresis.

## Honest limits
- The building has **no roof**. A real building does: its top would never be seen from inside, so the drone would treat it as unknown height and stay inside.
- Thin things (wires, branches) are easy to miss with 504 beams. Real drones use far denser 3D lidars or depth cameras, and still miss wires.
- The energy numbers are a rough model, good for comparing routes, not for predicting battery percent.

## Self-check
1. Why can't the flat-lidar drone ever choose to go over a wall?
2. The 3D drone sees a wall's face but no beam has passed above it yet. What does it do, and why is that the safe choice?
3. A 20 m detour or a 4 m climb with a 10 m straight line: which costs less for a 1 kg drone?

## Answers
1. It only measures at one height, so it has no idea where the wall ends: as far as it knows, the wall goes up forever.
2. It treats the top as unknown and only goes around (or says it can't get there). Guessing a height it hasn't measured is how drones hit things.
3. Around: 20 m × 80 J ≈ 1.6 kJ. Over: 10 m × 80 + 4 m climb × ~140 + 4 m descent × ~120 ≈ 1.8 kJ. The detour is slightly cheaper, so with the 15 % rule it goes around.
