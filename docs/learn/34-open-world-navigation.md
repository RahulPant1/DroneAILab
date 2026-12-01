# 34 · The open world: learning to navigate

**Big idea:** real pilots don't fly toward "that way". They fly a **heading** to a **bearing** for a **distance**. The 🌍 open world is a big countryside to practise that in: roads, villages, farms, forests, lakes, and six landmarks to find.

## The world
- **It never ends.** It's built from 64 m squares (*chunks*). Each one is generated from the world's seed and its own position, so any chunk can be made at any time, in any order.
- **It's the same every time**, so you can learn your way: the Windmill is north-east of home, the Lighthouse is on an island in the Big Lake to the south-west.
- **The browser and the simulator build the same chunks.** The browser asks for the 11 × 11 chunks around the drone (704 m across) whenever it has moved one chunk. The simulator builds the ones near the drone to know what it can hit.
- **Trees, houses and landmarks are solid.** Touching one stops the motors. Landing on water is a splash.
- **The pilot's 200 m leash from home is lifted** (5 km here). Pick a speed: 🐢 1.5, 🐇 4, 🚀 8 or ⚡ 12 m/s.

## Sport mode
Above 3 m/s the keys don't just move a target point any more. They tell the controller the **speed** you want (a velocity *feedforward*, as in the agile-flight lesson). The target sits on the drone, and the controller is told "go 8 m/s that way".
- When you let go, it holds the spot where a firm stop would end: about v² / 8 metres, so **8 m from 8 m/s** and 18 m from 12 m/s.
- Real drones have the same switch (DJI "Sport", ArduPilot's speed limits).

## Heading, bearing, distance
- **Heading:** where the nose points, in degrees clockwise from north. 000 = north, 090 = east. It's the number in the middle of the compass tape.
- **Bearing:** the direction *to* something. The landmark icons sit on the tape at their bearing.
- **Turn = bearing − heading.** The quest box says "turn left 59°". Press Q until the landmark is under the yellow mark, then fly forward.
- **The minimap:** north-up (the map stays still and the arrow turns), or turning with you (ahead is always up). Pilots use both.

## Quests
"Find the Windmill" picks the nearest landmark you haven't found. Get within 25 m (in any direction, at any height) and you get a ⭐ and the time it took. Your stars are remembered.

Watch out: the Windmill is 17 m tall and the Radio Mast 60 m. Fly at 10 m straight at them and you hit them. Height matters as much as direction.

## 🚁 Fly me there (autopilot travel)
Press **🚁 Fly me there** on a quest, click the ground (further than 40 m) or **click the minimap**. Or say "go to the windmill"; in the open world, "come home" also travels this way. The drone then flies by itself, like a real drone's *Fly to* or ArduPilot's RTL:
1. **Plan:** the straight line to the target. Find the tallest thing within 6 m of it; the cruise height is that plus 5 m (at least 8 m). Something too tall to fly over (the 60 m Radio Mast) gets a detour point beside it.
2. **Climb** on the spot, **cruise** at your chosen speed (at least 4 m/s, speeding up and slowing down gently), **come down** to 3 m above whatever is at the target.

Any key or button takes over. A glowing beam marks the target, and the blue line is the planned route.

## 🪙 Coins and ⭐ stars
Trails of coins float a few metres up all over the countryside. Each landmark has a big star above its top, worth 10. Fly through them to collect them. You'll hear a ding, and the score is in the 📍 line.
- The simulator judges a catch on the drone's TRUE position, so with the GPS off and the camera drifting, you can miss a coin you *think* you're flying through.
- A trip *to* a landmark ends hovering just under its star, so "Fly me there" collects it.

## Try this
1. Find all six landmarks. Which order is quickest?
2. Switch the GPS off and use 👁 optical flow (lesson 33). Can you still find the Windmill? Watch the ghost drone drift, and whether the quest arrow still points the right way. It points from where the drone *thinks* it is.
3. Fly to the Big Lake with the camera on and the GPS off. What happens to the ghost over the water?

## Self-check
1. You're heading 090° and the Castle's bearing is 350°. Which way do you turn, and how far?
2. Why does letting go at 12 m/s take 18 m to stop, but at 4 m/s only 2 m?

## Answers
1. 350 − 90 = 260°, which is the same as −100°: turn left 100°.
2. Stopping distance grows with speed squared (v² / 2a). Three times faster needs nine times the distance.
