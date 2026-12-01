# 36 · Delivery missions: payload, energy and rules

**Big idea:** a delivery drone isn't just flying from A to B. Before every job it has to answer three questions. Can I lift it? Do I have the energy for the whole trip, with some left over? And am I allowed to fly that way? 🎮 Play → **📦 Deliveries** is a game built on exactly those questions.

## How the game works
1. **A job on offer:** "0.12 kg from the Depot to the Windmill · 480 m round trip · 123 points", with a **pre-flight check**:
   - ✅ / ⛔ **payload:** this drone can carry 0.35 kg;
   - ✅ / ⚠️ / ⛔ **battery:** the trip needs about X %, you have Y %, and you should keep a 25 % reserve;
   - **wind:** each job brings its own, set when you accept.
2. **Accept** or **Decline**. Declining a job that's too heavy gives +10 points for a safe decision.
3. **Pick up:** come down under 2 m over the glowing pad and hold still for 2 s, like a winch delivery. The parcel now hangs under the drone, and the physics really is heavier.
4. **Deliver** the same way, at the customer's pad. Then the next job.
5. **🔋 Land on the depot pad** (home) for a fresh battery.

**🚁 Fly me there** flies to the current pad by the rules. So does saying "deliver it". The other phrases are "deliveries", "accept the job" and "next job".

## Payload: why 0.35 kg?
- **More weight needs more power, and not in a straight line:** the hover power grows like **mass^1.5** (momentum theory: to hold more weight, the propellers must push air down faster).
  - Measured: 152 W hovering empty, **165 W with 0.3 kg**, which is exactly 1.3^1.5 × the empty figure.
- **The controller isn't told about the parcel.** Its altitude integral term has to learn the extra weight, and it can make up about 40 % of the drone's own mass.
  - With **0.6 kg** the drone **sank to the ground**: there's thrust left in the motors, but the autopilot can't use it to hold height.
  - That's why real drones publish a maximum payload, and why the game's "heavy" jobs fail the check.

## Energy: will the battery last?
- **The estimate:** time in the air for every leg (cruise at your speed, slowed by a third of the wind; climbs, descents and the pad) × the hover power for that leg's mass × 1.15, plus the energy to climb.
- **It's deliberately on the safe side:** for the Windmill job it said 31 %, and the flight really used about 18 %. Real operators also keep a **reserve** (20–30 %) for wind changes, a go-around or a detour.
- **Surprise:** flying *slower* needs **more** battery (59 % at 4 m/s against 31 % at 8 m/s for the same job). A multirotor pays its hover power every second it's in the air, so a shorter trip saves more than a gentle one. Real drones have a best cruise speed for the same reason.

## Rules: where you may fly
- **Village centres are no-fly zones** (red cylinders, 45 m radius): entering one costs 40 points. Real delivery drones keep away from where people gather. In Europe, the "Specific" category requires distance from uninvolved people.
- **Don't fly low over houses** (within 15 m of a roof): −5 per pass.
- **The autopilot follows the rules:** it plans round zone centres, and cruises 15 m above any roof on the way. On the first Windmill trip that meant 23 m up, round the centre of Fernvale, and no penalties.

## Try this
1. Take a heavy job anyway. What happens on the way up?
2. Do the same job at 🚶 Normal and at 🚀 Fast. Compare the battery check, and the battery actually used.
3. Fly a job by hand, straight through a village. How many points does the shortcut cost?

## Self-check
1. Why does 30 % more weight need about 48 % more hover power?
2. Why can flying faster use less battery on a multirotor?
3. The drone has thrust to spare, so why does it still sink with a 0.6 kg parcel?

## Answers
1. Hover power grows like mass^1.5: 1.3^1.5 ≈ 1.48.
2. Most of the power goes into just staying up (hover power), and you pay it every second. A shorter flight time saves more than the extra power of flying faster costs, up to a point.
3. The controller doesn't know about the parcel. Its integral term can only add so much (about 40 % of the drone's own weight), so it never asks the motors for enough.
