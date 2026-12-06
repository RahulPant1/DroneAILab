# 52 · Fixed-wing and VTOL: flying on a wing

**Big idea:** a multirotor holds itself up with its motors, all the time. A plane holds itself up with its **wing**, using its forward speed, and its motor only has to push against drag. That's why planes fly further on the same battery, and why mapping, delivery and long-range drones are often planes or **VTOL quadplanes**: they take off like a multirotor, then fly on a wing.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **30: Fixed-wing and VTOL: flying on a wing**. (This is DroneLab's own NumPy physics; ArduPlane's simulator is on the not-yet-approved list because of its disk space.)

## 1 · How a wing works
**Lift** = ½·ρ·V²·S·CL
- ρ = air density (1.225 kg/m³), V = airspeed (speed *through the air*), S = wing area.
- CL = lift coefficient. It grows with the **angle of attack** α (the angle between the wing and the oncoming air), about 5 per radian, until about **14°**. Beyond that, the air can't follow the curved top of the wing any more, it separates, and lift collapses: a **stall**.

**Drag** = ½·ρ·V²·S·(CD0 + k·CL²). CD0 is the drag of just pushing the shape through the air; k·CL² is the *induced* drag, the price of making lift. It is smaller for long, thin wings.

The DroneLab plane: 2 kg, 0.4 m² wing, 1.6 m span.

| Number | Formula | Plane | Quadplane (2.5 kg, draggier) |
|---|---|---|---|
| Stall speed | √(2mg / ρ·S·CLmax) | 7.4 m/s | 8.2 m/s |
| ... in a 45° banked turn | × √(1/cos 45°) | 8.8 m/s | 9.8 m/s |
| Best glide (L/D max) | where CD0 = k·CL² | 11.6 : 1 at 10.7 m/s | 9.5 : 1 at 10.8 m/s |

In a banked turn the wing must lift more than the weight (lift = weight / cos bank), so the stall speed goes up. That's why turning low and slow is dangerous.

## 2 · The autopilot (ArduPlane-like)
- **L1 guidance** steers for a point L1 metres ahead on the line: sideways acceleration = 2·V²·sin(η)/L1, bank = atan(a/g). It uses the *ground* velocity, so it handles wind.
- **TECS** (Total Energy Control System): height (g·h) and speed (V²/2) are both energy. The **throttle** adds or removes total energy; the **pitch** trades one for the other. When the plane is too slow, TECS gives priority to speed (nose down): that's its stall prevention.
- **Quadplane**: four lift motors hover it like a multirotor. To **transition**, the forward motor runs flat out while the lift motors hold the height. Once the airspeed passes 12 m/s, the wing takes over and the lift motors ramp down over 2 s. Back-transition: forward motor off, lift motors on, slow down, then hover and land.

## 3 · Results (calm air, cruise 16 m/s)

| Mission | Plane | Quadplane |
|---|---|---|
| 1 km trip and back (with take-off and landing) | **1.9 Wh** (0.8 Wh/km) | **9.3 Wh** (6.3 Wh of it on the lift motors) |
| Same distance as a multirotor at 12 m/s (estimate) | ~13 Wh | ~18 Wh |
| Landing | glides in: 0.8 m/s down, but **62 m** from the spot | hovers down: 0.3 m/s, **on the spot** |
| Transition / back | – | 2.6 s / 11.6 s |

- **The wing is cheap.** In level flight, thrust = drag ≈ weight / 10. The plane's motor draws about 52 W in level flight; hovering the same mass on rotors takes about 260 W.
- **A quadplane pays for its take-off and landing.** Two thirds of its energy on this short trip went into the few minutes of hovering. On a longer trip, the wing's advantage grows.
- **Faster isn't cheaper.** At 22 m/s the plane used 1.1 Wh/km instead of 0.8: drag grows with V².
- **Planes land where physics says.** The plane's touch-down point moves with the wind and with how far it floats in the flare. The quadplane simply hovers down on its spot.

**Glide** (motor off at 80 m): it glided 1,002 m, a ratio of 12.4:1. That's a bit more than L/D, because it also turned its extra speed into distance. With a tailwind it goes further.

**Stall** (motor off, and the "pilot" keeps pulling up to hold the height): the speed bleeds away, α passes 14°, and the wing stalls. The nose drops and a wing falls; it recovers, the pilot pulls again... **27 stalls** in under 40 s. It came down after **481 m** (half the proper glide) and hit the ground at 4.1 m/s (0.9 m/s when gliding). The lesson every pilot learns: without power you can't hold height by pulling. Lower the nose and fly at best-glide speed.

**Wind** (circuit, 8 m/s from the west): downwind the ground speed is 24 m/s and upwind 8 m/s. To fly the same square over the ground, the downwind turns need up to 45° of bank. In a strong headwind the autopilot flies faster through the air so it still makes progress over the ground (ArduPlane's `MIN_GNDSPD`).

## 4 · On real aircraft
- **ArduPlane**: `ARSPD_FBW_MIN/MAX` (airspeed limits), `TECS_*` (energy controller), `NAVL1_PERIOD` (L1 guidance), `LAND_*` (auto-landing), `MIN_GNDSPD`.
- **QuadPlane** (`Q_ENABLE`): `Q_ASSIST_SPEED` (the lift motors help below this airspeed), `Q_TRANSITION_MS` (hand-over time), `Q_TRANS_DECEL` (back-transition deceleration), `Q_WP_SPEED`.
- An **airspeed sensor** (pitot tube) matters on a plane: the wing feels airspeed, not ground speed.

## Self-check
1. Why does the stall speed go up in a banked turn?
2. On the 1 km trip the quadplane used 5× the plane's energy. Where did most of it go, and would the gap shrink or grow on a 20 km trip?
3. Why does pulling up without power end in a stall, and what should the pilot do instead?

## Answers
1. In a turn the lift must hold up the weight *and* pull the plane round: lift = weight / cos(bank), 1.41× at 45°. More lift at the same CLmax needs more speed: √1.41 = 1.19× the stall speed.
2. Into hovering: take-off, landing and the back-transition (6.3 of 9.3 Wh). That cost is the same for any trip length, so on 20 km it's a small part of the total. On the wing, the quadplane then costs about 1.4 Wh/km against the plane's 0.9: its extra mass and the drag of its booms and stopped rotors still cost about 50 % more.
3. Without thrust, holding height means trading speed for lift: the pilot raises the angle of attack until it passes the stall angle. Instead: lower the nose to best-glide speed (10.7 m/s here) and accept the descent. That's exactly what TECS does when the throttle is gone.
