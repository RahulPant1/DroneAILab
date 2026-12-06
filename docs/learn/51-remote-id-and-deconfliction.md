# 51 · Sharing the sky: Remote ID and deconfliction

**Big idea:** when many drones fly in the same place (deliveries, inspections, hobby flights), something has to keep them apart. There are two layers, the same as for aircraft: **plan** so you won't meet (strategic), and **see and step aside** when you might (tactical). Both depend on knowing who is up there, which is what **Remote ID** is for. Everything in this lesson is simulated: nothing transmits.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **29: Sharing the sky: Remote ID and deconfliction**.

## 1 · Remote ID: the electronic number plate
Since 2023 in the US (FAA Part 89) and 2024 in the EU, most drones must broadcast **who they are and where they are**, over Bluetooth or Wi-Fi, so anyone nearby can receive it with a phone app. The messages follow a standard (ASTM F3411; ASD-STAN EN 4709-002 in Europe). Each message is **25 bytes**:

| Type | Message | What's in it |
|---|---|---|
| 0 | Basic ID | the ID (e.g. the serial number), what kind of aircraft |
| 1 | **Location** | latitude, longitude, heights, track, speeds, accuracy, time (at least once a second) |
| 3 | Self-ID | a short text ("survey flight") |
| 4 | System | where the **pilot** is, the operating area, the time |
| 5 | Operator ID | the operator's registration number |
| F | Message pack | several of the above in one packet (Bluetooth 5, Wi-Fi) |

DroneLab encodes them byte by byte (`backend/link/remoteid.py`), like the MAVLink lesson (45). For example, a drone 62 m up, heading 183° at 12.25 m/s:

```
12 22 03 31 00 ca 01 ed ea a0 e3 e8 58 00 00 4c 08 4c 08 4b 43 dc 01 01 00
```
- `12`: type 1 (Location), protocol version 2.
- `22`: status 2 (airborne), and a flag saying "add 180 to the track".
- `03`: track 3 (+ 180 = 183°).
- `31`: speed 49 × 0.25 = 12.25 m/s.
- `ca 01 ed ea`: latitude as a whole number of 10⁻⁷ degrees (little-endian).
- `4c 08`: height 2124 × 0.5 − 1000 = 62 m.
- `00 00`: pressure altitude unknown.

Remote ID is for **identification**, not for collision avoidance: it's one message a second, with no promise that anyone receives it. Here we see how far it can be pushed.

## 2 · The test: a busy delivery hub
8 pilots (2-12 in the Lab): half fly out from a hub, half fly in, so the routes meet there. Most want 60 m. Each flight climbs straight up, cruises straight, and descends.

- **Strategic deconfliction** (as in the FAA's UTM and the EU's U-space): pilots file their plans in turn. Each new plan is checked against the ones already accepted (first come, first served). If two would come within 50 m sideways and 15 m in height within 10 s of each other, the new one must move: to another height (40-120 m in 20 m steps), or later.
- **Tactical, from Remote ID**: every drone listens to the others' broadcasts and predicts where each will be over the next 25 s (straight on, from the last message). If it sees a conflict, it changes height by 20 m. The pilot who filed later gives way, and everyone gives way to a drone that doesn't listen.
- **A pilot who didn't file**: crosses the busiest flight's path at its height. Either it still broadcasts Remote ID, or it's **dark**: no plan, no broadcast.

A **loss of separation** = two flying drones closer than 30 m sideways *and* 10 m in height. A **near mid-air collision** = closer than 5 m.

## 3 · Results (10 random skies each)

| 8 pilots | Losses of separation | Near mid-air collisions | Closest (median) | Cost |
|---|---|---|---|---|
| No checks | 35 (in all 10 skies) | 5 | 7.5 m | – |
| Plans checked | **0** | 0 | 48 m | flights wait 27 s on average |
| Plans checked, + a pilot who didn't file | 10 | **8** | 2.8 m | |
| + avoidance from Remote ID (Wi-Fi) | **0** | 0 | 40 m | ~2 manoeuvres per sky |
| ... over Bluetooth 4 (shorter range) | 0 | 0 | 29 m (closer: heard later) | |
| + avoidance, but the drone is **dark** | 10 | 8 | 3.4 m | |

With 12 pilots: 87 losses of separation unchecked; 0 with plans, but each flight then waits **73 s** on average. A busy hub becomes a queue.

What to notice:
- **Planning removes the conflicts between people who plan.** It costs waiting, and the busier the sky, the more.
- **A plan check can't see anyone who didn't file.** Every unfiled crossing lost separation, and 8 of the 10 became near collisions.
- **Remote ID lets the others step aside**, even though it's only one message a second and a second old: a 25 s look-ahead is plenty at these speeds. Shorter range (Bluetooth 4, ~300 m) means hearing it later and passing closer.
- **Nothing in this system sees a dark drone.** That takes sensors: cameras, radar, or acoustic detection, on the drone or on the ground.
- The phone app showed the broadcasting drones 5-6 m away from where they really were (a message a second, plus encoding steps), and over Bluetooth 4 it heard them only a third of the time.

## 4 · In the real world
- **FAA Remote ID** (14 CFR Part 89) and **EU direct remote identification** (Delegated Regulation 2019/945) are in force. ArduPilot supports it through an add-on Remote ID module (OpenDroneID, `DID_` parameters).
- **Network Remote ID** sends the same information over the internet to a service, so it isn't limited by radio range.
- **U-space** in the EU and **UTM** in the US provide strategic deconfliction services; in some areas, plans must be approved before flight.
- Crewed aircraft use **ADS-B** (a stronger cousin of Remote ID) and **TCAS** (tactical avoidance that coordinates who climbs and who descends).

## Self-check
1. Why can't strategic deconfliction protect against a drone that never filed a plan?
2. The tactical layer only gets one message a second, up to a second old. Why does it still work here?
3. Why did the drones pass closer to the unfiled drone with Bluetooth 4 than with Wi-Fi?

## Answers
1. The check compares plans with each other. A drone with no plan isn't in the comparison at all.
2. At ~12 m/s a drone moves 12 m in a second, and the look-ahead is 25 s with a 40 m safety distance. Being a second late changes very little; losing the messages entirely (a dark drone) changes everything.
3. Bluetooth 4 reaches about 300 m instead of ~1 km, so the broadcast is heard later, leaving less time and distance to climb out of the way.
