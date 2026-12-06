# 45 · The radio link: MAVLink bytes, range, bandwidth and signing

**Big idea:** the drone and the ground station (QGroundControl, Mission Planner) talk over a radio, in a language called **MAVLink**. Everything you see on the ground station's map arrived as a few dozen bytes, a little late, and sometimes not at all. A good pilot knows how far the link reaches, how much it can carry, and what the drone does when it goes quiet.

In DroneLab: 🔧 Engineer → 🧪 Lab → experiment **23: The radio link and MAVLink**.

## 1 · What a MAVLink packet looks like
Every message is a small packet. This is the drone's HEARTBEAT ("I'm here, I'm a quadcopter, I'm armed, I'm in AUTO"), byte by byte:

```
[start] FD  [len] 09  [flags] 00 00  [seq] 00  [sys/comp] 01 01  [msg id] 00 00 00  [payload] 03 00 00 00 02 03 59 04 03  [crc] 56 8F
```

- **FD**: "a MAVLink 2 packet starts here".
- **len**: how many payload bytes follow (9).
- **seq**: counts 0, 1, 2 … 255, 0 … The receiver spots lost packets from the gaps.
- **sys/comp**: who sent it. The drone is system 1; a ground station is usually 255.
- **msg id**: which message (0 = HEARTBEAT, 33 = GLOBAL_POSITION_INT …).
- **payload**: the numbers, packed tightly (`03 00 00 00` = mode 3 = AUTO; `02` = quadcopter; `03` = ArduPilot).
- **crc**: a checksum. If any bit got flipped on the way, it won't match and the packet is thrown away.

DroneLab builds these bytes itself (`backend/link/mavlink_raw.py`), and the tests check that every byte matches **pymavlink**, the library real ground stations use.

## 2 · Range: the signal fades with distance
Radio power spreads out: **double the distance, a quarter of the power (−6 dB)**. Each radio has a *sensitivity*, the weakest signal it can still decode. Close to it, bits start going wrong, and a packet with one wrong bit is lost (or caught by the CRC). Long packets are lost more often than short ones.

| Radio (100 mW, low drone) | Half the packets lost at about | Carries (towards the ground) |
|---|---|---|
| 📻 433 MHz telemetry radio (SiK-style) | 2.9 km | ~4,000 bytes/s |
| 📶 2.4 GHz Wi-Fi | 290 m | ~130,000 bytes/s |
| 📡 900 MHz long range (LoRa-style) | 9.8 km | ~380 bytes/s |

Real ranges depend on antennas, height and trees. The pattern holds, though: **long range means slow, fast means short.**

Flying the 433 MHz radio out to 4 km: past about 3 km the packets got lost, the map was up to 9 s out of date, and the drone came home on its own (next section).

## 3 · Bandwidth: you can't send everything
ArduPilot's normal stream (attitude 10×/s, position 5×/s, plus status) is about **2,250 bytes/s**:

| | Fills the link | What happened |
|---|---|---|
| 433 MHz, normal stream | 55 % | news ~20 ms old, almost nothing lost |
| 433 MHz, **50 Hz attitude** | 162 % | the radio's buffer overflowed: 1,320 packets thrown away, news **0.47 s** late |
| LoRa, normal stream | 589 % | 79 % lost, news **2.7 s** late, the map up to 18 s behind |
| LoRa, minimal stream (1×/s each) | 46 % | fine: 0 lost |

When you ask for more than the radio can carry, packets wait in its buffer (**latency**), then get thrown away. Real SiK radios tell ArduPilot how full their buffer is (RADIO_STATUS), and ArduPilot slows its stream down. The pilot's fix is the same: ask for less (`SRx_` stream rates in ArduPilot, or the "telemetry rate" in the ground station).

## 4 · When the link goes quiet: the GCS failsafe
The ground station sends its own HEARTBEAT once a second. If the drone hears none for `FS_GCS_TIMEOUT` (5 s) and `FS_GCS_ENABLE` is on, it flies home (RTL).

With Wi-Fi, told to fly 600 m:

| GCS failsafe | Furthest out | Map out of date (worst) | Map wrong by |
|---|---|---|---|
| on | 420 m (RTL at 384 m) | 22 s | 89 m |
| **off** | 600 m | **50 s** | **269 m** |

Without the failsafe the mission carried on with nobody watching. The drone came back because the mission said so; if anything had gone wrong out there, nobody would have known.

## 5 · Signing: who is allowed to command the drone?
MAVLink without signing believes **anyone** on the same radio settings. In the Lab, 25 s in, a stranger 80 m from the drone sends "LAND". With no signing, the drone landed in a field 265 m away.

**Signing** adds 13 bytes to every packet:
- a link id;
- a timestamp (so an old recorded packet can't be replayed);
- the first 6 bytes of **SHA-256(secret key + the packet + timestamp)**.

Without the 32-byte key, nobody can make a signature the drone accepts. With signing on, the stranger's LAND was ignored. The cost: the stream grew from 2,254 to 2,969 bytes/s (+32 %).

In ArduPilot the key is set with `SETUP_SIGNING` (Mission Planner / MAVProxy `signing setup`). It only works while disarmed. ArduPilot still accepts unsigned packets on **SERIAL0** (the USB cable, assumed private), so signing protects the radios. Another defence: the `MAV_OPTIONS` bit that accepts commands only from the ground station's system id.

## Checked on real ArduPilot
`python -m backend.sitl.link_check --write` repeats sections 4 and 5 on ArduCopter SITL ([docs/results/link-check.md](../results/link-check.md)):

| | ArduPilot did |
|---|---|
| heartbeats stop 60 m out, `FS_GCS_ENABLE` = 1 | RTL **4.4 s** later (5 s after the last heartbeat it heard), landed at home |
| … the heartbeats come back | it **stays in RTL** ("GCS Failsafe Cleared", but you must take control yourself) |
| heartbeats stop, `FS_GCS_ENABLE` = 0 | nothing: still hovering 60 m out after 15 s |
| stranger's LAND on a second port, no signing | obeyed ("accepted") |
| … after `SETUP_SIGNING`, unsigned | **ignored**: no reply at all, still flying |
| … the same LAND signed with the key | obeyed |

ArduPilot only counts the ground station as "there" when it hears its HEARTBEAT (or RC override / MANUAL_CONTROL) from `MAV_GCS_SYSID`. Commands alone don't keep the failsafe away.

## Self-check
1. The ground station shows the drone 100 m from where it really is. Name two reasons.
2. Why does a 50 Hz attitude stream make the *position* on the map late?
3. You fly with LoRa for range. What must you change, and why?
4. A stranger recorded one of your signed "LAND" packets. Why can't they replay it tomorrow?

## Answers
1. Lost packets (no new position for a while) and latency (the positions are old when they arrive). Both grow near the edge of the range or when the link is overloaded.
2. All messages share one queue. Extra attitude packets fill it, so the position packets wait behind them (or are thrown away).
3. The stream rate: LoRa carries a few hundred bytes a second, so send only about 1 message of each kind per second.
4. The timestamp: the drone only accepts signatures with a newer timestamp than the last one it saw, and changing the timestamp breaks the signature.
