# 44 · Your own code on the flight controller: Lua scripts

**Big idea:** ArduPilot can run small programs written in **Lua** *on the flight controller itself*, next to its own code. You don't have to change or rebuild the firmware: copy a `.lua` file onto the SD card (`APM/scripts/`), set `SCR_ENABLE` = 1, reboot. That's how people add a custom failsafe, a special manoeuvre, or a check for their own hardware.

## How a script works
Every script has the same shape:

```lua
function update()
  -- look at the drone: where is it, how fast, the battery, the mode...
  -- decide: change mode, send a target, say something to the ground station
  return update, 100      -- "call me again in 100 ms"
end
return update, 1000       -- first call after 1 s
```

ArduPilot calls `update()` again and again. The script must be **quick** each time: it shares the processor with the code that keeps the drone in the air, and ArduPilot stops a script that hogs it.

Things a script can ask and do (a few of hundreds):
- `ahrs:get_relative_position_NED_home()`, `ahrs:get_velocity_NED()`: where it is and how fast (north, east, down)
- `battery:voltage(0)`, `battery:current_amps(0)`, `battery:consumed_mah(0)`
- `vehicle:get_mode()`, `vehicle:set_mode(6)`: 6 = RTL, 17 = BRAKE, 4 = GUIDED
- `vehicle:set_target_posvel_NED(pos, vel)`: in GUIDED, "be here, going this fast"
- `param:get("SCR_USER1")`: read any parameter (the `SCR_USER1..6` ones are free for your scripts)
- `gcs:send_text(4, "hello")`: a message on the ground station (at most **50 characters**!)

## Our three scripts (`backend/sitl/lua/`, flown on ArduPilot's simulator)
Run them with `python -m backend.sitl.lua_scripts --write`; results in [docs/results/lua-scripts.md](../results/lua-scripts.md).

### 🚫 keep_out.lua: a no-fly circle
A circle (12 m round, 40 m east of home) that ArduPilot's own fence doesn't know about: a school, say. Told to fly straight through it, the drone **without** the script flew right through the middle. **With** it, the drone braked, said why, and flew home, never closer than about 17 m to the centre.

The first version looked 1.5 s ahead and still got 5 m inside: at about 7-10 m/s, stopping takes far more than 1.5 s of flying. The fix is the rule from lesson 42: look ahead by the **stopping distance**, reaction + *v²/2a* + a margin.

### ∞ figure_eight.lua: a manoeuvre ArduPilot doesn't have
In GUIDED, set `SCR_USER1` = 1 and it flies two laps of a 30 m figure eight by itself, then stops. Twenty times a second it sends a target position **and the target's velocity**:

| | Behind the moving target | Off the shape |
|---|---|---|
| position + velocity (feed-forward) | 0.6 m | 0.4 m |
| position only (`SCR_USER2` = 1) | 3.6 m (up to 5.8 m) | 0.2 m |

The same feed-forward lesson as racing (lesson 21) and chasing (lesson 41): without the speed, the drone only reacts once it's behind.

**A bug worth knowing:** the first version counted time by adding 0.05 s per call. But ArduPilot doesn't always call a script exactly on time, so the target ran slow. Always measure real time: `millis()`.

### 🔋 battery_home.lua: come home while you still can
ArduPilot's battery failsafe looks at fixed numbers ("RTL when 250 mAh are left"). It doesn't know how far away you are. This script works out, once a second:
- **time left** = the charge left (keeping 20 % back) ÷ the current it's using
- **time home** = climb to the RTL height + distance ÷ RTL speed + coming down (fast, then slowly for the last 10 m)

…and goes home when time left < time home × 1.3. It also goes home if the cells sag under 3.4 V for 3 s. With a small 1000 mAh battery, sent 350 m away to hover:

| | Went home at | Got home? |
|---|---|---|
| no failsafe | never | no: the battery went flat 350 m away |
| ArduPilot's failsafe (RTL at 250 mAh left) | 25 % | no: flat 150 m from home |
| battery_home.lua | 73 %, on the way out | yes, with 15 % left |

Its first version assumed 15 s to land and arrived with 2 %: from 30 m up, ArduPilot comes down at 1.5 m/s and then 0.5 m/s, more like a minute. It now reads the real speeds from ArduPilot's own parameters (`WP_SPD_DN`, `LAND_SPD_MS`, `LAND_ALT_LOW_M`).

## Safety
- A script can change modes and send targets: test it in the simulator first, every time.
- Keep a switch that turns your behaviour off (`SCR_USER1` here), and know which mode you'll flip to by hand.
- Long loops freeze the script (ArduPilot kills it): do a little each call.

## Self-check
1. Why does keep_out.lua look further ahead at higher speed?
2. The figure eight works in the simulator. On the real drone it's always a bit behind. What would you check first?
3. You hover 200 m away; the battery's at 40 %. ArduPilot's failsafe is set to 25 %. Why might you still not make it home?

## Answers
1. Stopping distance grows with the speed **squared**: twice as fast needs four times the room.
2. Is the velocity (feed-forward) being sent, and is the script's clock real time (`millis()`)? Then the drone's own tuning.
3. 25 % might be less than the trip home takes, and the current climbs while flying fast and climbing: the failsafe doesn't know how far away you are.
