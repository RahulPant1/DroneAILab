--[[
  figure_eight.lua: fly a figure eight by itself, then stop where it started.
  Start: armed, in GUIDED, at least 4 m up, then set SCR_USER1 = 1 (a ground station, or a switch).
  Twenty times a second it sends a position AND a velocity (set_target_posvel_NED): the
  velocity is the feed-forward, so the drone doesn't lag behind the moving target (DroneLab lessons 21 and 41).
  The shape: east = A sin(t), north = A sin(t) cos(t) (a "lemniscate of Gerono"), slowly sped up for the first lap.
--]]

-- ===== settings =====
local SIZE_M = 15.0        -- half the width of the eight
local LAP_S = 30.0         -- time for one lap at full speed
local LAPS = 2
local DT_S = 0.05
-- =====================
local MODE_GUIDED = 4
local running, t, phase, start, last_ms = false, 0.0, 0.0, nil, nil

local function shape(ph, rate)
  local s, c = math.sin(ph), math.cos(ph)
  local e, n = SIZE_M * s, SIZE_M * s * c
  local ve, vn = SIZE_M * c * rate, SIZE_M * (c * c - s * s) * rate
  return n, e, vn, ve
end

function update()
  local go = param:get("SCR_USER1") == 1
  if not (go and arming:is_armed() and vehicle:get_mode() == MODE_GUIDED) then
    running = false
    return update, 100
  end
  if not running then
    start = ahrs:get_relative_position_NED_origin()
    if not start or -start:z() < 4.0 then
      return update, 100
    end
    running, t, phase, last_ms = true, 0.0, 0.0, millis()
    gcs:send_text(6, "Figure eight: off we go")
  end
  -- the real time since the last call: a script isn't always called exactly on time, so count with the clock
  local now = millis()
  local dt = (now - last_ms):tofloat() / 1000.0
  last_ms = now
  local full = 2 * math.pi / LAP_S
  local rate = full * math.min(1.0, t / 10.0)   -- ramp up over 10 s
  phase = phase + rate * dt
  t = t + dt
  local done = phase >= LAPS * 2 * math.pi
  if done then
    phase, rate = LAPS * 2 * math.pi, 0.0
  end
  local n, e, vn, ve = shape(phase, rate)
  local target = Vector3f()
  target:x(start:x() + n)
  target:y(start:y() + e)
  target:z(start:z())
  local vel = Vector3f()
  vel:x(vn)
  vel:y(ve)
  vel:z(0)
  if param:get("SCR_USER2") == 1 then
    vehicle:set_target_pos_NED(target, false, 0, false, 0, false, false)  -- position only: no feed-forward
  else
    vehicle:set_target_posvel_NED(target, vel)
  end
  if done then
    gcs:send_text(6, string.format("Figure eight: %d laps done", LAPS))
    param:set("SCR_USER1", 0)
    running = false
  end
  return update, math.floor(DT_S * 1000)
end

gcs:send_text(6, "figure_eight: GUIDED + SCR_USER1=1")
return update, 1000
