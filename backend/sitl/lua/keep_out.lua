--[[
  keep_out.lua: a no-fly circle (say, round a school) that ArduPilot's own fence doesn't know about.
  Ten times a second: if the drone kept going straight, would it enter the circle before it could stop?
  Stopping distance = reaction (0.5 s of flying) + v² / (2 x braking) + a margin: at 10 m/s that's about 30 m,
  so it has to look well ahead (the same rule as DroneLab lesson 42). If so: BRAKE, say why, then fly home (RTL).
  DroneLab: backend/sitl/lua_scripts.py flies straight at it with and without this script.
--]]

-- ===== settings (metres, from home: north, east) =====
local CENTRE_N, CENTRE_E = 0.0, 40.0
local RADIUS_M = 12.0
local BRAKE_M_S2 = 2.0          -- how hard it can brake (careful: on the low side)
local MARGIN_M = 3.0
-- =====================================================

local MODE_RTL, MODE_BRAKE, MODE_LAND = 6, 17, 9
local braking_since = nil

local function distance_to_centre(n, e)
  return math.sqrt((n - CENTRE_N) ^ 2 + (e - CENTRE_E) ^ 2)
end

function update()
  if not arming:is_armed() then
    braking_since = nil
    return update, 100
  end
  local pos = ahrs:get_relative_position_NED_home()
  local vel = ahrs:get_velocity_NED()
  if not pos or not vel then
    return update, 100
  end
  local mode = vehicle:get_mode()
  if braking_since then
    -- stopped: now go home (RTL climbs and flies straight home: the zone must not be on that line, see below)
    if millis() - braking_since > uint32_t(1500) then
      vehicle:set_mode(MODE_RTL)
      braking_since = nil
    end
    return update, 100
  end
  if mode == MODE_RTL or mode == MODE_LAND then
    return update, 100
  end
  local now_d = distance_to_centre(pos:x(), pos:y())
  local v = math.sqrt(vel:x() ^ 2 + vel:y() ^ 2)
  if v < 0.3 then
    return update, 100
  end
  local stop_m = 0.5 * v + v * v / (2 * BRAKE_M_S2) + MARGIN_M
  -- closest the straight line ahead (up to stop_m) comes to the centre
  local ux, uy = vel:x() / v, vel:y() / v
  local along = (CENTRE_N - pos:x()) * ux + (CENTRE_E - pos:y()) * uy
  along = math.max(0, math.min(stop_m, along))
  local closest = distance_to_centre(pos:x() + ux * along, pos:y() + uy * along)
  if closest < RADIUS_M and along > 0 then
    vehicle:set_mode(MODE_BRAKE)
    braking_since = millis()
    -- a STATUSTEXT holds 50 characters at most
    gcs:send_text(4, string.format("No-fly zone %.0fm ahead, stop %.0fm: brake+home", now_d - RADIUS_M, stop_m))
  end
  return update, 100
end

gcs:send_text(6, string.format("keep_out: no-fly %.0fm at %.0fN %.0fE", RADIUS_M, CENTRE_N, CENTRE_E))
return update, 1000
