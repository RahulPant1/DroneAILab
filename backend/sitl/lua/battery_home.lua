--[[
  battery_home.lua: come home while the battery can still get you there.
  Once a second it works out:
    time left  = the charge still in the battery / the current it's using now (with a 20 % reserve kept back)
    time home  = climb to RTL height + distance home / the RTL speed + coming down (fast, then slowly for the
                 last LAND_ALT_LOW_M metres): read from ArduPilot's own parameters, so it matches what RTL does
  If time left < time home x 1.3, it flies home (RTL) and says why. It also watches the voltage SAG: if the
  cells stay under 3.4 V (under load) for 3 s, the battery is weaker than its numbers say: home, now.
  ArduPilot's own battery failsafe (BATT_LOW_MAH, BATT_LOW_VOLT) only looks at fixed numbers, not the trip home.
--]]

-- ===== settings =====
local CELLS = 4
local RESERVE = 0.20          -- keep 20 % for landing and surprises
local SAFETY = 1.3
local SAG_V_PER_CELL = 3.4
-- =====================
local MODE_RTL, MODE_LAND = 6, 9
local low_since = nil
local said = false
local amps_avg = nil          -- the current, averaged over ~10 s (one burst of climbing shouldn't panic it)

local function p(name, default)
  local v = param:get(name)
  if v == nil or v <= 0 then return default end
  return v
end

function update()
  if not arming:is_armed() then
    said, low_since = false, nil
    return update, 1000
  end
  local mode = vehicle:get_mode()
  if mode == MODE_RTL or mode == MODE_LAND then
    return update, 1000
  end
  local cap = battery:pack_capacity_mah(0)
  local used = battery:consumed_mah(0)
  local amps = battery:current_amps(0)
  local volts = battery:voltage(0)
  local pos = ahrs:get_relative_position_NED_home()
  if not cap or not used or not amps or not pos or amps < 1 then
    return update, 1000
  end
  local left_mah = cap * (1 - RESERVE) - used
  amps_avg = amps_avg and (amps_avg + 0.1 * (amps - amps_avg)) or amps
  local left_s = left_mah / 1000 / amps_avg * 3600
  -- ArduCopter 4.7: RTL_SPEED_MS (0 = use WP_SPD), both in m/s
  local speed = param:get("RTL_SPEED_MS") or 0
  if speed <= 0 then speed = param:get("WP_SPD") or 5 end
  speed = math.max(speed, 1)
  local alt = -pos:z()
  local low = p("LAND_ALT_LOW_M", 10)
  local climb_s = math.max(p("RTL_ALT_M", 15) - alt, 0) / p("WP_SPD_UP", 2.5)
  local top = math.max(alt, p("RTL_ALT_M", 15))
  local down_s = math.max(top - low, 0) / p("WP_SPD_DN", 1.5) + math.min(top, low) / p("LAND_SPD_MS", 0.5)
  local home_s = climb_s + math.sqrt(pos:x() ^ 2 + pos:y() ^ 2) / speed + down_s
  if volts / CELLS < SAG_V_PER_CELL then
    low_since = low_since or millis()
  else
    low_since = nil
  end
  if low_since and millis() - low_since > uint32_t(3000) then
    gcs:send_text(2, string.format("Battery sag %.2fV/cell: going home", volts / CELLS))
    vehicle:set_mode(MODE_RTL)
  elseif left_s < home_s * SAFETY then
    gcs:send_text(2, string.format("Battery %.0fs left, home %.0fs: going home", left_s, home_s))
    vehicle:set_mode(MODE_RTL)
  elseif not said then
    gcs:send_text(6, string.format("battery_home: %.0fs left, home %.0fs", left_s, home_s))
    said = true
  end
  return update, 1000
end

gcs:send_text(6, "battery_home.lua watching the battery")
return update, 1000
