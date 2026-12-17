-- Traffic Sign Recognition (TSR) via Map Data
-- Reads speed limits from BeamNG's map/graph data and displays them.
-- When active, feeds the speed limit into Adaptive Cruise Control.
--
-- luacheck: globals map mapmgr ui_message Engine

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local logger = require('scripts/driver_assistance_angelo234/logger')

local SPEED_LIMIT_UNKNOWN = -1
local current_speed_limit = SPEED_LIMIT_UNKNOWN
local displayed_speed_limit = SPEED_LIMIT_UNKNOWN
local speed_limit_source = nil  -- 'map', 'graph', or nil
local warning_played = false
local warning_enabled = true
local update_timer = 0
local UPDATE_INTERVAL = 1.0  -- 1 Hz update rate

-- Mapping of game-defined speed limit values to km/h
-- BeamNG uses speed limits in m/s; we convert to common limits
local function getNearestSpeedLimitKmh(speed_ms)
  if not speed_ms or speed_ms <= 0 then return nil end
  local limits_kmh = { 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130 }
  local nearest = limits_kmh[1]
  local nearest_diff = math.abs(speed_ms * 3.6 - nearest)
  for _, limit in ipairs(limits_kmh) do
    local diff = math.abs(speed_ms * 3.6 - limit)
    if diff < nearest_diff then
      nearest = limit
      nearest_diff = diff
    end
  end
  return nearest
end

-- Query map data for speed limit at the vehicle's current position
local function querySpeedLimitFromMap(veh)
  if not veh then return nil end

  -- Try mapmgr road rules first (most reliable)
  if mapmgr and mapmgr.rules then
    local rules = mapmgr.rules
    if rules.speedLimits then
      local pos = veh:getPosition()
      if pos then
        -- Check for nearby speed limit zones
        for _, zone in ipairs(rules.speedLimits) do
          if zone.position and zone.radius then
            local dist = (vec3(zone.position) - vec3(pos)):length()
            if dist <= (zone.radius or 50) then
              local limit = getNearestSpeedLimitKmh(zone.speed)
              if limit then
                speed_limit_source = 'map'
                return limit / 3.6  -- return in m/s
              end
            end
          end
        end
      end
    end
  end

  -- Try map.findClosestRoad for speed data
  if map and type(map.findClosestRoad) == "function" then
    local pos = veh:getPosition()
    if pos then
      local ok, result = pcall(map.findClosestRoad, pos)
      if ok and result then
        local speed_limit = result.speedLimit or result.speed_limit
        if speed_limit and speed_limit > 0 then
          speed_limit_source = 'graph'
          return speed_limit  -- already in m/s from game data
        end
      end
    end
  end

  -- Fallback: check AI graph for road speed hints
  local wps_props = extra_utils.getWaypointStartEndAdvanced(
    extra_utils.getVehicleProperties(veh),
    extra_utils.getVehicleProperties(veh),
    veh:getPosition(),
    nil
  )
  if wps_props and wps_props.speed_limit and wps_props.speed_limit > 0 then
    speed_limit_source = 'graph'
    return wps_props.speed_limit
  end

  return nil
end

local function getDisplaySpeedKmh()
  if current_speed_limit <= 0 then return nil end
  return math.floor(current_speed_limit * 3.6 + 0.5)
end

local function formatSpeedLimit()
  local kmh = getDisplaySpeedKmh()
  if not kmh then return nil end
  return tostring(kmh)
end

function M.getSpeedLimit()
  if current_speed_limit <= 0 then return nil end
  return current_speed_limit
end

function M.isSpeedLimitActive()
  return current_speed_limit > 0
end

function M.getSpeedLimitKmh()
  return getDisplaySpeedKmh()
end

function M.getSpeedLimitSource()
  return speed_limit_source
end

function M.getDisplaySpeedLimit()
  return formatSpeedLimit()
end

function M.setWarningEnabled(enabled)
  warning_enabled = enabled and true or false
end

function M.isWarningEnabled()
  return warning_enabled
end

function M.update(dt, veh)
  if not veh then return end

  update_timer = update_timer + dt
  if update_timer < UPDATE_INTERVAL then return end
  update_timer = 0

  local new_limit = querySpeedLimitFromMap(veh)
  current_speed_limit = new_limit or SPEED_LIMIT_UNKNOWN

  -- Log changes
  if current_speed_limit ~= displayed_speed_limit then
    displayed_speed_limit = current_speed_limit
    if current_speed_limit > 0 then
      logger.log('I', 'tsr',
        string.format('Speed limit: %d km/h (source: %s)', getDisplaySpeedKmh(), speed_limit_source or 'unknown'))
      warning_played = false
    else
      logger.log('I', 'tsr', 'Speed limit: unknown')
    end
  end

  -- Audible warning when exceeding speed limit
  local wave = behavior.alertWave(extra_utils.alertChoice('tsr'), 'art/sound/proximity_tone_50ms_moderate.wav')
  if warning_enabled and wave and behavior.ignitionOn() and current_speed_limit > 0 and veh.getVelocity then
    local speed = vec3(veh:getVelocity()):length()
    local over_limit = speed - current_speed_limit
    if over_limit > 5.0 and not warning_played then  -- more than 18 km/h over
      Engine.Audio.playOnce('AudioGui', wave)
      warning_played = true
    elseif over_limit <= 2.0 then
      warning_played = false
    end
  end
end

function M.reset()
  current_speed_limit = SPEED_LIMIT_UNKNOWN
  displayed_speed_limit = SPEED_LIMIT_UNKNOWN
  speed_limit_source = nil
  warning_played = false
  update_timer = 0
end

return M
