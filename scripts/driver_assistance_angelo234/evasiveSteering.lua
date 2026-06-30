-- Evasive Steering Assist
-- When a collision is imminent and braking alone is insufficient,
-- applies small steering corrections to help avoid the obstacle.
--
-- luacheck: globals vec3 input_steering_angelo234 input_steering_driver_angelo234

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local logger = require('scripts/driver_assistance_angelo234/logger')

local system_enabled = false
local system_state = "ready"  -- ready, active, recovering
local evasive_timer = 0
local steer_direction = 0
local steer_magnitude = 0
local steer_ramp_timer = 0
local recovery_timer = 0
local last_obstacle_side = nil  -- 'left' or 'right' or nil

-- Configuration
local EVASIVE_STEER_MAGNITUDE = 0.35     -- max steering correction (-1 to 1)
local EVASIVE_STEER_RAMP_TIME = 0.15     -- seconds to reach full correction
local EVASIVE_HOLD_TIME = 1.0            -- seconds to hold evasive steer
local EVASIVE_RECOVERY_TIME = 0.5        -- seconds to smoothly return to center
local MIN_SPEED_FOR_EVASIVE = 4.17       -- 15 km/h minimum
local MAX_SPEED_FOR_EVASIVE = 27.8       -- 100 km/h maximum
local LATERAL_CLEARANCE_THRESHOLD = 2.0  -- meters of space needed on escape side
local OBSTACLE_WIDTH_MARGIN = 0.5        -- meters extra width for obstacle
local SIDE_SCAN_ANGLE = math.rad(45)     -- angle to scan for escape path
local SIDE_SCAN_DISTANCE = 15            -- meters to check for side clearance

function M.setEnabled(enabled)
  system_enabled = enabled and true or false
  if not system_enabled then
    system_state = "ready"
    steer_direction = 0
    steer_magnitude = 0
    evasive_timer = 0
    recovery_timer = 0
  end
  logger.log('I', 'evasive', string.format('Evasive Steering %s', system_enabled and 'enabled' or 'disabled'))
end

function M.isEnabled()
  return system_enabled
end

function M.getState()
  return system_state
end

-- Check if there's enough space on a given side to steer into
local function checkSideClearance(veh, veh_props, side_dir)
  if not veh or not veh_props then return false end

  local origin = veh_props.center_pos or veh:getPosition()
  if not origin then return false end

  -- Scan in the side direction plus a slight forward angle
  local scan_dir = veh_props.dir * 0.3 + side_dir * 1.0
  scan_dir = scan_dir:normalized()

  local hit = castRayStatic(origin, scan_dir, SIDE_SCAN_DISTANCE)
  if hit and hit < SIDE_SCAN_DISTANCE * 0.8 then
    return false  -- obstacle in the way
  end

  -- Also check slightly more forward
  local scan_dir_fwd = veh_props.dir * 0.6 + side_dir * 0.8
  scan_dir_fwd = scan_dir_fwd:normalized()
  local hit2 = castRayStatic(origin, scan_dir_fwd, SIDE_SCAN_DISTANCE * 0.6)
  if hit2 and hit2 < SIDE_SCAN_DISTANCE * 0.4 then
    return false
  end

  return true
end

-- Determine best escape direction based on obstacle position and clearance
local function determineEscapeDirection(veh, veh_props, obstacle_center)
  if not veh_props or not obstacle_center then return 0 end

  local rel = obstacle_center - (veh_props.center_pos or veh_props.front_pos)
  local lateral = rel:dot(veh_props.dir_right)

  -- Determine which side the obstacle is on
  local preferred_side
  if lateral < 0 then
    preferred_side = 1   -- steer right (obstacle is left)
    last_obstacle_side = 'left'
  else
    preferred_side = -1  -- steer left (obstacle is right)
    last_obstacle_side = 'right'
  end

  -- Check if the escape path is clear
  local escape_dir = veh_props.dir_right * preferred_side
  if checkSideClearance(veh, veh_props, escape_dir) then
    return preferred_side
  end

  -- Try the other direction as fallback
  local fallback_dir = veh_props.dir_right * (-preferred_side)
  if checkSideClearance(veh, veh_props, fallback_dir) then
    return -preferred_side
  end

  -- No clear escape path, return 0 (don't steer)
  return 0
end

-- Main update: called when obstacle braking system detects imminent collision
function M.update(dt, veh, veh_props, obstacle_distance, obstacle_center, obstacle_velocity)
  if not system_enabled then return 0 end
  if not veh or not veh_props then return 0 end

  local speed = veh_props.speed or 0

  -- Speed gate
  if speed < MIN_SPEED_FOR_EVASIVE or speed > MAX_SPEED_FOR_EVASIVE then
    if system_state ~= "ready" then
      system_state = "ready"
      steer_magnitude = 0
      steer_direction = 0
    end
    return 0
  end

  -- Check if the driver is providing significant steering input
  local driver_steer = math.abs(input_steering_driver_angelo234 or 0)
  if driver_steer > 0.3 then
    -- Driver is already steering, don't interfere
    if system_state ~= "ready" then
      system_state = "ready"
      steer_magnitude = 0
    end
    return 0
  end

  if system_state == "ready" or system_state == "recovering" then
    -- Check if we need to activate
    if obstacle_distance and obstacle_distance < 8.0 and obstacle_distance > 0 then
      local direction = determineEscapeDirection(veh, veh_props, obstacle_center)
      if direction ~= 0 then
        system_state = "active"
        steer_direction = direction
        evasive_timer = 0
        steer_ramp_timer = 0
        steer_magnitude = 0
        logger.log('I', 'evasive',
          string.format('EVASIVE ACTIVE: obstacle at %.1f m, steering %s',
            obstacle_distance, direction > 0 and 'RIGHT' or 'LEFT'))
      end
    end
  end

  if system_state == "active" then
    evasive_timer = evasive_timer + dt
    steer_ramp_timer = steer_ramp_timer + dt

    -- Ramp up steering
    local ramp = math.min(steer_ramp_timer / EVASIVE_STEER_RAMP_TIME, 1.0)
    steer_magnitude = steer_direction * EVASIVE_STEER_MAGNITUDE * ramp

    -- Hold for specified duration, then recover
    if evasive_timer >= EVASIVE_HOLD_TIME then
      system_state = "recovering"
      recovery_timer = 0
    end

    return steer_magnitude
  end

  if system_state == "recovering" then
    recovery_timer = recovery_timer + dt
    local recovery_progress = math.min(recovery_timer / EVASIVE_RECOVERY_TIME, 1.0)
    steer_magnitude = steer_direction * EVASIVE_STEER_MAGNITUDE * (1.0 - recovery_progress)

    if recovery_progress >= 1.0 then
      system_state = "ready"
      steer_direction = 0
      steer_magnitude = 0
      last_obstacle_side = nil
    end

    return steer_magnitude
  end

  return 0
end

function M.reset()
  system_state = "ready"
  steer_direction = 0
  steer_magnitude = 0
  evasive_timer = 0
  recovery_timer = 0
  last_obstacle_side = nil
end

return M
