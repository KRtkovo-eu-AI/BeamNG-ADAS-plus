-- Auto Park Assist
-- Finds suitable parking spaces (parallel & perpendicular) and
-- executes autonomous parking maneuvers.
--
-- luacheck: globals input_steering_angelo234 input_throttle_angelo234
-- luacheck: globals input_brake_angelo234 input_steering_driver_angelo234 electrics

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local logger = require('scripts/driver_assistance_angelo234/logger')

-- Parking state machine
local STATE = {
  IDLE = "idle",
  SCANNING = "scanning",
  SPOT_FOUND = "spot_found",
  POSITIONING = "positioning",
  PARKING = "parking",
  COMPLETE = "complete",
  ABORTED = "aborted",
}

local state = STATE.IDLE
local park_type = nil         -- 'parallel' or 'perpendicular'
local park_side = nil         -- 'left' or 'right'
local phase_timer = 0
local phase_index = 0
local target_positions = {}   -- table of {x, z} waypoints
local start_pos = nil
local spot_dimensions = nil

-- Configuration
local SCAN_SPEED = 2.78               -- 10 km/h max scan speed
local SCAN_INTERVAL = 0.25            -- seconds between gap measurements
local MIN_PARALLEL_SPACE = 6.0        -- minimum length for parallel spot
local MIN_PERPENDICULAR_SPACE = 2.8   -- minimum width for perpendicular spot
local MAX_PARK_DISTANCE = 30          -- meters to look ahead for spots
local PARK_SPEED = 1.39               -- 5 km/h parking speed
local STEER_PARK_KP = 0.08
local STEER_PARK_KI = 0.0
local STEER_PARK_KD = 0.15
local THROTTLE_PARK = 0.15
local BRAKE_STOP = 0.3

-- Internal PID state
local steer_integral = 0
local last_steer_error = 0
local scan_accum = {}

function M.isActive()
  return state ~= STATE.IDLE and state ~= STATE.COMPLETE and state ~= STATE.ABORTED
end

function M.getState()
  return state
end

function M.getParkType()
  return park_type
end

function M.getStatusText()
  if state == STATE.IDLE then return "Park Assist: Off" end
  if state == STATE.SCANNING then return "Scanning for spots..." end
  if state == STATE.SPOT_FOUND then
    return string.format("Spot found! %s %s",
      tostring(park_type or "?"), tostring(park_side or "?"))
  end
  if state == STATE.POSITIONING then return "Positioning..." end
  if state == STATE.PARKING then return "Parking..." end
  if state == STATE.COMPLETE then return "Parking complete!" end
  if state == STATE.ABORTED then return "Parking aborted" end
  return "Unknown"
end

-- Start automatic parking search
function M.startScanning(veh)
  if not veh then return false end
  state = STATE.SCANNING
  phase_timer = 0
  scan_accum = {}
  start_pos = extra_utils.getVehicleProperties(veh)
  logger.log('I', 'park', 'Auto park: scanning for spaces')
  return true
end

-- Abort parking
function M.abort()
  state = STATE.ABORTED
  steer_integral = 0
  last_steer_error = 0
  phase_index = 0
  logger.log('I', 'park', 'Auto park: aborted')
end

-- Simulated spot detection: looks at clear space alongside the vehicle
local function scanForSpots(dt, veh, veh_props)
  if not veh_props then return nil end
  local speed = veh_props.speed or 0

  if speed > SCAN_SPEED then
    logger.log('D', 'park', 'Scanning: too fast')
    return nil  -- driving too fast to scan
  end

  phase_timer = phase_timer + dt
  if phase_timer < SCAN_INTERVAL then return nil end
  phase_timer = 0

  -- Use raycasts to measure clear space on each side
  local pos = veh_props.center_pos or veh:getPosition()
  local right = veh_props.dir_right
  local fwd = veh_props.dir

  -- Scan the right side
  local right_hit = castRayStatic(pos, right, 5.0)
  local right_clear = right_hit or 5.0

  -- Scan the left side
  local left_hit = castRayStatic(pos, -right, 5.0)
  local left_clear = left_hit or 5.0

  -- Accumulate clear distances to find gaps
  -- Simplified: if we have > MIN_PARALLEL_SPACE clear along the side,
  -- consider it a potential spot
  if right_clear > 3.0 and speed < 1.0 then
    table.insert(scan_accum, { side = 'right', dist = right_clear, pos = pos })
  end
  if left_clear > 3.0 and speed < 1.0 then
    table.insert(scan_accum, { side = 'left', dist = left_clear, pos = pos })
  end

  -- Keep only recent samples
  if #scan_accum > 20 then
    table.remove(scan_accum, 1)
  end

  -- Check if we have a consistent gap on one side
  if #scan_accum >= 10 then
    local right_count = 0
    local left_count = 0
    for _, sample in ipairs(scan_accum) do
      if sample.side == 'right' then right_count = right_count + 1 end
      if sample.side == 'left' then left_count = left_count + 1 end
    end

    if right_count >= 8 then
      return { type = 'parallel', side = 'right', confidence = right_count / #scan_accum }
    end
    if left_count >= 8 then
      return { type = 'parallel', side = 'left', confidence = left_count / #scan_accum }
    end
  end

  return nil
end

-- Execute parking maneuver sequence
local function executeParkingSequence(dt, veh, veh_props)
  if not veh or not veh_props then return end

  phase_timer = phase_timer + dt

  if phase_index == 0 then
    -- Phase 1: Align parallel to spot
    local steer = 0
    if park_side == 'right' then
      steer = -0.05  -- slight right
    else
      steer = 0.05   -- slight left
    end

    -- Move forward slowly
    if input_throttle_angelo234 then
      input_throttle_angelo234 = THROTTLE_PARK
    end

    if phase_timer > 2.0 then
      phase_index = 1
      phase_timer = 0
      steer_integral = 0
      last_steer_error = 0
    end

    return steer

  elseif phase_index == 1 then
    -- Phase 2: Full lock turn into spot
    local steer = 0
    if park_side == 'right' then
      steer = 0.35   -- full right lock
      input_throttle_angelo234 = THROTTLE_PARK * 0.6
    else
      steer = -0.35  -- full left lock
      input_throttle_angelo234 = THROTTLE_PARK * 0.6
    end

    if phase_timer > 2.5 then
      phase_index = 2
      phase_timer = 0
    end

    return steer

  elseif phase_index == 2 then
    -- Phase 3: Straighten up and reverse adjust
    local steer = 0
    if park_side == 'right' then
      steer = -0.35  -- countersteer
    else
      steer = 0.35
    end

    if phase_timer > 1.0 then
      phase_index = 3
      phase_timer = 0
    end

    return steer

  elseif phase_index == 3 then
    -- Phase 4: Straighten wheels and center
    local steer = 0  -- center wheels

    if phase_timer > 0.5 then
      state = STATE.COMPLETE
      phase_index = 0
      phase_timer = 0
      if input_throttle_angelo234 then
        input_throttle_angelo234 = 0
      end
      if input_brake_angelo234 then
        input_brake_angelo234 = BRAKE_STOP
      end
      logger.log('I', 'park', 'Auto park: complete!')
    end

    return steer
  end

  return 0
end

function M.update(dt, veh, veh_props)
  if not veh or not veh_props then
    return 0, nil
  end

  if state == STATE.IDLE then
    return 0, nil
  end

  -- Check for driver override
  local driver_steer = math.abs(input_steering_driver_angelo234 or 0)
  local driver_throttle = input_throttle_angelo234 or 0
  if driver_steer > 0.4 or driver_throttle > 0.5 then
    if state ~= STATE.IDLE and state ~= STATE.COMPLETE then
      self.abort()
    end
    return 0, nil
  end

  if state == STATE.SCANNING then
    local spot = scanForSpots(dt, veh, veh_props)
    if spot then
      state = STATE.SPOT_FOUND
      park_type = spot.type
      park_side = spot.side
      logger.log('I', 'park',
        string.format('Spot found: %s %s (confidence: %.0f%%)',
          tostring(spot.type), tostring(spot.side), spot.confidence * 100))
      phase_timer = 0
    end
    return 0, nil
  end

  if state == STATE.SPOT_FOUND then
    -- Pause briefly to confirm, then begin positioning
    phase_timer = phase_timer + dt
    if phase_timer > 1.0 then
      state = STATE.POSITIONING
      phase_timer = 0
      phase_index = 0
      logger.log('I', 'park', 'Auto park: beginning maneuver')
    end
    return 0, nil
  end

  if state == STATE.POSITIONING or state == STATE.PARKING then
    local steer = executeParkingSequence(dt, veh, veh_props)
    -- Also return status text for the UI
    local status = M.getStatusText()
    return steer, status
  end

  return 0, nil
end

function M.reset()
  state = STATE.IDLE
  park_type = nil
  park_side = nil
  phase_timer = 0
  phase_index = 0
  target_positions = {}
  start_pos = nil
  spot_dimensions = nil
  steer_integral = 0
  last_steer_error = 0
  scan_accum = {}
end

return M
