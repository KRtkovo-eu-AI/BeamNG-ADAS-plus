-- Overtake Assist Module
-- Handles automatic lane changes to pass slower vehicles ahead.
-- Uses the lane centering system's desired_offset to steer to adjacent lanes.
-- Integrates with ACC to detect lead vehicles.

-- luacheck: globals be vec3 electrics_values_angelo234 ui_message

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local logger = require('scripts/driver_assistance_angelo234/logger')

local abs = math.abs
local max = math.max
local min = math.min
local sqrt = math.sqrt

-- States
local STATE_IDLE = 'idle'
local STATE_SIGNALING = 'signaling'
local STATE_CHANGING = 'changing'
local STATE_OVERTAKING = 'overtaking'
local STATE_RETURNING = 'returning'
local STATE_ABORT = 'abort'

-- State machine vars
local state = STATE_IDLE
local state_timer = 0
local overtake_direction = 0       -- -1 left, +1 right
local target_vehicle_id = nil
local original_offset = 0
local target_lane_offset = 0
local overtake_start_time = 0

-- Config
local MIN_SPEED_KPH = 30
local MIN_SPEED_DIFF_KPH = 8
local MAX_LEAD_DIST = 80
local MIN_LEAD_DIST = 5
local SIGNAL_DURATION = 1.5
local CHANGE_DURATION = 2.5
local OVERTAKE_MIN_DURATION = 2.0
local RETURN_DURATION = 2.5
local LANE_CHECK_RADIUS = 65
local LANE_CHECK_BEHIND = -5
local SAFE_GAP_AHEAD = 15
local ABORT_COOLDOWN = 8.0

-- Scan for vehicles in the target lane zone
local function checkAdjacentLaneClear(veh_props, direction, lane_width)
  if not veh_props then return false, "no vehicle props" end
  local my_pos = veh_props.center_pos
  local my_right = veh_props.dir_right
  local my_dir = veh_props.dir
  local check_x = direction * lane_width * 1.2
  local half_lane = lane_width * 0.6
  local gap_ahead, gap_behind = 1e9, 1e9

  for i = 0, be:getObjectCount() - 1 do
    local other = be:getObject(i)
    if other and other:getID() ~= veh_props.id and other:getJBeamFilename() ~= "unicycle" then
      local other_props = extra_utils.getVehicleProperties(other)
      if other_props and not extra_utils.isVehicleGhost(other, other_props) then
        local rel = other_props.center_pos - my_pos
        local local_x = rel:dot(my_right)
        local local_y = rel:dot(my_dir)
        if local_y > LANE_CHECK_BEHIND and local_y < LANE_CHECK_RADIUS then
          if abs(local_x - check_x) < half_lane then
            if local_y >= 0 then
              gap_ahead = min(gap_ahead, local_y)
            else
              gap_behind = min(gap_behind, -local_y)
            end
          end
        end
      end
    end
  end
  if not behavior.laneChangeAffordable(gap_ahead, gap_behind, veh_props.speed) then
    return false, "vehicle blocking lane"
  end
  return true, nil
end

-- Find the closest lead vehicle in our lane
local function findLeadVehicle(veh_props)
  if not veh_props then return nil, nil, nil end
  local closest_dist = MAX_LEAD_DIST
  local closest_id = nil
  local closest_speed = nil
  -- Own half width does not change between candidates (was re-fetched per vehicle).
  local half_width = veh_props.half_x or (veh_props.bb and veh_props.bb:getHalfExtents().x) or 1.0

  for i = 0, be:getObjectCount() - 1 do
    local other = be:getObject(i)
    if other and other:getID() ~= veh_props.id and other:getJBeamFilename() ~= "unicycle" then
      local other_props = extra_utils.getVehicleProperties(other)
      if other_props and not extra_utils.isVehicleGhost(other, other_props) then
        local rel = other_props.center_pos - veh_props.center_pos
        local local_y = rel:dot(veh_props.dir)
        local local_x = abs(rel:dot(veh_props.dir_right))
        
        -- Must be ahead, roughly in same lane, facing same direction
        if local_y > MIN_LEAD_DIST and local_y < MAX_LEAD_DIST 
           and local_x < half_width * 2.5
           and math.acos(max(-1, min(1, veh_props.dir:dot(other_props.dir)))) < math.pi / 2.5 then
          if local_y < closest_dist then
            closest_dist = local_y
            closest_id = other:getID()
            closest_speed = other_props.speed
          end
        end
      end
    end
  end
  return closest_id, closest_dist, closest_speed
end

-- Send turn signal command
local function setSignal(veh, direction)
  if not veh then return end
  if direction < 0 then
    veh:queueLuaCommand("electrics.set('signal_left', true); electrics.set('signal_right', false)")
  elseif direction > 0 then
    veh:queueLuaCommand("electrics.set('signal_left', false); electrics.set('signal_right', true)")
  else
    veh:queueLuaCommand("electrics.set('signal_left', false); electrics.set('signal_right', false)")
  end
end

-- Reset state machine
local function reset()
  state = STATE_IDLE
  state_timer = 0
  overtake_direction = 0
  target_vehicle_id = nil
  original_offset = 0
  target_lane_offset = 0
  if M._lcas and M._lcas.setDesiredOffset then
    M._lcas.setDesiredOffset(nil)
  end
  setSignal(be:getPlayerVehicle(0), 0)
end

function M.update(dt, veh, veh_props, lcas_ref, params, signalStopActive)
  if not dt or not veh or not veh_props or not lcas_ref then
    if state ~= STATE_IDLE then reset() end
    return
  end

  if signalStopActive then
    -- A red light/stop hold is an intentional queue. Cancel any lane change
    -- already in progress rather than treating the stopped lead vehicle as a
    -- reason to pass it.
    if state ~= STATE_IDLE then reset() end
    return false
  end
  
  if not M._enabled then
    if state ~= STATE_IDLE then reset() end
    return
  end

  M._lcas = lcas_ref
  state_timer = state_timer + dt
  
  local lane_width = (params and params.lane_width) or 3.75
  local min_speed = (params and params.min_overtake_speed) or MIN_SPEED_KPH
  local speed_kmh = veh_props.speed * 3.6

  if state == STATE_IDLE then
    -- Look for a slower vehicle ahead
    local lead_id, lead_dist, lead_speed = findLeadVehicle(veh_props)
    if lead_id and lead_dist and lead_speed then
      local lead_kmh = lead_speed * 3.6
      if speed_kmh >= min_speed and (speed_kmh - lead_kmh) >= MIN_SPEED_DIFF_KPH then
        -- Try left lane first, then right
        local left_clear, _ = checkAdjacentLaneClear(veh_props, -1, lane_width)
        local right_clear, _ = checkAdjacentLaneClear(veh_props, 1, lane_width)
        
        local dir = 0
        if left_clear then
          dir = -1
        elseif right_clear then
          dir = 1
        end
        
        if dir ~= 0 then
          overtake_direction = dir
          target_vehicle_id = lead_id
          
          -- Remember original lane offset from LCAS
          original_offset = lcas_ref.getDesiredOffset and lcas_ref.getDesiredOffset() or 0
          
          -- Calculate target lane offset (one lane over)
          local current_offsets = lcas_ref.getLaneOffsets and lcas_ref.getLaneOffsets()
          if current_offsets and #current_offsets > 1 then
            local best = dir * lane_width * 1.5
            for _, off in ipairs(current_offsets) do
              if (dir < 0 and off < 0 and off < original_offset - lane_width * 0.3) or
                 (dir > 0 and off > 0 and off > original_offset + lane_width * 0.3) then
                best = off
                break
              end
            end
            target_lane_offset = best
          else
            target_lane_offset = original_offset + dir * lane_width
          end
          
          state = STATE_SIGNALING
          state_timer = 0
          logger.log('D', 'overtake', 
            string.format('Initiate overtake dir=%d lead=%.0fm %.0fkm/h offset=%.1f->%.1f',
              dir, lead_dist, lead_kmh, original_offset, target_lane_offset))
        end
      end
    end
    
  elseif state == STATE_SIGNALING then
    setSignal(veh, overtake_direction)
    
    if state_timer >= SIGNAL_DURATION then
      -- Re-check lane is still clear
      local clear, reason = checkAdjacentLaneClear(veh_props, overtake_direction, lane_width)
      if clear then
        -- Execute lane change via LCAS
        if lcas_ref.setDesiredOffset then
          lcas_ref.setDesiredOffset(target_lane_offset)
        end
        state = STATE_CHANGING
        state_timer = 0
        logger.log('D', 'overtake', 'Changing lane')
      else
        logger.log('D', 'overtake', 'Abort: lane blocked - ' .. tostring(reason))
        setSignal(veh, 0)
        reset()
      end
    end
    
  elseif state == STATE_CHANGING then
    if state_timer >= CHANGE_DURATION then
      setSignal(veh, 0)
      state = STATE_OVERTAKING
      state_timer = 0
      overtake_start_time = state_timer
      logger.log('D', 'overtake', 'Lane change complete, passing')
    end
    
  elseif state == STATE_OVERTAKING then
    -- Check if we've passed the target vehicle
    local passed = true
    local still_ahead = false
    if target_vehicle_id then
      for i = 0, be:getObjectCount() - 1 do
        local other = be:getObject(i)
        if other and other:getID() == target_vehicle_id then
          local other_props = extra_utils.getVehicleProperties(other)
          if other_props then
            local rel = other_props.center_pos - veh_props.center_pos
            local local_y = rel:dot(veh_props.dir)
            if local_y < SAFE_GAP_AHEAD then
              passed = false
              if local_y > 0 then
                still_ahead = true
              end
            end
          end
          break
        end
      end
    end
    
    if passed and state_timer >= OVERTAKE_MIN_DURATION then
      -- Return to original lane
      if lcas_ref.setDesiredOffset then
        lcas_ref.setDesiredOffset(original_offset)
      end
      setSignal(veh, -overtake_direction)  -- signal back
      state = STATE_RETURNING
      state_timer = 0
      logger.log('D', 'overtake', 'Passing complete, returning to lane')
    end
    
    -- Safety: if we lose track of target or timer too long, abort overtake
    if state_timer > 12.0 then
      logger.log('D', 'overtake', 'Overtake timeout, returning')
      if lcas_ref.setDesiredOffset then
        lcas_ref.setDesiredOffset(original_offset)
      end
      setSignal(veh, -overtake_direction)
      state = STATE_RETURNING
      state_timer = 0
    end
    
  elseif state == STATE_RETURNING then
    if state_timer >= RETURN_DURATION then
      setSignal(veh, 0)
      -- Reset desired offset to let LCAS auto-select
      if lcas_ref.setDesiredOffset then
        lcas_ref.setDesiredOffset(nil)
      end
      logger.log('D', 'overtake', 'Overtake complete')
      reset()
    end
  end
end

function M.isActive()
  return state ~= STATE_IDLE
end

function M.getState()
  return state
end

function M.getDirection()
  return overtake_direction
end

function M.setEnabled(enabled)
  M._enabled = enabled
  if not enabled and state ~= STATE_IDLE then
    setSignal(be:getPlayerVehicle(0), 0)
    reset()
  end
end

function M.reset()
  reset()
end

-- Default: enabled
M._enabled = true

return M
