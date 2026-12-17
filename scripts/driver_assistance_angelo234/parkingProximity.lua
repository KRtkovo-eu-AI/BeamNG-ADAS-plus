-- Low-speed parking sensors. The body swing from the steering wheel is
-- included, and the sides are measured separately from the front and rear
-- rays. This does not drive the autonomous parking maneuver.
local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local beep_timer = 0
local last_rear_warn = -100
local rear_warning = false

local function sideClearance(props, steerAngle)
  local best = 99
  if not be or not be.getObjectCount or not props.center_pos or not props.dir or not props.dir_right then
    return best
  end
  local dlen = math.sqrt(props.dir.x ^ 2 + props.dir.y ^ 2)
  local rlen = math.sqrt(props.dir_right.x ^ 2 + props.dir_right.y ^ 2)
  if dlen < 1e-6 or rlen < 1e-6 then return best end
  local fx, fy = props.dir.x / dlen, props.dir.y / dlen
  local rx, ry = props.dir_right.x / rlen, props.dir_right.y / rlen
  local halfL = props.half_y or 2.2
  local halfW = props.half_x or 0.9
  local wheelbase = math.max(1.8, halfL * 1.15)
  local count = be:getObjectCount()
  for i = 0, count - 1 do
    local other = be:getObject(i)
    if other and other:getID() ~= props.id then
      local other_props = extra_utils.getVehicleProperties(other)
      if other_props and other_props.center_pos and not extra_utils.isVehicleGhost(other, other_props) then
        local relx = other_props.center_pos.x - props.center_pos.x
        local rely = other_props.center_pos.y - props.center_pos.y
        local lon = relx * fx + rely * fy
        local lat = relx * rx + rely * ry
        if lon > -halfL and lon < halfL + 2.5 and math.abs(lat) < 3.2 then
          local swing = behavior.sweptOffset(steerAngle, wheelbase, math.max(lon, 0))
          local clearance = math.abs(lat) - halfW - math.abs(swing)
          if clearance < best then best = clearance end
        end
      end
    end
  end
  return best
end

local function parkingWave(beepPath)
  local id = extra_utils.getPart('parking_sensors_angelo234') and 'parking' or 'rcw'
  return behavior.alertWave(extra_utils.alertChoice(id), beepPath)
end

local function scanRear(props)
  if not be or not be.getObjectCount or not props.velocity then return false end
  local dlen = math.sqrt(props.dir.x ^ 2 + props.dir.y ^ 2)
  local rlen = math.sqrt(props.dir_right.x ^ 2 + props.dir_right.y ^ 2)
  if dlen < 1e-6 or rlen < 1e-6 then return false end
  local fx, fy = props.dir.x / dlen, props.dir.y / dlen
  local rx, ry = props.dir_right.x / rlen, props.dir_right.y / rlen
  local count = be:getObjectCount()
  for i = 0, count - 1 do
    local other = be:getObject(i)
    if other and other:getID() ~= props.id then
      local other_props = extra_utils.getVehicleProperties(other)
      if other_props and other_props.center_pos and other_props.velocity
        and not extra_utils.isVehicleGhost(other, other_props) then
        local relx = other_props.center_pos.x - props.center_pos.x
        local rely = other_props.center_pos.y - props.center_pos.y
        local lon = relx * fx + rely * fy
        local lat = relx * rx + rely * ry
        local closing = -((other_props.velocity.x - props.velocity.x) * fx
          + (other_props.velocity.y - props.velocity.y) * fy)
        if behavior.rearApproach(props.speed or 0, -lon, lat, closing, props.half_y, other_props.half_y) then
          return true
        end
      end
    end
  end
  return false
end

function M.update(dt, veh, props, frontDist, rearDist, steer, reversing)
  rear_warning = false
  if not behavior.ignitionOn() or not props or (props.speed or 0) > 4.5 then
    brakes.demand('park', nil)
    return
  end
  local steerAngle = (steer or 0) * math.rad(34)
  local side = sideClearance(props, steerAngle)
  local forwardGap = reversing and (rearDist or 999) or (frontDist or 999)
  local travel = math.min(forwardGap or 999, math.max(side, 0))
  local stage = behavior.aebStage(travel, props.speed or 0, 6, 0.5, 0.35, 0.7)
  if (props.speed or 0) > 0.25 and (stage == 'FULL' or stage == 'PARTIAL') then
    brakes.demand('park', 16, stage == 'FULL' and 0.95 or 0.55)
  else
    brakes.demand('park', nil)
  end
  local nearest = math.min(forwardGap or 999, math.max(side, 0))
  beep_timer = beep_timer + (dt or 0)
  -- A stopped car in Drive is not parking. The front ray is still live on a
  -- motorway and must not chirp at a guardrail, the road, or a phantom hit.
  local maneuvering = reversing or (props.speed or 0) > 0.4
  local nearWave = parkingWave('art/sound/proximity_tone_50ms_moderate.wav')
  if maneuvering and nearWave and nearest < 2.4 and beep_timer > math.max(0.08, nearest * 0.18)
    and Engine and Engine.Audio and Engine.Audio.playOnce then
    Engine.Audio.playOnce('AudioGui', nearWave)
    beep_timer = 0
  end
  if scanRear(props) then
    rear_warning = true
    local rearWave = parkingWave('art/sound/proximity_tone_50ms_loud.wav')
    if rearWave and os.clock() - last_rear_warn > 1.4 and Engine and Engine.Audio and Engine.Audio.playOnce then
      Engine.Audio.playOnce('AudioGui', rearWave)
      last_rear_warn = os.clock()
    end
  end
end

function M.isRearWarning()
  return rear_warning
end

function M.reset()
  brakes.demand('park', nil)
  rear_warning = false
end

return M
