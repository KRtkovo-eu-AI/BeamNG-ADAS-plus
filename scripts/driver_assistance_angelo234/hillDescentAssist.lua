-- Holds a crawl speed while the nose points downhill and both pedals are free.
local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local target_speed = nil
local active = false

function M.update(dt, veh)
  if not veh then
    brakes.demand('hdc', nil)
    active = false
    return
  end
  local props = extra_utils.getVehicleProperties(veh)
  if not props or not props.dir then
    brakes.demand('hdc', nil)
    active = false
    return
  end
  local pitch = math.asin(math.max(-1, math.min(1, props.dir.z or 0)))
  local values = rawget(_G, 'electrics_values_angelo234') or {}
  local throttle = rawget(_G, 'input_throttle_angelo234') or 0
  local brake = rawget(_G, 'input_brake_angelo234') or 0
  if pitch < -math.rad(4) and target_speed == nil then
    target_speed = math.max(props.speed or 0, 2.5)
  end
  if pitch >= -math.rad(3) then target_speed = nil end
  local command = behavior.hillDescentBrake(pitch, props.speed, target_speed or props.speed, throttle, brake)
  if command > 0.02 then
    brakes.demand('hdc', 5, command)
    active = true
  else
    brakes.demand('hdc', nil)
    active = false
  end
end

function M.isActive()
  return active
end

function M.reset()
  target_speed = nil
  active = false
  brakes.demand('hdc', nil)
end

return M
