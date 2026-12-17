local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local activated = false
local off_brake_timer = 0

-- nil: neutral or park. true: a forward gear. false: reverse.
local function drivingForward(gear)
  gear = tostring(gear or '')
  if gear == 'R' or gear == '-1' then return false end
  if gear == '' or gear == 'nil' or gear == 'P' or gear == 'N' then return nil end
  return true
end

local function update(dt, veh)
  local props = extra_utils.getVehicleProperties(veh)
  local gear = electrics_values_angelo234 and electrics_values_angelo234["gear"]
  local forward = drivingForward(gear)
  local pitch = 0
  if props and props.dir then
    pitch = math.asin(math.max(-1, math.min(1, props.dir.z or 0)))
  end
  local values = electrics_values_angelo234 or {}
  local clutch = values.clutchRatio or values.clutch
  local was = activated
  local hold, timer = false, 0
  if forward ~= nil and (input_parkingbrake_angelo234 or 0) <= 0 then
    hold, timer = behavior.hillStartStep(
      pitch, props and props.speed or 0,
      input_brake_angelo234 or 0, input_throttle_angelo234 or 0,
      clutch, forward, activated, off_brake_timer, dt, 2.5, math.rad(4))
  end
  off_brake_timer = timer
  activated = hold
  if hold then
    brakes.demand('hsa', 3, 1)
  else
    brakes.demand('hsa', nil)
  end
  if hold and not was then
    ui_message("Hill Start Assist Activated", 3)
  elseif was and not hold then
    ui_message("Hill Start Assist Deactivated", 3)
  end
end

function M.isActive()
  return activated
end

function M.reset()
  activated = false
  off_brake_timer = 0
  brakes.demand('hsa', nil)
end

M.update = update

return M
