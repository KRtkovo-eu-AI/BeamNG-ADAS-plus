-- Keeps the service brake on after a stop until the driver takes up the clutch
-- and presses the accelerator. The parking brake still belongs to the driver.
local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local active = false

function M.update(dt, veh)
  if not veh then
    brakes.demand('hold', nil)
    active = false
    return
  end
  local props = extra_utils.getVehicleProperties(veh)
  local values = rawget(_G, 'electrics_values_angelo234') or {}
  local throttle = rawget(_G, 'input_throttle_angelo234') or 0
  local brake = rawget(_G, 'input_brake_angelo234') or 0
  local parking = rawget(_G, 'input_parkingbrake_angelo234') or values.parkingbrake or 0
  local clutch = values.clutchRatio or values.clutch
  local speed = props and props.speed or 0
  active = behavior.autoHoldStep(speed, brake, throttle, clutch, parking, active)
  if active then
    brakes.demand('hold', 2, 0.85)
  else
    brakes.demand('hold', nil)
  end
end

function M.isActive()
  return active
end

function M.reset()
  active = false
  brakes.demand('hold', nil)
end

return M
