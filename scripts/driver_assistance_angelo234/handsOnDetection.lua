-- While ACC and lane centering are both driving, a quiet steering wheel
-- escalates from a warning to an emergency stop.
local M = {}

local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local state = {phase = 'idle', timer = 0}
local hazards_on = false

local function setHazards(veh, on)
  if not veh or hazards_on == on then return end
  hazards_on = on
  veh:queueLuaCommand(string.format(
    'if electrics and electrics.set_warn_signal then electrics.set_warn_signal(%s) end',
    on and 'true' or 'false'))
end

function M.update(dt, veh, steer, speed, assisted)
  state = behavior.handsOnStep(state, dt, steer, speed, assisted)
  if state.stop then
    brakes.demand('hands', 15, 0.55)
    setHazards(veh, true)
  else
    brakes.demand('hands', nil)
    if state.phase == 'idle' then setHazards(veh, false) end
  end
  return state
end

function M.getState()
  return state
end

function M.reset()
  state = {phase = 'idle', timer = 0}
  brakes.demand('hands', nil)
  hazards_on = false
end

return M
