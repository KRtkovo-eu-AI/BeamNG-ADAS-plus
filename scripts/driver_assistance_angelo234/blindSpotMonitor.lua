-- Driver-facing blind spot monitor. The zone sits beside and just behind
-- the car. A blinker on that side beeps; steering into the occupied side
-- asks lane centering for a small opposite correction.
local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')

local left_occupied = false
local right_occupied = false
local last_beep = -100
local intervention = true

local function blinkerSign()
  local values = rawget(_G, 'electrics_values_angelo234')
  if type(values) ~= 'table' then return 0 end
  local hazard = values.hazard or values.signal_warn or values.hazard_enabled
  if hazard and hazard ~= 0 and hazard ~= false then return 0 end
  local turn = values.turnsignal
  if type(turn) == 'number' then
    if turn > 0.2 then return 1 end
    if turn < -0.2 then return -1 end
  end
  local left = values.signal_left_input or values.signal_L
  local right = values.signal_right_input or values.signal_R
  local leftOn = left == true or left == 1
  local rightOn = right == true or right == 1
  if leftOn and rightOn then return 0 end
  if rightOn then return 1 end
  if leftOn then return -1 end
  return 0
end

function M.update(dt, veh, props)
  left_occupied, right_occupied = false, false
  if not props or not props.center_pos or not props.dir or not props.dir_right then return end
  local dlen = math.sqrt(props.dir.x ^ 2 + props.dir.y ^ 2)
  local rlen = math.sqrt(props.dir_right.x ^ 2 + props.dir_right.y ^ 2)
  if dlen < 1e-6 or rlen < 1e-6 or not be or not be.getObjectCount then return end
  local fx, fy = props.dir.x / dlen, props.dir.y / dlen
  local rx, ry = props.dir_right.x / rlen, props.dir_right.y / rlen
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
        if behavior.inBlindSpot(lon, lat) then
          if lat > 0 then right_occupied = true else left_occupied = true end
        end
      end
    end
  end
  local sign = blinkerSign()
  local warned = (sign > 0 and right_occupied) or (sign < 0 and left_occupied)
  local wave = behavior.alertWave(extra_utils.alertChoice('bsm'), 'art/sound/proximity_tone_50ms_moderate.wav')
  if warned and wave and behavior.ignitionOn() and os.clock() - last_beep > 1.6
    and Engine and Engine.Audio and Engine.Audio.playOnce then
    Engine.Audio.playOnce('AudioGui', wave)
    last_beep = os.clock()
  end
end

function M.countersteer(steer)
  if not intervention then return 0 end
  return behavior.blindSpotCountersteer(steer, left_occupied, right_occupied)
end

function M.setIntervention(enabled)
  intervention = enabled and true or false
end

function M.getState()
  return {left = left_occupied, right = right_occupied, intervention = intervention}
end

function M.reset()
  left_occupied, right_occupied = false, false
end

return M
