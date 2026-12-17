-- Front and rear cross-traffic braking. This is separate from the lane-based
-- forward AEB, which ignores vehicles whose road segment crosses ours.
local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

local hold_until = 0
local last_beep = -100
local active = false

local function signedForward(props)
  local dir = props.dir
  local len = math.sqrt(dir.x * dir.x + dir.y * dir.y)
  if len < 1e-6 then return 0 end
  return (props.velocity.x * dir.x + props.velocity.y * dir.y) / len
end

local function consider(props, other, ahead)
  local relx = other.center_pos.x - props.center_pos.x
  local rely = other.center_pos.y - props.center_pos.y
  local dir = props.dir
  local dlen = math.sqrt(dir.x * dir.x + dir.y * dir.y)
  local rlen = math.sqrt(props.dir_right.x ^ 2 + props.dir_right.y ^ 2)
  if dlen < 1e-6 or rlen < 1e-6 then return nil end
  local fx, fy = dir.x / dlen, dir.y / dlen
  local rx, ry = props.dir_right.x / rlen, props.dir_right.y / rlen
  local lon = relx * fx + rely * fy
  local lat = relx * rx + rely * ry
  if not ahead then lon = -lon end
  local ovx, ovy = other.velocity.x, other.velocity.y
  local cross = ovx * rx + ovy * ry
  local parallel = math.abs(ovx * fx + ovy * fy) / math.max(math.sqrt(ovx * ovx + ovy * ovy), 0.01)
  if parallel > 0.8 then return nil end
  local egoSpeed = math.abs(signedForward(props))
  return behavior.crossTrafficConflict(
    lon, lat, egoSpeed, cross,
    props.half_y or 2.2, props.half_x or 0.9,
    other.half_y or 2.2, other.half_x or 0.9, 2.4)
end

function M.update(dt, veh, props)
  if not veh or not props or not props.dir or not props.velocity or not props.center_pos or not props.dir_right then
    brakes.demand('cross', nil)
    active = false
    return false
  end
  local forward = signedForward(props)
  local threat = nil
  local count = be and be.getObjectCount and be:getObjectCount() or 0
  for i = 0, count - 1 do
    local other = be:getObject(i)
    if other and other:getID() ~= props.id then
      local other_props = extra_utils.getVehicleProperties(other)
      if other_props and other_props.center_pos and other_props.velocity and other_props.dir
        and not extra_utils.isVehicleGhost(other, other_props) then
        local when = nil
        if forward > 1.5 then
          when = consider(props, other_props, true)
        elseif forward < -1.0 then
          when = consider(props, other_props, false)
        end
        if when and (not threat or when < threat) then threat = when end
      end
    end
  end
  local now = os.clock()
  if threat then
    hold_until = now + 0.4
    local wave = behavior.alertWave(extra_utils.alertChoice('cta'), 'art/sound/proximity_tone_50ms_loud.wav')
    if wave and behavior.ignitionOn() and now - last_beep > 1.2 and Engine and Engine.Audio and Engine.Audio.playOnce then
      Engine.Audio.playOnce('AudioGui', wave)
      last_beep = now
    end
  end
  if now < hold_until then
    brakes.demand('cross', 18, 0.9)
    active = true
    return true
  end
  brakes.demand('cross', nil)
  active = false
  return false
end

function M.isActive()
  return active
end

function M.reset()
  hold_until = 0
  active = false
  brakes.demand('cross', nil)
end

return M
