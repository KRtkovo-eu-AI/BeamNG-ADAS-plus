local M = {}

local logger = require('scripts/driver_assistance_angelo234/logger')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')


--Based on US Law (about 500 feet)
local dim_distance = 150

local headlights_turned_off = false
local armed = false
local desired_light_state = nil
local pending_light_state = nil
local last_applied_light_state = nil
local manual_override_state = nil
local restore_timer = 0

--Called when headlights get turned off by user
local function onHeadlightsOff()
  armed = false
  manual_override_state = 0
  desired_light_state = nil
  pending_light_state = nil
  headlights_turned_off = true
end

--Called when headlights get turned on by user
local function onHeadlightsOn()
  headlights_turned_off = false
end

--If system just switched on, then check if headlights are already in high-beam mode
--if they are, then make note of it
--BeamNG electrics expose lights_state/lights as numbers (0=off, 1=low, 2=high);
--string/boolean forms are normalised defensively.
local function getLightState()
  local v = electrics_values_angelo234["lights_state"]
  if v == nil then v = electrics_values_angelo234["lights"] end
  if type(v) == "string" then
    v = ({ off = 0, low = 1, on = 1, high = 2 })[v:lower()]
  elseif type(v) == "boolean" then
    v = v and 1 or 0
  end
  return v or 0
end

local function systemSwitchedOn()
  local light_state = getLightState()

  manual_override_state = nil
  pending_light_state = nil
  desired_light_state = nil
  last_applied_light_state = light_state

  headlights_turned_off = light_state == 0
  armed = light_state == 2

  if armed then
    desired_light_state = 2
  end
end

local function getClosestVehicle(other_vehs_data)
  local distance = 9999
  local other_veh = nil

  for _, other_veh_data in ipairs(other_vehs_data) do
    local veh = other_veh_data.other_veh
    local this_distance = other_veh_data.shortest_dist

    if this_distance <= distance then
      distance = this_distance
      other_veh = veh
    end
  end

  return {other_veh, distance}
end

-- Lit is true, false, or nil when the other car does not say.
-- A missing lights field stays nil so older callers still dim.
local function vehicleIsLit(other_veh)
  if type(other_veh) ~= 'table' then return nil end
  if other_veh.lights == false or other_veh.lightsOn == false then return false end
  if other_veh.lights == true or other_veh.lightsOn == true then return true end
  if other_veh.highbeam or other_veh.lowbeam then return true end
  return nil
end

local function surroundingsAreDark()
  local values = rawget(_G, 'electrics_values_angelo234')
  if type(values) ~= 'table' then return nil end
  if values.adasDark ~= nil then return values.adasDark and true or false end
  if type(values.ambColor) == 'number' then return values.ambColor < 0.7 end
  return nil
end

local function autoHeadlightFunction(dt, veh, vehs_in_front_table, light_state)
  local closest_veh_data = getClosestVehicle(vehs_in_front_table)
  local other_veh = closest_veh_data[1]
  local distance = closest_veh_data[2]

  if other_veh ~= nil then
    local id
    if other_veh.getJBeamFilename then
      id = other_veh:getJBeamFilename()
    elseif other_veh.getID then
      id = tostring(other_veh:getID())
    else
      id = "unknown"
    end
    logger.log('I', 'auto_headlight_system', string.format('Detected vehicle %s at %.1f', id, distance))
  end

  local blocked = type(other_veh) == 'table' and other_veh.blocked or false
  local dim = other_veh ~= nil and distance <= dim_distance
    and behavior.shouldDimHighBeam(surroundingsAreDark(), vehicleIsLit(other_veh), blocked)

  -- Dim at once. High beams come back only after the other car has been
  -- gone long enough that a dip in the road does not flash them.
  if dim then
    restore_timer = 0
    desired_light_state = 1

    if light_state ~= 1 then
      logger.log('I', 'auto_headlight_system', 'Attempting to switch to low beams')
      pending_light_state = 1
      veh:queueLuaCommand("electrics.highbeam = false; electrics.setLightsState(1)")
    end
  else
    desired_light_state = 2
    restore_timer = restore_timer + (dt or 0)

    if light_state ~= 2 and restore_timer >= 0.75 then
      logger.log('I', 'auto_headlight_system', 'Attempting to restore high beams')
      pending_light_state = 2
      veh:queueLuaCommand("electrics.highbeam = true; electrics.setLightsState(2)")
    end
  end
end

local function update(dt, veh, vehs_in_front_table)
  local reported_light_state = getLightState()
  local light_state = reported_light_state

  if headlights_turned_off then
    light_state = 0

    if reported_light_state == 0 then
      headlights_turned_off = false
    end
  end

  if pending_light_state and light_state == pending_light_state then
    last_applied_light_state = light_state
    pending_light_state = nil
  end

  if manual_override_state ~= nil then
    if light_state == 2 then
      manual_override_state = nil
      headlights_turned_off = false
      armed = true
      desired_light_state = 2
      last_applied_light_state = 2
    else
      manual_override_state = light_state
      headlights_turned_off = light_state == 0
      return
    end
  end

  if armed and desired_light_state ~= nil then
    local awaiting_command = pending_light_state ~= nil and pending_light_state == desired_light_state
    local manual_change = last_applied_light_state ~= nil and light_state ~= last_applied_light_state

    if light_state ~= desired_light_state and light_state ~= 2 and (not awaiting_command or manual_change) then
      manual_override_state = light_state
      headlights_turned_off = light_state == 0
      armed = false
      desired_light_state = nil
      pending_light_state = nil
      return
    end
  end

  if not armed then
    if light_state == 2 then
      armed = true
      manual_override_state = nil
      headlights_turned_off = false
      desired_light_state = 2
      last_applied_light_state = 2
    else
      if light_state == 0 then
        headlights_turned_off = true
      end
      return
    end
  end

  last_applied_light_state = last_applied_light_state or light_state

  autoHeadlightFunction(dt, veh, vehs_in_front_table or {}, light_state)
end

M.onHeadlightsOff = onHeadlightsOff
M.onHeadlightsOn = onHeadlightsOn
M.systemSwitchedOn = systemSwitchedOn
M.update = update

return M
