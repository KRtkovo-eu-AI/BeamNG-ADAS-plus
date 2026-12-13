local M = {}

local control_systems = require("controlSystems") -- for newPIDStandard
local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local logger = require('scripts/driver_assistance_angelo234/logger')

--PID for getting vehicle up to desired speed when no car in front
--Input = desired velocity, Output = pedal position
local speed_pid = newPIDStandard(0.2, 2, 0.0, 0, 1, 1, 1, 0, 2)
local speed_smooth = newTemporalSmoothing(200, 200)

--PID for setting car to following distance
--Input = desired distance, Output = pedal position
local dist_pid = newPIDStandard(0.06, 2, 1, -0.3, 0.3)
local dist_smooth = newTemporalSmoothing(200, 200)

local target_acceleration = 2.5

local target_speed = 13.8
local ramped_target_speed = 0

local following_time = 1

-- Curve Speed Adaptation (A4 - Predictive ACC)
local curve_speed_enabled = true
local curve_lookahead_time = 2.0      -- seconds to look ahead for curves
local curve_speed_factor = 0.6        -- multiplier for curve entry speed (0-1)
local curve_detection_threshold = 0.15  -- rad/s minimum yaw rate for curve detection
local curve_speed_reduction_kp = 0.5  -- how aggressively to reduce speed for curves
local curve_exit_ramp = 0.3           -- how quickly to re-accelerate after curve (0-1)
local curve_advisory_only = false     -- if true, shows target speed only (doesn't brake)
local curve_last_yaw_rate = 0
local curve_speed_limit = nil         -- computed curve-safe speed, or nil
local curve_detected = false
local curve_ramp_timer = 0

-- Traffic Sign Recognition speed limit override
local speed_limit_override = nil      -- from TSR, in m/s
local speed_limit_priority = false    -- if true, TSR speed limit wins over ACC set speed

local following_mode = false

local function onToggled(acc_on)
  if acc_on then
    local display_speed = target_speed

    local units = settings.getValue("uiUnitLength")
    local the_unit = "m/s"

    if units == "metric" then
      the_unit = "kph"
      display_speed = display_speed * 3.6
    elseif units == "imperial" then
      the_unit = "mph"
      display_speed = display_speed * 2.24
    end

    display_speed = math.floor(display_speed / 5 + 0.5) * 5

    ui_message("Adaptive Cruise Control switched ON (" .. display_speed .. " " .. the_unit .. ")")

  else
    speed_pid:reset()
    speed_smooth:reset()
    dist_pid:reset()
    dist_smooth:reset()

    local veh = be:getPlayerVehicle(0)

    veh:queueLuaCommand("electrics.values.throttleOverride = nil")
    veh:queueLuaCommand("electrics.values.brakeOverride = nil")

    ramped_target_speed = 0

    ui_message("Adaptive Cruise Control switched OFF")
  end
end

local function setACCSpeed()
  local my_veh = be:getPlayerVehicle(0)
  local veh_speed = vec3(my_veh:getVelocity()):length()

  if veh_speed <= 8.3 then
    ui_message("ERROR Adaptive Cruise Control must be set above 30 km/h (20 mph)")
    return
  end

  target_speed = veh_speed
  ramped_target_speed = veh_speed

  --Display speed in user's units

  local units = settings.getValue("uiUnitLength")
  local the_unit = "m/s"

  if units == "metric" then
    the_unit = "kph"
    veh_speed = veh_speed * 3.6
  elseif units == "imperial" then
    the_unit = "mph"
    veh_speed = veh_speed * 2.24
  end

  veh_speed = math.floor(veh_speed / 5 + 0.5) * 5

  ui_message("Adaptive Cruise Control speed set to " .. tostring(veh_speed) .. " " .. the_unit)
end

local function changeACCSpeed(amt)
  local my_veh = be:getPlayerVehicle(0)
  local veh_speed = vec3(my_veh:getVelocity()):length()

  --amt is 1 or -1 so increment/decrement by user's units

  local display_speed = target_speed

  local units = settings.getValue("uiUnitLength")
  local the_unit = "m/s"

  if units == "metric" then
    the_unit = "kph"
    target_speed = target_speed + amt / 3.6

    display_speed = target_speed * 3.6
  elseif units == "imperial" then
    the_unit = "mph"
    target_speed = target_speed + amt / 2.24

    display_speed = target_speed * 2.24
  end


  --Minimum of 30 km/h or 20 mph

  if math.floor(target_speed) < 8.34 then
    target_speed = 8.34
    if units == "metric" then
      display_speed = 30

    elseif units == "imperial" then
      display_speed = 20
    end
  end

  ramped_target_speed = veh_speed

  display_speed = math.floor(display_speed / 5 + 0.5) * 5

  ui_message("Adaptive Cruise Control speed set to " .. tostring(display_speed) .. " " .. the_unit)
end

local function changeACCFollowingDistance(amt)
  following_time = following_time + amt

  --0.5 ~ 3 seconds
  if following_time <= 0 then
    following_time = 0.5
  elseif following_time > 3 then
    following_time = 3
  end

  ui_message("Adaptive Cruise Control following distance set to " .. tostring(following_time) .. "s")
end

local function getVehicleAheadInLane(dt, my_veh_props, data_table)
  local distance = 9999
  local other_veh_vel = 0
  local curr_veh_in_path = nil

  --Analyze the trajectory of other vehicles with my trajectory
  --to see if collision imminent
  local my_half_x = my_veh_props.half_x or my_veh_props.bb:getHalfExtents().x
  for _, data in ipairs(data_table) do
    --Other vehicle properties (sensorSystem already resolved them this poll)
    local other_veh_props = data.other_veh_props or extra_utils.getVehicleProperties(data.other_veh)
    local other_half_x = other_veh_props.half_x or other_veh_props.bb:getHalfExtents().x

    --Vehicle must be facing in same dir as my vehicle
    if math.acos(my_veh_props.dir:dot(other_veh_props.dir)) < math.pi / 2.0 then

      local this_rel_vel = (my_veh_props.velocity - other_veh_props.velocity):length()

      --Capping to 5 seconds to prevent too much error in predicting position
      local ttc = math.min(data.distance / this_rel_vel, 5)

      if data.my_veh_wps_props ~= nil and data.other_veh_wps_props ~= nil then

        local my_lat_dist_from_wp = data.my_veh_wps_props.lat_dist_from_wp
        local other_lat_dist_from_wp = data.other_veh_wps_props.lat_dist_from_wp

        if my_lat_dist_from_wp - my_half_x < other_lat_dist_from_wp + other_half_x
        and my_lat_dist_from_wp + my_half_x > other_lat_dist_from_wp - other_half_x
        then
          --This may be the car to adapt to

          --If this distance is less than current min distance
          --then this is new min distance
          if data.distance <= distance then
            distance = data.distance
            other_veh_vel = other_veh_props.velocity

            curr_veh_in_path = data.other_veh
          end
        else
          --debugDrawer:drawTextAdvanced((other_veh_props.front_pos), String("Delta distance: " .. math.abs(my_lat_dist_from_wp - other_lat_dist_from_wp)),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))
        end
      end
    end
  end

  if curr_veh_in_path then
    --debugDrawer:drawSphere((vec3(curr_veh_in_path:getPosition())), 1, ColorF(1,0,0,1))
  end

  return distance, other_veh_vel
end

local function accelerateVehicle(dt, veh, output)
  if output > 0 then
    --Accelerate
    veh:queueLuaCommand("electrics.values.throttleOverride = " .. output)
    veh:queueLuaCommand("electrics.values.brakeOverride = 0")
  else
    --Brake
    veh:queueLuaCommand("electrics.values.brakeOverride = " .. -output)
    veh:queueLuaCommand("electrics.values.throttleOverride = 0")
  end
end

--Maintaining distance to vehicle using PID controller
local function maintainDistanceFromVehicleAhead(dt, veh, veh_props, aeb_params, distance, following_distance, only_braking)
  local output = dist_pid:get(-(distance), -following_distance, dt)

  output = dist_smooth:getUncapped(output, dt)

  if (only_braking and output < 0) or not only_braking then
    accelerateVehicle(dt, veh, output)
  end

  return output
end

local function maintainSetSpeed(dt, veh, veh_props, aeb_params)
  --Code from BeamNG's cruiseControl.lua

  --ramp up/down our target speed with our desired target acceleration to avoid integral wind-up
  if ramped_target_speed ~= target_speed then
    local upper_limit = target_speed > ramped_target_speed and target_speed or ramped_target_speed
    local lower_limit = target_speed < ramped_target_speed and target_speed or ramped_target_speed
    ramped_target_speed = clamp(ramped_target_speed + fsign(target_speed - ramped_target_speed) * target_acceleration * dt, lower_limit, upper_limit)
  end

  local currentSpeed = veh_props.speed
  local output = speed_pid:get(currentSpeed, ramped_target_speed, dt)
  output = speed_smooth:getUncapped(output, dt)

  accelerateVehicle(dt, veh, output)

  --print("Desired Acceleration: " .. output)
end

local function update(dt, veh, system_params, aeb_params, front_sensor_data)
  local veh_props = extra_utils.getVehicleProperties(veh)

  local in_reverse = electrics_values_angelo234["reverse"]
  local gear_selected = electrics_values_angelo234["gear"]
  local esc_color = electrics_values_angelo234["dseColor"]

  --ESC must be in comfort mode, otherwise it is deactivated
  --sunburst uses different color for comfort mode
  --if (veh_name == "sunburst" and esc_color == "98FB00")
   --or (veh_name ~= "sunburst" and esc_color == "238BE6")
  --then

  --Deactivate system based on any of these variables
  if in_reverse == nil or in_reverse == 1 or gear_selected == nil
    or gear_selected == 'P' then
    scripts_driver__assistance__angelo234_extension.setACCSystemOn(false)
    return
  end

  --If user presses any pedals, then deactivate system

  if input_throttle_angelo234 > 0 or input_clutch_angelo234 > 0 then
    veh:queueLuaCommand("electrics.values.throttleOverride = " .. input_throttle_angelo234)
  end

  --Turn off ACC system if braking
  if input_brake_angelo234 > 0 then
    veh:queueLuaCommand("electrics.values.brakeOverride = " .. input_brake_angelo234)
    scripts_driver__assistance__angelo234_extension.setACCSystemOn(false)
  end

  if input_throttle_angelo234 > 0 or input_brake_angelo234 > 0 or input_clutch_angelo234 > 0 then return end

  local distance = 9999
  local other_veh_vel = 0

  --If table is empty then return
  if next(front_sensor_data[3]) ~= nil then
    --Determine if a collision will actually occur and return the distance and relative velocity
    --to the vehicle that I'm planning to collide with
    distance, other_veh_vel = getVehicleAheadInLane(dt, veh_props, front_sensor_data[3])
  end

  --5 meter of leeway
  local following_distance = math.max(veh_props.speed * following_time, 5)

  local output = maintainDistanceFromVehicleAhead(dt, veh, veh_props, aeb_params, distance, following_distance, true)

  if output < 0 then
    ramped_target_speed = veh_props.speed
    speed_pid:reset()
    speed_smooth:reset()
  else
    if veh_props.speed > target_speed then
      maintainSetSpeed(dt, veh, veh_props, aeb_params)
    else
      if distance < following_distance * 1.5 then
        maintainDistanceFromVehicleAhead(dt, veh, veh_props, aeb_params, distance, following_distance, false)

        ramped_target_speed = veh_props.speed
        speed_pid:reset()
        speed_smooth:reset()
      else
        maintainSetSpeed(dt, veh, veh_props, aeb_params)
      end
    end
  end
end

--[[
  Curve Speed Adaptation (Predictive ACC)
  Uses yaw rate, steering angle, and upcoming road curvature
  to reduce speed appropriately before corners.
]]
local function predictCurveSpeed(veh, veh_props, dt)
  if not veh_props then return nil end

  local speed = veh_props.speed or 0
  if speed < 1.0 then return nil end  -- too slow to matter

  -- Method 1: Use yaw rate + speed to estimate curvature
  local yaw_rate = 0
  if electrics and electrics.values then
    yaw_rate = electrics.values.yawRate or 0
  end

  -- Also get steering angle for lookahead prediction
  local steer_angle = 0
  if electrics and electrics.values then
    steer_angle = electrics.values.steering or 0
  end

  -- Smooth yaw rate
  curve_last_yaw_rate = curve_last_yaw_rate * 0.9 + (yaw_rate or 0) * 0.1

  local abs_yaw_rate = math.abs(curve_last_yaw_rate)
  curve_detected = abs_yaw_rate > curve_detection_threshold

  if not curve_detected then
    curve_speed_limit = nil
    curve_ramp_timer = 0
    return nil
  end

  -- Estimate curve radius from yaw rate and speed
  -- radius = speed / yaw_rate (if yaw_rate > 0)
  local radius = abs_yaw_rate > 0.001 and (speed / abs_yaw_rate) or 999

  -- Method 2: Use steering angle for lookahead prediction
  -- Predict future curvature based on steering input
  local predicted_curvature = math.abs(steer_angle) * 3.0  -- approximate

  -- Use the more conservative (smaller radius) estimate
  local effective_radius = math.min(radius, 1.0 / math.max(predicted_curvature, 0.001))

  -- Calculate safe speed for this curve
  -- Using lateral acceleration limit: v = sqrt(a_lat * r)
  -- Max comfortable lateral acceleration ~ 2.5 m/s^2, sporty ~ 4.0 m/s^2
  local lat_accel_limit = 2.5 + (1.0 - curve_speed_factor) * 2.0
  local safe_speed = math.sqrt(lat_accel_limit * effective_radius)

  -- Clamp safe speed relative to current target
  local profile_factor = profile_curve_speed_factor_angelo234 or curve_speed_factor
  safe_speed = safe_speed * profile_factor

  -- Don't increase speed beyond target
  local max_speed = target_speed
  if speed_limit_override and speed_limit_priority then
    max_speed = math.min(max_speed, speed_limit_override)
  end

  safe_speed = math.min(safe_speed, max_speed)

  -- Only reduce speed, never increase
  if safe_speed >= speed then
    curve_ramp_timer = math.min(curve_ramp_timer + dt * curve_exit_ramp, 1.0)
    if curve_ramp_timer >= 1.0 then
      curve_speed_limit = nil
      return nil
    end
    return nil
  end

  curve_speed_limit = safe_speed
  curve_ramp_timer = 0

  return safe_speed
end

local function getCurveAdjustedTargetSpeed(veh, veh_props, dt)
  local curve_speed = predictCurveSpeed(veh, veh_props, dt)

  -- Apply speed limit override from Traffic Sign Recognition
  if speed_limit_override and speed_limit_priority then
    local adjusted_target = math.min(target_speed, speed_limit_override)
    if curve_speed then
      return math.min(curve_speed, adjusted_target)
    end
    return adjusted_target
  end

  if curve_speed then
    return curve_speed
  end

  return target_speed
end

-- Called by extension.lua to set TSR speed limit
function M.setSpeedLimitOverride(limit_ms, active)
  speed_limit_override = limit_ms
  speed_limit_priority = active
end

function M.clearSpeedLimitOverride()
  speed_limit_override = nil
  speed_limit_priority = false
end

function M.setCurveSpeedAdaptationEnabled(enabled)
  curve_speed_enabled = enabled and true or false
end

function M.isCurveSpeedAdaptationEnabled()
  return curve_speed_enabled
end

function M.isCurveDetected()
  return curve_detected
end

function M.getCurveSpeedLimit()
  return curve_speed_limit
end

--[[ Modified update that supports curve speed adaptation ]]
local original_update = update
update = function(dt, veh, system_params, aeb_params, front_sensor_data)
  -- Call original logic
  original_update(dt, veh, system_params, aeb_params, front_sensor_data)

  -- Apply curve speed adaptation on top
  if curve_speed_enabled then
    local veh_props = extra_utils.getVehicleProperties(veh)
    local adjusted_speed = getCurveAdjustedTargetSpeed(veh, veh_props, dt)
    if adjusted_speed and adjusted_speed < target_speed then
      -- Temporarily reduce effective target speed for curve
      -- We override ramped_target_speed to match the adjusted speed
      if ramped_target_speed > adjusted_speed then
        ramped_target_speed = math.max(adjusted_speed, ramped_target_speed - 1.0 * dt)
      end

      -- Log curve adjustment periodically
      if curve_detected and math.random() < 0.05 then
        logger.log('D', 'acc',
          string.format('Curve adaptation: target=%.1f->%.1f m/s, yaw=%.2f rad/s',
            target_speed, adjusted_speed, curve_last_yaw_rate))
      end
    end
  end
end

local function getCurrentTargetSpeed()
  return target_speed, ramped_target_speed, curve_speed_limit
end

local function getFollowingTime()
  return following_time
end

M.onToggled = onToggled
M.setACCSpeed = setACCSpeed
M.changeACCSpeed = changeACCSpeed
M.changeACCFollowingDistance = changeACCFollowingDistance
M.update = update
M.getCurrentTargetSpeed = getCurrentTargetSpeed
M.getFollowingTime = getFollowingTime

return M
