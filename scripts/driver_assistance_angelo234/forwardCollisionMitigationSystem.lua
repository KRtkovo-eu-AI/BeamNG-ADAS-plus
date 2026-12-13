local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')

--ready = system not doing anything
--braking = AEB active
--holding = car is stopped and system is holding the brakes
local system_state = "ready"

-- Half extents come from the props cache (one getHalfExtents() per vehicle
-- per frame in extraUtils) instead of a fresh vec3-returning C++ call here.
local function getMyVehBoundingBox(my_veh_props)
  local my_bb = my_veh_props.bb
  local hx = my_veh_props.half_x or my_bb:getHalfExtents().x
  local hy = my_veh_props.half_y or my_bb:getHalfExtents().y
  local hz = my_veh_props.half_z or my_bb:getHalfExtents().z

  local my_x = hx * vec3(my_bb:getAxis(0)) * 0.8 -- width
  local my_y = hy * vec3(my_bb:getAxis(1)) -- length
  local my_z = hz * vec3(my_bb:getAxis(2)) * 2 -- height

  return my_x, my_y, my_z
end

local function getOtherVehBoundingBox(other_veh_props, distance)
  local other_bb = other_veh_props.bb
  local hx = other_veh_props.half_x or other_bb:getHalfExtents().x
  local hy = other_veh_props.half_y or other_bb:getHalfExtents().y
  local hz = other_veh_props.half_z or other_bb:getHalfExtents().z

  local other_x = hx * vec3(other_bb:getAxis(0)) -- width
  local other_y = hy * vec3(other_bb:getAxis(1)) * (1 + distance / 25.0) -- length
  local other_z = hz * vec3(other_bb:getAxis(2)) * 2 -- height

  return other_x, other_y, other_z
end

-- Scratch outputs for the TTC loop: the my/other future positions are only
-- consumed by the overlapsOBB_OBB call immediately below. Lazily created so
-- module load stays vec3-free (unit-test mocks).
local _my_pos_future, _other_pos_future

--Check if we'll actually crash at TTC
--my_x/my_y/my_z: own bounding box, computed once by the caller and reused
--for every candidate vehicle (it does not change between candidates).
local function checkIfCarsIntersectAtTTC(my_veh_props, other_veh_props, data, lateral_acc_to_avoid_collision, my_x, my_y, my_z)
  --Calculate TTC
  local vel_rel = (my_veh_props.velocity - other_veh_props.velocity):length()
  local speed_rel = my_veh_props.speed - other_veh_props.speed

  --Deactivate system if this car is slower than other car
  if vel_rel <= 0 then
    return false
  end

  --Capping to 5 seconds to prevent too much error in predicting position
  local ttc = math.min(data.distance / vel_rel, 5)

  local my_veh_pos_future = extra_utils.getFuturePositionXYInto(my_veh_props, ttc, "front", _my_pos_future or vec3())
  local other_veh_pos_future = extra_utils.getFuturePositionXYInto(other_veh_props, ttc, "center", _other_pos_future or vec3())
  _my_pos_future, _other_pos_future = my_veh_pos_future, other_veh_pos_future


  --Calculate the bounding boxes of both vehicles

  --My BB (width, length, height), unless the caller supplied it
  if my_x == nil then
    my_x, my_y, my_z = getMyVehBoundingBox(my_veh_props)
  end

  --Other BB
  -- width, length, height
  local other_x, other_y, other_z = getOtherVehBoundingBox(other_veh_props, data.distance)

  --Check for overlap between both bounding boxess
  local overlap = overlapsOBB_OBB(my_veh_pos_future, my_x, my_y, my_z, other_veh_pos_future, other_x, other_y, other_z)

  return overlap
end

local function getVehicleCollidingWith(dt, my_veh_props, data_table)
  local distance = 9999
  local rel_vel = 0

  --If table is empty then return
  if next(data_table) == nil then
    return distance, rel_vel
  end

  --Analyze the trajectory of other vehicles with my trajectory
  --to see if collision imminent
  --Own bounding box is identical for every candidate: build it once.
  local my_x, my_y, my_z = getMyVehBoundingBox(my_veh_props)

  for _, data in ipairs(data_table) do
    --Other vehicle properties (sensorSystem already resolved them this poll)
    local other_veh_props = data.other_veh_props or extra_utils.getVehicleProperties(data.other_veh)

    local this_rel_vel = (my_veh_props.velocity - other_veh_props.velocity):length()

    local overlap = checkIfCarsIntersectAtTTC(my_veh_props, other_veh_props, data, 0.1, my_x, my_y, my_z)

    if overlap then
      if data.distance <= distance then
        distance = data.distance
        rel_vel = this_rel_vel
      end
    end
  end

  return distance, rel_vel
end


local function getVehicleCollidingWithInLane(dt, my_veh_props, data_table, lateral_acc_to_avoid_collision)
  local distance = 9999
  local rel_vel = 0
  local curr_veh_in_path = nil

  --Analyze the trajectory of other vehicles with my trajectory
  --to see if collision imminent
  local my_half_x = my_veh_props.half_x or my_veh_props.bb:getHalfExtents().x
  local my_speed = my_veh_props.velocity:length()
  for _, data in ipairs(data_table) do
    --Other vehicle properties (sensorSystem already resolved them this poll)
    local other_veh_props = data.other_veh_props or extra_utils.getVehicleProperties(data.other_veh)
    local other_half_x = other_veh_props.half_x or other_veh_props.bb:getHalfExtents().x

    local this_rel_vel = (my_veh_props.velocity - other_veh_props.velocity):length()

    if this_rel_vel > my_speed then
      this_rel_vel = my_speed * (my_speed / this_rel_vel)
    end

    --Deactivate system if this car is slower than other car
    if this_rel_vel > 0 then
      --Capping to 5 seconds to prevent too much error in predicting position
      local ttc = math.min(data.distance / this_rel_vel, 5)

      if data.my_veh_wps_props ~= nil and data.other_veh_wps_props ~= nil then

        local my_lat_dist_from_wp = data.my_veh_wps_props.lat_dist_from_wp
        local other_lat_dist_from_wp = data.other_veh_wps_props.lat_dist_from_wp

        --Skip vehicles whose road segment runs across ours (cross traffic at
        --junctions): their lateral distance is measured on a different road,
        --so comparing it against ours produced false braking in turns.
        --Same-road vehicles ahead are near-parallel to our segment.
        local my_dx = data.my_veh_wps_props.end_wp_pos.x - data.my_veh_wps_props.start_wp_pos.x
        local my_dy = data.my_veh_wps_props.end_wp_pos.y - data.my_veh_wps_props.start_wp_pos.y
        local my_dz = data.my_veh_wps_props.end_wp_pos.z - data.my_veh_wps_props.start_wp_pos.z
        local ot_dx = data.other_veh_wps_props.end_wp_pos.x - data.other_veh_wps_props.start_wp_pos.x
        local ot_dy = data.other_veh_wps_props.end_wp_pos.y - data.other_veh_wps_props.start_wp_pos.y
        local ot_dz = data.other_veh_wps_props.end_wp_pos.z - data.other_veh_wps_props.start_wp_pos.z
        local my_wplen = math.sqrt(my_dx * my_dx + my_dy * my_dy + my_dz * my_dz)
        local ot_wplen = math.sqrt(ot_dx * ot_dx + ot_dy * ot_dy + ot_dz * ot_dz)
        local aligned = my_wplen > 1e-9 and ot_wplen > 1e-9
          and (my_dx * ot_dx + my_dy * ot_dy + my_dz * ot_dz) / (my_wplen * ot_wplen) >= 0.5

        --debugDrawer:drawTextAdvanced((other_veh_props.front_pos), String(other_lat_dist_from_wp),  ColorF(1,1,1,1), true, false, ColorF(1,1,1,1))

        if aligned and my_lat_dist_from_wp - my_half_x * 0.6 < other_lat_dist_from_wp + other_half_x
        and my_lat_dist_from_wp + my_half_x * 0.6 > other_lat_dist_from_wp - other_half_x
        then
          --debugDrawer:drawSphere((other_veh_props.center_pos), 1, ColorF(0,1,0,1))

          --Lateral velocity component: dot(velocity, perp(wp_dir)) worked out
          --in scalars (was 3 vec3 allocs: sub, normalized, perp constructor).
          local wp_dx = data.my_veh_wps_props.end_wp_pos.x - data.my_veh_wps_props.start_wp_pos.x
          local wp_dy = data.my_veh_wps_props.end_wp_pos.y - data.my_veh_wps_props.start_wp_pos.y
          local wp_dz = data.my_veh_wps_props.end_wp_pos.z - data.my_veh_wps_props.start_wp_pos.z
          local wp_len = math.sqrt(wp_dx * wp_dx + wp_dy * wp_dy + wp_dz * wp_dz)
          local vel_comp = 0
          if wp_len > 1e-9 then
            vel_comp = (my_veh_props.velocity.x * wp_dy - my_veh_props.velocity.y * wp_dx) / wp_len
          end

          --Collision may be possible
          if (my_lat_dist_from_wp - my_half_x) + vel_comp * ttc < other_lat_dist_from_wp + other_half_x
          and (my_lat_dist_from_wp + my_half_x) + vel_comp * ttc > other_lat_dist_from_wp - other_half_x
          then

            --If this distance is less than current min distance
            --then this is new min distance
            if data.distance <= distance then
              distance = data.distance
              rel_vel = this_rel_vel

              curr_veh_in_path = data.other_veh

              --debugDrawer:drawSphere((other_veh_props.center_pos + vec3(0,0,1)), 1, ColorF(1,0,0,1))
            end
          end
        end
      end
    end
  end

  return distance, rel_vel
end

local beeper_timer = 0

local function soundBeepers(dt, time_before_braking, vel_rel, beeper_params)
  beeper_timer = beeper_timer + dt

  --Sound warning tone before braking
  if time_before_braking <= 0.65 then --* (math.min(0.5 + vel_rel / 30.0, 1.0)) then
    --
    if beeper_timer >= 1.0 / beeper_params.fwd_warning_tone_hertz then
      Engine.Audio.playOnce('AudioGui','art/sound/proximity_tone_50ms_loud.wav')
      beeper_timer = 0
    end
  end
end

local release_brake_confidence_level = 0

local function disableAdaptiveCruiseControl()
  local extension = rawget(_G, 'scripts_driver__assistance__angelo234_extension')
  if not extension then return end

  local setter = extension.setACCSystemOn
  if type(setter) ~= 'function' then return end

  local ok, err = pcall(setter, false)
  if not ok then
    local msg = string.format('Failed to disable ACC: %s', tostring(err))
    if log then
      log('E', 'fcm', msg)
    else
      print('[fcm] ' .. msg)
    end
  end
end

local function performEmergencyBraking(dt, veh, aeb_params, time_before_braking, speed)
  --If throttle or brake is highly requested then override braking.
  --With Autopilot engaged those inputs come from the AI, not the driver:
  --they must not cancel emergency braking, or the AI (which drives with
  --avoidCars off) accelerates straight through whatever is ahead.
  if not autopilot_mode_active_angelo234 and (input_throttle_angelo234 > 0.5 or input_brake_angelo234 > 0.3) then
    if system_state == "braking" then
      veh:queueLuaCommand("electrics.values.brakeOverride = nil")
      veh:queueLuaCommand("electrics.values.throttleOverride = nil")
      system_state = "ready"
    end
    return
  end

  --Stop car completely if below certain speed regardless of sensor information
  if system_state == "braking" and speed < aeb_params.brake_till_stop_speed then
    veh:queueLuaCommand("electrics.values.brakeOverride = 1")
    return
  end

  --debugDrawer:drawTextAdvanced((my_veh_props.front_pos + my_veh_props.dir * 2), String("Time till braking: " .. tostring(time_before_braking)),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))

  --Maximum Braking
  if time_before_braking <= 0 then
    if input_throttle_angelo234 > 0.1 then
      veh:queueLuaCommand("electrics.values.throttleOverride = 0")
    end
    veh:queueLuaCommand("electrics.values.brakeOverride = 1")

    --Turn off Adaptive Cruise Control
    disableAdaptiveCruiseControl()

    system_state = "braking"

    release_brake_confidence_level = 0
  else
    release_brake_confidence_level = release_brake_confidence_level + 1

    --Only release brakes if confident
    if release_brake_confidence_level >= 5 then
      if system_state == "braking" then
        veh:queueLuaCommand("electrics.values.brakeOverride = nil")
        veh:queueLuaCommand("electrics.values.throttleOverride = nil")

        system_state = "ready"
      end
    end
  end
end

local function calculateTimeBeforeBraking(distance, vel_rel, system_params, aeb_params)
  --Max braking acceleration = gravity * coefficient of static friction
  --local acc = math.min(-veh_accs_angelo234[veh_props.id][3], system_params.gravity) * params_per_veh[veh_props.name].fwd_friction_coeff

  local acc = math.min(10, system_params.gravity) * system_params.fwd_friction_coeff

  --Calculate TTC
  local ttc = distance / vel_rel
  local time_to_brake = vel_rel / acc

  --leeway time depending on speed
  local time_before_braking = ttc - time_to_brake - aeb_params.braking_time_leeway

  return time_before_braking
end

local function holdBrakes(veh, veh_props, aeb_params)
  if veh_props.speed <= aeb_params.min_speed then
    if system_state == "braking" then
      --When coming to a stop with system activated, release brakes but apply parking brake in arcade mode :P
      if gearbox_mode_angelo234.previousGearboxBehavior == "realistic" then
        veh:queueLuaCommand("electrics.values.brakeOverride = 1")
      else
        --Release brake and apply parking brake
        veh:queueLuaCommand("electrics.values.brakeOverride = nil")
        veh:queueLuaCommand("input.event('parkingbrake', 1, 2)")
      end
      veh:queueLuaCommand("electrics.values.throttleOverride = nil")

      system_state = "holding"
    end
  end

  --If vehicle held by brake after AEB and user modulates throttle or brake pedal then release brakes
  if system_state == "holding" and (input_throttle_angelo234 > 0 or input_brake_angelo234 > 0) then
    if gearbox_mode_angelo234.previousGearboxBehavior == "realistic" then
      veh:queueLuaCommand("electrics.values.brakeOverride = nil")
    else
      veh:queueLuaCommand("input.event('parkingbrake', 0, 2)")
    end

    system_state = "ready"
  end

  return system_state == "holding"
end

local function update(dt, veh, system_params, aeb_params, beeper_params, front_sensor_data)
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
    if system_state ~= "ready" then
      veh:queueLuaCommand("electrics.values.brakeOverride = nil")
      veh:queueLuaCommand("electrics.values.throttleOverride = nil")
      system_state = "ready"
    end
    return
  end

  local veh_props = extra_utils.getVehicleProperties(veh)

  if holdBrakes(veh, veh_props, aeb_params) then return end

  local static_distance = 9999
  local distance = 9999
  local vel_rel = 0

  --Do static object detection up to certain speed
  if veh_props.speed < 11.11 then
    --Do static object raycasting
    static_distance = front_sensor_data[1]
  end

  --If speed less than certain value, use different AEB system (not using lane lines)
  if veh_props.speed < 8.33 then
    --Get nearby vehicles
    distance, vel_rel = getVehicleCollidingWith(dt, veh_props, front_sensor_data[2])
  else
    --Else at higher speeds, use lane lines
    --If table is empty then return
    if next(front_sensor_data[3]) ~= nil then
      --Determine if a collision will actually occur and return the distance and relative velocity
      --to the vehicle that I'm planning to collide with
      distance, vel_rel = getVehicleCollidingWithInLane(dt, veh_props, front_sensor_data[3], aeb_params.lateral_acc_to_avoid_collision)
    end
  end

  --If static object is closer than nearest vehicle, then use static object raycast data
  if static_distance < distance then
    distance = static_distance
    vel_rel = veh_props.speed
  end

  local time_before_braking = calculateTimeBeforeBraking(distance, vel_rel, system_params, aeb_params)

  if extra_utils.getPart("forward_aeb_angelo234") then
    --Use distance, relative velocity, and max acceleration to determine when to apply emergency braking
    performEmergencyBraking(dt, veh, aeb_params, time_before_braking, veh_props.speed)
  end

  if extra_utils.getPart("forward_collision_warning_angelo234") then
    --At low speeds don't sound beepers
    if veh_props.speed > 11.11 then
      soundBeepers(dt, time_before_braking, vel_rel, beeper_params)
    end
  end
end

M.update = update

return M