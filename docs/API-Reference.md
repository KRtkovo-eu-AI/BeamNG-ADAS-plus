# ADAS+ Lua API Reference

> **Version:** 2.01+ | **Last Updated:** 2026-06-30

This document describes all public functions of the ADAS+ mod's Lua API. Each module exports a table `M` of public functions.

---

## Extension: `driver_assistance_angelo234`

The main extension interface. Registered as the BeamNG engine extension and accessible via `extensions.driver_assistance_angelo234`.

### System Toggles

| Function | Description |
|----------|-------------|
| `toggleFCMSystem()` | Toggle Forward Collision Mitigation on/off |
| `toggleRCMSystem()` | Toggle Reverse Collision Mitigation on/off |
| `toggleObstacleAEBSystem()` | Toggle Obstacle Collision AEB on/off |
| `toggleLaneCenteringSystem()` | Toggle Lane Centering Assist on/off |
| `toggleAutopilotSystem()` | Toggle Autopilot on/off |
| `toggleAutoHeadlightSystem()` | Toggle Auto Headlight Dimming on/off |

### Adaptive Cruise Control

| Function | Description |
|----------|-------------|
| `toggleACCSystem()` | Toggle ACC on/off |
| `setACCSystemOn(bool)` | Programmatically enable/disable ACC |
| `setACCSpeed()` | Set ACC target to current vehicle speed |
| `changeACCSpeed(amt)` | Adjust ACC speed by ±1 unit (metric/imperial aware) |
| `changeACCFollowingDistance(amt)` | Adjust following time gap (±0.5s, range 0.5–3.0s) |

### Driving Profiles (v2.02+)

| Function | Description |
|----------|-------------|
| `setDrivingProfile(name)` | Apply a named profile: `"comfort"`, `"sport"`, `"eco"`, `"custom"` |
| `getDrivingProfile()` | Returns current profile name as string |
| `getProfileParams(profile)` | Returns the parameter table for a given profile name |

### Traffic Sign Recognition (v2.02+)

| Function | Description |
|----------|-------------|
| `getSpeedLimit()` | Returns current speed limit in m/s, or `nil` if unavailable |
| `isSpeedLimitActive()` | Returns `true` if speed limit data is currently being displayed |
| `setSpeedLimitWarningEnabled(bool)` | Enable/disable audible speed limit warnings |

### Predictive ACC (v2.02+)

| Function | Description |
|----------|-------------|
| `setCurveSpeedAdaptationEnabled(bool)` | Enable/disable predictive curve slowing |
| `getCurveSpeedAdaptationEnabled()` | Returns whether curve adaptation is active |

### Evasive Steering Assist (v2.02+)

| Function | Description |
|----------|-------------|
| `setEvasiveSteeringEnabled(bool)` | Enable/disable evasive steering assist |
| `getEvasiveSteeringEnabled()` | Returns current enable state |

### Auto Park Assist (v2.02+)

| Function | Description |
|----------|-------------|
| `toggleAutoParkAssist()` | Toggle automatic parking search/maneuver |
| `setAutoParkAssistEnabled(bool)` | Programmatically enable/disable |
| `isAutoParkAssistActive()` | Returns `true` if a parking maneuver is in progress |
| `getParkingSpaceStatus()` | Returns info about detected parking space |

### Virtual LiDAR & PCD

| Function | Description |
|----------|-------------|
| `setVirtualLidarPcdExportEnabled(bool)` | Enable/disable PCD file export |
| `setVirtualLidarPcdOutputPath(path)` | Set custom PCD output file path |
| `setVirtualLidarPcdStreamEnabled(bool)` | Enable/disable TCP streaming |
| `setVirtualLidarPcdStreamPort(port)` | Set TCP stream port (default: 23511) |
| `getVirtualLidarPointCloud(frame, veh)` | Returns accumulated main point cloud |
| `getVirtualLidarOverheadPointCloud(frame, veh)` | Returns overhead point cloud |
| `getVirtualLidarData()` | Returns `{points, groundPoints, color, bounds}` |
| `getLaneCenteringData()` | Returns lane centering status and debug data |

### Debug Logging

| Function | Description |
|----------|-------------|
| `toggleDebugLogging()` | Toggle all debug log output |
| `toggleFrontSensorLogging()` | Toggle front sensor-specific logging |
| `toggleRearSensorLogging()` | Toggle rear sensor-specific logging |
| `toggleLidarLogging()` | Toggle LiDAR-specific logging |

### Events (Engine Callbacks)

| Callback | Trigger |
|----------|---------|
| `onExtensionLoaded()` | Mod loaded → initializes systems, starts stream server |
| `onVehicleSwitched(oldId, newId, player)` | Player switched vehicles → re-initializes |
| `onVehicleDestroyed(vehId)` | Vehicle destroyed → cleans up state |
| `onUpdate(dt)` | Main per-frame update (60+ Hz) |
| `onCameraModeChanged(newMode)` | Camera view changed → tracks mode |
| `onHeadlightsOff()` | Headlights turned off manually |
| `onHeadlightsOn()` | Headlights turned on manually |

---

## Module: `sensorSystem`

Accessible via `require('scripts/driver_assistance_angelo234/sensorSystem')`.

| Function | Description |
|----------|-------------|
| `beginFrame(dt)` | Called at start of each frame to update internal timing |
| `getNearbyVehicles(dt, myProps, maxDist, inFront)` | Returns table of nearby vehicles with distances |
| `getNearbyVehiclesOnSameRoad(dt, myProps, maxDist, vehsData, onlyPosRelVel, lastVehs)` | Filters vehicles to same-road only |
| `pollFrontSensors(dt, vehProps, sysParams, aebParams)` | Returns front sensor data: `{staticMinDist, vehTable, vehsOnSameRoad}` |
| `pollRearSensors(dt, vehProps, sysParams, revAebParams)` | Returns rear sensor data: `{closestVeh, minDist}` |

### Sensor Data Return Format

```lua
-- Front sensors return:
{
  [1] = frontStaticMinDist,     -- number or nil
  [2] = {                       -- nearby vehicles table (unsorted)
    { other_veh = <obj>, other_veh_props = <props>, distance = <num>, shortest_dist = <num> },
    ...
  },
  [3] = {                       -- vehicles on same road (sorted by relevance)
    { other_veh = <obj>, ..., my_veh_wps_props = <wp>, other_veh_wps_props = <wp> },
    ...
  }
}

-- Rear sensors return:
{
  [1] = closestVehicle,  -- object or nil
  [2] = minStaticDist    -- number
}
```

---

## Module: `virtualLidar`

Accessible via `require('scripts/driver_assistance_angelo234/virtualLidar')`.

| Function | Description |
|----------|-------------|
| `scan(origin, dir, up, maxDist, hFov, vFov, hRes, vRes, minDist, ignoreId, opts)` | Performs a multi-ray LiDAR scan |

### Scan Options (`opts` table)

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `hStart` | number | 0 | Starting horizontal sample index |
| `hStep` | number | 1 | Horizontal step increment |
| `vStart` | number | 0 | Starting vertical sample index |
| `vStep` | number | 1 | Vertical step increment |
| `maxRays` | number | nil | Maximum number of rays to cast (auto-reduces res) |
| `maxPoints` | number | nil | Maximum number of return points |
| `includeDynamic` | bool | true | Whether to include dynamic objects |

---

## Module: `accSystem`

Accessible via `require('scripts/driver_assistance_angelo234/accSystem')`.

| Function | Description |
|----------|-------------|
| `onToggled(accOn)` | Called when ACC is turned on/off |
| `setACCSpeed()` | Records current speed as ACC target |
| `changeACCSpeed(amt)` | Adjusts target speed by ±1 unit |
| `changeACCFollowingDistance(amt)` | Adjusts following time gap |
| `getCurrentTargetSpeed()` | Returns `(targetSpeed, rampedTargetSpeed)` |
| `update(dt, veh, sysParams, aebParams, frontSensorData)` | Main ACC update (called at ~60 Hz) |

---

## Module: `forwardCollisionMitigationSystem`

| Function | Description |
|----------|-------------|
| `update(dt, veh, sysParams, aebParams, beeperParams, frontSensorData)` | Main FCW/AEB update |

---

## Module: `reverseCollisionMitigationSystem`

| Function | Description |
|----------|-------------|
| `update(dt, veh, sysParams, parkingLinesParams, revAebParams, beeperParams, rearSensorData)` | Main rear AEB update |

---

## Module: `obstacleBrakingSystem`

| Function | Description |
|----------|-------------|
| `update(dt, veh, sysParams, aebParams, beeperParams, frontSensors, rearSensors)` | Main obstacle AEB update |
| `getPointCloud()` | Returns latest LiDAR point cloud used for obstacle detection |

---

## Module: `laneCenteringAssistSystem`

| Function | Description |
|----------|-------------|
| `update(dt, veh, sysParams, laneCenteringEnabled)` | Main lane centering update |
| `getLaneData()` | Returns status table with lane geometry |
| `isVehicleOnRoad()` | Returns `true` if vehicle is detected on a mapped road |
| `setActivationCallback(callback)` | Registers callback for activation requests |
| `updateAiRouteData(payload)` | Receives AI route data from vehicle Lua |

---

## Module: `logger`

| Function | Description |
|----------|-------------|
| `setEnabled(bool)` | Enable/disable all logging |
| `toggle()` | Toggle all logging, returns new state |
| `setSensorEnabled(sensor, bool)` | Enable/disable per-sensor logging |
| `toggleSensor(sensor)` | Toggle per-sensor logging |
| `isEnabled()` | Returns whether logging is enabled |
| `isSensorEnabled(sensor)` | Returns whether a sensor's logging is enabled |
| `log(level, tag, msg)` | Write a log entry (`level`: `I`/`W`/`E`, `tag`: sensor name) |

---

## Module: `extraUtils`

| Function | Description |
|----------|-------------|
| `getVehicleProperties(veh)` | Returns comprehensive vehicle state table |
| `isVehicleGhost(veh, props)` | Detects ghost/despawned vehicles |
| `getWaypointStartEndAdvanced(myProps, otherProps, pos, prevWps)` | Gets waypoint data for lane analysis |
| `checkIfOtherCarOnSameRoad(myProps, otherProps, myWps)` | Checks if two vehicles share the same road |
| `getCircularDistance(myProps, otherProps)` | Calculates arc-distance along road curve |
| `getStraightDistance(myProps, otherProps, ...)` | Calculates straight-line distance |
| `getFuturePositionXY(props, ttc, mode)` | Predicts future 2D position |
| `getPart(partName)` | Checks if a JBeam part is installed on the vehicle |
| `getTrafficSide()` | Returns `"left"` or `"right"` based on map rules |
| `beginFrame(dt)` | Starts frame timing |
| `updateVehicleMotionState(id, velocity)` | Tracks vehicle acceleration state |
| `resetVehicleMotionState(id)` | Clears motion state for a vehicle |
| `resetAllMotionStates()` | Clears all motion states |
| `toNormXYVec(v)` | Normalizes a vec3 to XY plane (Z=0) |

---

## Module: `driftProximity`

| Function | Description |
|----------|-------------|
| `apply(point, oldFrame, newFrame)` | Transforms a point from one LiDAR frame to another, compensating for vehicle motion |

---

## Module: `lidarPcdPublisher`

| Function | Description |
|----------|-------------|
| `configure(opts)` | Sets path and enabled state |
| `setEnabled(bool)` | Enable/disable publishing |
| `publish(frame, clouds, opts)` | Builds PCD payload from point clouds |
| `getOutputPath()` | Returns the actual output path being used |
| `getRequestedPath()` | Returns the user-requested path |
| `getSandboxFallback()` | Returns sandbox fallback info or nil |

## Module: `lidarPcdStreamServer`

| Function | Description |
|----------|-------------|
| `start(host, port)` | Start TCP stream server |
| `stop()` | Stop the server |
| `update(dt)` | Per-frame client acceptance and heartbeat |
| `broadcast(pcdBytes)` | Send PCD data to all connected clients |
| `isRunning()` | Returns whether the server is active |

---

## Vehicle Parameter Structure (`vehicles/<name>/parameters.lua`)

```lua
M.gravity = 9.81
M.fwd_friction_coeff = 0.85
M.rev_friction_coeff = 0.8
M.max_steer_radius = 4.3
M.min_steer_radius = 3.1

M.fwd_aeb_params = {
  min_speed = 2.78,              -- m/s
  brake_till_stop_speed = 5,
  apply_parking_brake_speed = 16.7,
  braking_time_leeway = 1.5,     -- seconds
  braking_distance_leeway = 8,   -- meters
  vehicle_relative_speed_threshold = 1.0,
  obstacle_brake_acc_factor = 0.7,
  vehicle_search_radius = 200,
  min_distance_from_car = 1,
  lateral_acc_to_avoid_collision = 0.15,
  parking_sensor_rel_height = -0.5,
  num_of_sensors = 9,
  sensors_polled_per_iteration = 1,
  sensor_offset_forward = 0.0,
  sensor_max_distance = 60,
  high_speed_braking_time_leeway = 0.5,
  very_high_speed_braking_time_leeway = 1.0,
  max_high_speed_braking_leeway = 20,
  slope_height_allowance = 0.25,
  low_speed_slope_allowance = 0.25,
  overhead_ignore_distance = 10,
  overhead_height_margin = 0.1,
  no_obstacle_brake_release_time = 2,
  side_clearance_threshold = 0.3
}

M.rev_aeb_params = {
  min_speed = 0.75,
  parking_sensor_rel_height = -0.5,
  num_of_sensors = 9,
  sensors_polled_per_iteration = 2,
  sensor_offset_forward = 0.2,
  sensor_max_distance = 15
}

M.beeper_params = {
  fwd_warning_tone_hertz = 7,
  parking_warning_tone_hertz = 20,
  parking_warning_tone_dist_per_hertz = 2.75
}

M.rev_cam_params = {
  cam_fov = 120,
  cam_down_angle = 35,
  rel_cam_height = 0.25,
  cam_to_wheel_len = -1,
  parking_lines_params = { ... }
}

M.lane_centering_params = {
  steer_kp = 0.35,  steer_ki = 0.08,  steer_kd = 0.3,
  heading_kp = 0.6,  steer_smoothing = 0.06,
  warning_ratio = 0.8,  steer_limit = 0.15,
  override_threshold = 0.2,
  activation_override_grace = 1.0,
  offset_deadzone = 0.002,
  lookahead_base = 22,  lookahead_min = 120,
  lookahead_speed_gain = 1.6,  lookahead_max = 220,
  -- ... (full details in `vehicles/common/parameters.lua`)
}
```

---

## Debug Globals

The following globals exist for debug/development access:

| Global | Type | Description |
|--------|------|-------------|
| `veh_accs_angelo234` | table | Per-vehicle acceleration vectors (engine-side populated) |
| `electrics_values_angelo234` | table | Decoded electrics values from vehicle Lua |
| `input_throttle_angelo234` | number | Last throttle input (0–1) |
| `input_brake_angelo234` | number | Last brake input (0–1) |
| `input_clutch_angelo234` | number | Last clutch input (0–1) |
| `input_parkingbrake_angelo234` | number | Last parking brake input (0–1) |
| `input_steering_angelo234` | number | Combined steering input (-1 to 1) |
| `input_steering_driver_angelo234` | number | Driver-only steering input |
| `input_steering_assist_angelo234` | number | Assist-only steering contribution |
| `angular_speed_angelo234` | number | Smoothed yaw angular velocity |
| `rotation_angelo234` | vec3 | Current roll/pitch/yaw |
| `gearbox_mode_angelo234` | table | Gearbox serialization data |
| `lane_centering_ai_mode_active_angelo234` | bool | Whether lane centering AI mode is active |
| `autopilot_mode_active_angelo234` | bool | Whether autopilot mode is active |
