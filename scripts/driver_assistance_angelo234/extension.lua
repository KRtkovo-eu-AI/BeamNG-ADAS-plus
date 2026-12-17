-- This Source Code Form is subject to the terms of the bCDDL, v. 1.1.
-- If a copy of the bCDDL was not distributed with this
-- file, You can obtain one at http://beamng.com/bCDDL-1.1.txt

-- Global table of all vehicles acceleration vectors expressed in vehicle space.
-- Populated from velocity changes on the game engine side to avoid per-frame
-- Vehicle Lua queries.  The legacy axis conventions are preserved for
-- compatibility with existing modules:
-- veh_accs_angelo234[id][1] = lateral (-x = right, +x = left)
-- veh_accs_angelo234[id][2] = longitudinal (-x = accelerating, +x = braking)
-- veh_accs_angelo234[id][3] = up/down direction (-x = down, +x = up)
veh_accs_angelo234 = {}

local M = {}

-- UI-facing stubs: the implementation below runs inside a pcall; if it fails
-- partway, the UI apps polling these getters would otherwise spam FATAL
-- "attempt to call field ... (a nil value)" errors several times per second
-- (and the same happens if another mod's extension wins the name). The real
-- implementations overwrite these when the extension loads cleanly.
M.getADASStatus = function() return {} end
M.getLaneCenteringData = function() return nil end
M.getVirtualLidarData = function() return nil end
M.getADASVisionRoadData = function() return {roads = {}, count = 0, total = 0} end
M.changeACCSpeed = function() end
M.changeACCFollowingDistance = function() end
M.setDrivingProfile = function() end

rawset(_G, 'input_throttle_angelo234', rawget(_G, 'input_throttle_angelo234') or 0)
rawset(_G, 'input_brake_angelo234', rawget(_G, 'input_brake_angelo234') or 0)
rawset(_G, 'input_clutch_angelo234', rawget(_G, 'input_clutch_angelo234') or 0)
rawset(_G, 'input_parkingbrake_angelo234', rawget(_G, 'input_parkingbrake_angelo234') or 0)
rawset(_G, 'angular_speed_angelo234', rawget(_G, 'angular_speed_angelo234') or 0)
rawset(_G, 'rotation_angelo234', rawget(_G, 'rotation_angelo234') or (vec3 and vec3(0, 0, 0) or { x = 0, y = 0, z = 0 }))

-- Expose the extension instance through the legacy global name that other
-- driver assistance modules expect. Some modules (such as the forward
-- collision mitigation system) reference
-- `scripts_driver__assistance__angelo234_extension` directly and crash if it
-- is missing.  We publish the module table under that global after the IIFE
-- completes so M is fully populated before any dependent module accesses it.
-- IIFE wrapping all module code to avoid LuaJIT's 200-local-variable limit
-- in the main chunk (LJ_MAX_SLOTS = 200).  Everything except M and the
-- veh_accs_angelo234 global lives inside this scope.
-- The IIFE is wrapped in pcall to catch any init errors gracefully, preventing
-- BeamNG's extension system from caching a "previous error" state.
;(function()
local initOk, initErr = pcall(function()

-- Load a sub-module using loadfile instead of require.
-- This completely bypasses BeamNG's extension system, which would otherwise
-- intercept require() calls matching extension path patterns and cause
-- re-entrant loading errors ("loop or previous error").
-- After loading, each module is cached in package.loaded so that internal
-- require() calls from sub-modules find them without hitting the filesystem.
local function loadModule(name)
    local loaded = package.loaded['scripts/driver_assistance_angelo234/' .. name]
    if loaded ~= nil then return loaded end
    local modPath = 'scripts/driver_assistance_angelo234/' .. name .. '.lua'
    local chunk, loadErr = loadfile(modPath)
    if not chunk then
        print('[adas] WARNING: failed to load "' .. name .. '": ' .. tostring(loadErr))
        return nil
    end
    local ok, mod = pcall(chunk)
    if not ok then
        print('[adas] WARNING: error in "' .. name .. '": ' .. tostring(mod))
        return nil
    end
    -- Make module findable by sub-module require() calls
    package.loaded['scripts/driver_assistance_angelo234/' .. name] = mod
    return mod
end

local extra_utils = loadModule('extraUtils')
local sensor_system = loadModule('sensorSystem')
local fcm_system = loadModule('forwardCollisionMitigationSystem')
local rcm_system = loadModule('reverseCollisionMitigationSystem')
local acc_system = loadModule('accSystem')
local hsa_system = loadModule('hillStartAssistSystem')
local auto_headlight_system = loadModule('autoHeadlightSystem')
local logger = loadModule('logger')
local obstacle_aeb_system = loadModule('obstacleBrakingSystem')
local lane_centering_system = loadModule('laneCenteringAssistSystem')
local virtual_lidar = loadModule('virtualLidar')
local drift_proximity = loadModule('driftProximity')
local lidarPcdPublisher = loadModule('lidarPcdPublisher')
local lidarPcdStream = loadModule('lidarPcdStreamServer')

-- New ADAS+ modules (stored on M to stay under 200-local limit)
M._tsr = loadModule('trafficSignRecognition')
M._dp = loadModule('drivingProfiles')
M._evasive = loadModule('evasiveSteering')
M._park = loadModule('autoParkAssist')
M._overtakeAssist = loadModule('overtakeAssist')
M._visionRoadNetwork = loadModule('visionRoadNetwork')
M._autopilotAssist = loadModule('autopilotAssist')
M._inputActionRegistration = loadModule('inputActionRegistration')
M._autopilotVisionVehicleLayer = loadModule('autopilotVisionVehicleLayer')
M._visionVehicleClass = loadModule('visionVehicleClass')
M._adasBehavior = loadModule('adasBehavior')
M._brakeAuthority = loadModule('brakeAuthority')
M._crossTraffic = loadModule('crossTrafficAlert')
M._blindSpot = loadModule('blindSpotMonitor')
M._parkingProximity = loadModule('parkingProximity')
M._hillDescent = loadModule('hillDescentAssist')
M._autoHold = loadModule('autoHold')
M._handsOn = loadModule('handsOnDetection')

local first_update = true

local system_params = nil
local aeb_params = nil
local rev_aeb_params = nil
local parking_lines_params = nil
local beeper_params = nil

local fcm_system_on = true
local rcm_system_on = true
local auto_headlight_system_on = false
local prev_auto_headlight_system_on = false
local acc_system_on = false
local obstacle_aeb_system_on = false
local lane_centering_assist_on = false
local lane_centering_ai_active = false
local lane_centering_ai_last_speed = nil
local lane_centering_ai_refresh_timer = 0
local lane_centering_ai_last_reason = nil
local lane_centering_ai_uses_speed_control = false

local autopilot_system_on = false
local autopilot_ai_active = false
local autopilot_current_target = nil
local lane_centering_autopilot_block_notified = false

-- New system states (stored on M to stay under 200-local limit)
M._tsr_enabled = true
M._evasive_enabled = false
M._park_enabled = false
M._driving_profile = "comfort"
M._overtake_enabled = true
M._overtake_toggle_block = false

local autopilot_state = {
  disengage = nil,
  signalQueueAvoidCarsOff = false,
  refresh = function() end
}

local sensor_state = {
  front = nil,
  rear = nil
}

local timers = {
  other_systems = 0,
  hsa_system = 0,
  auto_headlight = 0,
  virtual_lidar = 0,
  tsr_system = 0,
  ui_data = 0,
  ve_fetch = 0,
}
local VIRTUAL_LIDAR_PHASES = 8
local FRONT_LIDAR_PHASES = 4
local virtual_lidar_point_cloud = {}
local virtual_lidar_ground_point_cloud = {}
local virtual_lidar_overhead_point_cloud = {}
local virtual_lidar_frames = {}
local front_lidar_point_cloud = {}
local front_lidar_ground_point_cloud = {}
local front_lidar_frames = {}
local front_lidar_point_cloud_wip = {}
local front_lidar_ground_point_cloud_wip = {}
local front_lidar_frames_wip = {}
local vehicle_lidar_point_cloud = {}
local vehicle_lidar_frame = nil
local aerial_lidar_frame_times = {}
local aerial_lidar_clock = 0
local aerial_reference_frame = nil
local aerial_reference_time = nil
local computeAerialReferenceFrame

local function computeDefaultVirtualLidarPath()
  if FS and FS.getUserPath then
    local ok, base = pcall(function()
      return FS:getUserPath()
    end)
    if ok and type(base) == 'string' and base ~= '' then
      return base .. 'settings/krtektm_lidar/latest.pcd'
    end
  end
  return 'settings/krtektm_lidar/latest.pcd'
end

local DEFAULT_VIRTUAL_LIDAR_PCD_PATH = computeDefaultVirtualLidarPath()
local virtual_lidar_pcd = {
  enabled = false,
  path = DEFAULT_VIRTUAL_LIDAR_PCD_PATH,
  requestedPath = DEFAULT_VIRTUAL_LIDAR_PCD_PATH,
  actualPath = DEFAULT_VIRTUAL_LIDAR_PCD_PATH,
  sandboxBlockedPath = nil,
  sandboxReason = nil,
  dirty = false
}

local virtual_lidar_stream = {
  enabled = false,
  host = '127.0.0.1',
  port = 23511,
  running = false,
  activePort = nil
}

local function reportLidarError(msg)
  logger.log('E', 'lidar', msg)
end

local function ensureVirtualLidarStreamServer()
  local running = lidarPcdStream.isRunning and lidarPcdStream.isRunning() or false
  if not running then
    virtual_lidar_stream.activePort = nil
  end
  if running and virtual_lidar_stream.activePort == virtual_lidar_stream.port then
    virtual_lidar_stream.running = true
    return true
  end
  local ok, err = lidarPcdStream.start(virtual_lidar_stream.host, virtual_lidar_stream.port)
  if not ok then
    virtual_lidar_stream.running = running
    return false, err
  end
  virtual_lidar_stream.running = true
  virtual_lidar_stream.activePort = virtual_lidar_stream.port
  return true
end

local function buildFrameBasis(forward, up)
  if not forward or not up then return end
  if forward:length() < 1e-6 then return end
  local dir = forward:normalized()
  if up:length() < 1e-6 then return end
  local upNorm = up:normalized()
  local right = dir:cross(upNorm)
  if right:length() < 1e-6 then
    local fallbackUp = vec3(0, 0, 1)
    right = dir:cross(fallbackUp)
    if right:length() < 1e-6 then
      fallbackUp = vec3(0, 1, 0)
      right = dir:cross(fallbackUp)
    end
  end
  if right:length() < 1e-6 then return end
  right = right:normalized()
  local orthoUp = right:cross(dir)
  if orthoUp:length() < 1e-6 then return end
  orthoUp = orthoUp:normalized()
  return dir, right, orthoUp
end

local function clampValue(value, minValue, maxValue)
  if value < minValue then return minValue end
  if value > maxValue then return maxValue end
  return value
end

local VIRTUAL_LIDAR_PITCH_BLEND_START = math.rad(4)
local VIRTUAL_LIDAR_PITCH_BLEND_FULL = math.rad(12)

local function buildVirtualLidarFrame(forward, up)
  if not forward or not up then return end
  if forward:length() < 1e-6 then return end
  if up:length() < 1e-6 then return end

  local upNorm = up:normalized()
  local forwardNorm = forward:normalized()
  local planar = vec3(forward.x, forward.y, 0)
  local planarLen = planar:length()

  if planarLen > 1e-6 then
    planar = planar / planarLen
    local pitch = math.asin(clampValue(forwardNorm:dot(upNorm), -1, 1))
    local absPitch = math.abs(pitch)
    local blend = 0
    if absPitch > VIRTUAL_LIDAR_PITCH_BLEND_START then
      if absPitch >= VIRTUAL_LIDAR_PITCH_BLEND_FULL then
        blend = 1
      else
        blend = (absPitch - VIRTUAL_LIDAR_PITCH_BLEND_START)
          / (VIRTUAL_LIDAR_PITCH_BLEND_FULL - VIRTUAL_LIDAR_PITCH_BLEND_START)
      end
    end

    local baseDir
    if blend > 0 then
      baseDir = planar * (1 - blend) + forwardNorm * blend
    else
      baseDir = planar
    end

    local dir, right, orthoUp = buildFrameBasis(baseDir, upNorm)
    if dir and right and orthoUp then
      return dir, right, orthoUp
    end
  end

  return buildFrameBasis(forward, up)
end

local function stopVirtualLidarStreamServer()
  lidarPcdStream.stop()
  virtual_lidar_stream.running = false
  virtual_lidar_stream.activePort = nil
end

lidarPcdPublisher.configure({path = DEFAULT_VIRTUAL_LIDAR_PCD_PATH, enabled = false})
lidarPcdPublisher.setEnabled(false)

local maybePublishVirtualLidarPcd

local C = {
  VEHICLE_POINT_MIN_SPACING = 0.3,
  VEHICLE_POINT_MAX_SPACING = 2.0,
  VEHICLE_POINT_MAX_STEPS = 20,
  VIRTUAL_LIDAR_H_FOV = math.rad(360),
  VIRTUAL_LIDAR_V_FOV = math.rad(40),
  VIRTUAL_LIDAR_H_RES = 60,
  VIRTUAL_LIDAR_V_RES = 15,
  VIRTUAL_LIDAR_MAX_RAYS = 80,
  FRONT_LIDAR_MAX_RAYS = 120,
  VIRTUAL_LIDAR_FRONT_EXTENSION = 120,
  VIRTUAL_LIDAR_SIDE_EXTENSION = 60,
  VIRTUAL_LIDAR_REAR_EXTENSION = 40,
  LIDAR_GROUND_THRESHOLD = -1.5,
  LIDAR_LOW_OBJECT_BAND = 1.0,
  AERIAL_LIDAR_PART_NAME = 'lidar_aerial_angelo234',
  AERIAL_LIDAR_SCAN_RANGE = 420,
  AERIAL_LIDAR_MIN_RANGE = 0.45,
  AERIAL_LIDAR_H_FOV = math.rad(360),
  AERIAL_LIDAR_V_FOV = math.rad(160),
  AERIAL_LIDAR_H_RES = 144,
  AERIAL_LIDAR_V_RES = 72,
  AERIAL_LIDAR_MAX_RAYS = 720,
  AERIAL_LIDAR_UPDATE_INTERVAL = 1.0 / 8.0,
  AERIAL_LIDAR_MOUNT_OFFSET = 0.8,
  AERIAL_LIDAR_SELF_MARGIN = 0.55,
  AERIAL_LIDAR_GROUND_ALIGNMENT = 0.72,
  AERIAL_LIDAR_GROUND_MIN_DEPTH = 1.0,
  AERIAL_LIDAR_MAIN_ALIGNMENT = 0.12,
  AERIAL_LIDAR_MIN_DOWN_ALIGNMENT = -0.05,
  AERIAL_LIDAR_ABOVE_SENSOR_LIMIT = 0.75,
  AERIAL_LIDAR_FRAME_MAX_AGE = 0.65,
  AERIAL_LIDAR_MAX_FRAME_TRANSLATION = 15.0,
  AERIAL_LIDAR_MAX_FRAME_TILT = math.rad(24),
  AERIAL_LIDAR_GHOST_BIN_SIZE = 0.12
}
C.VIRTUAL_LIDAR_H_STEP = C.VIRTUAL_LIDAR_H_FOV / math.max(1, C.VIRTUAL_LIDAR_H_RES - 1)
C.VIRTUAL_LIDAR_V_STEP = C.VIRTUAL_LIDAR_V_FOV / math.max(1, C.VIRTUAL_LIDAR_V_RES - 1)

local function resetAerialDeskewState()
  aerial_lidar_frame_times = {}
  aerial_lidar_clock = 0
  aerial_reference_frame = nil
  aerial_reference_time = nil
end

local function resetVirtualLidarPointCloud()
  virtual_lidar_point_cloud = {}
  virtual_lidar_ground_point_cloud = {}
  virtual_lidar_overhead_point_cloud = {}
  virtual_lidar_frames = {}
  front_lidar_point_cloud = {}
  front_lidar_ground_point_cloud = {}
  front_lidar_frames = {}
  front_lidar_point_cloud_wip = {}
  front_lidar_ground_point_cloud_wip = {}
  front_lidar_frames_wip = {}
  vehicle_lidar_point_cloud = {}
  vehicle_lidar_frame = nil
  resetAerialDeskewState()
  for i = 1, VIRTUAL_LIDAR_PHASES do
    virtual_lidar_point_cloud[i] = {}
    virtual_lidar_ground_point_cloud[i] = {}
    virtual_lidar_overhead_point_cloud[i] = {}
    virtual_lidar_frames[i] = nil
  end
  for i = 1, FRONT_LIDAR_PHASES do
    front_lidar_point_cloud[i] = {}
    front_lidar_ground_point_cloud[i] = {}
    front_lidar_frames[i] = nil
    front_lidar_point_cloud_wip[i] = {}
    front_lidar_ground_point_cloud_wip[i] = {}
    front_lidar_frames_wip[i] = nil
  end
end

resetVirtualLidarPointCloud()
local virtual_lidar_phase = 0
local front_lidar_phase = 0
local front_lidar_update_timer = 0
local front_lidar_thread = nil
local last_virtual_lidar_variant = nil

M.curr_camera_mode = "orbit"
M.prev_camera_mode = "orbit"

local function init(player)
  local veh = be:getPlayerVehicle(player)

  if not veh then return end

  if extra_utils.resetAllMotionStates then
    extra_utils.resetAllMotionStates()
  end

  veh_accs_angelo234 = {}

  local veh_name = veh:getJBeamFilename()

  local default_param_file_dir = 'vehicles/common/parameters'
  local param_file_dir = 'vehicles/' .. veh_name .. '/parameters'

  if FS:fileExists(param_file_dir .. ".lua") then
    --load parameter lua file dependent on vehicle
    system_params = require(param_file_dir)
  else
    --use default parameters if they don't exist for current vehicle
    system_params = require(default_param_file_dir)
  end

  aeb_params = system_params.fwd_aeb_params
  beeper_params = system_params.beeper_params
  rev_aeb_params = system_params.rev_aeb_params
  parking_lines_params = system_params.rev_cam_params.parking_lines_params

  -- enable auto headlight system by default when the part is installed
  -- (onUpdate also enables it lazily, in case init ran before the player
  -- vehicle/parts existed)
  M._auto_headlight_user_set = false
  if extra_utils.getPart("auto_headlight_angelo234") then
    auto_headlight_system_on = true
    prev_auto_headlight_system_on = false
  else
    auto_headlight_system_on = false
    prev_auto_headlight_system_on = false
  end
end

-- Register our actions with core_input_actions and force a binding reload.
-- This is needed because the action JSON file inside a mod zip may not be
-- discovered by FS:findFiles before the action cache is populated at startup.
local function registerActionsWithCore()
  if not M._inputActionRegistration then return end

  local our_actions = {
    toggle_fwd_aeb = { title="Toggle Forward Collision Mitigation", desc="Turns on or off Forward Collision Mitigation System", order=200, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleFCMSystem()", source="mod/json" },
    toggle_rev_aeb = { title="Toggle Reverse Collision Mitigation", desc="Turns on or off Reverse Collision Mitigation System", order=201, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleRCMSystem()", source="mod/json" },
    toggle_obstacle_aeb = { title="Toggle Obstacle Collision Mitigation", desc="Turns on or off Obstacle Collision Mitigation", order=202, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleObstacleAEBSystem()", source="mod/json" },
    toggle_acc = { title="Toggle Adaptive Cruise Control", desc="Turns on or off Adaptive Cruise Control (ACC)", order=203, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleACCSystem()", source="mod/json" },
    set_acc_speed = { title="Adaptive Cruise Control Set Speed", desc="Sets Adaptive Cruise Control Speed", order=204, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.setACCSpeed()", source="mod/json" },
    inc_acc_speed = { title="Adaptive Cruise Control Speed +", desc="Increases Adaptive Cruise Control Speed", order=205, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeACCSpeed(5)", source="mod/json" },
    dec_acc_speed = { title="Adaptive Cruise Control Speed -", desc="Decreases Adaptive Cruise Control Speed", order=206, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeACCSpeed(-5)", source="mod/json" },
    inc_acc_dist = { title="Adaptive Cruise Control Following Distance +", desc="Increases Adaptive Cruise Control Following Distance", order=207, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeACCFollowingDistance(0.5)", source="mod/json" },
    dec_acc_dist = { title="Adaptive Cruise Control Following Distance -", desc="Decreases Adaptive Cruise Control Following Distance", order=208, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeACCFollowingDistance(-0.5)", source="mod/json" },
    toggle_autopilot_assist = { title="Toggle Autopilot", desc="Enables or disables Autopilot", order=209, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleAutopilotSystem()", source="mod/json" },
    toggle_lane_centering_assist = { title="Toggle Lane Centering Assist", desc="Turns on or off Lane Centering Assist", order=210, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleLaneCenteringSystem()", source="mod/json" },
    toggle_tsr = { title="Toggle Traffic Sign Recognition", desc="Turns on or off Traffic Sign Recognition (TSR)", order=211, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleTSRSystem()", source="mod/json" },
    toggle_evasive_steering = { title="Toggle Evasive Steering Assist", desc="Turns on or off Evasive Steering Assist", order=212, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleEvasiveSteering()", source="mod/json" },
    toggle_auto_park = { title="Toggle Auto Park Assist", desc="Park in a found spot, exit a parked spot, or abort", order=213, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleAutoParkAssist()", source="mod/json" },
    toggle_park_entry_mode = { title="Toggle Park Entry Mode", desc="Front-in or rear-in (reverse) entry for perpendicular/angled bays", order=220, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.cycleParkEntryMode()", source="mod/json" },
    toggle_surround_view = { title="Toggle Surround View", desc="Shows or hides the top-down surround camera panel", order=221, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleSurroundView()", source="mod/json" },
    cycle_driving_profile = { title="Cycle Driving Profile", desc="Cycle through Comfort, Sport, Eco, Custom", order=214, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.cycleDrivingProfile()", source="mod/json" },
    toggle_overtake = { title="Toggle Overtake Assist", desc="Initiates or aborts automatic overtaking maneuver", order=215, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleOvertake()", source="mod/json" },
    toggle_auto_headlight = { title="Toggle Auto Headlight Dimming", desc="Turns on or off Automatic Headlight Dimming", order=216, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleAutoHeadlightSystem()", source="mod/json" },
    toggle_lca_sound = { title="Toggle Lane Centering Sound", desc="Turns the Lane Centering Assist warning/activation sounds on or off", order=217, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleLaneCenteringSound()", source="mod/json" },
    inc_autopilot_speed = { title="Autopilot Speed +", desc="Raises the Autopilot target speed (above the speed limit)", order=218, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeAutopilotSpeed(5)", source="mod/json" },
    dec_autopilot_speed = { title="Autopilot Speed -", desc="Lowers the Autopilot target speed (0 = back to speed limit)", order=219, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeAutopilotSpeed(-5)", source="mod/json" },
}

  M._inputActionRegistration.register(core_input_actions, core_input_bindings, our_actions)
end

local function onExtensionLoaded()
  init(0)
  ensureVirtualLidarStreamServer()
  -- Register actions & reload bindings (mod zip mounts after core actions are loaded)
  registerActionsWithCore()
end

local function onVehicleSwitched(_oid, _nid, player)
  if autopilot_state.disengage then
    autopilot_state.disengage()
  end
  if _oid and veh_accs_angelo234 then
    veh_accs_angelo234[_oid] = nil
  end
  if extra_utils.resetVehicleMotionState then
    if _oid then extra_utils.resetVehicleMotionState(_oid) end
    if _nid then extra_utils.resetVehicleMotionState(_nid) end
  end
  init(player)
end

local function resetVisionMap()
  autopilot_state.visionRoadGraph = nil
  autopilot_state.visionRoadSelection = nil
  autopilot_state.visionRoadAnchor = nil
  autopilot_state.visionRoadAt = nil
  autopilot_state.visionRoadBuiltAt = nil
  autopilot_state.visionRoadError = nil
  autopilot_state.visionTrafficCache = nil
  sensor_state.teslaCache = nil
end

local function onClientStartMission()
  resetVisionMap()
end

local function onClientEndMission()
  resetVisionMap()
end

local function onVehicleDestroyed(veh_id)
  if veh_id and veh_accs_angelo234 then
    veh_accs_angelo234[veh_id] = nil
  end
  if extra_utils.resetVehicleMotionState then
    extra_utils.resetVehicleMotionState(veh_id)
  end
end

local function onHeadlightsOff()
  auto_headlight_system.onHeadlightsOff()
end

local function onHeadlightsOn()
  auto_headlight_system.onHeadlightsOn()
end

--Functions called with key binding
local function toggleFCMSystem()
  if not extra_utils.getPart("forward_collision_mitigation_angelo234") then return end

  fcm_system_on = not fcm_system_on
  local state = fcm_system_on and "ON" or "OFF"
  ui_message("Forward Collision Mitigation System switched " .. state)
end

local function toggleRCMSystem()
  if not extra_utils.getPart("reverse_collision_mitigation_angelo234") then return end

  rcm_system_on = not rcm_system_on
  local state = rcm_system_on and "ON" or "OFF"
  ui_message("Reverse Collision Mitigation System switched " .. state)
end

local function toggleObstacleAEBSystem()
  if not extra_utils.getPart("obstacle_collision_mitigation_angelo234") then return end

  obstacle_aeb_system_on = not obstacle_aeb_system_on
  local state = obstacle_aeb_system_on and "ON" or "OFF"
  ui_message("Obstacle Collision AEB switched " .. state)
end

local function toggleOvertake()
  M._overtake_enabled = not M._overtake_enabled
  M._overtakeAssist.setEnabled(M._overtake_enabled)
  local state = M._overtake_enabled and "ON" or "OFF"
  ui_message("Overtake Assist switched " .. state)
end

local function hasLaneCenteringAssistPart()
  return extra_utils.getPart("lane_centering_assist_angelo234")
    or extra_utils.getPart("lane_centering_assist_system_angelo234")
end

local function hasAutopilotSystem()
  return extra_utils.getPart("autopilot_angelo234")
end

local function formatLaneCenteringReason(reason)
  if reason == "driver_override" then
    return "Driver steering input"
  end
  if reason == "low_speed" then
    return "Speed below 40 km/h"
  end
  if reason == "off_road" then
    return "Vehicle not on road"
  end
  if reason == "ai_route_conflict" then
    return "AI route conflict"
  end
  if reason and reason ~= "" and reason ~= "user_toggle" then
    return tostring(reason)
  end
  return nil
end

local function determineLaneCenteringTargetSpeed(veh)
  if not veh then return 0, false end

  local target_speed = nil

  if acc_system_on and acc_system and acc_system.getCurrentTargetSpeed then
    local acc_set_speed, acc_ramped_speed = acc_system.getCurrentTargetSpeed()
    if acc_ramped_speed and acc_ramped_speed > 0 then
      target_speed = acc_ramped_speed
    elseif acc_set_speed and acc_set_speed > 0 then
      target_speed = acc_set_speed
    end
    if target_speed and target_speed > 0 then
      return target_speed, true
    end
  end

  local velocity = veh.getVelocity and veh:getVelocity()
  if velocity then
    local speed = vec3(velocity):length()
    if speed and speed > 0 then
      target_speed = speed
    end
  end

  if not target_speed or target_speed < 0 then
    target_speed = 0
  end

  return target_speed, false
end

local lane_centering_ai_manual_enable_command = [[
    -- LC is a steering overlay, never an autonomous traffic driver. Traffic
    -- AI chooses intersections/lane changes (and emits blinkers), which is
    -- specifically unsafe to reuse for Lane Centering.
    if ai then
      if laneCenteringPrevAiMode == nil then laneCenteringPrevAiMode = ai.mode or 'disabled' end
      if ai.mode and ai.mode ~= 'disabled' then ai.setState({mode='disabled'}) end
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', false)
      input.setAllowedInputSource('steering', 'local', true)
      input.setAllowedInputSource('throttle', 'local', true)
      input.setAllowedInputSource('brake', 'local', true)
      input.setAllowedInputSource('parkingbrake', 'local', true)
    end
  ]]

local lane_centering_ai_manual_refresh_command = [[
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', false)
      input.setAllowedInputSource('steering', 'local', true)
    end
  ]]

local lane_centering_ai_speed_enable_template = [[
    if ai then
      local prevEnableElectrics = true
      if ai.getParameters then
        local params = ai.getParameters()
        if params and params.enableElectrics ~= nil then
          prevEnableElectrics = params.enableElectrics and true or false
        end
      end
      if laneCenteringPrevEnableElectrics == nil then
        laneCenteringPrevEnableElectrics = prevEnableElectrics
      end
      ai.setState({mode='traffic', manoeuvre=false})
      if ai.setParameters then
        ai.setParameters({enableElectrics = false})
      end
      ai.setSpeedMode('set')
      ai.driveInLane('on')
      ai.setAvoidCars('off')
      ai.setSpeed(%f)
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', true)
      input.setAllowedInputSource('steering', 'local', true)
      input.setAllowedInputSource('throttle', 'ai', false)
      input.setAllowedInputSource('brake', 'ai', false)
      input.setAllowedInputSource('parkingbrake', 'ai', false)
      input.setAllowedInputSource('throttle', 'local', true)
      input.setAllowedInputSource('brake', 'local', true)
      input.setAllowedInputSource('parkingbrake', 'local', true)
    end
  ]]

local lane_centering_ai_speed_refresh_template = [[
    if ai then
      if ai.setParameters then
        ai.setParameters({enableElectrics = false})
      end
      ai.setSpeedMode('set')
      ai.driveInLane('on')
      ai.setAvoidCars('off')
      ai.setSpeed(%f)
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', true)
      input.setAllowedInputSource('steering', 'local', true)
      input.setAllowedInputSource('throttle', 'ai', false)
      input.setAllowedInputSource('brake', 'ai', false)
      input.setAllowedInputSource('parkingbrake', 'ai', false)
      input.setAllowedInputSource('throttle', 'local', true)
      input.setAllowedInputSource('brake', 'local', true)
      input.setAllowedInputSource('parkingbrake', 'local', true)
    end
  ]]

local autopilot_enable_template = [[
    local prevEnableElectrics = true
    if ai and ai.getParameters then
      local params = ai.getParameters()
      if params and params.enableElectrics ~= nil then
        prevEnableElectrics = params.enableElectrics and true or false
      end
    end
    if autopilotPrevEnableElectrics == nil then
      autopilotPrevEnableElectrics = prevEnableElectrics
    end
    if ai then
      ai.setState({mode='manual', manoeuvre=false})
      if ai.setParameters then
        ai.setParameters({enableElectrics = true})
      end
      ai.setSpeedMode('legal')
      ai.driveInLane('on')
      ai.setAvoidCars('on')
      ai.driveUsingPath{wpTargetList = %s, driveInLane = 'on', avoidCars = 'on', routeSpeedMode = 'legal'}
    end
    autopilotEarlyLaneChangeAngelo234 = true
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', true)
      input.setAllowedInputSource('steering', 'local', false)
      input.setAllowedInputSource('throttle', 'ai', true)
      input.setAllowedInputSource('throttle', 'local', false)
      input.setAllowedInputSource('brake', 'ai', true)
      input.setAllowedInputSource('brake', 'local', false)
      input.setAllowedInputSource('parkingbrake', 'ai', true)
      input.setAllowedInputSource('parkingbrake', 'local', false)
    end
  ]]

local autopilot_retarget_template = [[
    if ai then
      ai.setState({mode='manual', manoeuvre=false})
      ai.setSpeedMode('legal')
      ai.driveInLane('on')
      ai.setAvoidCars('on')
      ai.driveUsingPath{wpTargetList = %s, driveInLane = 'on', avoidCars = 'on', routeSpeedMode = 'legal'}
    end
  ]]

local autopilot_disable_command = [[
    local prevEnableElectrics = autopilotPrevEnableElectrics
    autopilotPrevEnableElectrics = nil
    autopilotEarlyLaneChangeAngelo234 = nil
    if ai then
      if ai.setParameters and prevEnableElectrics ~= nil then
        ai.setParameters({enableElectrics = prevEnableElectrics and true or false})
      end
      ai.setSpeed(0)
      ai.setSpeedMode('set')
      ai.driveInLane('off')
      ai.setAvoidCars('on')
      ai.setState({mode='disabled'})
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', nil)
      input.setAllowedInputSource('throttle', nil)
      input.setAllowedInputSource('brake', nil)
      input.setAllowedInputSource('parkingbrake', nil)
    end
  ]]

local function queueLaneCenteringAiEnable(veh, target_speed, use_speed_control)
  if veh then veh:queueLuaCommand(lane_centering_ai_manual_enable_command) end
end

local function queueLaneCenteringAiDisable(veh)
  local command = [[
    local prevMode = laneCenteringPrevAiMode
    laneCenteringPrevAiMode = nil
    if ai and prevMode and prevMode ~= 'disabled' then ai.setState({mode=prevMode}) end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', nil)
      input.setAllowedInputSource('throttle', nil)
      input.setAllowedInputSource('brake', nil)
      input.setAllowedInputSource('parkingbrake', nil)
    end
  ]]
  if veh then veh:queueLuaCommand(command) end
end

local function applyLaneCenteringAiState(active, reason)
  lane_centering_ai_last_reason = reason
  local veh = be:getPlayerVehicle(0)
  if not veh then
    lane_centering_ai_active = false
    lane_centering_ai_last_speed = nil
    lane_centering_ai_refresh_timer = 0
    lane_centering_ai_uses_speed_control = false
    rawset(_G, 'lane_centering_ai_mode_active_angelo234', nil)
    rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', nil)
    return
  end

  if active then
    if lane_centering_ai_active then return end
    queueLaneCenteringAiEnable(veh)
    lane_centering_ai_active = true
    lane_centering_ai_uses_speed_control = false
    lane_centering_ai_last_speed = nil
    lane_centering_ai_refresh_timer = 0
    -- Deliberately do NOT set lane_centering_ai_mode_active_angelo234: doing
    -- so would request a random traffic-AI route through every intersection.
    rawset(_G, 'lane_centering_ai_mode_active_angelo234', nil)
    rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', nil)
  else
    if not lane_centering_ai_active then return end
    queueLaneCenteringAiDisable(veh)
    lane_centering_ai_active = false
    lane_centering_ai_uses_speed_control = false
    lane_centering_ai_last_speed = nil
    lane_centering_ai_refresh_timer = 0
    rawset(_G, 'lane_centering_ai_mode_active_angelo234', nil)
    rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', nil)
  end
end

local function refreshLaneCenteringAiState(dt, veh)
  -- Kept as a call-site-compatible no-op. The former refresh re-armed the
  -- traffic AI every 0.5s, reintroducing autonomous junction turns after LC
  -- had explicitly handed steering back to the driver.
  lane_centering_ai_refresh_timer = 0
end

local function setLaneCenteringAssistActive(active, reason)
  -- During Autopilot, Lane Centering runs as its subsystem (see
  -- toggleLaneCenteringSystem); standalone activation is not used then.

  if not hasLaneCenteringAssistPart() then
    if lane_centering_ai_active then
      applyLaneCenteringAiState(false, 'missing_part')
    end
    if active then
      ui_message("Lane Centering Assist not installed")
    end
    if lane_centering_assist_on then
      lane_centering_assist_on = false
      ui_message("Lane Centering Assist disengaged")
    end
    return
  end

  if lane_centering_assist_on == active then
    if active then
      if reason ~= "user_toggle" then
        if reason == "speed_ready" and not lane_centering_ai_active then
          ui_message("Lane Centering Assist engaged")
        end
        applyLaneCenteringAiState(true, reason)
      end
    else
      applyLaneCenteringAiState(false, reason)
      local detail = formatLaneCenteringReason(reason)
      if detail then
        ui_message("Lane Centering Assist disengaged: " .. detail)
      end
    end
    return
  end

  if active and lane_centering_system and lane_centering_system.isVehicleOnRoad then
    if not lane_centering_system.isVehicleOnRoad() then
      local detail = formatLaneCenteringReason("off_road") or "Vehicle not on road"
      ui_message("Lane Centering Assist unavailable: " .. detail)
      if lane_centering_ai_active then
        applyLaneCenteringAiState(false, 'off_road_block')
      end
      lane_centering_assist_on = false
      return
    end
  end

  lane_centering_assist_on = active

  if active then
    if reason == "user_toggle" then
      ui_message("Lane Centering Assist armed")
    else
      applyLaneCenteringAiState(true, reason)
      ui_message("Lane Centering Assist engaged")
    end
  else
    applyLaneCenteringAiState(false, reason)
    local detail = formatLaneCenteringReason(reason)
    if detail then
      ui_message("Lane Centering Assist disengaged: " .. detail)
    else
      ui_message("Lane Centering Assist disengaged")
    end
  end
end

local function handleLaneCenteringActivationRequest(active, reason)
  setLaneCenteringAssistActive(active, reason or 'system')
end

local function toggleLaneCenteringSystem()
  if autopilot_system_on then
    -- During Autopilot the toggle flips the lane-centering subsystem
    -- (LC assists the Autopilot AI instead of driving standalone).
    if not hasLaneCenteringAssistPart() then
      ui_message("Lane Centering Assist not installed")
      return
    end
    local pref = autopilot_state.lcSubsystemPref
    if pref == nil then pref = true end
    autopilot_state.lcSubsystemPref = not pref
    autopilot_state.lcSubsystem = not pref
    if not autopilot_state.lcSubsystem and M.queueLaneCenteringCorrection then
      M.queueLaneCenteringCorrection(be:getPlayerVehicle(0), 0)
    end
    ui_message(autopilot_state.lcSubsystem and "Autopilot lane-centering subsystem: ON" or "Autopilot lane-centering subsystem: OFF")
    return
  end

  if not hasLaneCenteringAssistPart() then
    ui_message("Lane Centering Assist not installed")
    lane_centering_assist_on = false
    return
  end

  setLaneCenteringAssistActive(not lane_centering_assist_on, "user_toggle")
end

local function autopilotHasNavigationTarget()
  local gm = core_groundMarkers
  if not gm then return false end
  local checker = gm.currentlyHasTarget
  if type(checker) ~= 'function' then return false end
  local ok, result = pcall(checker)
  if not ok then return false end
  return result and true or false
end

local function getAutopilotRouteTarget()
  local gm = core_groundMarkers
  if not gm then return nil end
  local planner = gm.routePlanner
  if not planner then return nil end
  local path = planner.path
  if type(path) ~= 'table' then return nil end
  for i = #path, 1, -1 do
    local node = path[i]
    local wp = node and node.wp
    if type(wp) == 'string' and wp ~= '' then
      return wp
    end
  end
  return nil
end

local function serializeWpList(list)
  local parts = {}
  for i, w in ipairs(list or {}) do
    parts[#parts + 1] = string.format('%q', w)
  end
  return '{' .. table.concat(parts, ',') .. '}'
end

local function queueAutopilotEnable(veh, wpList)
  if not veh then return end
  veh:queueLuaCommand(string.format(autopilot_enable_template, serializeWpList(wpList)))
end

local function queueAutopilotDisable(veh)
  if not veh then return end
  veh:queueLuaCommand(autopilot_disable_command)
end

local function queueAutopilotRetarget(veh, wpList)
  if not veh then return end
  veh:queueLuaCommand(string.format(autopilot_retarget_template, serializeWpList(wpList)))
end

-- Autopilot target-speed cap: nil maxSpeed = follow the speed limit
-- ('legal'); a value switches the AI to 'set' mode at that speed, which may
-- exceed the limit (requested on the forum). Stored on autopilot_state to
-- avoid new chunk locals (200-local limit).
-- Vehicle-Lua dump of the AI's next planned lane change (same currentRoute
-- upvalue trick as lane centering's route dump). Result arrives via
-- M.receiveAutopilotLaneChange below. The shared snippet resolves the AI's
-- currentRoute table in the vehicle Lua VM for both the periodic dump and
-- the early-commit command (Autopilot only: gated by the
-- autopilotEarlyLaneChangeAngelo234 flag set in the enable template).
autopilot_state.lanechange_route_dump_snippet = [[
  local routeData = nil
  if ai and ai.dumpCurrentRoute and type(debug) == 'table' and type(debug.getupvalue) == 'function' then
    local idx = 1
    while true do
      local name, value = debug.getupvalue(ai.dumpCurrentRoute, idx)
      if not name then break end
      if name == 'currentRoute' then routeData = value; break end
      idx = idx + 1
    end
  end
]]
autopilot_state.lanechange_request_command = autopilot_state.lanechange_route_dump_snippet .. [[
  local payload = nil
  if routeData and routeData.laneChanges and routeData.laneChanges[1] then
    local lc = routeData.laneChanges[1]
    local curIdx = routeData.plan and routeData.plan[2] and routeData.plan[2].pathidx
    local dist = nil
    if curIdx and routeData.pathLength and routeData.pathLength[lc.pathIdx] and routeData.pathLength[curIdx] then
      dist = routeData.pathLength[lc.pathIdx] - routeData.pathLength[curIdx]
    end
    payload = {
      side = lc.side, dist = dist, commit = lc.commit and true or false,
      pathIdx = lc.pathIdx, alternate = lc.alternate,
    }
  end
  local encoded = payload and jsonEncode(payload) or ''
  obj:queueGameEngineLua(string.format('extensions.driver_assistance_angelo234.receiveAutopilotLaneChange(%q)', encoded))
]]
-- Ask the vehicle AI to commit its currently planned lane change now
-- (setting laneChanges[1].commit is exactly what the AI does itself when
-- its own distance threshold trips; from then on it signals and moves over
-- towards the lane-change node). Guarded by the Autopilot flag, the
-- expected side, and the expected alternate node so a stale request can
-- never commit a different (newly replanned) lane change.
autopilot_state.lanechange_commit_template = autopilot_state.lanechange_route_dump_snippet .. [[
  if autopilotEarlyLaneChangeAngelo234 then
    local lc = routeData and routeData.laneChanges and routeData.laneChanges[1] or nil
    local expectedSide = %d
    local expectedAlternate = %q
    if lc and not lc.commit and lc.side and lc.side ~= 0
      and ((expectedSide < 0 and lc.side < 0) or (expectedSide > 0 and lc.side > 0))
      and (expectedAlternate == '' or tostring(lc.alternate or '') == expectedAlternate)
      and (not routeData.plan or not routeData.plan[2] or not lc.pathIdx
        or routeData.plan[2].pathidx <= lc.pathIdx) then
      lc.commit = true
    end
  end
]]
autopilot_state.queueLaneChangeCommit = function(veh, laneChange)
  if not veh or type(laneChange) ~= 'table' or not laneChange.dir then return end
  local alternate = laneChange.alternate
  if type(alternate) ~= 'string' and type(alternate) ~= 'number' then alternate = '' end
  veh:queueLuaCommand(string.format(
    autopilot_state.lanechange_commit_template,
    laneChange.dir < 0 and -1 or 1,
    tostring(alternate)))
end

autopilot_state.speed_template = [[
    if ai then
      ai.setSpeedMode(%q)
      if %f > 0 then ai.setSpeed(%f) end
    end
  ]]

autopilot_state.hold_template = [[
    if ai then
      ai.setSpeedMode('set')
      ai.setSpeed(0)
    end
  ]]

autopilot_state.signal_queue_avoid_cars_template = [[
    if ai and ai.setAvoidCars then ai.setAvoidCars(%q) end
  ]]

autopilot_state.applySignalQueueAvoidCars = function(veh, active)
  if not veh then return end
  active = active and true or false
  if autopilot_state.signalQueueAvoidCarsOff == active then return end
  veh:queueLuaCommand(string.format(
    autopilot_state.signal_queue_avoid_cars_template,
    active and 'off' or 'on'))
  autopilot_state.signalQueueAvoidCarsOff = active
end

-- decision (autopilotAssist) may impose a weather/signal speed cap or a
-- full hold (red light / stop sign at the stop line).
autopilot_state.applySpeed = function(veh, decision)
  if not veh then return end
  if decision and decision.hold and not decision.finalApproach then
    autopilot_state.smoothSpeed = nil
    autopilot_state.smoothClock = nil
    if autopilot_state.appliedSpeedMode ~= 'hold' then
      veh:queueLuaCommand(autopilot_state.hold_template)
      autopilot_state.appliedSpeedMode = 'hold'
      autopilot_state.appliedSpeed = 0
    end
    return
  end
  local cap = decision and decision.speedCapMs or nil
  local tsrLimit = (M._tsr and M._tsr.getSpeedLimit and M._tsr.getSpeedLimit()) or nil
  local mode, speed
  if autopilot_state.maxSpeed then
    mode = 'set'
    speed = autopilot_state.maxSpeed
    if cap and cap < speed then speed = cap end
    if tsrLimit and tsrLimit > 0 and decision and decision.weather
      and decision.weather.label ~= 'dry' and tsrLimit < speed then
      speed = tsrLimit
    end
  elseif cap and cap < math.huge / 2 then
    mode = 'set'
    speed = cap
    if tsrLimit and tsrLimit > 0 and tsrLimit < speed then speed = tsrLimit end
  else
    mode = 'legal'
    speed = 0
  end

  -- Smooth the set-speed towards the target (bounded accel/braking rate)
  -- so toggling caps (weather, lane change, signals) do not jerk the car
  -- between brake and throttle. 'legal' is handed to the AI directly.
  if mode == 'legal' then
    autopilot_state.smoothSpeed = nil
    autopilot_state.smoothClock = nil
    if autopilot_state.appliedSpeedMode == 'legal' then return end
    veh:queueLuaCommand(string.format(autopilot_state.speed_template, mode, speed, speed))
    autopilot_state.appliedSpeedMode = mode
    autopilot_state.appliedSpeed = speed
    return
  end

  local now = os.clock()
  local dt = autopilot_state.smoothClock and math.min(now - autopilot_state.smoothClock, 0.5) or 0
  autopilot_state.smoothClock = now
  if autopilot_state.smoothSpeed == nil then
    local props = extra_utils.getVehicleProperties and extra_utils.getVehicleProperties(veh)
    autopilot_state.smoothSpeed = (props and props.speed) or speed
  end
  local ramp = M._autopilotAssist and M._autopilotAssist._rampSpeed
  if ramp then
    autopilot_state.smoothSpeed = ramp(autopilot_state.smoothSpeed, speed, dt, 1.2, 2.5)
  else
    autopilot_state.smoothSpeed = speed
  end
  speed = autopilot_state.smoothSpeed
  if autopilot_state.appliedSpeedMode == mode
    and math.abs((autopilot_state.appliedSpeed or 0) - speed) <= 0.05 then
    return
  end
  veh:queueLuaCommand(string.format(autopilot_state.speed_template, mode, speed, speed))
  autopilot_state.appliedSpeedMode = mode
  autopilot_state.appliedSpeed = speed
end

local function autopilotEngage(wpList, announce)
  local veh = be:getPlayerVehicle(0)
  if not veh then return false end
  if M._autopilotAssist and M._autopilotAssist.reset then
    M._autopilotAssist.reset()
  end
  autopilot_state.appliedSpeedMode = nil
  autopilot_state.appliedSpeed = nil
  autopilot_state.smoothSpeed = nil
  autopilot_state.smoothClock = nil
  autopilot_state.stuckReverseDone = false
  autopilot_state.stuckRerouteTried = false
  autopilot_state.wasNudging = false
  autopilot_state.wasPullingOver = false
  autopilot_state.wasEscapingOffRoad = false
  autopilot_state.reverseManeuver = nil
  autopilot_state.signalQueueAvoidCarsOff = false
  autopilot_state.laneChange = nil
  autopilot_state.laneChangeCommitSent = nil
  autopilot_state.lcSubsystem = (hasLaneCenteringAssistPart()
    and autopilot_state.lcSubsystemPref ~= false) and true or false
  if M.queueLaneCenteringCorrection then M.queueLaneCenteringCorrection(veh, 0) end
  autopilot_state.slotTimer = 0
  autopilot_state.noRouteTimer = 0
  local routeInfo = M._autopilotAssist and M._autopilotAssist._analyzeRoute
    and M._autopilotAssist._analyzeRoute()
  autopilot_state.routeKey = (routeInfo and routeInfo.exact)
    and string.format('%.0f,%.0f', routeInfo.exact.x, routeInfo.exact.y) or nil
  queueAutopilotEnable(veh, wpList)
  autopilot_system_on = true
  autopilot_ai_active = true
  autopilot_current_target = wpList and wpList[#wpList] or nil
  lane_centering_autopilot_block_notified = false
  rawset(_G, 'autopilot_mode_active_angelo234', true)
  if announce then
    ui_message(announce)
  end
  return true
end

autopilot_state.disengage = function(message)
  if autopilot_ai_active then
    local veh = be:getPlayerVehicle(0)
    if veh then
      if autopilot_state.reverseManeuver and autopilot_state.finishReverseManeuver then
        autopilot_state.finishReverseManeuver(veh, false)
      end
      if M.queueLaneCenteringCorrection then M.queueLaneCenteringCorrection(veh, 0) end
      if M._autopilotAssist and M._autopilotAssist.resetEffects then
        M._autopilotAssist.resetEffects(veh)
      end
      queueAutopilotDisable(veh)
    end
  end
  if M._autopilotAssist and M._autopilotAssist.reset then
    M._autopilotAssist.reset()
  end
  autopilot_state.appliedSpeedMode = nil
  autopilot_state.appliedSpeed = nil
  autopilot_state.smoothSpeed = nil
  autopilot_state.smoothClock = nil
  autopilot_state.stuckReverseDone = false
  autopilot_state.stuckRerouteTried = false
  autopilot_state.wasNudging = false
  autopilot_state.wasPullingOver = false
  autopilot_state.wasEscapingOffRoad = false
  autopilot_state.lcSubsystem = false
  autopilot_state.signalQueueAvoidCarsOff = false
  autopilot_state.laneChange = nil
  autopilot_state.laneChangeCommitSent = nil
  autopilot_state.slotTimer = 0
  autopilot_state.routeKey = nil
  autopilot_state.noRouteTimer = 0
  autopilot_system_on = false
  autopilot_ai_active = false
  autopilot_current_target = nil
  lane_centering_autopilot_block_notified = false
  rawset(_G, 'autopilot_mode_active_angelo234', nil)
  if message then
    ui_message(message)
  end
end

-- Junction-blocked detour: from the end of the current road segment, pick
-- the most sideways legal neighbour NOT on the planned route (one or two
-- hops), then re-route via that point to the exact destination. Used when
-- Autopilot is stuck (see autopilotAssist stuck phases).
autopilot_state.tryDetour = function(veh, props, decision)
  local gm = core_groundMarkers
  if not gm or type(gm.setPath) ~= 'function' or not veh or not props or not props.center_pos then return false end
  local function nodePos(id)
    local n = extra_utils.getMapNode and extra_utils.getMapNode(id)
    local p = (type(n) == 'table' and n.pos) or n
    if p and tonumber(p.x) ~= nil and tonumber(p.y) ~= nil then return p end
    return nil
  end
  local pathSet = {}
  local planner = gm.routePlanner
  if planner and type(planner.path) == 'table' then
    for _, n in ipairs(planner.path) do
      if type(n) == 'table' and type(n.wp) == 'string' and n.wp ~= '' then pathSet[n.wp] = true end
    end
  end
  local seg = extra_utils.getWaypointStartEndAdvanced
    and extra_utils.getWaypointStartEndAdvanced(props, props, props.front_pos, nil)
  if not seg or not seg.start_wp or not seg.end_wp or not seg.start_wp_pos or not seg.end_wp_pos then return false end
  local sx, sy = seg.end_wp_pos.x - seg.start_wp_pos.x, seg.end_wp_pos.y - seg.start_wp_pos.y
  local sl = math.sqrt(sx * sx + sy * sy)
  if sl < 1e-6 then return false end
  sx, sy = sx / sl, sy / sl
  local best = nil
  local links = extra_utils.getGraphLinks and extra_utils.getGraphLinks(seg.end_wp)
  for nb in pairs(links or {}) do
    if nb ~= seg.start_wp and not pathSet[nb] then
      local np = nodePos(nb)
      if np then
        local dx, dy = np.x - props.center_pos.x, np.y - props.center_pos.y
        local dEgo = math.sqrt(dx * dx + dy * dy)
        if dEgo > 25 and dEgo < 170 then
          local ld = extra_utils.getGraphLinkData and extra_utils.getGraphLinkData(seg.end_wp, nb)
          local legal = (not ld) or ld.oneWay ~= 0
          local hx, hy = np.x - seg.end_wp_pos.x, np.y - seg.end_wp_pos.y
          local hl = math.sqrt(hx * hx + hy * hy)
          local score = 0
          if hl > 1e-6 then score = math.abs(sx * (hy / hl) - sy * (hx / hl)) end
          score = score + (legal and 0.5 or 0)
          if not best or score > best.score then best = { id = nb, pos = np, score = score } end
        end
      end
    end
  end
  if not best then return false end
  local detour = best
  local detourDist = math.sqrt((detour.pos.x - props.center_pos.x) ^ 2 + (detour.pos.y - props.center_pos.y) ^ 2)
  local links2 = extra_utils.getGraphLinks and extra_utils.getGraphLinks(best.id)
  for nb in pairs(links2 or {}) do
    if nb ~= seg.end_wp and nb ~= seg.start_wp and not pathSet[nb] then
      local np = nodePos(nb)
      if np then
        local dx, dy = np.x - props.center_pos.x, np.y - props.center_pos.y
        local dEgo = math.sqrt(dx * dx + dy * dy)
        if dEgo > 30 and dEgo < 280 and dEgo > detourDist then
          detour = { id = nb, pos = np }
          detourDist = dEgo
        end
      end
    end
  end
  local exact = decision and decision.exact
  if not exact or tonumber(exact.x) == nil or tonumber(exact.y) == nil then return false end
  local ok = pcall(function()
    gm.setPath({
      vec3(detour.pos.x, detour.pos.y, detour.pos.z or 0),
      vec3(exact.x, exact.y, exact.z or 0),
    }, { clearPathOnReachingTarget = false })
  end)
  if not ok then return false end
  autopilot_state.routeKey = nil
  if M._autopilotAssist and M._autopilotAssist.clearStuck then pcall(M._autopilotAssist.clearStuck) end
  ui_message("Autopilot: junction blocked - trying detour")
  return true
end

-- Short controlled reverse to free space in a junction deadlock. Phases:
-- waitStop (brake, then shift to R) -> reverse (~1.8 m or 2.5 s) ->
-- brake -> shift to D, restore AI input sources, force a retarget.
autopilot_state.finishReverseManeuver = function(veh, clearStuckToo)
  autopilot_state.reverseManeuver = nil
  if veh then
    veh:queueLuaCommand([[if electrics then electrics.values.throttleOverride = nil; electrics.values.brakeOverride = nil end
if input and input.setAllowedInputSource then
  input.setAllowedInputSource('steering', 'ai', true); input.setAllowedInputSource('steering', 'local', false)
  input.setAllowedInputSource('throttle', 'ai', true); input.setAllowedInputSource('throttle', 'local', false)
  input.setAllowedInputSource('brake', 'ai', true); input.setAllowedInputSource('brake', 'local', false)
  input.setAllowedInputSource('parkingbrake', 'ai', true); input.setAllowedInputSource('parkingbrake', 'local', false)
end
if ai then ai.setSpeedMode('legal') end]])
  end
  if clearStuckToo and M._autopilotAssist and M._autopilotAssist.clearStuck then
    pcall(M._autopilotAssist.clearStuck)
  end
  autopilot_state.routeKey = nil
  autopilot_state.wasNudging = false
end

autopilot_state.updateReverseManeuver = function(dt, veh, props)
  local man = autopilot_state.reverseManeuver
  if not man then return false end
  man.t = man.t + (dt or 0)
  man.phaseT = man.phaseT + (dt or 0)
  local fwd = 0
  if props and props.velocity and props.dir then
    local ok, v = pcall(function() return props.velocity:dot(props.dir) end)
    if ok and type(v) == 'number' then fwd = v end
  end
  if man.phase == 'waitStop' then
    if math.abs(fwd) < 0.3 then
      veh:queueLuaCommand([[if controller and controller.mainController and controller.mainController.shiftToGearIndex then controller.mainController.shiftToGearIndex(-1) end]])
      man.phase = 'reverse'
      man.phaseT = 0
    elseif man.phaseT > 3 then
      autopilot_state.finishReverseManeuver(veh, true)
    end
  elseif man.phase == 'reverse' then
    veh:queueLuaCommand([[if electrics then electrics.values.throttleOverride = 0.3; electrics.values.brakeOverride = 0 end
if input and input.event then input.event('steering', 0, 0, nil, nil, nil, 'local') end]])
    if not man.startPos and props and props.center_pos then
      man.startPos = { x = props.center_pos.x, y = props.center_pos.y }
    end
    local travelled = 0
    if man.startPos and props and props.center_pos then
      local dx, dy = props.center_pos.x - man.startPos.x, props.center_pos.y - man.startPos.y
      travelled = math.sqrt(dx * dx + dy * dy)
    end
    if travelled >= 1.8 or man.phaseT > 2.5 then
      man.phase = 'brake'
      man.phaseT = 0
      veh:queueLuaCommand([[if electrics then electrics.values.throttleOverride = 0; electrics.values.brakeOverride = 1 end]])
    end
  elseif man.phase == 'brake' then
    veh:queueLuaCommand([[if electrics then electrics.values.throttleOverride = 0; electrics.values.brakeOverride = 1 end]])
    if man.phaseT > 0.6 then
      veh:queueLuaCommand([[if controller and controller.mainController and controller.mainController.shiftToGearIndex then controller.mainController.shiftToGearIndex(1) end]])
      autopilot_state.finishReverseManeuver(veh, true)
    end
  end
  return true
end

autopilot_state.refresh = function(dt, veh)
  if not autopilot_system_on then return end
  if not hasAutopilotSystem() then
    autopilot_state.disengage("Autopilot disengaged: system removed")
    return
  end
  if not veh then
    autopilot_state.disengage()
    return
  end

  local props = extra_utils.getVehicleProperties(veh)

  -- Supervision (blinkers, traffic signals, weather, exact destination,
  -- final approach). Runs before the target checks so a cleared navigation
  -- route at the destination is recognised as "reached", not "cleared".
  -- Controlled reverse (junction deadlock) owns the car until finished.
  if autopilot_state.reverseManeuver and autopilot_state.updateReverseManeuver then
    autopilot_state.updateReverseManeuver(dt, veh, props)
    return
  end

  -- Periodically ask the vehicle AI for its next planned lane change.
  -- Poll often enough that the pre-signal lead time and the early-commit
  -- point are hit accurately even at highway speed.
  autopilot_state.lcTimer = (autopilot_state.lcTimer or 0) + (dt or 0)
  if autopilot_state.lcTimer >= 0.25 then
    autopilot_state.lcTimer = 0
    if autopilot_state.lanechange_request_command then
      veh:queueLuaCommand(autopilot_state.lanechange_request_command)
    end
  end
  local laneChangeCtx = autopilot_state.laneChange
  if laneChangeCtx and laneChangeCtx.at and (os.clock() - laneChangeCtx.at) > 1.25 then
    laneChangeCtx = nil
  end

  -- Night state + Auto Headlight Dimming availability for the assist's
  -- headlight logic: dimming is active when its part is installed and the
  -- system is on (default-on unless the user explicitly toggled it off).
  local autopilotNight = false
  local autopilotDimming = false
  if type(extra_utils.getPart) == 'function'
    and extra_utils.getPart("auto_headlight_angelo234") then
    if not M._auto_headlight_user_set then
      auto_headlight_system_on = true
    end
    autopilotDimming = auto_headlight_system_on and true or false
  end
  local coreEnv = rawget(_G, 'core_environment')
  if type(coreEnv) == 'table' and type(coreEnv.getLightState) == 'function' then
    local okLight, lightState = pcall(coreEnv.getLightState)
    if okLight and type(lightState) == 'table' then
      autopilotNight = lightState.isNight == true or lightState.phase == 'night'
    end
  end

  local decision = nil
  if M._autopilotAssist and M._autopilotAssist.update then
    local ok, res = pcall(M._autopilotAssist.update, dt, {
      veh = veh,
      props = props,
      frontData = sensor_state.front,
      userMaxSpeed = autopilot_state.maxSpeed,
      laneChange = laneChangeCtx,
      ev = electrics_values_angelo234,
      night = autopilotNight,
      autoHeadlightDimming = autopilotDimming,
      -- Vehicle scanning is only a fallback when sensor data has no stopped
      -- lead match, and the assist only considers it during a stop signal.
      scanVehicles = true,
    })
    if ok then decision = res end
  end
  autopilot_state.decision = decision
  if autopilot_state.applySignalQueueAvoidCars then
    autopilot_state.applySignalQueueAvoidCars(veh,
      decision and decision.signalQueueVehicle)
  end

  -- Early lane-change commit: the assist has pre-signalled for the lead
  -- time and the target lane is clear, so ask the vehicle AI to start its
  -- planned lane change now instead of at its own late commit point. Sent
  -- once per planned lane change (keyed by direction + alternate node).
  if decision and decision.laneChange and decision.laneChange.earlyCommit then
    local lc = decision.laneChange
    local commitKey = tostring(lc.dir) .. '|' .. tostring(lc.alternate or '')
    if autopilot_state.laneChangeCommitSent ~= commitKey then
      autopilot_state.laneChangeCommitSent = commitKey
      if autopilot_state.queueLaneChangeCommit then
        autopilot_state.queueLaneChangeCommit(veh, lc)
      end
    end
  elseif not (decision and decision.laneChange) then
    autopilot_state.laneChangeCommitSent = nil
  end

  if decision and decision.routeDone then
    autopilot_state.disengage("Autopilot: route done")
    return
  end

  if decision and decision.wrongWay then
    autopilot_state.disengage("Autopilot disengaged: wrong-way driving prevented")
    return
  end

  if decision and decision.shouldDisengageStuck then
    autopilot_state.disengage("Autopilot disengaged: stuck in intersection - take over")
    return
  end

  if not autopilotHasNavigationTarget() then
    if decision and decision.distToLastWp and decision.distToLastWp <= 8 then
      -- The game cleared the navigation route because we reached it.
      autopilot_state.disengage("Autopilot: route done")
    else
      autopilot_state.disengage("Autopilot disengaged: destination cleared")
    end
    return
  end
  local target = getAutopilotRouteTarget()
  if not target then
    -- The navigation route can be rebuilt asynchronously after the
    -- destination changes; give it a grace period before giving up.
    autopilot_state.noRouteTimer = (autopilot_state.noRouteTimer or 0) + (dt or 0)
    if autopilot_state.noRouteTimer < 3 then
      return
    end
    autopilot_state.disengage("Autopilot disengaged: unable to resolve route")
    return
  end
  autopilot_state.noRouteTimer = 0

  -- Safety net: the game AI plans a sustained reverse when it feels blocked
  -- (e.g. AEB holding the car against queued traffic while the AI keeps
  -- throttling towards its target). Autopilot must never reverse
  -- indefinitely, so disengage instead.
  local fwdSpeed = (props and props.velocity and props.dir) and props.velocity:dot(props.dir) or 0
  if fwdSpeed < -1 then
    autopilot_state.reverseTimer = (autopilot_state.reverseTimer or 0) + (dt or 0)
    if autopilot_state.reverseTimer > 3 then
      autopilot_state.reverseTimer = 0
      autopilot_state.disengage("Autopilot disengaged: vehicle reversing (blocked)")
      return
    end
  else
    autopilot_state.reverseTimer = 0
  end

  -- Junction deadlock executions (module decides, extension acts). Reset
  -- the one-shot guards whenever Autopilot is flowing again.
  if not (decision and decision.stuck) then
    autopilot_state.stuckReverseDone = false
    autopilot_state.stuckRerouteTried = false
  end
  if decision and decision.shouldReroute and not autopilot_state.stuckRerouteTried then
    autopilot_state.stuckRerouteTried = true
    if autopilot_state.tryDetour then autopilot_state.tryDetour(veh, props, decision) end
  end
  if decision and decision.shouldReverse and not autopilot_state.stuckReverseDone then
    autopilot_state.stuckReverseDone = true
    autopilot_state.reverseManeuver = { phase = 'waitStop', t = 0, phaseT = 0, startPos = nil }
    veh:queueLuaCommand([[if input and input.setAllowedInputSource then
  input.setAllowedInputSource('steering', 'ai', false); input.setAllowedInputSource('steering', 'local', true)
  input.setAllowedInputSource('throttle', 'ai', false); input.setAllowedInputSource('throttle', 'local', true)
  input.setAllowedInputSource('brake', 'ai', false); input.setAllowedInputSource('brake', 'local', true)
  input.setAllowedInputSource('parkingbrake', 'ai', false); input.setAllowedInputSource('parkingbrake', 'local', true)
end
if electrics then electrics.values.throttleOverride = 0; electrics.values.brakeOverride = 1 end]])
    ui_message("Autopilot: reversing to free space")
    return
  end
  -- Off-road escape (assist decides, extension acts): drive to the planned
  -- rejoin point on the route at creep speed via a slot traffic target.
  -- This preempts the ordinary route pursuit/retargeting while the vehicle
  -- is manoeuvring out of a yard or parking area; when the assist reports
  -- offRoadBlocked it also sets hold, so applySpeed keeps the car still
  -- instead of letting the base AI drive into the obstacle.
  if decision and decision.offRoad and decision.offRoadPoint
    and not decision.signalStopActive and not decision.hold
    and not decision.wrongWay then
    local op = decision.offRoadPoint
    veh:queueLuaCommand(string.format(
      "if ai and ai.setSlotTrafficTarget then ai.setSlotTrafficTarget(%f, %f, %f, %f) end",
      op.x, op.y, op.z or 0, decision.offRoadSpeed or 3))
    autopilot_state.wasEscapingOffRoad = true
    return
  end
  if autopilot_state.wasEscapingOffRoad
    and not (decision and decision.offRoad) then
    -- Back on the route (or the route was cleared): re-engage it normally.
    autopilot_state.wasEscapingOffRoad = false
    autopilot_state.routeKey = nil
  end

  if decision and decision.stuckPhase == 'nudge' and decision.escapePoint
    and not decision.wrongWay and (decision.alignment == nil or decision.alignment > -0.2) then
    local ep = decision.escapePoint
    veh:queueLuaCommand(string.format(
      "if ai and ai.setSlotTrafficTarget then ai.setSlotTrafficTarget(%f, %f, %f, %f) end",
      ep.x, ep.y, ep.z or 0, decision.escapeSpeed or 1.8))
    autopilot_state.wasNudging = true
    return
  end

  -- Pull over to the curb at the destination (assist decides, extension
  -- acts): drive to the planned curb point at creep speed via a slot
  -- traffic target, exactly like the nudge escape above. The assist marks
  -- routeDone once stopped there, which disengages above on a later pass.
  if decision and decision.pullOver and decision.pullOverPoint
    and not decision.signalStopActive and not decision.hold
    and not decision.wrongWay and (decision.alignment == nil or decision.alignment > -0.2) then
    local pp = decision.pullOverPoint
    veh:queueLuaCommand(string.format(
      "if ai and ai.setSlotTrafficTarget then ai.setSlotTrafficTarget(%f, %f, %f, %f) end",
      pp.x, pp.y, pp.z or 0, decision.pullOverSpeed or 3))
    autopilot_state.wasPullingOver = true
    return
  end
  if autopilot_state.wasPullingOver then
    -- Pull-over ended without routeDone (e.g. route cleared): re-engage
    -- the route like after a nudge.
    autopilot_state.wasPullingOver = false
    autopilot_state.routeKey = nil
  end
  if autopilot_state.wasNudging then
    -- Nudge finished (moving again or phase passed): re-engage the route.
    autopilot_state.wasNudging = false
    autopilot_state.routeKey = nil
  end

  if autopilot_state.applySpeed then
    autopilot_state.applySpeed(veh, decision)
  end

  -- Destination changed: rebuild the waypoint list from the new navigation
  -- route (starting ahead of the vehicle, along the legal direction).
  local routeKey = nil
  if decision and decision.exact then
    routeKey = string.format('%.0f,%.0f', decision.exact.x, decision.exact.y)
  end
  if routeKey and routeKey ~= autopilot_state.routeKey then
    autopilot_state.routeKey = routeKey
    local wpList = (M._autopilotAssist and M._autopilotAssist.buildRouteWpList
      and M._autopilotAssist.buildRouteWpList()) or { target }
    queueAutopilotRetarget(veh, wpList)
    -- Retargeting explicitly sets avoidCars='on'; re-apply queue suppression
    -- after that command, in FIFO order, if this red-light queue is still live.
    autopilot_state.signalQueueAvoidCarsOff = false
    if autopilot_state.applySignalQueueAvoidCars then
      autopilot_state.applySignalQueueAvoidCars(veh,
        decision and decision.signalQueueVehicle)
    end
    autopilot_current_target = wpList[#wpList] or target
  end
end

local function toggleAutopilotSystem()
  if autopilot_system_on then
    autopilot_state.disengage("Autopilot disengaged")
    return
  end

  if not hasAutopilotSystem() then
    ui_message("Autopilot not installed")
    return
  end

  -- Lane Centering becomes Autopilot's subsystem: stop its standalone
  -- traffic-AI mode first (the LC PID keeps assisting via correction).
  if lane_centering_assist_on or lane_centering_ai_active then
    lane_centering_assist_on = false
    applyLaneCenteringAiState(false, 'autopilot_takeover')
  end

  if M._park and M._park.isActive() then
    ui_message("Autopilot unavailable: Auto Park Assist active")
    return
  end

  if not autopilotHasNavigationTarget() then
    ui_message("Autopilot unavailable: Please select a destination on the map")
    return
  end

  local target = getAutopilotRouteTarget()
  if not target then
    ui_message("Autopilot unavailable: Unable to resolve the selected route")
    return
  end

  local veh = be:getPlayerVehicle(0)
  if not veh then
    ui_message("Autopilot unavailable: Player vehicle not available")
    return
  end

  local parkProps = extra_utils.getVehicleProperties(veh)
  local leaveSpot = M._park and M._park.needsExit and parkProps and M._park.needsExit(parkProps)
  if leaveSpot then
    local leaveRoute = (M._autopilotAssist and M._autopilotAssist.buildRouteWpList
      and M._autopilotAssist.buildRouteWpList()) or { target }
    if not leaveRoute or #leaveRoute == 0 then leaveRoute = { target } end
    M._park_pending_route = leaveRoute
    M._park_enabled = true
    if M._park.startExit(veh, parkProps) then
      ui_message("Auto Park Assist: leaving the spot, then following the route")
      return
    end
    M._park_pending_route = nil
    M._park_enabled = false
  end

  -- Never set off against the route direction: the manual AI's first leg
  -- has no wrong-way penalty, so refuse to engage while facing opposite
  -- to the planned route and let the driver turn around first.
  if not leaveSpot and M._autopilotAssist and M._autopilotAssist.checkEngageAlignment then
    local ok, alignment = pcall(M._autopilotAssist.checkEngageAlignment, veh)
    if ok and alignment ~= nil and alignment < -0.2 then
      ui_message("Autopilot unavailable: vehicle facing opposite to the route - turn around first")
      return
    end
  end

  local wpList = (M._autopilotAssist and M._autopilotAssist.buildRouteWpList
    and M._autopilotAssist.buildRouteWpList()) or { target }
  if not wpList or #wpList == 0 then wpList = { target } end

  if not autopilotEngage(wpList, "Autopilot engaged") then
    ui_message("Autopilot unavailable: Player vehicle not available")
  end
end

local function toggleAutoHeadlightSystem(on)
  if not extra_utils.getPart("auto_headlight_angelo234") then return end

  -- An explicit boolean sets the state (toggleAutoHeadlightSystem(true/false)
  -- from the console, as documented on the forum); no argument flips it.
  -- (Previously the argument was ignored and the value always flipped, so
  -- toggleAutoHeadlightSystem(false) turned an already-on system off.)
  if type(on) == "boolean" then
    auto_headlight_system_on = on
  else
    auto_headlight_system_on = not auto_headlight_system_on
  end
  M._auto_headlight_user_set = true

  local msg = auto_headlight_system_on and "ON" or "OFF"

  ui_message("Auto Headlight Dimming switched " .. msg)
end

-- Lane Centering Assist chimes on/off (warning + activation sounds).
M.toggleLaneCenteringSound = function()
  if not lane_centering_system or not lane_centering_system.toggleSoundEnabled then return end
  local on = lane_centering_system.toggleSoundEnabled()
  ui_message("Lane Centering Assist sound switched " .. (on and "ON" or "OFF"))
end

-- Autopilot target-speed controls (see autopilot_state.applySpeed).
M.setAutopilotMaxSpeed = function(speed)
  if not speed or speed <= 0 then
    autopilot_state.maxSpeed = nil
  else
    autopilot_state.maxSpeed = math.min(speed, 80)
  end
  if autopilot_system_on then
    autopilot_state.applySpeed(be:getPlayerVehicle(0))
  end
end

M.changeAutopilotSpeed = function(deltaKmh)
  local veh = be:getPlayerVehicle(0)
  local current = autopilot_state.maxSpeed
  if not current then
    local props = veh and extra_utils.getVehicleProperties(veh)
    current = props and props.speed or 0
  end
  local nextSpeed = current + (deltaKmh or 0) / 3.6
  if nextSpeed <= 0.5 then
    autopilot_state.maxSpeed = nil
    ui_message("Autopilot speed: back to speed limit")
  else
    autopilot_state.maxSpeed = math.min(nextSpeed, 80)
    ui_message(string.format("Autopilot speed set to %.0f km/h", autopilot_state.maxSpeed * 3.6))
  end
  if autopilot_system_on and veh then
    autopilot_state.applySpeed(veh)
  end
end

local function setACCSystemOn(on)
  if not extra_utils.getPart("acc_angelo234") then return end

  if acc_system_on ~= on then
    acc_system_on = on

    acc_system.onToggled(acc_system_on)
  end
end

local function toggleACCSystem()
  if not extra_utils.getPart("acc_angelo234") then return end

  acc_system_on = not acc_system_on

  acc_system.onToggled(acc_system_on)
end

local function setACCSpeed()
  if not extra_utils.getPart("acc_angelo234") then return end

  acc_system.setACCSpeed()
end

local function changeACCSpeed(amt)
  if not extra_utils.getPart("acc_angelo234") then return end

  acc_system.changeACCSpeed(amt)
end

local function changeACCFollowingDistance(amt)
  if not extra_utils.getPart("acc_angelo234") then return end

  acc_system.changeACCFollowingDistance(amt)
end

local function toggleDebugLogging()
  local enabled = logger.toggle()
  local msg = enabled and "enabled" or "disabled"
  ui_message("Driver assistance logs " .. msg)
end

local function toggleFrontSensorLogging()
  local enabled = logger.toggleSensor('front_sensor')
  local msg = enabled and "enabled" or "disabled"
  ui_message("Front sensor logs " .. msg)
end

local function toggleRearSensorLogging()
  local enabled = logger.toggleSensor('rear_sensor')
  local msg = enabled and "enabled" or "disabled"
  ui_message("Rear sensor logs " .. msg)
end

local function toggleLidarLogging()
  local enabled = logger.toggleSensor('lidar')
  local msg = enabled and "enabled" or "disabled"
  ui_message("Lidar logs " .. msg)
end

-- Toggle Traffic Sign Recognition
M.toggleTSRSystem = function()
  if not extra_utils.getPart("traffic_sign_recognition_angelo234") then return end
  M._tsr_enabled = not M._tsr_enabled
  M._tsr.setWarningEnabled(M._tsr_enabled)
  local state = M._tsr_enabled and "ON" or "OFF"
  ui_message("Traffic Sign Recognition switched " .. state)
end

-- Toggle Evasive Steering Assist
M.toggleEvasiveSteering = function()
  if not extra_utils.getPart("evasive_steering_angelo234") then return end
  M._evasive_enabled = not M._evasive_enabled
  M._evasive.setEnabled(M._evasive_enabled)
  local state = M._evasive_enabled and "ON" or "OFF"
  ui_message("Evasive Steering Assist switched " .. state)
end

-- Toggle Auto Park Assist: works standalone (just drive slowly along a
-- row/lot, stop beside a spot, press the action -- or press it while
-- already parked in a spot to exit it).
M.toggleAutoParkAssist = function()
  if not extra_utils.getPart("auto_park_assist_angelo234") then
    ui_message("Auto Park Assist unavailable: install the Auto Park Assist part")
    return
  end
  if not M._park.isActive() and autopilot_system_on then
    ui_message("Auto Park Assist unavailable: Autopilot active")
    return
  end
  if M._park.isActive() then
    M._park.abort()
    M._park_enabled = false
    ui_message("Auto Park Assist aborted")
    return
  end
  -- Standalone Lane Centering would fight the parking takeover: stop it.
  if lane_centering_assist_on or lane_centering_ai_active then
    lane_centering_assist_on = false
    applyLaneCenteringAiState(false, 'park_takeover')
  end
  local veh = be:getPlayerVehicle(0)
  if not veh then return end
  M._park_enabled = true
  local props = extra_utils.getVehicleProperties(veh)
  if props and M._park.startExit and M._park.startExit(veh, props) then
    ui_message("Auto Park Assist: exiting parking spot...")
  else
    M._park.startScanning(veh)
    ui_message("Auto Park Assist: scanning...")
  end
end

-- Bay entry mode (perpendicular/angled): 'rear' reverses into the bay
-- (default, so exit is forwards), 'front' drives nose-in.
M.setParkEntryMode = function(mode)
  if not M._park or not M._park.setEntryMode then return end
  if M._park.setEntryMode(mode) then
    ui_message("Auto Park entry mode: " .. (mode == 'rear' and "rear-in (reverse in)" or "front-in"))
  end
end

M.cycleParkEntryMode = function()
  if not M._park or not M._park.getEntryMode or not M._park.setEntryMode then return end
  M.setParkEntryMode(M._park.getEntryMode() == 'rear' and 'front' or 'rear')
end

-- Manual surround-view panel toggle (camera logic integrated from
-- kangkang's Surround View Camera; reverse gear also activates it when
-- the Surround View app is placed in the UI).
M.toggleSurroundView = function()
  local tc = extensions and extensions.adasTopCam
  if tc and tc.toggle then tc.toggle() end
end

-- Cycle Driving Profile
M.cycleDrivingProfile = function()
  local profiles = M._dp.getAvailableProfiles()
  local current = M._dp.getProfile()
  local idx = 1
  for i, name in ipairs(profiles) do
    if name == current then
      idx = i + 1
      break
    end
  end
  if idx > #profiles then idx = 1 end
  local new_profile = profiles[idx]
  M._dp.setProfile(new_profile)
  M._driving_profile = new_profile
  ui_message(string.format("Driving Profile: %s", M._dp.getProfileLabel(new_profile)))
end

-- Set a specific driving profile by name
M.setDrivingProfile = function(name)
  local profiles = M._dp.getAvailableProfiles()
  for _, pname in ipairs(profiles) do
    if pname == name then
      M._dp.setProfile(name)
      M._driving_profile = name
      ui_message(string.format("Driving Profile: %s", M._dp.getProfileLabel(name)))
      return
    end
  end
end

-- Get ADAS status data for UI app
M.getADASStatus = function()
  local veh = be:getPlayerVehicle(0)
  local veh_props = veh and extra_utils.getVehicleProperties(veh) or nil
  local speed = veh_props and veh_props.speed or 0
  local speed_kmh = speed * 3.6
  local fallback_electrics = type(electrics_values_angelo234) == 'table'
    and electrics_values_angelo234 or nil
  if type(electrics_values_angelo234) == 'string' and type(jsonDecode) == 'function' then
    local ok, values = pcall(jsonDecode, electrics_values_angelo234)
    if ok and type(values) == 'table' then fallback_electrics = values end
  end
  local live_electrics = nil
  if veh and veh.getElectrics then
    local ok, values = pcall(function() return veh:getElectrics() end)
    if ok and type(values) == 'table' then live_electrics = values end
  end
  local function egoElectricsValue(name)
    if live_electrics and live_electrics[name] ~= nil then return live_electrics[name] end
    if fallback_electrics then return fallback_electrics[name] end
    return nil
  end
  local function electricsNumber(value)
    if value == true then return 1 end
    if value == false or value == nil then return 0 end
    local number = tonumber(value)
    if number ~= nil then return number end
    if type(value) == 'string' then
      local mode = value:lower()
      if mode == 'high' then return 2 end
      if mode == 'low' or mode == 'on' or mode == 'true' then return 1 end
    end
    return 0
  end
  local function lightsStateFrom(source)
    if type(source) ~= 'table' then return nil end
    local value = source.lights_state
    if value == nil then value = source.lights end
    if value ~= nil then return electricsNumber(value) end
    if electricsNumber(source.highbeam) > 0 then return 2 end
    if electricsNumber(source.lowbeam) > 0 or electricsNumber(source.lowhighbeam) > 0 then return 1 end
    return nil
  end
  local snapshotState = lightsStateFrom(fallback_electrics)
  local liveState = lightsStateFrom(live_electrics)
  local snapshotReceivedAt = rawget(_G, 'electrics_values_received_at_angelo234')
  local snapshotAge = type(snapshotReceivedAt) == 'number'
    and (os.clock() - snapshotReceivedAt) or math.huge
  local snapshotIsFresh = snapshotAge >= 0 and snapshotAge <= 0.5
  -- Vehicle Lua's electrics.values.lights_state is the canonical switch
  -- state (0=off, 1=low, 2=high). Prefer its fresh snapshot; use the GE API
  -- only if that snapshot is stale or does not contain a light mode.
  local ego_lights_state
  if snapshotIsFresh and snapshotState ~= nil then
    ego_lights_state = snapshotState
  elseif liveState ~= nil then
    ego_lights_state = liveState
  else
    ego_lights_state = snapshotState or 0
  end
  local ego_lowbeam = ego_lights_state == 1 and 1 or 0
  local ego_highbeam = ego_lights_state == 2 and 1 or 0
  local ego_lights_on = ego_lights_state > 0

  local status = {
    speed = speed_kmh,
    speed_ms = speed,
    fcm_active = extra_utils.getPart("forward_collision_mitigation_angelo234") and fcm_system_on or false,
    rcm_active = extra_utils.getPart("reverse_collision_mitigation_angelo234") and rcm_system_on or false,
    acc_active = extra_utils.getPart("acc_angelo234") and acc_system_on or false,
    lane_centering_active = lane_centering_assist_on or false,
    lane_centering_ai = lane_centering_ai_active or false,
    autopilot_active = autopilot_system_on or false,
    autopilot_nav = autopilotHasNavigationTarget() or false,
    autopilot_weather = (M._autopilotAssist and M._autopilotAssist._state and M._autopilotAssist._state.weatherLabel) or nil,
    autopilot_route_done = (autopilot_state.decision and autopilot_state.decision.routeDone) or false,
    autopilot_signal = (autopilot_state.decision and autopilot_state.decision.signal and autopilot_state.decision.signal.kind) or nil,
    autopilot_turn_dir = (autopilot_state.decision and autopilot_state.decision.turnDir) or 0,
    autopilot_turn_dist = autopilot_state.decision and autopilot_state.decision.turnDist or nil,
    autopilot_remaining = autopilot_state.decision and autopilot_state.decision.remaining or nil,
    autopilot_dist_lastwp = autopilot_state.decision and autopilot_state.decision.distToLastWp or nil,
    steering_input = input_steering_angelo234 or 0,
    gear = (type(electrics_values_angelo234) == 'table' and electrics_values_angelo234.gear) or nil,
    gearIndex = (type(electrics_values_angelo234) == 'table' and electrics_values_angelo234.gearIndex) or nil,
    reverse_gear = sensor_state.isReverseGear and sensor_state.isReverseGear(electrics_values_angelo234) or false,
    rear_dist_m = (sensor_state.rear and sensor_state.rear[2] and sensor_state.rear[2] < 9000) and sensor_state.rear[2] or nil,
    rear_vehicle = (sensor_state.rear and sensor_state.rear[1] ~= nil) or false,
    rear_cam_seq = (sensor_state.rearCam and sensor_state.rearCam.seq) or 0,
    rear_cam_ok = (sensor_state.rearCam and sensor_state.rearCam.lastOk) or false,
    rear_cam_fail = (sensor_state.rearCam and sensor_state.rearCam.failCount) or 0,
    rear_cam_err = sensor_state.rearCam and sensor_state.rearCam.lastError or nil,
    autopilot_stuck = (autopilot_state.decision and autopilot_state.decision.stuck) or false,
    autopilot_stuck_phase = autopilot_state.decision and autopilot_state.decision.stuckPhase or nil,
    autopilot_lc_subsystem = (autopilot_system_on and autopilot_state.lcSubsystem) or false,
    vision_vehicle_layer_active = M._autopilotVisionVehicleLayer
      and M._autopilotVisionVehicleLayer.isActive() or false,
    vision_vehicle_layer_reason = M._autopilotVisionVehicleLayer
      and M._autopilotVisionVehicleLayer.getStatusReason
      and M._autopilotVisionVehicleLayer.getStatusReason() or nil,
    ego_color = M._vehicleColor and veh and M._vehicleColor(veh) or nil,
    ego_lights = ego_lights_state,
    ego_lights_on = ego_lights_on,
    ego_lowbeam = ego_lowbeam,
    ego_highbeam = ego_highbeam,
    ego_brake = electricsNumber(egoElectricsValue('brake')),
    ego_brakelights = electricsNumber(egoElectricsValue('brakelights')),
    ego_reverse = (type(electrics_values_angelo234) == 'table'
      and (electrics_values_angelo234.reverse == true
        or tonumber(electrics_values_angelo234.reverse) == 1)) or false,
    ego_len = veh_props and veh_props.half_y and veh_props.half_y * 2 or nil,
    ego_wid = veh_props and veh_props.half_x and veh_props.half_x * 2 or nil,
    ego_hei = veh_props and veh_props.half_z and veh_props.half_z * 2 or nil,
    lane_correction = (M._lcCorrState and M._lcCorrState.sent) or 0,
    obstacle_aeb_active = obstacle_aeb_system_on or false,
    tsr_active = extra_utils.getPart("traffic_sign_recognition_angelo234") and M._tsr_enabled or false,
    evasive_steering_active = extra_utils.getPart("evasive_steering_angelo234") and M._evasive_enabled or false,
    auto_park_active = M._park.isActive() or false,
    auto_park_state = M._park.getState() or "idle",
    auto_park_type = M._park.getParkType and M._park.getParkType() or nil,
    auto_park_entry_mode = M._park.getEntryMode and M._park.getEntryMode() or nil,
    auto_park_status = M._park.getStatusText() or "",
    driving_profile = M._dp.getProfileLabel(M._driving_profile),
    driving_profile_name = M._driving_profile,
    aeb_stage = fcm_system.getStage and fcm_system.getStage() or 'SAFE',
    blind_spot_left = M._blindSpot and M._blindSpot.getState and M._blindSpot.getState().left or false,
    blind_spot_right = M._blindSpot and M._blindSpot.getState and M._blindSpot.getState().right or false,
    acc_stop_go = acc_system.getStopGoPhase and acc_system.getStopGoPhase() or 'cruise',
    lane_color = M._laneColor or 'grey',
    hands_on = M._handsOn and M._handsOn.getState and M._handsOn.getState().phase or 'idle',
    adas_package = M._adasPackage or 'none',
    hill_descent_active = M._hillDescent and M._hillDescent.isActive and M._hillDescent.isActive() or false,
    auto_hold_active = M._autoHold and M._autoHold.isActive and M._autoHold.isActive() or false,
    cross_traffic_active = M._crossTraffic and M._crossTraffic.isActive and M._crossTraffic.isActive() or false,
    lane_departure = M._laneDeparture or 'none',
  }

  -- A single world pose anchors the map, Lane Centering, navigation, LiDAR
  -- and traffic layers. The UI interpolates this pose between status polls;
  -- static world-space roads must never be cached in ego-relative coordinates.
  if veh_props and veh_props.center_pos and veh_props.dir and veh_props.dir_right then
    local fx, fy = veh_props.dir.x, veh_props.dir.y
    local fl = math.sqrt(fx * fx + fy * fy)
    if fl > 1e-6 then fx, fy = fx / fl, fy / fl else fx, fy = 0, 1 end
    status.vision_pose = {
      x = veh_props.center_pos.x, y = veh_props.center_pos.y,
      z = veh_props.center_pos.z,
      gz = veh_props.center_pos.z - (veh_props.half_z or 0.8),
      fx = fx, fy = fy,
      rx = fy, ry = -fx,
    }
  end

  -- Selected Autopilot route ahead, in ego frame (x = right, y = forward),
  -- decimated to ~4 m spacing over the first 140 m. This is the actual
  -- navigation route the AI follows, so the vision app can bend the road
  -- along it (including the turn at an intersection).
  if autopilot_system_on and autopilot_state.decision and autopilot_state.decision.route
    and veh_props and veh_props.center_pos and veh_props.dir and veh_props.dir_right then
    local route = autopilot_state.decision.route
    local rpoints, worldPoints = {}, {}
    local lastDist = -10
    for i, p in ipairs(route.points or {}) do
      local cumD = route.cum and route.cum[i] or 0
      if cumD <= 140 and cumD - lastDist >= 4 then
        lastDist = cumD
        local dx, dy, dz = p.x - veh_props.center_pos.x, p.y - veh_props.center_pos.y, (p.z or 0) - (veh_props.center_pos.z or 0)
        local rx = dx * veh_props.dir_right.x + dy * veh_props.dir_right.y + dz * veh_props.dir_right.z
        local ry = dx * veh_props.dir.x + dy * veh_props.dir.y + dz * veh_props.dir.z
        rpoints[#rpoints + 1] = { x = rx, y = ry }
        worldPoints[#worldPoints + 1] = { x = p.x, y = p.y, z = p.z or 0 }
      end
    end
    if #rpoints >= 2 then
      status.autopilot_route = rpoints
      status.vision_route_world = worldPoints
    end
  end

  -- Autopilot supervision details for the vision app: the traffic signal
  -- currently seen (in ego frame), the planned lane change, and LiDAR
  -- vehicle-obstacle points (already built in ego frame).
  if autopilot_system_on and autopilot_state.decision then
    local dec = autopilot_state.decision
    if dec.laneChange then
      status.autopilot_lanechange_dir = dec.laneChange.dir
      status.autopilot_lanechange_dist = dec.laneChange.dist
      status.autopilot_lanechange_blocked = dec.laneChange.blocked or false
    end
    local sig = dec.signal
    if sig then
      status.autopilot_signal_state = sig.state
      status.autopilot_signal_kind = sig.kind
      status.autopilot_signal_stopdist = sig.stopDist
      if sig.pos and veh_props and veh_props.center_pos and veh_props.dir and veh_props.dir_right then
        local dx = sig.pos.x - veh_props.center_pos.x
        local dy = sig.pos.y - veh_props.center_pos.y
        local dz = (sig.pos.z or 0) - (veh_props.center_pos.z or 0)
        local groundZ = (veh_props.center_pos.z or 0) - (veh_props.half_z or 0.8)
        status.autopilot_signal_world = {
          x = sig.pos.x, y = sig.pos.y, z = sig.pos.z or 0,
        }
        status.autopilot_signal_rel = {
          x = dx * veh_props.dir_right.x + dy * veh_props.dir_right.y + dz * veh_props.dir_right.z,
          y = dx * veh_props.dir.x + dy * veh_props.dir.y + dz * veh_props.dir.z,
          z = (sig.pos.z or 0) - groundZ,
        }
      end
    end
  end
  if vehicle_lidar_point_cloud and #vehicle_lidar_point_cloud > 0 then
    local cloud = vehicle_lidar_point_cloud
    local stride = math.max(1, math.floor(#cloud / 140))
    local obstacles = {}
    for i = 1, #cloud, stride do
      local p = cloud[i]
      if p and p.y and p.y > -5 and p.y < 80 and math.abs(p.x or 99) < 30 then
        obstacles[#obstacles + 1] = { x = p.x, y = p.y, z = p.z or 0 }
        if #obstacles >= 140 then break end
      end
    end
    if #obstacles > 0 then status.autopilot_obstacles = obstacles end
  end

  -- The minimap graph is indexed once per level, then queried in WORLD space.
  -- Only the candidate set is cached; road coordinates never freeze relative
  -- to the ego vehicle for one second while live lane/route data keeps moving.
  if status.vision_pose and M._visionRoadNetwork then
    local now = os.clock()
    local graph = autopilot_state.visionRoadGraph
    if not graph or (#graph.segments == 0 and now - (autopilot_state.visionRoadBuiltAt or 0) > 2) then
      local okMap, nodes = pcall(function() return map.getMap().nodes end)
      if okMap and nodes then
        local roadRules = extra_utils.getRoadRules and extra_utils.getRoadRules() or nil
        local okGraph, built = pcall(M._visionRoadNetwork.build, nodes,
          roadRules and roadRules.rightHandDrive)
        if okGraph then
          autopilot_state.visionRoadGraph = built
          autopilot_state.visionRoadSelection = nil
          autopilot_state.visionRoadBuiltAt = now
          autopilot_state.visionRoadError = nil
          graph = built
          pcall(function() log('I', 'adasVision', 'road network indexed: ' .. tostring(#built.segments) .. ' unique links from map.getMap().nodes') end)
        else
          autopilot_state.visionRoadError = tostring(built)
        end
      else
        autopilot_state.visionRoadError = okMap and 'map.getMap().nodes unavailable' or tostring(nodes)
      end
    end
    if graph then
      local px, py = status.vision_pose.x, status.vision_pose.y
      local pz = status.vision_pose.gz or status.vision_pose.z or 0
      local anchor = autopilot_state.visionRoadAnchor
      if not autopilot_state.visionRoadSelection or not anchor
        or ((px - anchor.x) ^ 2 + (py - anchor.y) ^ 2) > 5 * 5
        or math.abs(pz - (anchor.z or pz)) > 1.5
        or now - (autopilot_state.visionRoadAt or 0) > 0.75 then
        autopilot_state.visionRoadSelection = M._visionRoadNetwork.query(
          graph, px, py, 150, pz, status.vision_route_world)
        autopilot_state.visionRoadAnchor = {x = px, y = py, z = pz}
        autopilot_state.visionRoadAt = now
      end
      status.autopilot_roads_total = #graph.segments
      status.autopilot_roads_count = #autopilot_state.visionRoadSelection
    end
    status.autopilot_roads_error = autopilot_state.visionRoadError
    if (autopilot_system_on or lane_centering_assist_on)
      and (not sensor_state.teslaCache or (now - sensor_state.teslaCache.at) > 0.3) then
      local pts = {}
      local okCloud, combined = pcall(function()
        return M.getVirtualLidarPointCloud and M.getVirtualLidarPointCloud(nil, veh) or nil
      end)
      local frame = M._visionLidarFrame and M._visionLidarFrame(veh)
      if okCloud and frame and type(combined) == 'table' and #combined > 0 then
        local stride = math.max(1, math.floor(#combined / 2200))
        local groundZ = veh_props.center_pos.z - (veh_props.half_z or 0.8)
        for i = 1, #combined, stride do
          local p = combined[i]
          if p and p.x and p.y and p.z then
            -- LiDAR p.z is relative to the SENSOR (+1.8 m), not the road.
            -- Convert to world before filtering raised kerbs/buildings and
            -- before caching, so points stay aligned between scans.
            local wx = frame.origin.x + frame.right.x * p.x + frame.dir.x * p.y + frame.up.x * p.z
            local wy = frame.origin.y + frame.right.y * p.x + frame.dir.y * p.y + frame.up.y * p.z
            local wz = frame.origin.z + frame.right.z * p.x + frame.dir.z * p.y + frame.up.z * p.z
            local dx, dy = wx - veh_props.center_pos.x, wy - veh_props.center_pos.y
            if dx * dx + dy * dy < 80 * 80 and wz - groundZ > 0.08 then
              pts[#pts + 1] = { x = wx, y = wy, z = math.min(4, wz - groundZ) }
              if #pts >= 300 then break end
            end
          end
        end
      end
      sensor_state.teslaCache = { at = now, pts = pts }
    end
    if sensor_state.teslaCache and sensor_state.teslaCache.pts and #sensor_state.teslaCache.pts > 0 then
      status.vision_lidar_world = sensor_state.teslaCache.pts
    end
    status.autopilot_lidar_count = (sensor_state.teslaCache and sensor_state.teslaCache.pts and #sensor_state.teslaCache.pts) or 0
  end

  -- TSR data
  if M._tsr_enabled then
    status.speed_limit = M._tsr.getDisplaySpeedLimit()
    status.speed_limit_ms = M._tsr.getSpeedLimit()
    status.speed_limit_active = M._tsr.isSpeedLimitActive()
    status.speed_limit_source = M._tsr.getSpeedLimitSource()
  end

  -- ACC data
  if acc_system_on and acc_system.getCurrentTargetSpeed then
    local set_speed, ramped_speed, curve_limit = acc_system.getCurrentTargetSpeed()
    status.acc_set_speed = set_speed and set_speed * 3.6 or nil
    status.acc_ramped_speed = ramped_speed and ramped_speed * 3.6 or nil
    status.acc_curve_limit = curve_limit and curve_limit * 3.6 or nil
    status.acc_curve_detected = acc_system.isCurveDetected and acc_system.isCurveDetected() or false
  end

  -- ACC following time (for UI display)
  if acc_system.getFollowingTime then
    status.following_time = acc_system.getFollowingTime()
  else
    status.following_time = 1.0
  end

  -- Lane centering data
  local lc_data = lane_centering_system.getLaneData and lane_centering_system.getLaneData()
  if lc_data then
    local lane = lc_data.lane
    status.lane_offset = lane and lane.offset or nil
    status.lane_heading = lane and lane.heading or nil
    status.lane_width = lane and lane.width or nil
    status.on_road = lc_data.status and not lc_data.status.offRoad or false
    status.vision_lane_base_offset = lane and lane.path and lane.path.offset or (lane and lane.lanes and lane.lanes.selectedOffset)
    status.vision_traffic_side = lane and lane.lanes and lane.lanes.trafficSide or nil
    if lane and lane.lanes then status.vision_lane_one_way = lane.lanes.oneWay end
    local lcWorld = lane and lane.path and lane.path.centerWorld
    if lcWorld and #lcWorld >= 2 then
      local worldPoints = {}
      for i = 1, math.min(#lcWorld, 140) do
        local p = lcWorld[i]
        if p then worldPoints[#worldPoints + 1] = {x = p.x, y = p.y, z = p.z or 0} end
      end
      if #worldPoints >= 2 then status.vision_lane_world = worldPoints end
    end
    -- Lane-model path (the same centreline the Lane Centering debug app
    -- draws), in ego frame, for the vision app's main road when no
    -- Autopilot route is active. Merged with the minimap road network.
    local lcPath = lc_data.lane and lc_data.lane.path and lc_data.lane.path.center
    if lcPath and #lcPath >= 2 then
      local pts = {}
      for i = 1, #lcPath do
        local p = lcPath[i]
        if p and type(p.x) == 'number' and type(p.y) == 'number' and p.y > -6 and p.y < 140 then
          pts[#pts + 1] = { x = p.x, y = p.y }
          if #pts >= 140 then break end
        end
      end
      if #pts >= 2 then status.lane_path = pts end
    end
  end

  -- Multi-lane and road edge data for UI visualization
  if lane_centering_system.getLaneOffsets then
    local offsets = lane_centering_system.getLaneOffsets()
    if offsets and #offsets > 0 then
      local offs = {}
      for _, v in ipairs(offsets) do table.insert(offs, v) end
      status.lane_offsets = offs
    end
  end
  if lane_centering_system.getRoadEdges then
    local edges = lane_centering_system.getRoadEdges()
    if edges then
      status.road_left_edge = edges.left
      status.road_right_edge = edges.right
    end
  end

  -- Overtake assist state
  status.overtake_state = M._overtakeAssist.getState()
  status.overtake_active = M._overtakeAssist.isActive()
  status.overtake_direction = M._overtakeAssist.getDirection()

  -- Traffic fixtures are polled separately from the road graph. Use
  -- BeamNG's traffic-signal manager: map signals are static GE instances,
  -- not necessarily vehicle objects, and their canonical state names are
  -- more reliable than guessing from an object's electrics fields.
  if veh_props and status.vision_pose then
    local now = os.clock()
    local heightReference = status.vision_route_world or status.vision_lane_world
    if not autopilot_state.visionTrafficCache
      or now - autopilot_state.visionTrafficCache.at > 0.5 then
      local lights = {}
      local my_pos = veh_props.center_pos
      local signal_api = rawget(_G, 'core_trafficSignals')
      local signal_list = nil
      if signal_api and type(signal_api.getSignals) == 'function' then
        local ok, result = pcall(signal_api.getSignals)
        if ok and type(result) == 'table' then signal_list = result end
      end
      for _, signal in ipairs(signal_list or {}) do
        local pos = signal and signal.pos
        if pos and type(pos.x) == 'number' and type(pos.y) == 'number' then
          local dx, dy = pos.x - my_pos.x, pos.y - my_pos.y
          local sameRoadLevel = not M._visionRoadNetwork
            or M._visionRoadNetwork.matchesPath(pos, signal.dir,
              heightReference, status.vision_pose)
          if dx * dx + dy * dy < 120 * 120 and sameRoadLevel
            and type(signal.getState) == 'function' then
            local ok, state_name = pcall(signal.getState, signal)
            if ok and type(state_name) == 'string'
              and state_name:lower():find('trafficlight', 1, true) then
              lights[#lights + 1] = {
                x = pos.x, y = pos.y, z = pos.z or 0,
                dirx = signal.dir and signal.dir.x or nil,
                diry = signal.dir and signal.dir.y or nil,
                state = state_name,
              }
            end
          end
        end
      end
      autopilot_state.visionTrafficCache = {at = now, lights = lights}
    end
    status.vision_traffic_lights_world = autopilot_state.visionTrafficCache.lights
  end
  -- LiDAR part detection
  status.has_lidar = extra_utils.getPart("lidar_angelo234") or extra_utils.getPart("lidar_aerial_angelo234") or false

  -- Nearby vehicles for UI visualization
  if veh_props then
    local my_pos = veh_props.center_pos
    local my_dir = veh_props.dir
    local my_right = veh_props.dir_right
    local nearby = {}
    local peds = {}
    local search_radius = 80
    for i = 0, be:getObjectCount() - 1 do
      local other = be:getObject(i)
      if other and other:getID() ~= veh:getID() and other:getJBeamFilename() ~= "unicycle" then
        local jbName = other:getJBeamFilename() or ''
        if jbName:find('pedestrian', 1, true) then
          local pp = extra_utils.getVehicleProperties(other)
          if pp and pp.center_pos then
            local rel = pp.center_pos - my_pos
            if rel:length() < 60 then
              peds[#peds + 1] = {
                x = rel:dot(my_right), y = rel:dot(my_dir),
                z = pp.center_pos.z - (pp.half_z or 0.9),
                hl = pp.dir and my_right:dot(pp.dir) or 0,
                heading = pp.dir and my_dir:dot(pp.dir) or 0,
              }
            end
          end
        end
        -- Pedestrians are represented as figures, not a duplicate car mesh.
        local other_props = not jbName:find('pedestrian', 1, true) and extra_utils.getVehicleProperties(other) or nil
        if other_props and not extra_utils.isVehicleGhost(other, other_props) then
          local rel = other_props.center_pos - my_pos
          local dist = rel:length()
          if dist < search_radius and (not M._visionRoadNetwork
            or type(M._visionRoadNetwork.matchesVehicleRoadLevel) ~= 'function'
            or M._visionRoadNetwork.matchesVehicleRoadLevel(other_props,
              status.vision_route_world or status.vision_lane_world, status.vision_pose)) then
            local local_x = rel:dot(my_right)
            local local_y = rel:dot(my_dir)
            local other_speed_kmh = other_props.speed * 3.6
            -- Heading: dot product of other's direction with forward (1=same, -1=opposite)
            local heading_dot = my_dir:dot(other_props.dir)
            local oLights, oBrake, oReverse = false, false, false
            pcall(function()
              local oe = other.getElectrics and other:getElectrics()
              if oe then
                oLights = (tonumber(oe.lights_state) or 0) > 0 or oe.lights == true or oe.lights == 1
                oBrake = (tonumber(oe.brakelights) or 0) > 0.05 or (tonumber(oe.brake) or 0) > 0.05
                oReverse = oe.reverse == true or tonumber(oe.reverse) == 1
              end
            end)
            table.insert(nearby, {
              x = local_x,
              y = local_y,
              speed = other_speed_kmh,
              heading = heading_dot,
              hl = my_right:dot(other_props.dir),
              z = other_props.center_pos.z,
               len = (other_props.half_y or 2.2) * 2,
               wid = (other_props.half_x or 0.9) * 2,
               hei = (other_props.half_z or 0.75) * 2,
               color = M._vehicleColor and M._vehicleColor(other) or nil,
               lights = oLights,
               brake = oBrake,
               reverse = oReverse,
               id = other_props.id,
               kind = M._visionVehicleClass and M._visionVehicleClass.forJBeam(jbName) or 'car'
            })
          end
        end
      end
    end
    status.nearby_vehicles = nearby
    if #peds > 0 then status.peds = peds end
  end

  return status
end

-- Sent on a slower, separate UI request than the 10 Hz driving status. The
-- nearby static map links are the largest payload and do not need to be
-- JSON-encoded for every speed/vehicle poll.
M.getADASVisionRoadData = function()
  local roads = autopilot_state.visionRoadSelection or {}
  local graph = autopilot_state.visionRoadGraph
  return {
    roads = roads,
    count = #roads,
    total = graph and #graph.segments or 0,
    error = autopilot_state.visionRoadError,
  }
end

-- Parallel parking debug data for the park debug UI app
M.getParkAssistData = function()
  if M._park and M._park.refreshDebug and be and be.getPlayerVehicle then
    local veh = be:getPlayerVehicle(0)
    local props = veh and extra_utils.getVehicleProperties(veh)
    if props then pcall(M._park.refreshDebug, props) end
  end
  if M._park and M._park.getDebugData then
    local ok, data = pcall(M._park.getDebugData)
    if ok and type(data) == 'table' then return data end
  end
  return {}
end

-- Send data to UI app
M.sendDataToUI = function()
  local status = M.getADASStatus()
  local json = jsonEncode(status)
  if gui and gui.sendSimpleMessage then
    gui.sendSimpleMessage("adas_config", json)
    gui.sendSimpleMessage("autopilot_vision", json)
  end
end

local function isPlayerVehicle(veh)
  local i = 0
  while true do
    local playerVeh = be:getPlayerVehicle(i)
    if playerVeh == nil then break end
    if playerVeh:getID() == veh:getID() then return true end
    i = i + 1
  end
  return false
end

--Used for what camera to switch the player to when the player gets out of reverse gear using reverse camera
local function onCameraModeChanged(new_camera_mode)
  if new_camera_mode ~= M.curr_camera_mode then
    M.prev_camera_mode = M.curr_camera_mode
    M.curr_camera_mode = new_camera_mode
  end
end

-- One combined Vehicle-Lua command (was eight queueLuaCommand calls, each
-- parsed separately in VLUA, every graphics frame). It builds a single
-- GameEngine-Lua chunk and ships it with one queueGameEngineLua call.
-- Only the electrics keys actually read in GELUA are sent (was the entire
-- electrics.values table, ~100 keys, JSON-encoded every frame), and of the
-- gearbox serialize table only previousGearboxBehavior, the sole field read.
-- (Stored on `timers`: this chunk is at LuaJIT's 200-local limit, so no new
-- local may be added here.)
timers.ve_fetch_command = [==[
  local _p = {}
  if input.throttle ~= nil then _p[#_p + 1] = 'input_throttle_angelo234 = ' .. input.throttle end
  if input.brake ~= nil then _p[#_p + 1] = 'input_brake_angelo234 = ' .. input.brake end
  if input.clutch ~= nil then _p[#_p + 1] = 'input_clutch_angelo234 = ' .. input.clutch end
  if input.parkingbrake ~= nil then _p[#_p + 1] = 'input_parkingbrake_angelo234 = ' .. input.parkingbrake end
  do
    local driver = input._lcRawLocalAngelo234
    if driver == nil and input.lastInputs and input.lastInputs["local"] and input.lastInputs["local"].steering ~= nil then
      driver = input.lastInputs["local"].steering
    end
    if type(driver) ~= 'number' then driver = tonumber(driver) or 0 end
    _p[#_p + 1] = string.format("input_steering_driver_angelo234 = %.6f", driver or 0)

    local assist = 0
    if input.lastInputs and input.lastInputs.lane_centering and input.lastInputs.lane_centering.steering ~= nil then
      assist = input.lastInputs.lane_centering.steering
    end
    if type(assist) ~= 'number' then assist = tonumber(assist) or 0 end
    _p[#_p + 1] = string.format("input_steering_assist_angelo234 = %.6f", assist or 0)

    local combined = 0
    if input.steering ~= nil then
      combined = input.steering
      if type(combined) ~= 'number' then combined = tonumber(combined) or 0 end
    end
    _p[#_p + 1] = string.format("input_steering_angelo234 = %.6f", combined)
  end
  local _ev = electrics.values
  _p[#_p + 1] = "electrics_values_angelo234 = ('" .. jsonEncode({
    gear = _ev.gear, gearIndex = _ev.gearIndex, reverse = _ev.reverse, dseColor = _ev.dseColor, brake = _ev.brake,
    ignitionLevel = _ev.ignitionLevel,
    brakelights = _ev.brakelights,
    steering_input = _ev.steering_input, lights_state = _ev.lights_state,
    lowbeam = _ev.lowbeam, highbeam = _ev.highbeam,
    lights = _ev.lights, turnsignal = _ev.turnsignal,
    signal_left_input = _ev.signal_left_input, signal_L = _ev.signal_L,
    signal_right_input = _ev.signal_right_input, signal_R = _ev.signal_R,
    hazard = _ev.hazard, signal_warn = _ev.signal_warn,
    -- Bell 407 stabilized gimbal world frame (407gimbal.lua; nil on other vehicles)
    b407_gimbal_origin_x = _ev.b407_gimbal_origin_x, b407_gimbal_origin_y = _ev.b407_gimbal_origin_y,
    b407_gimbal_origin_z = _ev.b407_gimbal_origin_z,
    b407_gimbal_fwd_x = _ev.b407_gimbal_fwd_x, b407_gimbal_fwd_y = _ev.b407_gimbal_fwd_y,
    b407_gimbal_fwd_z = _ev.b407_gimbal_fwd_z,
    b407_gimbal_right_x = _ev.b407_gimbal_right_x, b407_gimbal_right_y = _ev.b407_gimbal_right_y,
    b407_gimbal_right_z = _ev.b407_gimbal_right_z,
    b407_gimbal_up_x = _ev.b407_gimbal_up_x, b407_gimbal_up_y = _ev.b407_gimbal_up_y,
    b407_gimbal_up_z = _ev.b407_gimbal_up_z}) .. "')"
  _p[#_p + 1] = 'electrics_values_received_at_angelo234 = os.clock()'
  -- NOTE: values are computed HERE in vehicle Lua and sent as literals;
  -- sending the expression text would execute it in GE (no 'electrics').
  _p[#_p + 1] = 'reverse_angelo234 = ' .. (((_ev.gearIndex or 0) < 0) and 1 or 0)
  _p[#_p + 1] = 'gear_index_angelo234 = ' .. tostring(_ev.gearIndex or 0)
  _p[#_p + 1] = 'gear_name_angelo234 = ' .. string.format('%q', tostring(_ev.gear or ''))
  _p[#_p + 1] = 'angular_speed_angelo234 = ' .. obj:getYawAngularVelocity()
  _p[#_p + 1] = 'rotation_angelo234 = ' .. vec3(obj:getRollPitchYaw()):__tostring()
  if controller.mainController.onSerialize ~= nil then
    local _gb = controller.mainController.onSerialize()
    _p[#_p + 1] = "gearbox_mode_angelo234 = ('" .. jsonEncode({previousGearboxBehavior = _gb and _gb.previousGearboxBehavior}) .. "')"
  end
  obj:queueGameEngineLua(table.concat(_p, ';'))
]==]

local function getAllVehiclesPropertiesFromVELua(my_veh, dt)
  if not my_veh then return false end

  -- The consumers of this data run at 60 Hz (onUpdate's 120 Hz timer
  -- alternates poll/update phases), so fetching on every graphics frame
  -- only multiplied VM traffic at high FPS. Between fetches the previously
  -- decoded tables are reused as-is.
  local VE_FETCH_INTERVAL = 1.0 / 60.0
  timers.ve_fetch = timers.ve_fetch + (dt or 0)
  if type(electrics_values_angelo234) == "table" and timers.ve_fetch < VE_FETCH_INTERVAL then
    return true
  end
  timers.ve_fetch = 0

  my_veh:queueLuaCommand(timers.ve_fetch_command)

  -- A fresh reply is still in flight in Vehicle Lua: last decoded data wins.
  if type(electrics_values_angelo234) == "table" then
    return true
  end

  if electrics_values_angelo234 == nil then
    return false
  end

  return #electrics_values_angelo234 ~= 0
    and angular_speed_angelo234 ~= nil
    and input_throttle_angelo234 ~= nil
    and input_brake_angelo234 ~= nil
    and input_clutch_angelo234 ~= nil
    and input_parkingbrake_angelo234 ~= nil
    and gearbox_mode_angelo234 ~= nil
    and gearbox_mode_angelo234 ~= "null"
    and type(gearbox_mode_angelo234) ~= "table"
end

M._yawSmooth = newExponentialSmoothing(10) --exponential smoothing for yaw rate

local function processVELuaData()
  --Decode only freshly arrived JSON strings. Between fetches these globals
  --hold the decoded tables, and re-decoding them every frame was pure waste.
  if type(electrics_values_angelo234) == "string" then
    electrics_values_angelo234 = jsonDecode(electrics_values_angelo234)
  end
  if type(gearbox_mode_angelo234) == "string" then
    gearbox_mode_angelo234 = jsonDecode(gearbox_mode_angelo234)
  end

  --Smoothes angular velocity
  angular_speed_angelo234 = M._yawSmooth:get(angular_speed_angelo234)
end


-- Rear-camera frame capture for the Reverse Camera UI app: an offscreen
-- render view from the same pose/FOV as the reverse_cam camera mode
-- (120 deg, 35 deg down-tilt, above the rear bumper), saved to PNG at
-- ~2.5 fps while reverse gear is engaged. The CEF app displays the file
-- (local://settings/krtektm_lidar/rear_cam.png) under its overlay lines.
-- Stored on sensor_state to avoid new chunk locals (200-local limit).
sensor_state.rearCam = { timer = 0, view = nil, capturing = false, seq = 0, path = nil, dirReady = false, failCount = 0, lastOk = false, lastError = nil }

-- BeamNG electrics 'reverse' is a BOOLEAN ((gearIndex or 0) < 0), and after
-- the JSON round-trip gearIndex/gear may be number or string. The previous
-- `reverse == 1` check was therefore never true and no frame was captured.
sensor_state.isReverseGear = function(ev)
  -- Primary: plain numeric globals from the VE fetch (bypasses any JSON
  -- boolean encoding quirks of the electrics table round-trip).
  if rawget(_G, 'reverse_angelo234') == 1 then return true end
  local gi = tonumber(rawget(_G, 'gear_index_angelo234'))
  if gi ~= nil and gi < 0 then return true end
  if rawget(_G, 'gear_name_angelo234') == 'R' then return true end
  if type(ev) ~= 'table' then return false end
  if ev.reverse == true or ev.reverse == 1 or ev.reverse == 'true' or ev.reverse == '1' then return true end
  gi = tonumber(ev.gearIndex)
  if gi ~= nil and gi < 0 then return true end
  if ev.gear ~= nil and tostring(ev.gear):upper() == 'R' then return true end
  return false
end

function sensor_state.updateRearCamCapture(dt, veh, props)
  -- Superseded: the reverse camera now renders live via the integrated
  -- adasReverseCam extension (ImGui RenderView panel, adapted from
  -- kangkang's Backup Camera App). PNG saveToDisk capture is disabled.
  if true then return end
  local rc = sensor_state.rearCam
  if not rc then return end
  local ev = electrics_values_angelo234
  local inReverse = sensor_state.isReverseGear(ev)
  if not inReverse or not veh or not props or not props.center_pos then
    rc.timer = 0
    return
  end
  rc.timer = rc.timer + (dt or 0)
  -- Back off hard after repeated save failures instead of hammering the
  -- GPU readback path every 0.4 s.
  local captureInterval = (rc.failCount or 0) >= 3 and 2.0 or 0.6
  if rc.timer < captureInterval or rc.capturing then return end
  rc.timer = 0
  if not RenderViewManagerInstance or not FS then return end

  if not rc.path then
    local basePath = computeDefaultVirtualLidarPath()
    local dir = basePath:match('^(.*[/\\])latest%.pcd$')
    if not dir then return end
    if not rc.dirReady then
      rc.dirReady = true
      pcall(function()
        if FS.directoryCreate then FS:directoryCreate(dir, true) end
      end)
    end
    rc.path = dir .. 'rear_cam.png'
  end

  local okView, view = pcall(function()
    local v = rc.view
    if not v then
      v = RenderViewManagerInstance:getOrCreateView('adasReverseCam')
      v.luaOwned = true
      v.renderCubemap = false
      v.renderEditorIcons = false
      v.usePostEffects = false
      v.resolution = Point2I(480, 270)
      v.viewPort = RectI(0, 0, 480, 270)
      v.namedTexTargetColor = 'adasReverseCam'
      v.frustum = Frustum.construct(false, math.rad(120), 480 / 270, 0.1, 2000)
      v.fov = 120
      rc.view = v
    end
    -- Camera pose mirrors the reverse_cam mode: above the rear bumper,
    -- looking backwards, tilted down by cam_down_angle (35 deg).
    local backDir = props.dir * -1
    local downRad = math.rad(35)
    local lookDir = backDir * math.cos(downRad) - props.dir_up * math.sin(downRad)
    lookDir:normalize()
    local quat = quatFromDir(lookDir, props.dir_up)
    local mat = QuatF(quat.x, quat.y, quat.z, quat.w):getMatrix()
    local camPos = props.rear_pos + props.dir_up * 0.25
    mat:setPosition(camPos)
    v.cameraMatrix = mat
    return v
  end)
  if not okView or not view then
    rc.failCount = rc.failCount + 1
    rc.lastOk = false
    rc.lastError = 'render view failed'
    return
  end

  rc.capturing = true
  local capturedView, capturePath = rc.view, rc.path
  local tmpPath = capturePath .. '.tmp.png'
  local okJob = pcall(function()
    core_jobsystem.create(function(job)
      job.sleep(0.1)
      local saved = false
      local okTmp, tmpResult = pcall(function() return capturedView:saveToDisk(tmpPath) end)
      if okTmp and tmpResult then
        local okCopy, copyResult = pcall(function() return FS:copyFile(tmpPath, capturePath) end)
        saved = okCopy and (copyResult == true or copyResult == 0)
        if FS.removeFile then pcall(function() FS:removeFile(tmpPath) end) end
      end
      if not saved then
        -- Direct save retry (some builds only accept the final name rendered).
        local okDirect, directResult = pcall(function() return capturedView:saveToDisk(capturePath) end)
        saved = okDirect and directResult and true or false
      end
      if saved then
        rc.seq = rc.seq + 1 -- only now: the UI reloads the frame on seq change
        rc.lastOk = true
        rc.lastError = nil
      else
        rc.failCount = rc.failCount + 1
        rc.lastOk = false
        rc.lastError = 'saveToDisk failed'
      end
      rc.capturing = false
    end, 0.02)
  end)
  if not okJob then
    rc.capturing = false
    rc.failCount = rc.failCount + 1
    rc.lastOk = false
    rc.lastError = 'job create failed'
  end
end

-- Adaptive lidar rate: a scan's cost depends on the scene (on maps with dense static geometry, e.g. BeamNG.Earth, one
-- 120-ray scan took ~8 ms, and two 20 Hz lidars cost a third of the frame time). Each lidar keeps the average cost of
-- its scans and runs no more often than BUDGET of the time allows; never more often than 20 Hz as before. Hung off the
-- existing sensor_state table (no new main-chunk local: LuaJIT caps that at 200, and this module is already at it).
sensor_state.lidar = { BUDGET = 0.025, MAX_INTERVAL = 0.5, cost = {} }  -- BUDGET: share of real time a lidar may scan
function sensor_state.lidarInterval(name)
  local c = sensor_state.lidar.cost[name]
  if not c then return 1.0 / 20.0 end
  return math.min(sensor_state.lidar.MAX_INTERVAL, math.max(1.0 / 20.0, c / sensor_state.lidar.BUDGET))
end
function sensor_state.lidarScan(name, ...)
  local t0 = os.clock()
  local hits = virtual_lidar.scan(...)
  local dt = os.clock() - t0
  local c = sensor_state.lidar.cost[name]
  sensor_state.lidar.cost[name] = c and (c * 0.8 + dt * 0.2) or dt
  return hits
end

-- Bell 407 stabilized gimbal (407gimbal.lua in the Bell407 mod) publishes its
-- platform pose in world space via electrics. When present, the airborne scan
-- originates at the platform centre and points along the platform down axis,
-- so flight pitch/roll of the airframe no longer tilts the swath. Hung off
-- sensor_state (no new main-chunk local, see ve_fetch note above).
function sensor_state.gimbalFrame()
  local ev = electrics_values_angelo234
  if type(ev) ~= 'table' then return nil end
  local nums = {
    ev.b407_gimbal_origin_x, ev.b407_gimbal_origin_y, ev.b407_gimbal_origin_z,
    ev.b407_gimbal_fwd_x, ev.b407_gimbal_fwd_y, ev.b407_gimbal_fwd_z,
    ev.b407_gimbal_right_x, ev.b407_gimbal_right_y, ev.b407_gimbal_right_z,
    ev.b407_gimbal_up_x, ev.b407_gimbal_up_y, ev.b407_gimbal_up_z
  }
  for i = 1, #nums do
    if type(nums[i]) ~= 'number' or nums[i] ~= nums[i] then return nil end
  end
  local fwd = vec3(nums[4], nums[5], nums[6])
  local right = vec3(nums[7], nums[8], nums[9])
  local up = vec3(nums[10], nums[11], nums[12])
  if fwd:length() < 1e-6 or right:length() < 1e-6 or up:length() < 1e-6 then return nil end
  fwd = fwd:normalized()
  right = right:normalized()
  up = up:normalized()
  -- Sanity: published axes must be (roughly) orthonormal; guards stale/garbage data.
  if math.abs(fwd:dot(up)) > 0.35 or math.abs(right:dot(up)) > 0.35 or math.abs(fwd:dot(right)) > 0.35 then
    return nil
  end
  return {
    origin = vec3(nums[1], nums[2], nums[3]),
    fwd = fwd,
    right = right,
    up = up
  }
end

local function frontLidarLoop()
  while true do
    local dt, veh = coroutine.yield()
    if extra_utils.getPart("lidar_angelo234") and aeb_params and veh and veh.getPosition and veh.getDirectionVector and veh.getDirectionVectorUp then
      front_lidar_update_timer = front_lidar_update_timer + dt
      if front_lidar_update_timer >= sensor_state.lidarInterval('front') then
        local pos = veh:getPosition()
        local forward = veh:getDirectionVector()
        local upVec = veh:getDirectionVectorUp()
        local dir, right, up = buildVirtualLidarFrame(forward, upVec)
        if dir and right and up then
          local origin = vec3(pos.x, pos.y, pos.z + 1.8)
          front_lidar_frames_wip[front_lidar_phase + 1] = {
            origin = origin,
            dir = dir,
            right = right,
            up = up
          }
          local base_dist = aeb_params.sensor_max_distance
          local front_dist = base_dist + C.VIRTUAL_LIDAR_FRONT_EXTENSION
          local hits = sensor_state.lidarScan('front',
            origin,
            dir,
            up,
            front_dist,
            math.rad(170),
            math.rad(30),
            60,
            15,
            0,
            veh:getID(),
            {
              hStart = front_lidar_phase,
              hStep = FRONT_LIDAR_PHASES,
              maxRays = C.FRONT_LIDAR_MAX_RAYS
            }
          )
          local groundThreshold = C.LIDAR_GROUND_THRESHOLD
          local lowObjectMin = groundThreshold - C.LIDAR_LOW_OBJECT_BAND
          local current_cloud = {}
          local low_cloud = {}
          for _, p in ipairs(hits) do
            local rel = p - origin
            local z = rel:dot(up)
            if rel:length() <= front_dist then
              local point = {
                x = rel:dot(right),
                y = rel:dot(dir),
                z = z
              }
              if z >= groundThreshold then
                current_cloud[#current_cloud + 1] = point
              elseif z >= lowObjectMin then
                low_cloud[#low_cloud + 1] = point
              end
            end
          end
          front_lidar_point_cloud_wip[front_lidar_phase + 1] = current_cloud
          front_lidar_ground_point_cloud_wip[front_lidar_phase + 1] = low_cloud
          front_lidar_phase = (front_lidar_phase + 1) % FRONT_LIDAR_PHASES
          if front_lidar_phase == 0 then
            front_lidar_point_cloud, front_lidar_point_cloud_wip = front_lidar_point_cloud_wip, front_lidar_point_cloud
            front_lidar_ground_point_cloud, front_lidar_ground_point_cloud_wip = front_lidar_ground_point_cloud_wip, front_lidar_ground_point_cloud
            front_lidar_frames, front_lidar_frames_wip = front_lidar_frames_wip, front_lidar_frames
          end
        end
        front_lidar_update_timer = 0
      end
    end
  end
end

front_lidar_thread = coroutine.create(frontLidarLoop)

--local p = LuaProfiler("my profiler")

local function updateAirborneVirtualLidar(dt, veh)
  aerial_lidar_clock = aerial_lidar_clock + dt
  local interval = C.AERIAL_LIDAR_UPDATE_INTERVAL or (1.0 / 20.0)
  local function clearAerialFrame(index)
    if not index then return end
    virtual_lidar_frames[index] = nil
    virtual_lidar_point_cloud[index] = {}
    virtual_lidar_ground_point_cloud[index] = {}
    virtual_lidar_overhead_point_cloud[index] = {}
    aerial_lidar_frame_times[index] = nil
    vehicle_lidar_point_cloud = {}
    vehicle_lidar_frame = nil
    computeAerialReferenceFrame()
  end
  if timers.virtual_lidar >= interval then
    local pos = veh and veh.getPosition and veh:getPosition()
    local forward = veh and veh.getDirectionVector and veh:getDirectionVector()
    local upVec = veh and veh.getDirectionVectorUp and veh:getDirectionVectorUp()
    if pos and forward and upVec then
      local dir, right, up = buildVirtualLidarFrame(forward, upVec)
      local frameIndex = virtual_lidar_phase + 1
      if dir and right and up then
        local upLen = upVec:length()
        if upLen >= 1e-6 then
          local upNorm = upVec * (1 / upLen)
          -- Stabilized gimbal (Bell 407, see sensor_state.gimbalFrame): when
          -- present, originate the scan at the platform centre and point it
          -- along the platform down axis instead of the airframe down axis.
          -- Points are still stored/classified in the level (dir/right/up)
          -- frame below, so deskew and PCD publishing are unaffected.
          local gim = sensor_state.gimbalFrame()
          local origin = gim and gim.origin or (vec3(pos.x, pos.y, pos.z) - upNorm * C.AERIAL_LIDAR_MOUNT_OFFSET)
          local scanDir = gim and (-gim.up) or (-upNorm)
          local scanUp = gim and gim.fwd or dir
          virtual_lidar_frames[frameIndex] = {
            origin = origin,
            dir = dir,
            right = right,
            up = up
          }
          aerial_lidar_frame_times[frameIndex] = aerial_lidar_clock
          local hits = virtual_lidar.scan(
            origin,
            scanDir,
            scanUp,
            C.AERIAL_LIDAR_SCAN_RANGE,
            C.AERIAL_LIDAR_H_FOV,
            C.AERIAL_LIDAR_V_FOV,
            C.AERIAL_LIDAR_H_RES,
            C.AERIAL_LIDAR_V_RES,
            C.AERIAL_LIDAR_MIN_RANGE,
            veh:getID(),
            {
              hStart = virtual_lidar_phase,
              hStep = VIRTUAL_LIDAR_PHASES,
              maxRays = C.AERIAL_LIDAR_MAX_RAYS,
              includeDynamic = false
            }
          ) or {}

          local veh_props = extra_utils.getVehicleProperties(veh)
          local self_bb = veh_props and veh_props.bb or nil
          local self_center = self_bb and self_bb:getCenter() or nil
          local self_half = self_bb and self_bb:getHalfExtents() or nil
          local self_axes
          if self_bb then
            self_axes = {
              vec3(self_bb:getAxis(0)),
              vec3(self_bb:getAxis(1)),
              vec3(self_bb:getAxis(2))
            }
          end

          local function insideSelf(pt)
            if not self_bb or not self_axes then return false end
            local rel = pt - self_center
            return math.abs(rel:dot(self_axes[1])) <= self_half.x + C.AERIAL_LIDAR_SELF_MARGIN
              and math.abs(rel:dot(self_axes[2])) <= self_half.y + C.AERIAL_LIDAR_SELF_MARGIN
              and math.abs(rel:dot(self_axes[3])) <= self_half.z + C.AERIAL_LIDAR_SELF_MARGIN
          end

          local main_cloud = {}
          local ground_cloud = {}
          local overhead_cloud = {}

          for i = 1, #hits do
            local worldPoint = hits[i]
            if worldPoint then
              local rel = worldPoint - origin
              local point = {
                x = rel:dot(right),
                y = rel:dot(dir),
                z = rel:dot(up)
              }
              if insideSelf(worldPoint) then
                overhead_cloud[#overhead_cloud + 1] = point
              else
                local relLen = rel:length()
                if relLen > 1e-6 then
                  local relNorm = rel * (1 / relLen)
                  local downAlignment = -(relNorm:dot(up))
                  local aboveSensor = point.z > C.AERIAL_LIDAR_ABOVE_SENSOR_LIMIT
                  local upward = downAlignment <= C.AERIAL_LIDAR_MIN_DOWN_ALIGNMENT
                  local tooClose = relLen <= (C.AERIAL_LIDAR_MIN_RANGE + 1e-3)
                  if not (aboveSensor or upward or tooClose) then
                    if downAlignment >= C.AERIAL_LIDAR_GROUND_ALIGNMENT and point.z <= -C.AERIAL_LIDAR_GROUND_MIN_DEPTH then
                      ground_cloud[#ground_cloud + 1] = point
                    elseif downAlignment >= C.AERIAL_LIDAR_MAIN_ALIGNMENT or point.z <= -C.AERIAL_LIDAR_GROUND_MIN_DEPTH * 0.5 then
                      main_cloud[#main_cloud + 1] = point
                    end
                  end
                elseif point.z <= -C.AERIAL_LIDAR_GROUND_MIN_DEPTH * 0.5 then
                  main_cloud[#main_cloud + 1] = point
                end
              end
            end
          end

          virtual_lidar_point_cloud[frameIndex] = main_cloud
          virtual_lidar_ground_point_cloud[frameIndex] = ground_cloud
          virtual_lidar_overhead_point_cloud[frameIndex] = overhead_cloud

          computeAerialReferenceFrame()
          virtual_lidar_phase = (virtual_lidar_phase + 1) % VIRTUAL_LIDAR_PHASES
          if virtual_lidar_phase == 0 then
            computeAerialReferenceFrame()
            maybePublishVirtualLidarPcd(veh)
          end
        else
          clearAerialFrame(frameIndex)
        end
      else
        clearAerialFrame(frameIndex)
      end
    else
      clearAerialFrame(virtual_lidar_phase + 1)
    end
    timers.virtual_lidar = 0
  else
    timers.virtual_lidar = timers.virtual_lidar + dt
  end
end

local function updateVirtualLidar(dt, veh)
  local groundPart = extra_utils.getPart("lidar_angelo234")
  local aerialPart = extra_utils.getPart(C.AERIAL_LIDAR_PART_NAME)

  if aerialPart and not groundPart then
    if last_virtual_lidar_variant ~= 'aerial' then
      resetVirtualLidarPointCloud()
      vehicle_lidar_point_cloud = {}
      vehicle_lidar_frame = nil
      virtual_lidar_phase = 0
      timers.virtual_lidar = 0
    end
    last_virtual_lidar_variant = 'aerial'
    updateAirborneVirtualLidar(dt, veh)
    return
  end

  if not groundPart then
    if last_virtual_lidar_variant ~= nil then
      resetVirtualLidarPointCloud()
      vehicle_lidar_point_cloud = {}
      vehicle_lidar_frame = nil
      virtual_lidar_phase = 0
      timers.virtual_lidar = 0
      last_virtual_lidar_variant = nil
    end
    return
  end

  if last_virtual_lidar_variant ~= 'ground' then
    resetVirtualLidarPointCloud()
    vehicle_lidar_point_cloud = {}
    vehicle_lidar_frame = nil
    virtual_lidar_phase = 0
    timers.virtual_lidar = 0
    last_virtual_lidar_variant = 'ground'
  end

  if not aeb_params then return end
  if not veh or not veh.getPosition or not veh.getDirectionVector or not veh.getDirectionVectorUp then return end
  if timers.virtual_lidar >= sensor_state.lidarInterval('ground') then
    local pos = veh:getPosition()
    local forward = veh:getDirectionVector()
    local upVec = veh:getDirectionVectorUp()
    local dir, right, up = buildVirtualLidarFrame(forward, upVec)
    if dir and right and up then
      local origin = vec3(pos.x, pos.y, pos.z + 1.8)
      -- In BeamNG's left-handed system, forward × up yields the vehicle's right
      virtual_lidar_frames[virtual_lidar_phase + 1] = {
        origin = origin,
        dir = dir,
        right = right,
        up = up
      }
      local base_dist = aeb_params.sensor_max_distance
      -- extend coverage beyond the base sensor range to match LiDAR reach
      local front_dist = base_dist + C.VIRTUAL_LIDAR_FRONT_EXTENSION
      local rear_dist = base_dist + C.VIRTUAL_LIDAR_REAR_EXTENSION
      local side_dist = base_dist + C.VIRTUAL_LIDAR_SIDE_EXTENSION
      local scan_range = math.max(front_dist, rear_dist, side_dist)
      local ANG_FRONT = 95
      local ANG_REAR = 120
      local scan_hits = sensor_state.lidarScan('ground',
        origin,
        dir,
        up,
        scan_range,
        C.VIRTUAL_LIDAR_H_FOV,
        C.VIRTUAL_LIDAR_V_FOV,
        C.VIRTUAL_LIDAR_H_RES,
        C.VIRTUAL_LIDAR_V_RES,
        0,
        veh:getID(),
        {
          hStart = virtual_lidar_phase,
          hStep = VIRTUAL_LIDAR_PHASES,
          maxRays = C.VIRTUAL_LIDAR_MAX_RAYS,
          includeDynamic = false
        }
      )

      -- cache properties of the player's vehicle for later filtering
      local veh_props = extra_utils.getVehicleProperties(veh)
      local self_bb = veh_props.bb
      local self_center = self_bb:getCenter()
      local self_axes = {
        vec3(self_bb:getAxis(0)),
        vec3(self_bb:getAxis(1)),
        vec3(self_bb:getAxis(2))
      }
      local self_half = self_bb:getHalfExtents()
      local self_margin = 0.25

      -- return true if the world-space point lies within our own vehicle's bounds
      local function insideSelf(pt)
        local rel = pt - self_center
        return math.abs(rel:dot(self_axes[1])) <= self_half.x + self_margin
          and math.abs(rel:dot(self_axes[2])) <= self_half.y + self_margin
          and math.abs(rel:dot(self_axes[3])) <= self_half.z + self_margin
      end

      local detections = {}
      local processed = {[veh:getID()] = true}
      local vehicle_hits = {}

      local function allowedDistance(rel)
        local ang = math.deg(math.atan2(rel:dot(right), rel:dot(dir)))
        local absAng = math.abs(ang)
        if absAng <= ANG_FRONT then
          return front_dist
        elseif absAng >= ANG_REAR then
          return rear_dist
        else
          return side_dist
        end
      end

      local function addVehicle(vehObj, props)
        if not vehObj then return end
        local freshProps = extra_utils.getVehicleProperties(vehObj)
        if freshProps then
          props = freshProps
        end
        if not props then return end
        local id = props.id or vehObj:getID()
        if id == veh:getID() or processed[id] then return end
        processed[id] = true
        if extra_utils.isVehicleGhost(vehObj, props) then return end
        local bb = props.bb
        if not bb then return end
        local center = props.center_pos or bb:getCenter()
        local half_extents = bb:getHalfExtents()
        local axis_x = vec3(bb:getAxis(0))
        local axis_y = vec3(bb:getAxis(1))
        local axis_z = vec3(bb:getAxis(2))
        local top = center + axis_z * half_extents.z
        local relCenter = center - origin
        local relTop = top - origin
        local forwardDist = relCenter:dot(dir)
        local sideDist = relCenter:dot(right)
        local planarDist = math.max(0.5, math.sqrt(forwardDist * forwardDist + sideDist * sideDist))
        local heightOffset = math.abs(relCenter:dot(up))
        local function clampSpacing(value)
          if value < C.VEHICLE_POINT_MIN_SPACING then return C.VEHICLE_POINT_MIN_SPACING end
          if value > C.VEHICLE_POINT_MAX_SPACING then return C.VEHICLE_POINT_MAX_SPACING end
          return value
        end
        local spacing_x = clampSpacing(planarDist * math.tan(C.VIRTUAL_LIDAR_H_STEP))
        local spacing_y = clampSpacing(planarDist * math.tan(C.VIRTUAL_LIDAR_V_STEP) + heightOffset * math.tan(C.VIRTUAL_LIDAR_V_STEP))
        local function stepsForHalfSpan(halfSpan, spacing)
          local steps = math.floor(halfSpan / math.max(spacing, C.VEHICLE_POINT_MIN_SPACING) + 0.5)
          if steps < 1 then steps = 1 end
          if steps > C.VEHICLE_POINT_MAX_STEPS then steps = C.VEHICLE_POINT_MAX_STEPS end
          return steps
        end
        local steps_x = stepsForHalfSpan(half_extents.x, spacing_x)
        local steps_y = stepsForHalfSpan(half_extents.y, spacing_y)
        for xi = -steps_x, steps_x do
          local offset_x = axis_x * (half_extents.x * xi / steps_x)
          for yi = -steps_y, steps_y do
            local offset_y = axis_y * (half_extents.y * yi / steps_y)
            local p = top + offset_x + offset_y
            local rel = p - origin
            if rel:length() < allowedDistance(rel) then
              vehicle_hits[#vehicle_hits + 1] = p
            end
          end
        end
        if relTop:length() <= allowedDistance(relTop) then
          local id = vehObj.getJBeamFilename and vehObj:getJBeamFilename() or tostring(vehObj:getID())
          local veh_type = isPlayerVehicle(vehObj) and 'player vehicle' or 'traffic vehicle'
          detections[#detections + 1] = {pos = top, desc = string.format('%s %s', veh_type, id)}
        end
      end

      if sensor_state.front and sensor_state.front[2] then
        for _, data in ipairs(sensor_state.front[2]) do
          if data.other_veh and data.other_veh_props and not extra_utils.isVehicleGhost(data.other_veh, data.other_veh_props) then
            addVehicle(data.other_veh, data.other_veh_props)
          end
        end
      end

      if sensor_state.rear and sensor_state.rear[1] then
        local vehRear = sensor_state.rear[1]
        if vehRear then
          local propsRear = extra_utils.getVehicleProperties(vehRear)
          if not extra_utils.isVehicleGhost(vehRear, propsRear) then
            addVehicle(vehRear, propsRear)
          end
        end
      end

      for i = 0, be:getObjectCount() - 1 do
        local other = be:getObject(i)
        if other:getID() ~= veh:getID() and other:getJBeamFilename() ~= "unicycle" then
          local otherProps = extra_utils.getVehicleProperties(other)
          if not extra_utils.isVehicleGhost(other, otherProps) then
            addVehicle(other, otherProps)
          end
        end
      end

      local groundThreshold = C.LIDAR_GROUND_THRESHOLD
      local lowObjectMin = groundThreshold - C.LIDAR_LOW_OBJECT_BAND
      local current_cloud = {}
      local ground_cloud = {}
      local overhead_cloud = {}
      for _, p in ipairs(scan_hits) do
        local rel = p - origin
        local withinRange = rel:length() <= allowedDistance(rel)
        local z = rel:dot(up)
        local point = {
          x = rel:dot(right),
          y = rel:dot(dir),
          z = z
        }
        if insideSelf(p) then
          if withinRange and z >= groundThreshold then
            overhead_cloud[#overhead_cloud + 1] = point
          end
        elseif withinRange then
          if z >= groundThreshold then
            current_cloud[#current_cloud + 1] = point
          elseif z >= lowObjectMin then
            ground_cloud[#ground_cloud + 1] = point
          end
        end
      end
      virtual_lidar_point_cloud[virtual_lidar_phase + 1] = current_cloud
      virtual_lidar_ground_point_cloud[virtual_lidar_phase + 1] = ground_cloud
      virtual_lidar_overhead_point_cloud[virtual_lidar_phase + 1] = overhead_cloud

      local veh_cloud = {}
      for _, p in ipairs(vehicle_hits) do
        local rel = p - origin
        if rel:dot(up) >= groundThreshold and rel:length() <= allowedDistance(rel) then
          veh_cloud[#veh_cloud + 1] = {
            x = rel:dot(right),
            y = rel:dot(dir),
            z = rel:dot(up)
          }
        end
      end
      vehicle_lidar_point_cloud = veh_cloud
      vehicle_lidar_frame = {origin = origin, dir = dir, right = right, up = up}

      for _, d in ipairs(detections) do
        local rel = d.pos - origin
        local x = rel:dot(right)
        local y = rel:dot(dir)
        local z = rel:dot(up)
        local dist = rel:length()
        local ang = math.deg(math.atan2(x, y))
        logger.log('I', 'lidar', string.format('Detected %s at %.1f m %.1f° (%.1f, %.1f, %.1f)', d.desc, dist, ang, x, y, z))
      end
      virtual_lidar_phase = (virtual_lidar_phase + 1) % VIRTUAL_LIDAR_PHASES
      if virtual_lidar_phase == 0 then
        maybePublishVirtualLidarPcd(veh)
      end
    end
    timers.virtual_lidar = 0
  else
    timers.virtual_lidar = timers.virtual_lidar + dt
  end
end

local phase = 0

local function onUpdate(dt)
  --p:start()

  lidarPcdStream.update(dt)
  if extra_utils.beginFrame then
    extra_utils.beginFrame(dt)
  end

  if first_update then
    if sensor_system.init then sensor_system.init() end
    if fcm_system.init then fcm_system.init() end
    if rcm_system.init then rcm_system.init() end
    if acc_system.init then acc_system.init() end
    if hsa_system.init then hsa_system.init() end
    first_update = false
  end

  local my_veh = be:getPlayerVehicle(0)
  if my_veh == nil then
    if M._autopilotVisionVehicleLayer then M._autopilotVisionVehicleLayer.update(dt, nil, nil) end
    return
  end

  -- The native vehicle-only RenderView needs only GE vehicle pose data. Keep
  -- it alive independently of the unrelated Vehicle-Lua electrics handshake,
  -- otherwise the Canvas falls back to its synthetic polygon car while that
  -- handshake is pending.
  local veh_props = extra_utils.getVehicleProperties(my_veh)
  if M._autopilotVisionVehicleLayer then
    M._autopilotVisionVehicleLayer.update(dt, my_veh, veh_props)
  end

  local ready = getAllVehiclesPropertiesFromVELua(my_veh, dt)
  --If Vehicle Lua data is nil then return
  if not ready then
    return
  end

  --Process data gathered from Vehicle Lua to be usable in our context
  processVELuaData()

  if front_lidar_thread and coroutine.status(front_lidar_thread) ~= "dead" then
    coroutine.resume(front_lidar_thread, dt, my_veh)
  end

  if not be:getEnabled() or not system_params then return end
  -- Default-on must not depend on init() timing (extension load can run
  -- before the player vehicle and its parts exist): enable lazily until
  -- the user explicitly toggles the system off.
  if not M._auto_headlight_user_set and not auto_headlight_system_on
    and extra_utils.getPart("auto_headlight_angelo234") then
    auto_headlight_system_on = true
  end
  local need_front_sensors = extra_utils.getPart("acc_angelo234")
    or extra_utils.getPart("forward_collision_mitigation_angelo234")
    or extra_utils.getPart("obstacle_collision_mitigation_angelo234")
    or (extra_utils.getPart("auto_headlight_angelo234") and auto_headlight_system_on)
  local need_rear_sensors = extra_utils.getPart("reverse_collision_mitigation_angelo234")
    or extra_utils.getPart("obstacle_collision_mitigation_angelo234")

  if need_front_sensors or need_rear_sensors then
    --Update at 120 Hz
    if timers.other_systems >= 1.0 / 120.0 then
      if phase == 0 then
        --Get sensor data
        if need_front_sensors then
          sensor_state.front = sensor_system.pollFrontSensors(timers.other_systems * 2, veh_props, system_params, aeb_params)
        end
        if need_rear_sensors then
          sensor_state.rear = sensor_system.pollRearSensors(timers.other_systems * 2, veh_props, system_params, rev_aeb_params)
        end

        phase = 1

      elseif phase == 1 then
        --Update Adaptive Cruise Control
        if extra_utils.getPart("acc_angelo234") and acc_system_on then
          if M._laneLook and acc_system.setLookaheadPath then
            acc_system.setLookaheadPath(M._laneLook.samples, M._laneLook.curvature)
          end
          acc_system.update(timers.other_systems * 2, my_veh, system_params, aeb_params, sensor_state.front)
        end

          --Update Forward Collision Mitigation System
          if extra_utils.getPart("forward_collision_mitigation_angelo234") and fcm_system_on then
            fcm_system.update(
              timers.other_systems * 2,
              my_veh,
              system_params,
              aeb_params,
              beeper_params,
              sensor_state.front
            )
          end

          if (extra_utils.getPart("forward_collision_mitigation_angelo234")
              or extra_utils.getPart("cross_traffic_alert_angelo234"))
            and M._crossTraffic then
            if M._adasBehavior and M._adasBehavior.ignitionOn(electrics_values_angelo234) then
              M._crossTraffic.update(timers.other_systems * 2, my_veh, veh_props)
            elseif M._crossTraffic.reset then
              M._crossTraffic.reset()
            end
          end

          --Update Self-driving Assist
          if extra_utils.getPart("obstacle_collision_mitigation_angelo234")
            and extra_utils.getPart("obstacle_aeb_angelo234")
            and obstacle_aeb_system_on then
            obstacle_aeb_system.update(
              timers.other_systems * 2,
              my_veh,
              system_params,
              aeb_params,
              beeper_params,
              sensor_state.front,
              sensor_state.rear
            )
          end

          --Update Reverse Collision Mitigation System
          if extra_utils.getPart("reverse_collision_mitigation_angelo234") and rcm_system_on then
            rcm_system.update(
              timers.other_systems * 2,
              my_veh,
              system_params,
              parking_lines_params,
              rev_aeb_params,
              beeper_params,
              sensor_state.rear
            )
          end

          --Update Lane Centering Assist System (standalone, or as the
          --Autopilot subsystem keeping the AI centred in its lane).
          local lcSubsystemActive = autopilot_system_on and autopilot_state.lcSubsystem
            and not lane_centering_assist_on
          local lcDriveEnabled = lane_centering_assist_on or lcSubsystemActive
          lane_centering_system.update(
            timers.other_systems * 2,
            my_veh,
            system_params,
            lcDriveEnabled,
            { subsystem = lcSubsystemActive, driverSteering = input_steering_angelo234 }
          )

          local lane_centering_state = lane_centering_system.getLaneData()
          local lane_centering_status = lane_centering_state and lane_centering_state.status or nil
          local assist_active = lane_centering_status and lane_centering_status.active
          M._lcAssistActive = assist_active and true or false
          if lane_centering_state and lane_centering_state.lane then
            local lane = lane_centering_state.lane
            M._laneLook = {
              samples = lane.path and lane.path.center or nil,
              curvature = lane.curvature,
            }
            M._laneModel = lane
          end

          -- Apply the LC PID delta as a bounded correction on the AI
          -- steering (previously computed but never applied to the car).
          if assist_active and lcDriveEnabled and not autopilot_state.reverseManeuver
            and M.queueLaneCenteringCorrection then
            local appliedDelta = lane_centering_state.assist
              and lane_centering_state.assist.steering
              and lane_centering_state.assist.steering.applied or 0
            local correction = appliedDelta
            if lcSubsystemActive and M._autopilotAssist and M._autopilotAssist._lcCorrectionFor then
              correction = M._autopilotAssist._lcCorrectionFor(autopilot_state.decision, appliedDelta)
            end
            -- The beep comes with lane centering. The steering nudge is the
            -- optional part, so an older config does not start pushing the wheel.
            if M._blindSpot and extra_utils.getPart("blind_spot_monitor_angelo234") then
              correction = correction + M._blindSpot.countersteer(input_steering_angelo234)
            end
            M.queueLaneCenteringCorrection(my_veh, correction)
          elseif M._lcCorrState and M._lcCorrState.sent ~= 0 and M.queueLaneCenteringCorrection then
            M.queueLaneCenteringCorrection(my_veh, 0)
          end

          if lane_centering_assist_on and assist_active and not autopilot_system_on then
            if not lane_centering_ai_active then
              applyLaneCenteringAiState(true, 'refresh')
            end
            refreshLaneCenteringAiState(timers.other_systems * 2, my_veh)
          elseif lane_centering_ai_active and not autopilot_system_on then
            applyLaneCenteringAiState(false, 'sync')
          end

          -- Update Overtake Assist (uses LCAS + ACC data)
          if lane_centering_assist_on and assist_active and M._overtake_enabled then
            M._overtakeAssist.update(
              timers.other_systems * 2,
              my_veh,
              veh_props,
              lane_centering_system,
              system_params and system_params.overtake_params,
              autopilot_state.decision and autopilot_state.decision.signalStopActive or false
            )
          elseif M._overtakeAssist.isActive() then
            M._overtakeAssist.reset()
          end

        if M._brakeAuthority then M._brakeAuthority.apply(my_veh) end

        phase = 0
      end

      timers.other_systems = 0
    end
  end

  --Update at 10 Hz
  if timers.hsa_system >= 0.1 then
    --Update Hill Start Assist System
    local parkBusy = M._park and M._park.isActive and M._park.isActive()
    if extra_utils.getPart("hill_start_assist_angelo234") and not parkBusy then
      hsa_system.update(timers.hsa_system, my_veh)
    elseif hsa_system.reset and hsa_system.isActive and hsa_system.isActive() then
      hsa_system.reset()
    end
    if (extra_utils.getPart("hill_descent_assist_angelo234")
        or extra_utils.getPart("hill_start_assist_angelo234"))
      and M._hillDescent and not parkBusy then
      M._hillDescent.update(timers.hsa_system, my_veh)
    elseif M._hillDescent and M._hillDescent.isActive and M._hillDescent.isActive() then
      M._hillDescent.reset()
    end
    if (extra_utils.getPart("auto_hold_angelo234")
        or extra_utils.getPart("hill_start_assist_angelo234"))
      and M._autoHold and not parkBusy then
      M._autoHold.update(timers.hsa_system, my_veh)
    elseif M._autoHold and M._autoHold.isActive and M._autoHold.isActive() then
      M._autoHold.reset()
    end
    local slow = veh_props and (veh_props.speed or 0) < 4.5
    if slow and not parkBusy and M._parkingProximity
      and M._adasBehavior and M._adasBehavior.ignitionOn(electrics_values_angelo234)
      and (extra_utils.getPart("parking_sensors_angelo234")
        or extra_utils.getPart("reverse_collision_mitigation_angelo234")) then
      local frontDist = sensor_state.front and sensor_state.front[1] or 999
      local rearDist = sensor_state.rear and sensor_state.rear[2] or 999
      local reversing = type(electrics_values_angelo234) == 'table'
        and (electrics_values_angelo234.reverse == 1 or electrics_values_angelo234.reverse == true)
      M._parkingProximity.update(timers.hsa_system, my_veh, veh_props, frontDist, rearDist,
        input_steering_angelo234, reversing)
    elseif M._parkingProximity and M._parkingProximity.reset then
      M._parkingProximity.reset()
    end
    if M._blindSpot and M._adasBehavior and M._adasBehavior.ignitionOn(electrics_values_angelo234)
      and (extra_utils.getPart("blind_spot_monitor_angelo234")
        or extra_utils.getPart("lane_centering_assist_system_angelo234")) then
      M._blindSpot.update(timers.hsa_system, my_veh, veh_props)
    elseif M._blindSpot and M._blindSpot.reset then
      M._blindSpot.reset()
    end
    local handsEnabled = extra_utils.getPart("hands_on_detection_angelo234")
      or (extra_utils.getPart("lane_centering_assist_system_angelo234")
        and extra_utils.getPart("acc_angelo234"))
    if handsEnabled and M._handsOn then
      local assisted = M._lcAssistActive and acc_system_on and lane_centering_assist_on
      M._handsOn.update(timers.hsa_system, my_veh, input_steering_angelo234,
        veh_props and veh_props.speed or 0, assisted)
    elseif M._handsOn and M._handsOn.reset then
      M._handsOn.reset()
    end
    if M._adasBehavior and (extra_utils.getPart("lane_departure_warning_angelo234")
        or extra_utils.getPart("lane_centering_assist_system_angelo234"))
      and M._laneModel and M._laneModel.offset and not M._lcAssistActive
      and M._adasBehavior.laneDepartureActive(veh_props and veh_props.speed or 0, electrics_values_angelo234) then
      local half = (M._laneModel.width or 3.6) * 0.5
      local blinker = 0
      local turn = type(electrics_values_angelo234) == 'table' and electrics_values_angelo234.turnsignal
      if type(turn) == 'number' then
        if turn > 0.2 then blinker = 1 elseif turn < -0.2 then blinker = -1 end
      end
      -- occupiedError is the lane the car is actually in. offset.error is the
      -- legal lane, so a car parked in another lane of a motorway looked departed.
      local departure = M._adasBehavior.laneDeparture(
        type(M._laneModel.offset.occupiedError) == 'number' and M._laneModel.offset.occupiedError or M._laneModel.offset.error,
        half, blinker)
      M._laneDeparture = departure
      M._ldwWave = M._adasBehavior.alertWave(
        extra_utils.alertChoice(extra_utils.getPart('lane_departure_warning_angelo234') and 'ldw' or 'lc'),
        'art/sound/proximity_tone_50ms_moderate.wav')
      if departure ~= 'none' and M._ldwWave and os.clock() - (M._ldwBeep or -100) > 1.5
        and Engine and Engine.Audio and Engine.Audio.playOnce then
        Engine.Audio.playOnce('AudioGui', M._ldwWave)
        M._ldwBeep = os.clock()
      end
    else
      M._laneDeparture = 'none'
    end
    if M._brakeAuthority then M._brakeAuthority.apply(my_veh) end
    if M._adasBehavior and my_veh then
      local spot = M._blindSpot and M._blindSpot.getState and M._blindSpot.getState() or {}
      local hands = M._handsOn and M._handsOn.getState and M._handsOn.getState() or {}
      local hasLane = M._laneModel and M._laneModel.offset and true or false
      local color = M._adasBehavior.laneColor(hasLane, M._lcAssistActive, M._laneDeparture, hands.stop)
      M._laneColor = color
      local packageName = M._adasBehavior.equipmentPackage({
        aeb = extra_utils.getPart("forward_aeb_angelo234") and true or false,
        acc = extra_utils.getPart("acc_angelo234") and true or false,
        centering = extra_utils.getPart("lane_centering_assist_system_angelo234") and true or false,
        bsm = extra_utils.getPart("blind_spot_monitor_angelo234")
          or extra_utils.getPart("lane_centering_assist_system_angelo234") and true or false,
        tsr = extra_utils.getPart("traffic_sign_recognition_angelo234") and true or false,
        ldw = extra_utils.getPart("lane_departure_warning_angelo234") and true or false,
        parking = extra_utils.getPart("parking_sensors_angelo234")
          or extra_utils.getPart("reverse_collision_mitigation_angelo234") and true or false,
        hands = extra_utils.getPart("hands_on_detection_angelo234") and true or false,
        predictive = extra_utils.getPart("acc_angelo234") and true or false,
        rcta = extra_utils.getPart("cross_traffic_alert_angelo234") and true or false,
      })
      M._adasPackage = packageName
      local stopGo = acc_system.getStopGoPhase and acc_system.getStopGoPhase() or 'cruise'
      local fields = {
        adasBlindSpotL = spot.left and 1 or 0,
        adasBlindSpotR = spot.right and 1 or 0,
        adasStopGo = stopGo,
        adasLaneColor = color,
        adasHandsOn = hands.phase or 'idle',
        adasPackage = packageName,
        adasHdc = (M._hillDescent and M._hillDescent.isActive and M._hillDescent.isActive()) and 1 or 0,
        adasAutoHold = (M._autoHold and M._autoHold.isActive and M._autoHold.isActive()) and 1 or 0,
      }
      local changed = false
      M._cockpitSent = M._cockpitSent or {}
      local parts = {}
      for key, value in pairs(fields) do
        if M._cockpitSent[key] ~= value then changed = true end
        M._cockpitSent[key] = value
        if type(value) == 'string' then
          parts[#parts + 1] = string.format('electrics.values.%s=%q', key, value)
        else
          parts[#parts + 1] = string.format('electrics.values.%s=%s', key, tostring(value))
        end
      end
      if changed then
        my_veh:queueLuaCommand('if electrics and electrics.values then '
          .. table.concat(parts, '; ') .. ' end')
      end
    end

    timers.hsa_system = 0

    --p:add("hsa update")
  end

  --Update Auto Headlight System at 4 Hz
  if timers.auto_headlight >= 0.25 then
    if extra_utils.getPart("auto_headlight_angelo234") and auto_headlight_system_on then
      if sensor_state.front ~= nil then
        if prev_auto_headlight_system_on ~= auto_headlight_system_on then
          auto_headlight_system.systemSwitchedOn()
        end

        auto_headlight_system.update(timers.auto_headlight, my_veh, sensor_state.front[2])
      end

      timers.auto_headlight = 0
    end

    prev_auto_headlight_system_on = auto_headlight_system_on

    --p:add("auto headlight update")
  end

  -- Update TSR system at 1 Hz
  if timers.tsr_system >= 1.0 then
    if extra_utils.getPart("traffic_sign_recognition_angelo234") and M._tsr_enabled then
      M._tsr.update(timers.tsr_system, my_veh)
    end
    timers.tsr_system = 0
  end

  -- Update Evasive Steering (needs obstacle data)
  if extra_utils.getPart("evasive_steering_angelo234") and M._evasive_enabled then
    if autopilot_system_on and autopilot_state.decision
      and autopilot_state.decision.signalStopActive then
      -- A queued vehicle at a red signal is a deliberate stop, not an obstacle
      -- to steer around. Clear any already latched correction once; Evasive
      -- Steering resumes as soon as the signal decision releases the hold.
      if M._evasive.reset then M._evasive.reset() end
      if not autopilot_state.evasiveSignalSuppressed then
        my_veh:queueLuaCommand(
          "if electrics and electrics.values then electrics.values.steeringOverride = nil end")
      end
      autopilot_state.evasiveSignalSuppressed = true
    else
      autopilot_state.evasiveSignalSuppressed = false
      -- Get obstacle data from front sensor or obstacle AEB
      local obstacle_dist = nil
      local obstacle_center = nil
      local obstacle_vel = nil
      if sensor_state.front and sensor_state.front[3] and #sensor_state.front[3] > 0 then
        local closest_data = sensor_state.front[3][1]
        obstacle_dist = closest_data.distance
        obstacle_center = closest_data.other_pos
        obstacle_vel = closest_data.other_vel
      end
      local evasive_steer = M._evasive.update(dt, my_veh, veh_props, obstacle_dist, obstacle_center, obstacle_vel)
      if math.abs(evasive_steer) > 0.01 then
        -- Apply evasive steering override
        my_veh:queueLuaCommand(string.format("electrics.values.steeringOverride = %.6f", evasive_steer))
      end
    end
  end

  -- Update Auto Park Assist (parallel/perpendicular/angled parking). The module queues its own
  -- vehicle-Lua control commands (input events / overrides / gear); the
  -- legacy electrics.values.steeringOverride field does not exist in the
  -- game and was silently ignored.
  if extra_utils.getPart("auto_park_assist_angelo234") and M._park_enabled and not autopilot_system_on then
    M._park.update(dt, my_veh, veh_props)
    local parkState = M._park.getState()
    if parkState == 'complete' or parkState == 'aborted' then
      if parkState == 'complete' and M._park_pending_route then
        local pendingRoute = M._park_pending_route
        M._park_pending_route = nil
        M._park_enabled = false
        autopilotEngage(pendingRoute, "Autopilot engaged")
      else
        if parkState == 'aborted' and M._park_pending_route then
          ui_message("Auto Park Assist could not leave the spot")
        end
        M._park_pending_route = nil
        M._park_enabled = false
      end
    end
  end

  -- Apply driving profile parameters (periodic refresh)
  if M._dp then
    M._dp.applyCurrentProfile(system_params)
  end

  -- Send data to UI apps at 10 Hz
  if timers.ui_data >= 0.1 then
    M.sendDataToUI()
    timers.ui_data = 0
  end

  --Update timers for updating systems
  timers.other_systems = timers.other_systems + dt
  timers.hsa_system = timers.hsa_system + dt
  timers.auto_headlight = timers.auto_headlight + dt
  timers.tsr_system = timers.tsr_system + dt
  timers.ui_data = timers.ui_data + dt

  autopilot_state.refresh(dt, my_veh)
  if sensor_state.updateRearCamCapture then
    local okRearCam = pcall(sensor_state.updateRearCamCapture, dt, my_veh, veh_props)
    if not okRearCam then sensor_state.rearCam = sensor_state.rearCam or { timer = 0, capturing = false, seq = 0 } end
  end
  updateVirtualLidar(dt, my_veh)

  --p:finish(true)
end

local function buildCurrentFrame(veh)
  if not veh or not veh.getPosition or not veh.getDirectionVector or not veh.getDirectionVectorUp then return nil end
  local pos = veh:getPosition()
  local forward = veh:getDirectionVector()
  local upVec = veh:getDirectionVectorUp()
  if not pos or not forward or not upVec then return nil end
  local dir, right, up = buildVirtualLidarFrame(forward, upVec)
  if not dir or not right or not up then return nil end
  local origin = vec3(pos.x, pos.y, pos.z + 1.8)
  local variant = last_virtual_lidar_variant
  if not variant then
    if extra_utils.getPart and extra_utils.getPart(C.AERIAL_LIDAR_PART_NAME) then
      variant = 'aerial'
    else
      variant = 'ground'
    end
  end
  if variant == 'aerial' then
    -- Keep the current-frame origin consistent with the scan frames: the
    -- gimbal platform centre when a stabilized Bell 407 gimbal is fitted.
    local gim = sensor_state.gimbalFrame()
    local upLen = upVec:length()
    if gim then
      origin = gim.origin
    elseif upLen >= 1e-6 then
      local upNorm = upVec * (1 / upLen)
      origin = vec3(pos.x, pos.y, pos.z) - upNorm * C.AERIAL_LIDAR_MOUNT_OFFSET
    else
      origin = vec3(pos.x, pos.y, pos.z - C.AERIAL_LIDAR_MOUNT_OFFSET)
    end
  end
  return {
    origin = origin,
    dir = dir,
    right = right,
    up = up
  }
end

local function copyVec3(value)
  if not value then return nil end
  return vec3(value.x, value.y, value.z)
end

local function lerpVec3(a, b, alpha)
  if not a or not b then return nil end
  local t = math.max(0, math.min(1, alpha or 0))
  return vec3(
    a.x + (b.x - a.x) * t,
    a.y + (b.y - a.y) * t,
    a.z + (b.z - a.z) * t
  )
end

local function safeNormalize(v, fallback)
  if v then
    local len = v:length()
    if len >= 1e-9 then
      return v * (1 / len)
    end
  end
  if fallback then
    local copy = copyVec3(fallback)
    if copy then
      local len = copy:length()
      if len >= 1e-9 then
        return copy * (1 / len)
      end
    end
  end
  return nil
end

local function copyFrame(frame)
  if not frame then return nil end
  return {
    origin = frame.origin and copyVec3(frame.origin) or nil,
    dir = frame.dir and copyVec3(frame.dir) or nil,
    right = frame.right and copyVec3(frame.right) or nil,
    up = frame.up and copyVec3(frame.up) or nil
  }
end

local function blendFrames(a, b, alpha)
  if not a then return copyFrame(b) end
  if not b then return copyFrame(a) end
  local t = math.max(0, math.min(1, alpha or 0))
  local origin = lerpVec3(a.origin, b.origin, t) or copyVec3(a.origin) or copyVec3(b.origin)
  local dirBlend = lerpVec3(a.dir, b.dir, t)
  local upBlend = lerpVec3(a.up, b.up, t)
  local dir = safeNormalize(dirBlend, a.dir or b.dir)
  local upCandidate = safeNormalize(upBlend, a.up or b.up)
  local right = nil
  if dir and upCandidate then
    right = safeNormalize(dir:cross(upCandidate), a.right or b.right)
  end
  if not right then
    local rightBlend = lerpVec3(a.right, b.right, t)
    right = safeNormalize(rightBlend, a.right or b.right)
  end
  if not right and dir then
    local fallback = dir:cross(vec3(0, 0, 1))
    right = safeNormalize(fallback, nil)
    if not right then
      fallback = dir:cross(vec3(0, 1, 0))
      right = safeNormalize(fallback, nil)
    end
  end
  local up = nil
  if right and dir then
    up = safeNormalize(right:cross(dir), upCandidate or a.up or b.up)
  else
    up = upCandidate and copyVec3(upCandidate) or copyVec3(a.up) or copyVec3(b.up)
    up = safeNormalize(up, a.up or b.up)
  end
  if dir and right then
    dir = safeNormalize(dir, a.dir or b.dir)
    right = safeNormalize(right, a.right or b.right)
  end
  if not dir then
    dir = safeNormalize(copyVec3(a.dir) or copyVec3(b.dir), vec3(0, 1, 0)) or vec3(0, 1, 0)
  end
  if not right then
    right = safeNormalize(copyVec3(a.right) or copyVec3(b.right), vec3(1, 0, 0)) or vec3(1, 0, 0)
  end
  if not up then
    up = safeNormalize(copyVec3(a.up) or copyVec3(b.up), vec3(0, 0, 1)) or vec3(0, 0, 1)
  end
  return {
    origin = origin,
    dir = dir,
    right = right,
    up = up
  }
end

function computeAerialReferenceFrame()
  local entries = {}
  for i = 1, #virtual_lidar_frames do
    local frame = virtual_lidar_frames[i]
    local ts = aerial_lidar_frame_times[i]
    if frame and ts then
      entries[#entries + 1] = {time = ts, frame = frame}
    end
  end
  if #entries == 0 then
    aerial_reference_frame = nil
    aerial_reference_time = nil
    return
  end
  table.sort(entries, function(lhs, rhs)
    return lhs.time < rhs.time
  end)
  local refTime
  if #entries == 1 then
    refTime = entries[1].time
  else
    refTime = (entries[1].time + entries[#entries].time) * 0.5
  end
  local refFrame = nil
  if #entries == 1 then
    refFrame = copyFrame(entries[1].frame)
  else
    for i = 1, #entries - 1 do
      local curr = entries[i]
      local next = entries[i + 1]
      if refTime >= curr.time and refTime <= next.time then
        local span = next.time - curr.time
        local alpha = span > 1e-9 and (refTime - curr.time) / span or 0
        refFrame = blendFrames(curr.frame, next.frame, alpha)
        break
      end
    end
    if not refFrame then
      if refTime <= entries[1].time then
        refFrame = copyFrame(entries[1].frame)
      else
        refFrame = copyFrame(entries[#entries].frame)
      end
    end
  end
  if refFrame then
    aerial_reference_frame = refFrame
    aerial_reference_time = refTime
  else
    aerial_reference_frame = nil
    aerial_reference_time = nil
  end
end

local function shouldSkipAerialFrame(frame, curr, ts)
  if last_virtual_lidar_variant ~= 'aerial' then return false end
  if not frame or not curr then return false end

  if aerial_reference_time and ts then
    if math.abs(aerial_reference_time - ts) > C.AERIAL_LIDAR_FRAME_MAX_AGE then
      return true
    end
  end

  if frame.origin and curr.origin then
    local delta = frame.origin - curr.origin
    if delta:length() > C.AERIAL_LIDAR_MAX_FRAME_TRANSLATION then
      return true
    end
  end

  local function frameAngle(a, b)
    if not a or not b then return 0 end
    local dot = clampValue(a:dot(b), -1, 1)
    return math.acos(dot)
  end

  local tilt = math.max(frameAngle(frame.up, curr.up), frameAngle(frame.dir, curr.dir))
  if tilt > C.AERIAL_LIDAR_MAX_FRAME_TILT then
    return true
  end

  return false
end

local function accumulateTransformedPoints(buffers, frames, curr, combined, times)
  for i = 1, #buffers do
    local frame = frames[i]
    if frame then
      local skip = times and shouldSkipAerialFrame(frame, curr, times[i])
      if not skip then
        local bucket = buffers[i]
        for j = 1, #bucket do
          combined[#combined + 1] = drift_proximity.apply(bucket[j], frame, curr)
        end
      end
    end
  end
end

local function resolveCurrentFrame(curr, veh)
  if curr then return curr end
  if last_virtual_lidar_variant == 'aerial' and aerial_reference_frame then
    return aerial_reference_frame
  end
  return buildCurrentFrame(veh or be:getPlayerVehicle(0))
end
M._visionLidarFrame = function(veh) return resolveCurrentFrame(nil, veh) end

local function getVirtualLidarPointCloud(curr, veh)
  local frame = resolveCurrentFrame(curr, veh)
  if not frame then return {} end
  local combined = {}
  local times = last_virtual_lidar_variant == 'aerial' and aerial_lidar_frame_times or nil
  accumulateTransformedPoints(virtual_lidar_point_cloud, virtual_lidar_frames, frame, combined, times)
  accumulateTransformedPoints(front_lidar_point_cloud, front_lidar_frames, frame, combined)
  if vehicle_lidar_frame then
    for i = 1, #vehicle_lidar_point_cloud do
      combined[#combined + 1] = drift_proximity.apply(vehicle_lidar_point_cloud[i], vehicle_lidar_frame, frame)
    end
  end
  return combined
end

local function getVirtualLidarGroundPointCloud(curr, veh)
  local frame = resolveCurrentFrame(curr, veh)
  if not frame then return {} end
  local combined = {}
  local times = last_virtual_lidar_variant == 'aerial' and aerial_lidar_frame_times or nil
  accumulateTransformedPoints(virtual_lidar_ground_point_cloud, virtual_lidar_frames, frame, combined, times)
  accumulateTransformedPoints(front_lidar_ground_point_cloud, front_lidar_frames, frame, combined)
  return combined
end

local function getVirtualLidarOverheadPointCloud(curr, veh)
  local frame = resolveCurrentFrame(curr, veh)
  if not frame then return {} end
  local combined = {}
  local times = last_virtual_lidar_variant == 'aerial' and aerial_lidar_frame_times or nil
  accumulateTransformedPoints(virtual_lidar_overhead_point_cloud, virtual_lidar_frames, frame, combined, times)
  return combined
end

local function roundToMillis(value)
  if value >= 0 then
    return math.floor(value * 1000 + 0.5)
  end
  return -math.floor(-value * 1000 + 0.5)
end

local function makePointKey(pt)
  if not pt then return nil end
  return string.format('%d:%d:%d', roundToMillis(pt.x or 0), roundToMillis(pt.y or 0), roundToMillis(pt.z or 0))
end

local function toWorldPoint(pt, frame)
  if not pt or not frame then return nil end
  local relX = pt.x or pt[1] or 0
  local relY = pt.y or pt[2] or 0
  local relZ = pt.z or pt[3] or 0
  local world = frame.origin + frame.right * relX + frame.dir * relY + frame.up * relZ
  return {x = world.x, y = world.y, z = world.z}
end

local function convertPointsToWorld(points, frame, skipMap)
  local worldPoints = {}
  if not points or not frame then return worldPoints end
  for i = 1, #points do
    local worldPt = toWorldPoint(points[i], frame)
    if worldPt then
      local key = skipMap and makePointKey(worldPt)
      if not key or not skipMap[key] then
        worldPoints[#worldPoints + 1] = worldPt
      end
    end
  end
  return worldPoints
end

local function filterAerialWorldPoints(points, frame)
  if last_virtual_lidar_variant ~= 'aerial' then return points end
  if not points or #points == 0 then return points end
  if not frame or not frame.origin then return points end
  local bin = C.AERIAL_LIDAR_GHOST_BIN_SIZE or 0
  if bin <= 0 then return points end
  local inv = 1 / bin
  local buckets = {}
  local order = {}
  local origin = frame.origin
  for i = 1, #points do
    local pt = points[i]
    if pt then
      local x = pt.x or 0
      local y = pt.y or 0
      local z = pt.z or 0
      local key = string.format('%d:%d:%d', math.floor(x * inv + 0.5), math.floor(y * inv + 0.5), math.floor(z * inv + 0.5))
      local dx = x - origin.x
      local dy = y - origin.y
      local dz = z - origin.z
      local distSq = dx * dx + dy * dy + dz * dz
      local bucket = buckets[key]
      if not bucket then
        buckets[key] = {point = pt, dist = distSq}
        order[#order + 1] = key
      elseif distSq < bucket.dist then
        bucket.point = pt
        bucket.dist = distSq
      end
    end
  end
  if #order == 0 then return points end
  local filtered = {}
  for i = 1, #order do
    local bucket = buckets[order[i]]
    if bucket and bucket.point then
      filtered[#filtered + 1] = bucket.point
    end
  end
  return filtered
end

local function gatherVehicleWorldPoints(frame)
  local vehiclePoints = {}
  local keyMap = {}
  if vehicle_lidar_frame and vehicle_lidar_point_cloud then
    for i = 1, #vehicle_lidar_point_cloud do
      local drifted = drift_proximity.apply(vehicle_lidar_point_cloud[i], vehicle_lidar_frame, frame)
      local worldPt = toWorldPoint(drifted, frame)
      if worldPt then
        vehiclePoints[#vehiclePoints + 1] = worldPt
        local key = makePointKey(worldPt)
        if key then
          keyMap[key] = true
        end
      end
    end
  end
  return vehiclePoints, keyMap
end

local function ensureVirtualLidarPcdConfigured(active)
  if not virtual_lidar_pcd.path or virtual_lidar_pcd.path == '' then
    virtual_lidar_pcd.path = DEFAULT_VIRTUAL_LIDAR_PCD_PATH
    virtual_lidar_pcd.requestedPath = virtual_lidar_pcd.path
    virtual_lidar_pcd.dirty = true
  end
  if virtual_lidar_pcd.dirty then
    lidarPcdPublisher.configure({
      path = virtual_lidar_pcd.path,
      enabled = active and true or false
    })
    virtual_lidar_pcd.dirty = false
  end

  if lidarPcdPublisher.getOutputPath then
    local actualPath = lidarPcdPublisher.getOutputPath()
    if actualPath and actualPath ~= '' then
      virtual_lidar_pcd.actualPath = actualPath
      virtual_lidar_pcd.path = actualPath
    end
  end
  if lidarPcdPublisher.getRequestedPath then
    local requested = lidarPcdPublisher.getRequestedPath()
    if requested and requested ~= '' then
      virtual_lidar_pcd.requestedPath = requested
    end
  end
  if lidarPcdPublisher.getSandboxFallback then
    local fallback = lidarPcdPublisher.getSandboxFallback()
    if fallback then
      virtual_lidar_pcd.sandboxBlockedPath = fallback.blockedPath
      virtual_lidar_pcd.sandboxReason = fallback.reason
    else
      virtual_lidar_pcd.sandboxBlockedPath = nil
      virtual_lidar_pcd.sandboxReason = nil
    end
  end
end

local function announceVirtualLidarExportPath()
  if not virtual_lidar_pcd.enabled then return end
  local pathMessage = string.format('Virtual LiDAR PCD export path: %s', virtual_lidar_pcd.path)
  ui_message(pathMessage)
  if virtual_lidar_pcd.sandboxBlockedPath and virtual_lidar_pcd.sandboxBlockedPath ~= virtual_lidar_pcd.path then
    local reason = virtual_lidar_pcd.sandboxReason and string.format(' (%s)', virtual_lidar_pcd.sandboxReason) or ''
    ui_message(string.format(
      'Sandbox blocked %s%s; writing to %s instead',
      virtual_lidar_pcd.sandboxBlockedPath,
      reason,
      virtual_lidar_pcd.path
    ))
  end
end

function maybePublishVirtualLidarPcd(veh)
  local exportActive = virtual_lidar_pcd.enabled
  ensureVirtualLidarPcdConfigured(exportActive)
  lidarPcdPublisher.setEnabled(exportActive)

  local streamActive = virtual_lidar_stream.enabled
  if not exportActive and not streamActive then
    return
  end

  local streamReady = false
  if streamActive then
    local ok = ensureVirtualLidarStreamServer()
    streamReady = ok and true or false
  end

  local frame = resolveCurrentFrame(nil, veh)
  if not frame then
    if exportActive then
      lidarPcdPublisher.setEnabled(false)
    end
    return
  end

  local vehicleWorld, vehicleKeyMap = gatherVehicleWorldPoints(frame)
  local mainPoints = convertPointsToWorld(getVirtualLidarPointCloud(frame, veh), frame, vehicleKeyMap)
  local groundPoints = convertPointsToWorld(getVirtualLidarGroundPointCloud(frame, veh), frame)
  local overheadPoints = convertPointsToWorld(getVirtualLidarOverheadPointCloud(frame, veh), frame)

  if last_virtual_lidar_variant == 'aerial' then
    mainPoints = filterAerialWorldPoints(mainPoints, frame)
    groundPoints = filterAerialWorldPoints(groundPoints, frame)
    overheadPoints = filterAerialWorldPoints(overheadPoints, frame)
  end

  local payload = lidarPcdPublisher.publish(frame, {
    main = mainPoints,
    ground = groundPoints,
    vehicle = vehicleWorld,
    overhead = overheadPoints
  }, {
    writeFile = exportActive,
    wantPayload = streamActive
  })

  if streamActive and streamReady and payload then
    lidarPcdStream.broadcast(payload)
  end
end

local function getVehicleColor(veh)
  veh = veh or be:getPlayerVehicle(0)
  if veh then
    -- Cached per vehicle id (paint changes are rare; this runs per status poll).
    local id = nil
    pcall(function() id = veh:getID() end)
    M._vehicleColorCache = M._vehicleColorCache or {}
    local now = os.clock()
    local hit = id ~= nil and M._vehicleColorCache[id] or nil
    if hit and (now - hit.at) < 2.0 then return hit.color end
    local function byte(v) return math.max(0, math.min(255, (tonumber(v) or 0) * 255)) end
    local color = nil
    -- Official API (core_vehicle_partmgmt): array of {r,g,b,a} 0..1 paints.
    pcall(function()
      if veh.getColorFTable then
        local tbl = veh:getColorFTable()
        if tbl and tbl[1] then
          color = { r = byte(tbl[1].r), g = byte(tbl[1].g), b = byte(tbl[1].b) }
        end
      end
    end)
    if not color then
      local c = veh.color or (veh.getColor and veh:getColor())
      if c then
        color = {r = byte(c.x or c.r or 1), g = byte(c.y or c.g or 1), b = byte(c.z or c.b or 1)}
      end
    end
    if color and id ~= nil then M._vehicleColorCache[id] = { color = color, at = now } end
    if color then return color end
  end
  return {r = 255, g = 255, b = 255}
end
M._vehicleColor = getVehicleColor

local function getPlayerVehicleBounds(veh)
  veh = veh or be:getPlayerVehicle(0)
  if not veh then return nil end
  local props = extra_utils.getVehicleProperties(veh)
  if not props or not props.bb then return nil end
  local hx = props.half_x or props.bb:getHalfExtents().x
  local hy = props.half_y or props.bb:getHalfExtents().y
  local hz = props.half_z or props.bb:getHalfExtents().z
  return {width = hx * 2, length = hy * 2, height = hz * 2}
end

local function getVirtualLidarData()
  local veh = be:getPlayerVehicle(0)
  local frame = buildCurrentFrame(veh)
  local points = {}
  local groundPoints = {}
  if frame then
    points = getVirtualLidarPointCloud(frame, veh)
    groundPoints = getVirtualLidarGroundPointCloud(frame, veh)
  end
  return {
    points = points,
    groundPoints = groundPoints,
    color = getVehicleColor(veh),
    bounds = getPlayerVehicleBounds(veh)
  }
end

local function getLaneCenteringData()
  local data = lane_centering_system.getLaneData()
  if data then
    data.color = getVehicleColor()
  end
  return data
end

local function receiveLaneCenteringAiRoute(payload)
  if lane_centering_system and lane_centering_system.updateAiRouteData then
    lane_centering_system.updateAiRouteData(payload)
  end
end

-- Lane-centering steering correction applied on top of the vehicle AI:
-- installs (once, vehicle-side) a wrapper around input.event that adds
-- the current correction to 'ai'-source steering events only. BeamNG
-- input sources do not sum (last writer wins), and electrics steering
-- overrides do not exist in 0.40, so this is the reliable way to bias
-- the AI's steering by the LC PID delta (bounded, smoothed by the same
-- AI filter as the base steering). Stored on M (no new chunk local).
M._lcCorrState = { sent = 0, at = 0 }
M.queueLaneCenteringCorrection = function(veh, correction)
  if not veh then return end
  correction = tonumber(correction) or 0
  if correction ~= correction then correction = 0 end
  local st = M._lcCorrState
  local now = os.clock()
  local target = math.max(-0.12, math.min(0.12, correction))
  local elapsed = math.max(0, math.min(0.1, now - (st.at or 0)))
  if elapsed <= 0 then elapsed = 0.05 end
  -- Slew-limit the final command as well as the PID. This protects against
  -- noisy map/lidar samples and AI steering updates arriving at a different
  -- cadence from the 20 Hz LC controller.
  local rate = math.abs(target) > math.abs(st.sent or 0) and 0.32 or 0.75
  local maxStep = rate * elapsed
  local delta = target - (st.sent or 0)
  if delta > maxStep then delta = maxStep elseif delta < -maxStep then delta = -maxStep end
  correction = (st.sent or 0) + delta
  if math.abs(correction - st.sent) < 0.003 and (now - st.at) < 0.15 then return end
  st.sent = correction
  st.at = now
  veh:queueLuaCommand(string.format([[
local _lcCorr = %f
if input and input.event and input._lcWrapperVersionAngelo234 ~= 2 then
  local _origEvent = input.event
  -- An older ADAS+ version already wrapped AI steering. Preserve that wrapper
  -- for Autopilot and add the new local-driver path without double-applying it.
  local _legacyWrapped = input._lcWrappedAngelo234 and true or false
  local _wrapped = function(itype, ivalue, filter, angle, lockType, osClockHP, source)
    if itype == 'steering' and source == 'local' and type(ivalue) == 'number' then
      input._lcRawLocalAngelo234 = ivalue
      local c = input._lcCorrectionAngelo234 or 0
      if c ~= 0 then ivalue = math.max(-1, math.min(1, ivalue + c)) end
    elseif itype == 'steering' and source == 'ai' and type(ivalue) == 'number' and not _legacyWrapped then
      local c = input._lcCorrectionAngelo234 or 0
      if c ~= 0 then ivalue = math.max(-1, math.min(1, ivalue + c)) end
    end
    return _origEvent(itype, ivalue, filter, angle, lockType, osClockHP, source)
  end
  input._lcWrappedAngelo234 = true
  input._lcWrapperVersionAngelo234 = 2
  input.event = _wrapped
end
if input then input._lcCorrectionAngelo234 = _lcCorr end
]], correction))
end

-- Stored directly on M (no new chunk local: 200-local limit).
M.receiveAutopilotLaneChange = function(payload)
  if type(payload) == 'string' and payload ~= '' and jsonDecode then
    local ok, decoded = pcall(jsonDecode, payload)
    if ok and type(decoded) == 'table' then payload = decoded else payload = nil end
  end
  local side = type(payload) == 'table' and tonumber(payload.side) or nil
  if type(payload) == 'table' and side and side ~= 0 then
    autopilot_state.laneChange = {
      side = side,
      dist = tonumber(payload.dist),
      commit = payload.commit and true or false,
      pathIdx = tonumber(payload.pathIdx),
      alternate = payload.alternate,
      at = os.clock(),
    }
  else
    autopilot_state.laneChange = nil
  end
end

local function setVirtualLidarPcdExportEnabled(flag)
  local enabled = flag and true or false
  virtual_lidar_pcd.enabled = enabled
  local active = enabled
  ensureVirtualLidarPcdConfigured(active)
  lidarPcdPublisher.setEnabled(active)
  announceVirtualLidarExportPath()
end

local function setVirtualLidarPcdOutputPath(path)
  if type(path) ~= 'string' or path == '' then
    path = DEFAULT_VIRTUAL_LIDAR_PCD_PATH
  end
  virtual_lidar_pcd.path = path
  virtual_lidar_pcd.requestedPath = path
  virtual_lidar_pcd.dirty = true
  local active = virtual_lidar_pcd.enabled
  ensureVirtualLidarPcdConfigured(active)
  announceVirtualLidarExportPath()
end

local function setVirtualLidarPcdStreamEnabled(flag)
  local enabled = flag and true or false
  if virtual_lidar_stream.enabled == enabled then return end
  if enabled then
    local ok, err = ensureVirtualLidarStreamServer()
    if not ok then
      local msg = string.format(
        'Failed to enable virtual LiDAR PCD streaming on %s:%d (%s)',
        virtual_lidar_stream.host,
        virtual_lidar_stream.port,
        tostring(err or 'unknown')
      )
      reportLidarError(msg)
      return
    end
    virtual_lidar_stream.enabled = true
    if ui_message then
      ui_message(string.format(
        'Virtual LiDAR PCD streaming enabled on %s:%d',
        virtual_lidar_stream.host,
        virtual_lidar_stream.port
      ))
    end
  else
    virtual_lidar_stream.enabled = false
    if ui_message then
      ui_message('Virtual LiDAR PCD streaming disabled')
    end
  end
end

local function setVirtualLidarPcdStreamPort(port)
  local numeric = tonumber(port)
  if not numeric or math.floor(numeric) ~= numeric or numeric < 1 or numeric > 65535 then
    local msg = string.format('Invalid virtual LiDAR PCD stream port: %s', tostring(port))
    reportLidarError(msg)
    if ui_message then ui_message(msg) end
    return
  end
  if virtual_lidar_stream.port == numeric then return end
  local previousPort = virtual_lidar_stream.port
  virtual_lidar_stream.port = numeric
  local ok, err = ensureVirtualLidarStreamServer()
  if not ok then
    local msg = string.format(
      'Failed to bind virtual LiDAR PCD stream to port %d (%s)',
      numeric,
      tostring(err or 'unknown')
    )
    reportLidarError(msg)
    if ui_message then
      ui_message(string.format('%s. Reverting to port %d', msg, previousPort or virtual_lidar_stream.port))
    end
    virtual_lidar_stream.port = previousPort
    virtual_lidar_stream.activePort = previousPort
    ensureVirtualLidarStreamServer()
    return
  end
  if ui_message then
    ui_message(string.format('Virtual LiDAR PCD stream port set to %d', numeric))
  end
end

local function onInit()
  setExtensionUnloadMode(M, "manual")
end

local function onExtensionUnloaded()
  if autopilot_state.disengage then
    autopilot_state.disengage()
  end
  stopVirtualLidarStreamServer()
  if sensor_state.rearCam and sensor_state.rearCam.view and RenderViewManagerInstance then
    pcall(function() RenderViewManagerInstance:destroyView(sensor_state.rearCam.view) end)
    sensor_state.rearCam.view = nil
  end
  if M._autopilotVisionVehicleLayer and M._autopilotVisionVehicleLayer.destroy then
    M._autopilotVisionVehicleLayer.destroy()
  end
  if extra_utils.resetAllMotionStates then
    extra_utils.resetAllMotionStates()
  end
  veh_accs_angelo234 = {}
end

if lane_centering_system and lane_centering_system.setActivationCallback then
  lane_centering_system.setActivationCallback(handleLaneCenteringActivationRequest)
end

M.onExtensionLoaded = onExtensionLoaded
M.onVehicleSwitched = onVehicleSwitched
M.onClientStartMission = onClientStartMission
M.onClientEndMission = onClientEndMission
M.onVehicleDestroyed = onVehicleDestroyed
M.onHeadlightsOff = onHeadlightsOff
M.onHeadlightsOn = onHeadlightsOn
M.toggleFCMSystem = toggleFCMSystem
M.toggleRCMSystem = toggleRCMSystem
M.toggleObstacleAEBSystem = toggleObstacleAEBSystem
M.toggleLaneCenteringSystem = toggleLaneCenteringSystem
M.toggleAutopilotSystem = toggleAutopilotSystem
M.toggleAutoHeadlightSystem = toggleAutoHeadlightSystem
M.setACCSystemOn = setACCSystemOn
M.toggleACCSystem = toggleACCSystem
M.setACCSpeed = setACCSpeed
M.changeACCSpeed = changeACCSpeed
M.changeACCFollowingDistance = changeACCFollowingDistance
M.toggleDebugLogging = toggleDebugLogging
M.toggleFrontSensorLogging = toggleFrontSensorLogging
M.toggleRearSensorLogging = toggleRearSensorLogging
M.toggleLidarLogging = toggleLidarLogging
M.toggleOvertake = toggleOvertake
M.setVirtualLidarPcdExportEnabled = setVirtualLidarPcdExportEnabled
M.setVirtualLidarPcdOutputPath = setVirtualLidarPcdOutputPath
M.setVirtualLidarPcdStreamEnabled = setVirtualLidarPcdStreamEnabled
M.setVirtualLidarPcdStreamPort = setVirtualLidarPcdStreamPort
M.setAutopilotVisionViewRect = function(x, y, width, height)
  if M._autopilotVisionVehicleLayer and M._autopilotVisionVehicleLayer.setRect then
    return M._autopilotVisionVehicleLayer.setRect(x, y, width, height)
  end
  return false
end
M.onCameraModeChanged = onCameraModeChanged
M.onUpdate = onUpdate
M.onInit = onInit
M.onExtensionUnloaded = onExtensionUnloaded
M.getVirtualLidarPointCloud = getVirtualLidarPointCloud
M.getVirtualLidarOverheadPointCloud = getVirtualLidarOverheadPointCloud
M.getVehicleColor = getVehicleColor
M.getVirtualLidarData = getVirtualLidarData
M.getLaneCenteringData = getLaneCenteringData
M.receiveLaneCenteringAiRoute = receiveLaneCenteringAiRoute
M._resetVirtualLidarPointCloud = resetVirtualLidarPointCloud
M._virtual_lidar_point_cloud = function() return virtual_lidar_point_cloud end
M._virtual_lidar_overhead_point_cloud = function() return virtual_lidar_overhead_point_cloud end
M._front_lidar_point_cloud = function() return front_lidar_point_cloud end
M._setFrontLidarThread = function(th) front_lidar_thread = th end

end)
if not initOk then
    print('[adas] EXTENSION INIT ERROR: ' .. tostring(initErr))
end
end)()
rawset(_G, 'scripts_driver__assistance__angelo234_extension', M)
rawset(_G, 'laneCenteringPrevEnableElectrics', nil)
rawset(_G, 'autopilotPrevEnableElectrics', nil)
-- End IIFE --

return M
