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
  if not core_input_actions then return end
  local actions_tbl = core_input_actions.getActiveActions()
  if not actions_tbl then return end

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
    toggle_auto_park = { title="Toggle Auto Park Assist", desc="Starts or aborts automatic parking", order=213, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleAutoParkAssist()", source="mod/json" },
    cycle_driving_profile = { title="Cycle Driving Profile", desc="Cycle through Comfort, Sport, Eco, Custom", order=214, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.cycleDrivingProfile()", source="mod/json" },
    toggle_overtake = { title="Toggle Overtake Assist", desc="Initiates or aborts automatic overtaking maneuver", order=215, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleOvertake()", source="mod/json" },
    toggle_auto_headlight = { title="Toggle Auto Headlight Dimming", desc="Turns on or off Automatic Headlight Dimming", order=216, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleAutoHeadlightSystem()", source="mod/json" },
    toggle_lca_sound = { title="Toggle Lane Centering Sound", desc="Turns the Lane Centering Assist warning/activation sounds on or off", order=217, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.toggleLaneCenteringSound()", source="mod/json" },
    inc_autopilot_speed = { title="Autopilot Speed +", desc="Raises the Autopilot target speed (above the speed limit)", order=218, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeAutopilotSpeed(5)", source="mod/json" },
    dec_autopilot_speed = { title="Autopilot Speed -", desc="Lowers the Autopilot target speed (0 = back to speed limit)", order=219, cat="vehicle", ctx="tlua", onDown="scripts_driver__assistance__angelo234_extension.changeAutopilotSpeed(-5)", source="mod/json" },
}

  local dirty = false
  for name, def in pairs(our_actions) do
    if not actions_tbl[name] then
      actions_tbl[name] = def
      dirty = true
    end
  end

  if dirty then
    -- Clear the normal actions cache so the JSON file is also re-read for other consumers
    if core_input_actions.onFileChanged then
      core_input_actions.onFileChanged("/lua/ge/extensions/core/input/actions/input_actions_driver_assistance_angelo234.json")
    end
    -- Force bindings to re-process against the updated action table
    if core_input_bindings and core_input_bindings.onFileChanged then
      core_input_bindings.onFileChanged("/settings/inputmaps/keyboard.diff")
    end
  end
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
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', true)
      input.setAllowedInputSource('steering', 'local', true)
      input.setAllowedInputSource('throttle', nil)
      input.setAllowedInputSource('brake', nil)
      input.setAllowedInputSource('parkingbrake', nil)
      input.setAllowedInputSource('throttle', 'local', true)
      input.setAllowedInputSource('brake', 'local', true)
      input.setAllowedInputSource('parkingbrake', 'local', true)
    end
  ]]

local lane_centering_ai_manual_refresh_command = [[
    if ai then
      if ai.setParameters then
        ai.setParameters({enableElectrics = false})
      end
      ai.setSpeedMode('set')
      ai.driveInLane('on')
      ai.setAvoidCars('off')
    end
    if input and input.setAllowedInputSource then
      input.setAllowedInputSource('steering', 'ai', true)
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
      ai.setAvoidCars('off')
      ai.setTarget(%q)
    end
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
      ai.setAvoidCars('off')
      ai.setTarget(%q)
    end
  ]]

local autopilot_disable_command = [[
    local prevEnableElectrics = autopilotPrevEnableElectrics
    autopilotPrevEnableElectrics = nil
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
  local command = nil
  if use_speed_control then
    command = string.format(lane_centering_ai_speed_enable_template, target_speed or 0)
  else
    command = lane_centering_ai_manual_enable_command
  end
  veh:queueLuaCommand(command)
end

local function queueLaneCenteringAiDisable(veh)
  local command = [[
    local prevEnableElectrics = laneCenteringPrevEnableElectrics
    laneCenteringPrevEnableElectrics = nil
    if ai then
      if prevEnableElectrics == nil then
        prevEnableElectrics = true
      end
      if ai.setParameters then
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
  veh:queueLuaCommand(command)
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
    local target_speed, use_speed_control = determineLaneCenteringTargetSpeed(veh)
    queueLaneCenteringAiEnable(veh, target_speed, use_speed_control)
    lane_centering_ai_active = true
    lane_centering_ai_uses_speed_control = use_speed_control and true or false
    lane_centering_ai_last_speed = use_speed_control and target_speed or nil
    lane_centering_ai_refresh_timer = 0
    rawset(_G, 'lane_centering_ai_mode_active_angelo234', true)
    if lane_centering_ai_uses_speed_control then
      rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', true)
    else
      rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', nil)
    end
  else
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
  if not lane_centering_ai_active or not lane_centering_assist_on or not veh then
    lane_centering_ai_refresh_timer = 0
    return
  end

  lane_centering_ai_refresh_timer = lane_centering_ai_refresh_timer + (dt or 0)

  local target_speed, use_speed_control = determineLaneCenteringTargetSpeed(veh)

  if (use_speed_control and not lane_centering_ai_uses_speed_control)
    or (not use_speed_control and lane_centering_ai_uses_speed_control) then
    queueLaneCenteringAiEnable(veh, target_speed, use_speed_control)
    lane_centering_ai_uses_speed_control = use_speed_control and true or false
    lane_centering_ai_last_speed = use_speed_control and target_speed or nil
    if lane_centering_ai_uses_speed_control then
      rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', true)
    else
      rawset(_G, 'lane_centering_ai_speed_control_active_angelo234', nil)
    end
    lane_centering_ai_refresh_timer = 0
    return
  end

  if not use_speed_control then
    lane_centering_ai_last_speed = nil
    if lane_centering_ai_refresh_timer >= 0.5 then
      veh:queueLuaCommand(lane_centering_ai_manual_refresh_command)
      lane_centering_ai_refresh_timer = 0
    end
    return
  end

  if lane_centering_ai_last_speed == nil then
    lane_centering_ai_last_speed = target_speed
  end

  local speed_delta = math.abs((target_speed or 0) - (lane_centering_ai_last_speed or 0))

  if speed_delta > 0.25 or lane_centering_ai_refresh_timer >= 0.5 then
    veh:queueLuaCommand(string.format(lane_centering_ai_speed_refresh_template, target_speed or 0))
    lane_centering_ai_last_speed = target_speed
    lane_centering_ai_refresh_timer = 0
  end
end

local function setLaneCenteringAssistActive(active, reason)
  if active and autopilot_system_on then
    if reason == 'user_toggle' or not lane_centering_autopilot_block_notified then
      ui_message("Lane Centering Assist unavailable: Autopilot active")
      lane_centering_autopilot_block_notified = true
    end
    return
  end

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

local function queueAutopilotEnable(veh, target)
  if not veh then return end
  veh:queueLuaCommand(string.format(autopilot_enable_template, target))
end

local function queueAutopilotDisable(veh)
  if not veh then return end
  veh:queueLuaCommand(autopilot_disable_command)
end

local function queueAutopilotRetarget(veh, target)
  if not veh then return end
  veh:queueLuaCommand(string.format(autopilot_retarget_template, target))
end

-- Autopilot target-speed cap: nil maxSpeed = follow the speed limit
-- ('legal'); a value switches the AI to 'set' mode at that speed, which may
-- exceed the limit (requested on the forum). Stored on autopilot_state to
-- avoid new chunk locals (200-local limit).
autopilot_state.speed_template = [[
    if ai then
      ai.setSpeedMode(%q)
      if %f > 0 then ai.setSpeed(%f) end
    end
  ]]

autopilot_state.applySpeed = function(veh)
  if not veh then return end
  local mode = autopilot_state.maxSpeed and 'set' or 'legal'
  local speed = autopilot_state.maxSpeed or 0
  if autopilot_state.appliedSpeedMode == mode
    and math.abs((autopilot_state.appliedSpeed or 0) - speed) <= 0.01 then
    return
  end
  veh:queueLuaCommand(string.format(autopilot_state.speed_template, mode, speed, speed))
  autopilot_state.appliedSpeedMode = mode
  autopilot_state.appliedSpeed = speed
end

local function autopilotEngage(target, announce)
  local veh = be:getPlayerVehicle(0)
  if not veh then return false end
  queueAutopilotEnable(veh, target)
  autopilot_system_on = true
  autopilot_ai_active = true
  autopilot_current_target = target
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
      queueAutopilotDisable(veh)
    end
  end
  autopilot_system_on = false
  autopilot_ai_active = false
  autopilot_current_target = nil
  lane_centering_autopilot_block_notified = false
  rawset(_G, 'autopilot_mode_active_angelo234', nil)
  if message then
    ui_message(message)
  end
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
  if not autopilotHasNavigationTarget() then
    autopilot_state.disengage("Autopilot disengaged: destination cleared")
    return
  end
  local target = getAutopilotRouteTarget()
  if not target then
    autopilot_state.disengage("Autopilot disengaged: unable to resolve route")
    return
  end

  -- Safety net: the game AI plans a sustained reverse when it feels blocked
  -- (e.g. AEB holding the car against queued traffic while the AI keeps
  -- throttling towards its target). Autopilot must never reverse
  -- indefinitely, so disengage instead.
  local props = extra_utils.getVehicleProperties(veh)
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

  if autopilot_state.applySpeed then
    autopilot_state.applySpeed(veh)
  end

  if target ~= autopilot_current_target then
    queueAutopilotRetarget(veh, target)
    autopilot_current_target = target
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

  if lane_centering_assist_on or lane_centering_ai_active then
    ui_message("Autopilot unavailable: Lane Centering Assist active")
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

  if not autopilotEngage(target, "Autopilot engaged") then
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

-- Toggle Auto Park Assist
M.toggleAutoParkAssist = function()
  if not extra_utils.getPart("auto_park_assist_angelo234") then return end
  if M._park.isActive() then
    M._park.abort()
    M._park_enabled = false
    ui_message("Auto Park Assist aborted")
  else
    M._park_enabled = true
    local veh = be:getPlayerVehicle(0)
    if veh then
      M._park.startScanning(veh)
      ui_message("Auto Park Assist: scanning...")
    end
  end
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
    obstacle_aeb_active = obstacle_aeb_system_on or false,
    tsr_active = extra_utils.getPart("traffic_sign_recognition_angelo234") and M._tsr_enabled or false,
    evasive_steering_active = extra_utils.getPart("evasive_steering_angelo234") and M._evasive_enabled or false,
    auto_park_active = M._park.isActive() or false,
    auto_park_state = M._park.getState() or "idle",
    auto_park_status = M._park.getStatusText() or "",
    driving_profile = M._dp.getProfileLabel(M._driving_profile),
    driving_profile_name = M._driving_profile,
  }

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
    status.lane_offset = lc_data.offset
    status.lane_heading = lc_data.heading
    status.lane_width = lc_data.lane_width
    status.on_road = lc_data.on_road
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

  -- Road preview waypoints (sampled along the road ahead for curvature rendering)
  if veh_props and extra_utils.getWaypointStartEndAdvanced and extra_utils.getGraphLinks then
    local preview = {}
    local seg = extra_utils.getWaypointStartEndAdvanced(veh_props, veh_props, veh_props.front_pos, nil)
    if seg and seg.start_wp and seg.end_wp then
      -- Walk the road graph ahead by following links
      local visited = {}
      local points = {}
      local current_wp = seg.end_wp
      local prev_wp = seg.start_wp
      local steps = 0
      local max_steps = 8

      -- Add the two current waypoint positions first
      if seg.start_wp_pos then
        table.insert(points, seg.start_wp_pos)
      end
      if seg.end_wp_pos then
        table.insert(points, seg.end_wp_pos)
      end

      -- Walk the graph forward
      while steps < max_steps and current_wp and not visited[current_wp] do
        visited[current_wp] = true
        local links = extra_utils.getGraphLinks(current_wp)
        if not links then break end
        local next_wp = nil
        for neighbor, _ in pairs(links) do
          if neighbor ~= prev_wp then
            local link_data = extra_utils.getGraphLinkData(current_wp, neighbor)
            if link_data and link_data.oneWay ~= 0 then
              next_wp = neighbor
              break
            end
          end
        end
        if not next_wp then break end
        local node = extra_utils.getMapNode(next_wp)
        if not node then break end
        -- node may be a table {pos=vec3,...} or a raw cdata vec3
        local node_pos = (type(node) == "table" and node.pos) or node
        table.insert(points, node_pos)
        prev_wp = current_wp
        current_wp = next_wp
        steps = steps + 1
      end

      -- Convert points to local coordinates
      for _, pt in ipairs(points) do
        -- pt may be a cdata vec3 or a node table with .pos field
        local vec = (type(pt) == "table" and pt.pos) or pt
        local rel = vec - veh_props.front_pos
        local local_x = rel:dot(veh_props.dir_right)
        local local_y = rel:dot(veh_props.dir)
        if local_y > 0 then
          table.insert(preview, { x = local_x, y = local_y })
        end
      end
    end
    status.road_preview = #preview > 0 and preview or nil

    -- Traffic light detection (scan for traffic light objects ahead)
    local lights = {}
    local my_pos = veh_props.center_pos
    local look_ahead = veh_props.dir * 100
    for i = 0, be:getObjectCount() - 1 do
      local obj = be:getObject(i)
      if obj and obj:getJBeamFilename() then
        local name = obj:getJBeamFilename():lower()
        if name:find("traffic_light") or name:find("trafficlight") or name:find("traffic-light") then
          local obj_pos = obj:getPosition()
          if obj_pos then
            local rel = obj_pos - my_pos
            local dist = rel:length()
            if dist < 100 then
              local local_y = rel:dot(veh_props.dir)
              if local_y > -5 and local_y < 80 then
                local local_x = rel:dot(veh_props.dir_right)
                local r = 0; local g = 0; local b = 1
                local has_light = obj:getElectrics()
                if has_light then
                  local state_val = has_light.light_state or 0
                  if state_val == 1 then r = 1; g = 0; b = 0
                  elseif state_val == 2 then r = 1; g = 1; b = 0
                  else r = 0; g = 1; b = 0 end
                end
                table.insert(lights, {
                  x = local_x, y = local_y, dist = dist,
                  r = r, g = g, b = b
                })
              end
            end
          end
        end
      end
    end
    status.traffic_lights = #lights > 0 and lights or nil
  end

  -- LiDAR part detection
  status.has_lidar = extra_utils.getPart("lidar_angelo234") or extra_utils.getPart("lidar_aerial_angelo234") or false

  -- Nearby vehicles for UI visualization
  if veh_props then
    local my_pos = veh_props.center_pos
    local my_dir = veh_props.dir
    local my_right = veh_props.dir_right
    local nearby = {}
    local search_radius = 80
    for i = 0, be:getObjectCount() - 1 do
      local other = be:getObject(i)
      if other and other:getID() ~= veh:getID() and other:getJBeamFilename() ~= "unicycle" then
        local other_props = extra_utils.getVehicleProperties(other)
        if other_props and not extra_utils.isVehicleGhost(other, other_props) then
          local rel = other_props.center_pos - my_pos
          local dist = rel:length()
          if dist < search_radius then
            local local_x = rel:dot(my_right)
            local local_y = rel:dot(my_dir)
            local other_speed_kmh = other_props.speed * 3.6
            -- Heading: dot product of other's direction with forward (1=same, -1=opposite)
            local heading_dot = my_dir:dot(other_props.dir)
            table.insert(nearby, {
              x = local_x,
              y = local_y,
              speed = other_speed_kmh,
              heading = heading_dot,
              id = other_props.id
            })
          end
        end
      end
    end
    status.nearby_vehicles = nearby
  end

  return status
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
    local driver = 0
    if input.lastInputs and input.lastInputs["local"] and input.lastInputs["local"].steering ~= nil then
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
    gear = _ev.gear, reverse = _ev.reverse, dseColor = _ev.dseColor,
    steering_input = _ev.steering_input, lights_state = _ev.lights_state,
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
  if my_veh == nil then return end

  local ready = getAllVehiclesPropertiesFromVELua(my_veh, dt)
  --If Vehicle Lua data is nil then return
  if not ready then return end

  --Process data gathered from Vehicle Lua to be usable in our context
  processVELuaData()

  if front_lidar_thread and coroutine.status(front_lidar_thread) ~= "dead" then
    coroutine.resume(front_lidar_thread, dt, my_veh)
  end

  if not be:getEnabled() or not system_params then return end

  local veh_props = extra_utils.getVehicleProperties(my_veh)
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

          --Update Lane Centering Assist System
          lane_centering_system.update(
            timers.other_systems * 2,
            my_veh,
            system_params,
            lane_centering_assist_on
          )

          local lane_centering_state = lane_centering_system.getLaneData()
          local lane_centering_status = lane_centering_state and lane_centering_state.status or nil
          local assist_active = lane_centering_status and lane_centering_status.active

          if lane_centering_assist_on and assist_active then
            if not lane_centering_ai_active then
              applyLaneCenteringAiState(true, 'refresh')
            end
            refreshLaneCenteringAiState(timers.other_systems * 2, my_veh)
          elseif lane_centering_ai_active then
            applyLaneCenteringAiState(false, 'sync')
          end

          -- Update Overtake Assist (uses LCAS + ACC data)
          if lane_centering_assist_on and assist_active and M._overtake_enabled then
            M._overtakeAssist.update(
              timers.other_systems * 2,
              my_veh,
              veh_props,
              lane_centering_system,
              system_params and system_params.overtake_params
            )
          elseif M._overtakeAssist.isActive() then
            M._overtakeAssist.reset()
          end

        phase = 0
      end

      timers.other_systems = 0
    end
  end

  --Update at 10 Hz
  if timers.hsa_system >= 0.1 then
    --Update Hill Start Assist System
    if extra_utils.getPart("hill_start_assist_angelo234") then
      hsa_system.update(timers.hsa_system, my_veh)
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

  -- Update Auto Park Assist
  if extra_utils.getPart("auto_park_assist_angelo234") and M._park_enabled then
    local park_steer, park_status = M._park.update(dt, my_veh, veh_props)
    if math.abs(park_steer) > 0.01 then
      my_veh:queueLuaCommand(string.format("electrics.values.steeringOverride = %.6f", park_steer))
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
    -- Some vehicle APIs expose color via a "color" field rather than a getter.
    -- Fall back to veh:getColor() when available for older versions.
    local c = veh.color or (veh.getColor and veh:getColor())
    if c then
      local r = c.x or c.r or 1
      local g = c.y or c.g or 1
      local b = c.z or c.b or 1
      return {r = r * 255, g = g * 255, b = b * 255}
    end
  end
  return {r = 255, g = 255, b = 255}
end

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
