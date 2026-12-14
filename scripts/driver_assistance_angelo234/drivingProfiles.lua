-- Driving Mode Profiles
-- Predefined profiles (Comfort, Sport, Eco, Custom) that adjust
-- ADAS behavior parameters to match different driving styles.
--
-- Each profile defines a complete set of tuning overrides that are
-- merged into the system parameters at runtime.

local M = {}

local logger = require('scripts/driver_assistance_angelo234/logger')

-- Profile definitions: each contains overrides for various subsystems
local PROFILES = {
  comfort = {
    label = "Comfort",
    description = "Smooth, relaxed driving with earlier interventions",
    icon = "comfort",
    fwd_aeb_params = {
      braking_time_leeway = 2.0,
      braking_distance_leeway = 12,
      high_speed_braking_time_leeway = 0.8,
    },
    rev_aeb_params = {
      sensor_max_distance = 12,
    },
    acc_params = {
      target_acceleration = 1.8,
      following_time = 1.5,
      speed_pid_kp = 0.15,
      speed_pid_ki = 1.5,
      dist_pid_kp = 0.04,
      dist_pid_ki = 1.5,
      curve_speed_factor = 0.7,      -- slow more for curves
      curve_lookahead = 3.0,          -- look further ahead
    },
    lane_centering_params = {
      steer_kp = 0.22,
      steer_ki = 0.02,
      steer_kd = 0.075,
      heading_kp = 0.40,
      steer_limit = 0.075,
      steer_hard_limit = 0.085,
      steer_output_rate = 0.27,
      steer_release_rate = 0.75,
      steer_smoothing = 0.17,
      warning_ratio = 0.85,
    },
    obstacle_aeb_params = {
      obstacle_brake_acc_factor = 0.6,
      high_speed_braking_time_leeway = 0.8,
    },
  },

  sport = {
    label = "Sport",
    description = "Dynamic driving with later interventions and quicker response",
    icon = "sport",
    fwd_aeb_params = {
      braking_time_leeway = 1.0,
      braking_distance_leeway = 5,
      high_speed_braking_time_leeway = 0.3,
    },
    rev_aeb_params = {
      sensor_max_distance = 18,
    },
    acc_params = {
      target_acceleration = 3.5,
      following_time = 0.8,
      speed_pid_kp = 0.3,
      speed_pid_ki = 2.5,
      dist_pid_kp = 0.08,
      dist_pid_ki = 2.0,
      curve_speed_factor = 0.4,      -- maintain more speed through curves
      curve_lookahead = 1.5,
    },
    lane_centering_params = {
      steer_kp = 0.28,
      steer_ki = 0.025,
      steer_kd = 0.09,
      heading_kp = 0.48,
      steer_limit = 0.085,
      steer_hard_limit = 0.09,
      steer_output_rate = 0.32,
      steer_release_rate = 0.8,
      steer_smoothing = 0.13,
      warning_ratio = 0.70,
    },
    obstacle_aeb_params = {
      obstacle_brake_acc_factor = 0.85,
      high_speed_braking_time_leeway = 0.3,
    },
  },

  eco = {
    label = "Eco",
    description = "Fuel-efficient driving with gentler acceleration and earlier coasting",
    icon = "eco",
    fwd_aeb_params = {
      braking_time_leeway = 1.8,
      braking_distance_leeway = 10,
      high_speed_braking_time_leeway = 0.6,
    },
    rev_aeb_params = {
      sensor_max_distance = 14,
    },
    acc_params = {
      target_acceleration = 1.2,
      following_time = 2.0,
      speed_pid_kp = 0.12,
      speed_pid_ki = 1.2,
      dist_pid_kp = 0.03,
      dist_pid_ki = 1.0,
      curve_speed_factor = 0.6,
      curve_lookahead = 2.5,
    },
    lane_centering_params = {
      steer_kp = 0.21,
      steer_ki = 0.02,
      steer_kd = 0.075,
      heading_kp = 0.40,
      steer_limit = 0.075,
      steer_hard_limit = 0.085,
      steer_output_rate = 0.25,
      steer_release_rate = 0.75,
      steer_smoothing = 0.18,
      warning_ratio = 0.80,
    },
    obstacle_aeb_params = {
      obstacle_brake_acc_factor = 0.65,
      high_speed_braking_time_leeway = 0.5,
    },
  },

  custom = {
    label = "Custom",
    description = "User-defined settings (configured via UI)",
    icon = "custom",
    -- Custom profile starts with comfort defaults, user can edit
    fwd_aeb_params = {},
    rev_aeb_params = {},
    acc_params = {},
    lane_centering_params = {},
    obstacle_aeb_params = {},
  },
}

local current_profile = "comfort"
local profile_applied = false

-- Maps profile names to their param overrides
local function getDefaults(profile_name)
  return PROFILES[profile_name] or PROFILES.comfort
end

-- Apply a profile's ACC parameters to the ACC system module
local function applyACCParams(acc_params)
  if not acc_params then return end
  -- The ACC system reads these from globals; we set them directly
  if acc_params.target_acceleration then
    rawset(_G, 'profile_acc_target_acceleration_angelo234', acc_params.target_acceleration)
  end
  if acc_params.following_time then
    rawset(_G, 'profile_acc_following_time_angelo234', acc_params.following_time)
  end
  if acc_params.curve_speed_factor then
    rawset(_G, 'profile_curve_speed_factor_angelo234', acc_params.curve_speed_factor)
  end
  if acc_params.curve_lookahead then
    rawset(_G, 'profile_curve_lookahead_angelo234', acc_params.curve_lookahead)
  end
end

-- Get profile display name
function M.getProfileLabel(profile_name)
  local p = PROFILES[profile_name]
  return p and p.label or "Unknown"
end

-- Get profile description
function M.getProfileDescription(profile_name)
  local p = PROFILES[profile_name]
  return p and p.description or ""
end

-- Get profile icon ID
function M.getProfileIcon(profile_name)
  local p = PROFILES[profile_name]
  return p and p.icon or "custom"
end

-- Apply a named profile
function M.setProfile(name)
  if not PROFILES[name] then
    logger.log('W', 'profiles', string.format('Unknown profile: %s', tostring(name)))
    return false
  end

  current_profile = name
  profile_applied = false  -- will be applied on next updateParameters call
  logger.log('I', 'profiles', string.format('Profile set to: %s (%s)', name, PROFILES[name].label))
  return true
end

-- Get current profile name
function M.getProfile()
  return current_profile
end

-- Get the full parameter table for a profile
function M.getProfileParams(name)
  return PROFILES[name]
end

-- Get all available profile names
function M.getAvailableProfiles()
  local names = {}
  for name, _ in pairs(PROFILES) do
    table.insert(names, name)
  end
  return names
end

-- Update custom profile parameters (called from UI)
function M.updateCustomProfile(params)
  if type(params) ~= 'table' then return false end
  PROFILES.custom = {
    label = "Custom",
    description = "User-defined settings",
    icon = "custom",
    fwd_aeb_params = params.fwd_aeb_params or {},
    rev_aeb_params = params.rev_aeb_params or {},
    acc_params = params.acc_params or {},
    lane_centering_params = params.lane_centering_params or {},
    obstacle_aeb_params = params.obstacle_aeb_params or {},
  }
  if current_profile == 'custom' then
    profile_applied = false
  end
  return true
end

-- Apply the current profile's parameters to the running system.
-- Called from extension.lua's update loop and when profile changes.
function M.applyCurrentProfile(base_params)
  local profile = PROFILES[current_profile]
  if not profile then return base_params end

  -- Deep-merge profile overrides into base params
  local merged = {}

  -- Copy base params
  if base_params then
    for k, v in pairs(base_params) do
      merged[k] = v
    end
  end

  -- Override with profile values where they exist
  for category, overrides in pairs(profile) do
    if type(overrides) == 'table' and base_params and base_params[category] then
      for k, v in pairs(overrides) do
        merged[category] = merged[category] or {}
        merged[category][k] = v
      end
    end
  end

  -- Apply ACC-specific params globally
  applyACCParams(profile.acc_params or {})
  profile_applied = true

  return merged
end

-- Reset to defaults
function M.reset()
  current_profile = "comfort"
  profile_applied = false
end

return M
