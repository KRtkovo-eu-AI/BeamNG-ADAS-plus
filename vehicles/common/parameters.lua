local M = {}

M.gravity = 9.81
M.fwd_friction_coeff = 0.85
M.rev_friction_coeff = 0.8
M.max_steer_radius = 4.3
M.min_steer_radius = 3.1

M.fwd_aeb_params = {
    min_speed = 2.78,
    brake_till_stop_speed = 5,
    apply_parking_brake_speed = 16.7,
    braking_time_leeway = 1.5,
    braking_distance_leeway = 8,

    vehicle_relative_speed_threshold = 1.0,
    obstacle_brake_acc_factor = 0.7,

    vehicle_search_radius = 200,
    
    min_distance_from_car = 1,
    lateral_acc_to_avoid_collision = 0.15,
    
    parking_sensor_rel_height = -0.5,
    num_of_sensors = 9,
    sensors_polled_per_iteration = 1,
    sensor_offset_forward = 0.0,
    sensor_max_distance = 60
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
    parking_warning_tone_dist_per_hertz = 2.75,
}

M.rev_cam_params = {
    cam_fov = 120,
    cam_down_angle = 35,
    rel_cam_height = 0.25,
    cam_to_wheel_len = -1,

    parking_lines_params = {
        num_of_lines = 10,
        line_width = 0.05,
        line_length = 2.95,
        perp_line_length = 0.2,
      
        parking_line_offset_long = 0.2,
        parking_line_red_len = 0.2,
        parking_line_yellow_len = 0.6,
        parking_line_green_len = 1.0,
        parking_line_total_len = 0.2 + 0.6 + 1.0
    }
}

M.lane_centering_params = {
    -- Conservative, rate-limited lane keeping. Large direction decisions are
    -- rejected at junctions; the PID only makes small corrections to the
    -- driver's steering input.
    steer_kp = 0.23,
    steer_ki = 0.025,
    steer_kd = 0.08,
    heading_kp = 0.42,
    steer_smoothing = 0.16,
    warning_ratio = 0.8,
    steer_limit = 0.08,
    steer_hard_limit = 0.09,
    steer_output_rate = 0.28,
    steer_release_rate = 0.75,
    override_threshold = 0.2,
    activation_override_grace = 1.0,
    offset_deadzone = 0.002,
    lookahead_base = 22,
    lookahead_min = 120,
    lookahead_speed_gain = 1.6,
    lookahead_max = 220,
    path_segments = 24,
    path_segments_extend = 24,
    path_segments_cap = 160,
    segment_length_hint = 5,
    curve_subdivisions = 6,
    future_dir_distance = 20,
    curvature_samples = 9,
    segment_alignment_weight = 0.7,
    segment_heading_weight = 0.3,
    segment_probe_distance = 6,
    branch_lookahead = 80,
    branch_max_per_node = 3,
    branch_total_cap = 12,
    prev_path_heading_keep = 0.45,
    prefer_straight_min_align = 0.82,
    prefer_straight_gate_penalty = 0.2,
    prefer_straight_fallback_align = 0.82,
    prefer_straight_score_margin = 0.15,
    lane_branch_min_alignment = 0.82,
    lane_branch_check_distance = 36,
    offroad_distance_ratio = 0.65,
    offroad_distance_release_ratio = 0.5,
    offroad_distance_min = 1.5,
    offroad_distance_release_min = 1.0,
    lane_data_grace = 1.0,
    lane_data_hold_extend = 2.8,
    lane_data_hold_max = 7.0,
    lane_hold_recovery_rate = 1.2,
    lane_hold_extend_trigger = 20,
    lane_hold_extend_distance = 55,
    offroad_distance_margin = 0.6,
    offroad_confirm_time = 0.35,
    offroad_release_time = 0.5,
    ai_route_conflict_confirm_time = 0.45,
    ai_route_conflict_release_time = 0.7,
    ai_route_conflict_turn_threshold = 0.3,
    ai_route_conflict_straight_threshold = 0.12,
    default_lane_width = 3.75,
    curvature_feedforward = 0.45,
    assist_weight_gain = 4.0,
    min_active_speed = 40 / 3.6, -- 40 km/h expressed in m/s
    subsystem_min_speed = 2.0, -- m/s; LC-as-Autopilot-subsystem floor (no 40 km/h gate)
    lane_sensor_blend = 0.3,
    lane_sensor_offset_blend = 0.3,
    lane_sensor_width_blend = 0.225,
    lane_sensor_heading_blend = 0.18,
    lane_sensor_future_blend = 0.18,
    lane_sensor_curvature_blend = 0.15,
    lane_sensor_offset_limit = 0.75,
    lane_sensor_width_limit = 1.0,
    lane_sensor_curvature_limit = 0.1,
    lane_offset_smooth = 0.2,
    signal_override_duration = 2.6,
    signal_override_turn_threshold = 0.22,
    signal_override_turn_penalty = 3.0,
    signal_override_block_penalty = 7.5,
    signal_override_bonus = 0.45,
    signal_override_release_threshold = 0.1,
    signal_suppression_cooldown = 0.35,
}

-- Traffic Sign Recognition (TSR) parameters
M.tsr_params = {
    enabled = true,
    update_interval = 1.0,
    warning_enabled = true,
    speed_override_priority = false,  -- if true, TSR speed limit overrides ACC set speed
    overspeed_warning_threshold = 5.0,  -- m/s over limit before warning
}

-- Auto Park Assist parameters
M.auto_park_params = {
    enabled = true,
    scan_speed = 2.78,           -- 10 km/h
    min_parallel_space = 6.0,    -- minimum length for parallel spot
    min_perpendicular_space = 2.8, -- minimum width for perpendicular/angled bay (module uses ego width + 1.1 m clearance)
    max_park_distance = 30,      -- meters to look ahead
    park_speed = 1.39,           -- 5 km/h
    steer_kp = 0.08,
    steer_ki = 0.0,
    steer_kd = 0.15,
    throttle_park = 0.15,
    brake_stop = 0.3,
    override_threshold = 0.4,    -- driver steering override threshold
}

-- Evasive Steering Assist parameters
M.evasive_steering_params = {
    enabled = true,
    steer_magnitude = 0.35,
    ramp_time = 0.15,
    hold_time = 1.0,
    recovery_time = 0.5,
    min_speed = 4.17,            -- 15 km/h
    max_speed = 27.8,            -- 100 km/h
    activation_distance = 8.0,   -- obstacle distance to trigger
    lateral_clearance = 2.0,     -- meters needed on escape side
    side_scan_distance = 15,     -- meters to check side clearance
}

-- Predictive ACC / Curve Speed Adaptation parameters
M.predictive_acc_params = {
    enabled = true,
    lookahead_time = 2.0,
    speed_factor = 0.6,
    yaw_rate_threshold = 0.15,
    speed_reduction_kp = 0.5,
    exit_ramp = 0.3,
}

-- Driving Profile definitions (meta-params for UI)
M.driving_profiles = {
    available = { "comfort", "sport", "eco", "custom" },
    default = "comfort",
}

-- Overtake Assist parameters
M.overtake_params = {
    enabled = true,
    min_overtake_speed = 30,       -- km/h minimum to initiate overtake
    min_speed_diff = 8,            -- km/h speed advantage required
    max_lead_distance = 80,        -- max lead vehicle distance (meters)
    min_lead_distance = 5,         -- min lead vehicle distance (meters)
    signal_duration = 1.5,         -- turn signal before lane change (sec)
    change_duration = 2.5,         -- lane change duration (sec)
    overtake_min_duration = 2.0,   -- minimum time in passing lane
    return_duration = 2.5,         -- return to lane duration (sec)
    lane_check_radius = 65,        -- adjacent lane scan range ahead (meters)
    lane_check_behind = -5,        -- adjacent lane scan range behind (meters)
    safe_gap_ahead = 15,           -- minimum gap ahead in passing lane (meters)
    abort_cooldown = 8.0,          -- time before retry after abort (sec)
}

return M

