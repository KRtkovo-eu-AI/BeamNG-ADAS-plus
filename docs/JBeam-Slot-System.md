# ADAS+ JBeam Slot System Documentation

> **Version:** 3.00 | **Last Updated:** 2026-12-14 (slots2 migration for BeamNG 0.40)

This document describes how the ADAS+ mod integrates with BeamNG's part slot system, how to install ADAS systems on vehicles, and how to create custom vehicle configs.

---

## Overview

ADAS+ uses BeamNG's **slot system** to attach electronic control units (ECUs) and sensors to vehicles. Each ADAS feature is a separate JBeam part that plugs into a slot hierarchy. The top-level slot is a replacement for the **license plate design** slot (`licenseplate_design_2_1`).

## Slot Hierarchy

```
┌──────────────────────────────────────────────────┐
│ licenseplate_design_2_1                          │
│ (Driver Assistance System Plus - Main Slot)      │
├──────────────────────────────────────────────────┤
│ ├─ forward_collision_mitigation_angelo234        │
│ ├─ reverse_collision_mitigation_angelo234        │
│ ├─ obstacle_collision_mitigation_angelo234       │
│ │   ├─ lidar_angelo234                           │
│ │   ├─ obstacle_aeb_angelo234                    │
│ │   ├─ lane_centering_assist_system_angelo234    │
│ │   ├─ autopilot_angelo234                       │
│ │   ├─ auto_park_assist_angelo234  (NEW)         │
│ │   └─ evasive_steering_angelo234  (NEW)         │
│ ├─ backup_cam_angelo234                          │
│ ├─ acc_angelo234                                 │
│ ├─ hill_start_assist_angelo234                   │
│ ├─ auto_headlight_angelo234                      │
│ └─ traffic_sign_recognition_angelo234  (NEW)     │
└──────────────────────────────────────────────────┘
```

### Part Hierarchy Rules

1. **Main slot** (`driver_assistance_angelo234_mainslot`) must be installed first — it replaces the license plate design.
2. **Child slots** are listed in the `"slots2"` array of their parent JBeam definition.
3. **Nested slots** allow feature grouping: `obstacle_collision_mitigation_angelo234` is a parent that contains LiDAR, AEB, Lane Centering, Autopilot, Auto Park, and Evasive Steering.
4. **Sibling parts** (e.g., `acc_angelo234` and `forward_collision_mitigation_angelo234`) are independent and can be installed/uninstalled separately.

## Creating Vehicle Configs with ADAS

### Method 1: Use Included Configs

The mod ships with pre-configured vehicle variants postfixed with `"w/ ADAS"` or `"_adas"`:
- `Etk856td_A_adas.pc`
- `Etk856ttsport_M_adas.pc`
- `City_adas.pc`

### Method 2: Manual Installation via Vehicle Customization UI

1. Open the Vehicle Customization UI.
2. Click on the **License Plate Design** slot.
3. Find **"Driver Assistance System Plus"** and install it.
4. Navigate into the installed part to enable sub-systems.

### Method 3: Add ADAS to Any Vehicle Config

Create or edit a `.pc` file for the target vehicle:

```json
{
  "vars": {
    "licenseplate_design_2_1": "driver_assistance_angelo234_mainslot"
  }
}
```

To auto-install specific sub-systems:

```json
{
  "vars": {
    "licenseplate_design_2_1": "driver_assistance_angelo234_mainslot",
    "acc_angelo234": "acc_angelo234",
    "forward_collision_mitigation_angelo234": "forward_collision_mitigation_angelo234",
    "reverse_collision_mitigation_angelo234": "reverse_collision_mitigation_angelo234",
    "obstacle_collision_mitigation_angelo234": "obstacle_collision_mitigation_angelo234",
    "lidar_angelo234": "lidar_angelo234",
    "obstacle_aeb_angelo234": "obstacle_aeb_angelo234",
    "lane_centering_assist_system_angelo234": "lane_centering_assist_system_angelo234",
    "autopilot_angelo234": "autopilot_angelo234",
    "backup_cam_angelo234": "backup_cam_angelo234",
    "hill_start_assist_angelo234": "hill_start_assist_angelo234",
    "auto_headlight_angelo234": "auto_headlight_angelo234",
    "auto_park_assist_angelo234": "auto_park_assist_angelo234",
    "evasive_steering_angelo234": "evasive_steering_angelo234",
    "traffic_sign_recognition_angelo234": "traffic_sign_recognition_angelo234"
  }
}
```

## Adding a New ADAS Part

### 1. Create the JBeam File

Create `vehicles/common/<part_name>.jbeam`:

```json
{
  "<part_name>": {
    "information": {
      "authors": "YourName",
      "name": "Human-Readable Part Name",
      "value": 250
    },
    "slotType": "<part_name>"
  }
}
```

### 2. Add to Parent Slot

Edit the parent JBeam's `"slots2"` array (the slot format used by BeamNG
0.40+; the legacy v1 `"slots"` format is still converted by the game, but
new parts must use slots2):

```json
"slots2": [
  ["name", "allowTypes", "denyTypes", "default", "description"],
  ["<part_name>", ["<part_name>"], [], "<part_name>", "Description"],
  ...
]
```

`getPart()` in `extraUtils.lua` resolves installed parts from all of the
structures the current slot system maintains (`vdata.activePartsData`,
`vdata.activeParts`, `vdata.slotPartMap`, `config.parts` and
`config.partsTree`), so detection keeps working whether the vehicle was
spawned from a flat `.pc` parts map or from a partsTree produced by the
vehicle configurator. Do not gate systems on `activePartsData` alone.

### 3. Register in Lua

Check for the part in your Lua module:

```lua
local function hasMyPart()
  return extra_utils.getPart("<part_name>")
end
```

### 4. Add Lua Module

Create `scripts/driver_assistance_angelo234/<mySystem>.lua` with an `M.update(dt, veh, ...)` function and wire it into `extension.lua`'s `onUpdate()` loop.

## Slot Type Compatibility

| Slot Type | Used By | Notes |
|-----------|---------|-------|
| `licenseplate_design_2_1` | Main ADAS slot | Replaces license plate design |
| `acc_angelo234` | Adaptive Cruise Control | Independent child |
| `forward_collision_mitigation_angelo234` | Forward AEB/FCW | Independent child |
| `reverse_collision_mitigation_angelo234` | Reverse AEB/Parking | Independent child |
| `obstacle_collision_mitigation_angelo234` | Self-driving Assist parent | Contains sub-slots |
| `lidar_angelo234` | 12-phase LiDAR | Child of obstacle_collision_mitigation |
| `lidar_aerial_angelo234` | Airborne Survey LiDAR | Child of obstacle_collision_mitigation |
| `obstacle_aeb_angelo234` | Obstacle AEB | Child of obstacle_collision_mitigation |
| `lane_centering_assist_system_angelo234` | Lane Centering | Child of obstacle_collision_mitigation |
| `autopilot_angelo234` | Autopilot | Child of obstacle_collision_mitigation |
| `auto_park_assist_angelo234` | Auto Park Assist | Child of obstacle_collision_mitigation |
| `evasive_steering_angelo234` | Evasive Steering | Child of obstacle_collision_mitigation |
| `backup_cam_angelo234` | Back-up Camera | Independent child |
| `hill_start_assist_angelo234` | Hill Start Assist | Independent child |
| `auto_headlight_angelo234` | Auto Headlight Dimming | Independent child |
| `traffic_sign_recognition_angelo234` | Traffic Sign Recognition | Independent child |

## Vehicle Parameter Files

Each vehicle can have custom ADAS parameters in `vehicles/<vehicle_name>/parameters.lua`. If this file doesn't exist, defaults from `vehicles/common/parameters.lua` are used.

### Creating Vehicle-Specific Parameters

```lua
local M = {}

M.gravity = 9.81
M.fwd_friction_coeff = 0.85
M.rev_friction_coeff = 0.8
M.max_steer_radius = 4.3
M.min_steer_radius = 3.1

M.fwd_aeb_params = {
  -- Override only what you need; missing fields use defaults
  sensor_max_distance = 80,
  braking_time_leeway = 1.8,
}

-- Copy remaining fields from vehicles/common/parameters.lua
-- as needed, or just set the fields you want to override.

return M
```

## Part Value / Cost System

Each part has a `value` field that represents its in-game cost:

| Part | Value |
|------|-------|
| Main ADAS System | 1000 |
| Forward Collision Mitigation | 250 |
| Reverse Collision Mitigation | 250 |
| Obstacle Collision Mitigation | 250 |
| LiDAR | 350 |
| Lane Centering Assist | 250 |
| Autopilot | 500 |
| Adaptive Cruise Control | 250 |
| Back-up Camera | 150 |
| Hill Start Assist | 100 |
| Auto Headlight Dimming | 100 |
| Traffic Sign Recognition | 200 |
| Auto Park Assist | 400 |
| Evasive Steering Assist | 300 |

## Vehicle Config Templates

### Basic ADAS Setup

Simple front/rear collision mitigation only:

```json
{
  "vars": {
    "licenseplate_design_2_1": "driver_assistance_angelo234_mainslot",
    "forward_collision_mitigation_angelo234": "forward_collision_mitigation_angelo234",
    "reverse_collision_mitigation_angelo234": "reverse_collision_mitigation_angelo234"
  }
}
```

### Full Tesla-Style Autopilot Setup

All systems enabled:

```json
{
  "vars": {
    "licenseplate_design_2_1": "driver_assistance_angelo234_mainslot",
    "acc_angelo234": "acc_angelo234",
    "forward_collision_mitigation_angelo234": "forward_collision_mitigation_angelo234",
    "reverse_collision_mitigation_angelo234": "reverse_collision_mitigation_angelo234",
    "obstacle_collision_mitigation_angelo234": "obstacle_collision_mitigation_angelo234",
    "lidar_angelo234": "lidar_angelo234",
    "obstacle_aeb_angelo234": "obstacle_aeb_angelo234",
    "lane_centering_assist_system_angelo234": "lane_centering_assist_system_angelo234",
    "autopilot_angelo234": "autopilot_angelo234",
    "auto_park_assist_angelo234": "auto_park_assist_angelo234",
    "evasive_steering_angelo234": "evasive_steering_angelo234",
    "traffic_sign_recognition_angelo234": "traffic_sign_recognition_angelo234",
    "auto_headlight_angelo234": "auto_headlight_angelo234",
    "hill_start_assist_angelo234": "hill_start_assist_angelo234",
    "backup_cam_angelo234": "backup_cam_angelo234"
  }
}
```
