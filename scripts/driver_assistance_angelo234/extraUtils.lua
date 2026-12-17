local M = {}

require("lua/common/luaProfiler")
local mapmgr = require("lua/vehicle/mapmgr")

--For efficiency
local max = math.max
local min = math.min
local sin = math.sin
local asin = math.asin
local acos = math.acos
local atan2 = math.atan2
local pi = math.pi
local abs = math.abs
local sqrt = math.sqrt
local floor = math.floor
local ceil = math.ceil
local function clamp(value, low, high)
  if value < low then return low end
  if value > high then return high end
  return value
end

local graph_data
local graph_positions
local graph_radius
local graph_links

local function refreshGraphData()
  graph_data = mapmgr and mapmgr.mapData or graph_data
  if graph_data and graph_data.graph then
    graph_positions = graph_data.positions
    graph_radius = graph_data.radius
    graph_links = graph_data.graph
  else
    graph_positions = nil
    graph_radius = nil
    graph_links = nil
  end
end

local map_nodes = map.getMap().nodes
local findClosestRoad = map.findClosestRoad

refreshGraphData()

local function getRoadRules()
  if mapmgr and mapmgr.rules then
    return mapmgr.rules
  end
  if map and type(map.getRoadRules) == "function" then
    local ok, rules = pcall(map.getRoadRules)
    if ok and type(rules) == "table" then
      return rules
    end
  end
  return nil
end

local function getTrafficSide()
  local rules = getRoadRules()
  if rules and rules.rightHandDrive ~= nil then
    return rules.rightHandDrive and "left" or "right"
  end
  return nil
end

-- Installed-part detection (BeamNG 0.40 slots2/partsTree slot system).
--
-- The legacy single lookup
--   getPlayerVehicleData().vdata.activePartsData[partName]
-- is not reliable on its own any more: depending on how the vehicle was
-- spawned (flat ".pc" parts map, partsTree from the vehicle configurator,
-- cached vehicle bundle, renamed slots2 slots), a chosen part may only be
-- recorded in vdata.slotPartMap / vdata.activeParts / config.partsTree /
-- config.parts. Every ADAS system gates on getPart(), so resolve the
-- installed set from ALL of those sources. The set is cached per
-- vehicle-data table, rebuilt once per frame (beginFrame) and whenever the
-- player vehicle-data table identity changes (vehicle switch / parts
-- respawn) -- a stale set from the previous vehicle must never be reused.
local part_cache = { vehData = nil, set = nil, valid = false, active = false }

local function resolvePlayerVehData()
  local cvm = rawget(_G, 'core_vehicle_manager')
  if type(cvm) ~= 'table' and type(extensions) == 'table' then
    cvm = extensions.core_vehicle_manager
  end
  if type(cvm) ~= 'table' then return nil end
  if type(cvm.getPlayerVehicleData) == 'function' then
    local ok, res = pcall(cvm.getPlayerVehicleData)
    if ok and type(res) == 'table' then return res end
    local ok2, res2 = pcall(cvm.getPlayerVehicleData, cvm)
    if ok2 and type(res2) == 'table' then return res2 end
  end
  local beObj = rawget(_G, 'be')
  if type(cvm.getVehicleData) == 'function' and beObj then
    local ok, id = pcall(function() return beObj:getPlayerVehicleID(0) end)
    if ok and id ~= nil then
      local ok2, res = pcall(function() return cvm.getVehicleData(id) end)
      if ok2 and type(res) == 'table' then return res end
      local ok3, res3 = pcall(cvm.getVehicleData, cvm, id)
      if ok3 and type(res3) == 'table' then return res3 end
    end
  end
  return nil
end

local function addInstalledPart(set, partName, value)
  if type(partName) ~= 'string' or partName == '' or partName == 'none' then return end
  if set[partName] == nil then
    set[partName] = value
    if set[partName] == nil then set[partName] = true end
  end
end

local function collectInstalledParts(vehData)
  local set = {}
  if type(vehData) ~= 'table' then return set end
  local vdata = vehData.vdata or vehData.data or vehData
  if type(vdata) == 'table' then
    local activePartsData = vdata.activePartsData
    if type(activePartsData) == 'table' then
      for key, partData in pairs(activePartsData) do
        addInstalledPart(set, key, partData)
        if type(partData) == 'table' then
          -- NOTE: do not add partData.slotType: lidar_aerial_angelo234 shares
          -- the lidar_angelo234 slotType, and callers rely on telling the
          -- ground and aerial LiDAR variants apart by part name.
          addInstalledPart(set, partData.partName, partData)
        end
      end
    end
    local activeParts = vdata.activeParts
    if type(activeParts) == 'table' then
      for path, partName in pairs(activeParts) do
        addInstalledPart(set, partName, true)
        if type(path) == 'string' then
          -- partPath ends with the chosen part name
          addInstalledPart(set, path:match('([^/]+)$'), true)
        end
      end
    end
    local slotPartMap = vdata.slotPartMap
    if type(slotPartMap) == 'table' then
      for _, partName in pairs(slotPartMap) do
        addInstalledPart(set, partName, true)
      end
    end
  end
  local config = vehData.config
  if type(config) == 'table' then
    local flatParts = config.parts
    if type(flatParts) == 'table' then
      for _, partName in pairs(flatParts) do
        addInstalledPart(set, partName, true)
      end
    end
    local function walkPartsTree(node, depth)
      if type(node) ~= 'table' or depth > 64 then return end
      addInstalledPart(set, node.chosenPartName, true)
      local children = node.children
      if type(children) == 'table' then
        for _, child in pairs(children) do
          walkPartsTree(child, depth + 1)
        end
      end
    end
    walkPartsTree(config.partsTree, 0)
  end
  return set
end

local function invalidatePartCache()
  part_cache.vehData = nil
  part_cache.set = nil
  part_cache.valid = false
end

local function getPart(partName)
  if type(partName) ~= 'string' or partName == '' then return nil end
  local vehData = resolvePlayerVehData()
  if not vehData then
    invalidatePartCache()
    return nil
  end
  if part_cache.valid and part_cache.set ~= nil and part_cache.vehData == vehData then
    return part_cache.set[partName]
  end
  local set = collectInstalledParts(vehData)
  part_cache.vehData = vehData
  part_cache.set = set
  part_cache.valid = true
  return set[partName]
end

local vehs_props_reusing = {}
local motion_state = {}
-- Per-frame ghost verdicts: isVehicleGhost() probes ~13 candidate methods via
-- pcall per call, and it runs per vehicle per system per frame.
local ghost_cache = {}
local current_time = 0
local frame_counter = 0
local MIN_TIME_DELTA = 1e-6

local function beginFrame(dt)
  frame_counter = frame_counter + 1
  part_cache.active = true
  part_cache.valid = false
  if type(dt) ~= 'number' or dt ~= dt then
    dt = 0
  end
  if dt < 0 then
    dt = 0
  end
  current_time = current_time + dt
end

local function updateVehicleMotionState(id, velocity)
  if not id or not velocity then return nil end
  local state = motion_state[id]
  if not state then
    state = {
      last_velocity = vec3(velocity.x, velocity.y, velocity.z),
      world_acceleration = vec3(0, 0, 0),
      timestamp = current_time,
      frame = frame_counter
    }
    motion_state[id] = state
    return state.world_acceleration
  end

  if state.frame == frame_counter then
    return state.world_acceleration
  end

  local dt = current_time - (state.timestamp or current_time)
  local last_velocity = state.last_velocity
  if dt < MIN_TIME_DELTA or dt > 1 then
    state.world_acceleration:set(0, 0, 0)
  else
    state.world_acceleration:set(
      (velocity.x - last_velocity.x) / dt,
      (velocity.y - last_velocity.y) / dt,
      (velocity.z - last_velocity.z) / dt
    )
  end
  last_velocity:set(velocity)
  state.timestamp = current_time
  state.frame = frame_counter

  return state.world_acceleration
end

local function resetVehicleMotionState(id)
  if not id then return end
  motion_state[id] = nil
end

local function resetAllMotionStates()
  motion_state = {}
  vehs_props_reusing = {}
  ghost_cache = {}
  current_time = 0
  frame_counter = 0
  invalidatePartCache()
end

local function safeCallMethod(obj, name)
  if not obj then return nil end
  local fn = obj[name]
  if type(fn) ~= "function" then return nil end
  local ok, res = pcall(fn, obj)
  if ok then return res end
  return nil
end

local function safeCallFunction(fn, ...)
  if type(fn) ~= "function" then return nil end
  local ok, res = pcall(fn, ...)
  if ok then return res end
  return nil
end

local function hasGhostTrait(candidate)
  if not candidate then return false end

  local truthyChecks = {
    "isGhost",
    "getIsGhost",
    "isTrafficGhost",
    "isGhostModeEnabled"
  }

  for _, name in ipairs(truthyChecks) do
    local res = safeCallMethod(candidate, name)
    if res then return true end
  end

  local falseyChecks = {
    "getActive",
    "isActive",
    "getActiveStatus"
  }

  for _, name in ipairs(falseyChecks) do
    local res = safeCallMethod(candidate, name)
    if res ~= nil then
      if res == false then return true end
      if type(res) == "string" then
        local lowered = res:lower()
        if lowered == "ghost" or lowered == "ghosted" or lowered == "ghosting"
          or lowered == "inactive" then
          return true
        end
      end
    end
  end

  local shown = safeCallMethod(candidate, "isObjectShown")
  if shown ~= nil and shown == false then return true end

  local hidden = safeCallMethod(candidate, "isObjectHidden")
  if hidden ~= nil and hidden == true then return true end

  local visible = safeCallMethod(candidate, "getMeshVisibility")
  if visible ~= nil and visible == false then return true end

  return false
end

local function getVehicleDataSafe(id)
  if not id or not core_vehicle_manager then return nil end
  local data = safeCallFunction(core_vehicle_manager.getVehicleData, id)
  if data ~= nil then return data end
  if type(core_vehicle_manager.getVehicleData) == "function" then
    local ok, res = pcall(core_vehicle_manager.getVehicleData, core_vehicle_manager, id)
    if ok then return res end
  end
  return nil
end

local function vehicleDataMarksGhost(data)
  if not data then return false end

  if data.ghost or data.isGhost or data.ghostMode or data.ghosted then
    return true
  end

  local booleanFields = {
    "isSpawned",
    "spawned",
    "active",
    "isActive",
    "inGame",
    "isInGame",
    "visible",
    "isVisible",
    "render",
    "rendered",
    "renderVisible",
    "renderedVisible"
  }

  for _, field in ipairs(booleanFields) do
    local value = data[field]
    if value ~= nil and value == false then
      return true
    end
  end

  local stringFields = {
    "state",
    "status",
    "spawnState",
    "spawn_state",
    "spawnStatus",
    "spawn_status",
    "renderState",
    "render_state",
    "visibility",
    "presence",
    "mode"
  }

  for _, field in ipairs(stringFields) do
    local value = data[field]
    if type(value) == "string" then
      local lowered = value:lower()
      if lowered == "ghost" or lowered == "ghosted" or lowered == "ghosting"
        or lowered == "despawned" or lowered == "hidden" or lowered == "inactive" then
        return true
      end
    end
  end

  return false
end

local function isVehicleGhostUncached(veh, props)
  if not veh then return true end

  if hasGhostTrait(veh) or hasGhostTrait(veh.obj) then
    return true
  end

  local id = veh.getID and veh:getID()
  if id then
    local data = getVehicleDataSafe(id)
    if vehicleDataMarksGhost(data) then
      return true
    end
  end

  if props and props.bb then
    -- half extents are cached on props by getVehicleProperties (one C++ call);
    -- fall back to a single fetch for foreign props tables.
    local hx, hy, hz = props.half_x, props.half_y, props.half_z
    if hx == nil then
      local half_extents = props.bb:getHalfExtents()
      hx, hy, hz = half_extents.x, half_extents.y, half_extents.z
    end
    if hx == 0 and hy == 0 and hz == 0 then
      return true
    end
  end

  return false
end

local function isVehicleGhost(veh, props)
  if not veh then return true end
  local id = (props and props.id) or (veh.getID and veh:getID())
  if id ~= nil and frame_counter ~= 0 then
    local cached = ghost_cache[id]
    if cached and cached.f == frame_counter then return cached.r end
    local result = isVehicleGhostUncached(veh, props)
    ghost_cache[id] = { f = frame_counter, r = result }
    return result
  end
  return isVehicleGhostUncached(veh, props)
end

local function getVehicleProperties(veh)
  local id = veh:getID()
  local props = vehs_props_reusing[id]
  if not props then
    props = {
      name = nil,
      id = nil,
      dir = vec3(),
      dir_up = vec3(),
      dir_right = vec3(),
      bb = nil,
      center_pos = vec3(),
      front_pos = vec3(),
      rear_pos = vec3(),
      velocity = vec3(),
      speed = nil,
      acceleration = vec3(),
      -- Cached once per frame from a single getHalfExtents() call, so hot
      -- loops can read props.half_x/y/z instead of re-allocating a vec3
      -- per candidate vehicle per frame.
      half_x = nil,
      half_y = nil,
      half_z = nil,
      _frame = -1
    }
    vehs_props_reusing[id] = props
  end

  -- Same vehicle state within one frame: every system (ACC, FCM, sensors,
  -- lidar, lane centering) asks for these properties, and the C++ side has
  -- not moved between calls. Recomputing cost ~6 C++ calls plus a fresh
  -- OBB and several vec3s per call.
  if frame_counter ~= 0 and props._frame == frame_counter then
    return props
  end
  props._frame = frame_counter

  props.name = veh:getJBeamFilename()
  props.id = id

  --Direction vectors of vehicle
  props.dir:set(veh.obj:getDirectionVector())
  props.dir_up:set(veh.obj:getDirectionVectorUp())
  props.dir_right:set(props.dir:cross(props.dir_up))

  --Bounding box of vehicle
  props.bb = veh:getSpawnWorldOOBB()
  props.center_pos:set(props.bb:getCenter())
  local half_extents = props.bb:getHalfExtents()
  props.half_x, props.half_y, props.half_z = half_extents.x, half_extents.y, half_extents.z
  local spawn_radius = veh:getSpawnAABBRadius()
  props.front_pos:set(
    props.center_pos.x + props.dir.x * spawn_radius,
    props.center_pos.y + props.dir.y * spawn_radius,
    props.center_pos.z + props.dir.z * spawn_radius)
  props.rear_pos:set(veh:getSpawnWorldOOBBRearPoint())

  props.velocity:set(veh:getVelocity())
  props.speed = props.velocity:length()

  local world_acc = updateVehicleMotionState(props.id, props.velocity)
  local lateral = 0
  local longitudinal = 0
  local vertical = 0

  if world_acc then
    local right = props.dir_right
    local forward = props.dir
    local up = props.dir_up

    if right and forward and up then
      lateral = -(world_acc:dot(right))
      longitudinal = -(world_acc:dot(forward))
      vertical = world_acc:dot(up)
    end
  end

  props.acceleration:set(lateral, longitudinal, vertical)

  if veh_accs_angelo234 then
    local entry = veh_accs_angelo234[props.id]
    local sensor_vertical = 9.81 - vertical
    if not entry then
      entry = {lateral, longitudinal, sensor_vertical}
      veh_accs_angelo234[props.id] = entry
    else
      entry[1] = lateral
      entry[2] = longitudinal
      entry[3] = sensor_vertical
    end
  end

  return props
end


local function getPathLen(path, startIdx, stopIdx)
  if not path then return end
  startIdx = startIdx or 1
  stopIdx = stopIdx or #path
  local pathLen = 0
  for i = startIdx+1, stopIdx do
    -- path ids come from the live graph; map_nodes is the cached copy, which on a graph that rebuilds while driving
    -- (BeamNG.Earth) can lack a node the path names -- indexing .pos on nil crashed here every frame. Bail instead;
    -- the caller treats a nil length as "cannot tell".
    local a, b = map_nodes[path[i]], map_nodes[path[i-1]]
    if not (a and b) then return nil end
    pathLen = pathLen + (a.pos - b.pos):length()
  end

  return pathLen
end

--Check if waypoint is on the same road as me (not lane)
local function checkIfWaypointsWithinMyCar(veh_props, wps_props)
  local xnorm = veh_props.center_pos:xnormOnLine(wps_props.start_wp_pos, wps_props.end_wp_pos)
  local wp_dir = wps_props.end_wp_pos - wps_props.start_wp_pos
  local veh_pos_on_wp_line = xnorm * wp_dir + wps_props.start_wp_pos

  local lat_dist = (veh_props.center_pos - veh_pos_on_wp_line):length()

  --debugDrawer:drawTextAdvanced((wps_props.end_wp_pos), String("Lateral Distance: " .. tostring(lat_dist)),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))

  return lat_dist < wps_props.wp_radius
end

local function toNormXYVec(dir)
  return dir:z0():normalized()
end

local function getFuturePosition(veh_props, time, rel_car_pos)
  local acc_vec = vec3(-veh_props.acceleration)

  --Convert from local space into world space acceleration vector
  acc_vec = quatFromDir(veh_props.dir, vec3(0,0,1)) * acc_vec

  local veh_pos_future = vec3(0,0,0)

  if rel_car_pos == "front" then
    veh_pos_future = veh_props.front_pos + (veh_props.velocity + acc_vec * time) * time
  elseif rel_car_pos == "center" then
    veh_pos_future = veh_props.center_pos + (veh_props.velocity + acc_vec * time) * time
  elseif rel_car_pos == "rear" then
    veh_pos_future = veh_props.rear_pos + (veh_props.velocity + acc_vec * time) * time
  end

  return veh_pos_future
end

-- Scratch vectors for getFuturePositionXYInto (reused, never escape that
-- call). Lazily created so module load stays vec3-free (unit-test mocks).
local _fut_acc, _fut_dir, _fut_up

-- Like getFuturePositionXY but writes into `out` instead of allocating ~8
-- vec3s per call (z0()/normalized()/quat products). Hot loops that evaluate
-- many candidate vehicles per frame should call this with their own scratch.
local function getFuturePositionXYInto(veh_props, time, rel_car_pos, out)
  local base = nil
  if rel_car_pos == "front" then
    base = veh_props.front_pos
  elseif rel_car_pos == "center" then
    base = veh_props.center_pos
  elseif rel_car_pos == "rear" then
    base = veh_props.rear_pos
  end
  if not base then
    out:set(0, 0, 0)
    return out
  end
  if not _fut_acc then
    _fut_acc, _fut_dir, _fut_up = vec3(), vec3(), vec3(0, 0, 1)
  end

  -- Normalised XY heading, components only (was toNormXYVec: 2 allocs).
  local dx, dy = veh_props.dir.x, veh_props.dir.y
  local dlen = sqrt(dx * dx + dy * dy)
  if dlen < 1e-9 then
    dx, dy, dlen = 1, 0, 1
  end
  _fut_dir:set(dx / dlen, dy / dlen, 0)

  -- Vehicle-space acceleration (negated, z flattened) rotated into world XY.
  _fut_acc:set(-veh_props.acceleration.x, -veh_props.acceleration.y, 0)
  _fut_acc:set(quatFromDir(_fut_dir, _fut_up) * _fut_acc)

  out:set(
    base.x + (veh_props.velocity.x + _fut_acc.x * time) * time,
    base.y + (veh_props.velocity.y + _fut_acc.y * time) * time,
    0)
  return out
end

local function getFuturePositionXY(veh_props, time, rel_car_pos)
  return getFuturePositionXYInto(veh_props, time, rel_car_pos, vec3())
end

local function getFuturePositionXYWithAcc(veh_props, time, acc_vec, rel_car_pos)
  --Set position, velocity, and acceleration vectors z component to zero
  --for less error in calculating future position
  local dir_xy = toNormXYVec(veh_props.dir)

  --Convert from local space into world space acceleration vector
  acc_vec = quatFromDir(dir_xy, vec3(0,0,1)) * -acc_vec

  local front_pos_xy = veh_props.front_pos:z0()
  local center_pos_xy = veh_props.center_pos:z0()
  local rear_pos_xy = veh_props.rear_pos:z0()

  local velocity_xy = veh_props.velocity:z0()

  local veh_pos_future = vec3(0,0,0)

  if rel_car_pos == "front" then
    veh_pos_future = front_pos_xy + (velocity_xy + acc_vec * time) * time
  elseif rel_car_pos == "center" then
    veh_pos_future = center_pos_xy + (velocity_xy + acc_vec * time) * time
  elseif rel_car_pos == "rear" then
    veh_pos_future = rear_pos_xy + (velocity_xy + acc_vec * time) * time
  end

  return veh_pos_future
end

local function lookupWaypointPosition(wp)
  if graph_positions and graph_positions[wp] then
    return vec3(graph_positions[wp])
  end
  if map_nodes and map_nodes[wp] and map_nodes[wp].pos then
    return vec3(map_nodes[wp].pos)
  end
  return nil
end

-- Maps that build their road graph while driving (e.g. BeamNG.Earth) replace map.getMap() and the vehicle map data:
-- the tables cached at mission start go stale, and findClosestRoad returns nodes they do not have. On a miss the
-- caches are taken again (at most every GRAPH_REFRESH_S of CPU time) before giving up.
local last_graph_refresh = -1
local GRAPH_REFRESH_S = 0.2

local function getWaypointPosition(wp)
  if not wp then return nil end
  if not graph_positions then
    refreshGraphData()
  end
  local pos = lookupWaypointPosition(wp)
  if pos then return pos end
  local now = os.clock()
  if now - last_graph_refresh > GRAPH_REFRESH_S then
    last_graph_refresh = now
    map_nodes = map.getMap().nodes
    findClosestRoad = map.findClosestRoad
    refreshGraphData()
    pos = lookupWaypointPosition(wp)
  end
  return pos
end

local function flipLaneString(lanes)
  if type(lanes) ~= "string" then return lanes end
  local buffer = {}
  for i = #lanes, 1, -1 do
    local ch = lanes:sub(i, i)
    if ch == '+' then
      buffer[#buffer + 1] = '-'
    elseif ch == '-' then
      buffer[#buffer + 1] = '+'
    else
      buffer[#buffer + 1] = ch
    end
  end
  return table.concat(buffer)
end

local function countLaneDirections(lanes)
  if type(lanes) ~= "string" then return 0, 0 end
  local forward, reverse = 0, 0
  for i = 1, #lanes do
    local byte = lanes:byte(i)
    if byte == 43 then -- "+"
      forward = forward + 1
    elseif byte == 45 then -- "-"
      reverse = reverse + 1
    end
  end
  return forward, reverse
end

local function extractLaneData(start_wp, end_wp)
  if not start_wp or not end_wp then return nil end
  if not graph_links then
    refreshGraphData()
  end

  local edge = graph_links and graph_links[start_wp] and graph_links[start_wp][end_wp]
  if not edge and map_nodes and map_nodes[start_wp] and map_nodes[start_wp].links then
    edge = map_nodes[start_wp].links[end_wp]
  end

  if not edge then return nil end

  local lanes = edge.lanes or edge.laneConfig or edge.lane_string or edge.laneString
  if lanes and edge.inNode and edge.inNode ~= start_wp then
    lanes = flipLaneString(lanes)
  end

  return {
    lanes = lanes,
    laneWidth = edge.laneWidth or edge.lane_width or edge.widthPerLane,
    roadWidth = edge.roadWidth or edge.road_width or edge.width,
    radius = edge.radius,
    oneWay = edge.oneWay,
    data = edge
  }
end

local function computeLaneCountAndWidth(wps_info)
  local data = extractLaneData(wps_info.start_wp, wps_info.end_wp)
  if not data then return nil end

  local lanes = data.lanes and data.lanes:gsub("%s+", "") or data.lanes
  if lanes == "" then lanes = nil end

  local forward, reverse = countLaneDirections(lanes)
  if forward == 0 and reverse > 0 then
    -- lane config might be oriented opposite of our travel direction
    lanes = flipLaneString(lanes)
    forward, reverse = reverse, forward
  end

  local total = forward + reverse
  if forward <= 0 and total <= 0 then
    return nil
  end

  local lane_count = forward > 0 and forward or total

  local max_lane_width = 3.75
  local lane_width = nil

  local width_hint = data.laneWidth
  if width_hint and width_hint > 0 then
    if width_hint > max_lane_width * 1.5 and total > 0 then
      lane_width = width_hint / total
    else
      lane_width = width_hint
    end
  end

  if (not lane_width or lane_width <= 0) then
    local road_width = data.roadWidth
    if road_width and road_width > 0 then
      local divisor = total > 0 and total or lane_count
      if divisor > 0 then
        lane_width = road_width / divisor
      end
    end
  end

  if (not lane_width or lane_width <= 0) then
    local radius = data.radius or wps_info.wp_radius
    if radius and radius > 0 then
      local divisor = total > 0 and total or lane_count
      if divisor > 0 then
        lane_width = (radius * 2.0) / divisor
      end
    end
  end

  if lane_width and lane_width > 0 then
    lane_width = clamp(lane_width, 1.8, max_lane_width)
  end

  return lane_width, lane_count
end

local function getLaneWidth(wps_info)
  local max_lane_width = 3.75
  local lane_width, lanes = computeLaneCountAndWidth(wps_info)

  if lane_width and lanes and lanes > 0 then
    return lane_width, lanes
  end

  lane_width = 0
  lanes = 0

  if wps_info.one_way then
    if wps_info.wp_radius * 2 < max_lane_width then
      --For one lane road
      lane_width = wps_info.wp_radius * 2.0
      lanes = 1

    elseif wps_info.wp_radius * 2 < max_lane_width * 2 then
      --For two lane road
      lane_width = wps_info.wp_radius
      lanes = 2

    elseif wps_info.wp_radius * 2 < max_lane_width * 3 then
      --For three lane road
      lane_width = wps_info.wp_radius * 2.0 / 3.0
      lanes = 3

    elseif wps_info.wp_radius * 2 < max_lane_width * 4 then
      --For four lane road
      lane_width = wps_info.wp_radius * 2.0 / 4.0
      lanes = 4

    end
  else
    lane_width = wps_info.wp_radius
    lanes = 2
  end

  return lane_width, lanes
end

--Gets whether we are to the left or right of waypoints
local function getWhichSideOfWaypointsCarIsOn(veh_props, start_pos, end_pos)
  local road_line_dir = toNormXYVec(end_pos - start_pos)
  local road_line_dir_perp_right = vec3(road_line_dir.y, -road_line_dir.x)
  local car_dir_xy = toNormXYVec(veh_props.dir)

  local wp_mid_pos = (end_pos - start_pos) * 0.5 + start_pos

  local line_to_center_dir = (veh_props.center_pos - wp_mid_pos):normalized()

  local center_angle = acos(line_to_center_dir:dot(road_line_dir_perp_right))

  --Determine side of road car is on
   --Right side
  if center_angle < pi / 2.0 then
    return "right"
    --Left side
  else
    return "left"
  end
end

local function getWaypointsProperties(veh_props, start_wp, end_wp, start_wp_pos, end_wp_pos, lat_dist_from_wp)
  local wps_props = {}

  --Get lane width
  if not graph_positions and (not map_nodes or not map_nodes[start_wp]) then
    refreshGraphData()
  end

  local wp_radius = 0
  if graph_radius and graph_radius[start_wp] then
    wp_radius = graph_radius[start_wp]
  elseif map_nodes and map_nodes[start_wp] and map_nodes[start_wp].radius then
    wp_radius = map_nodes[start_wp].radius
  end

  local one_way = false
  if graph_links and graph_links[start_wp] then
    local link = graph_links[start_wp][end_wp]
    if link and link.oneWay ~= nil then
      one_way = link.oneWay ~= 0
    else
      for _, data in pairs(graph_links[start_wp]) do
        if data.oneWay ~= nil then
          one_way = data.oneWay ~= 0
          break
        end
      end
    end
  elseif map_nodes and map_nodes[start_wp] and map_nodes[start_wp].links then
    for _, data in pairs(map_nodes[start_wp].links) do
      if data.oneWay ~= nil then
        one_way = data.oneWay
        break
      end
    end
  end

  wps_props.start_wp = start_wp
  wps_props.end_wp = end_wp
  wps_props.start_wp_pos = start_wp_pos
  wps_props.end_wp_pos = end_wp_pos
  wps_props.one_way = one_way
  wps_props.wp_radius = wp_radius
  wps_props.lat_dist_from_wp = lat_dist_from_wp

  local lane_width, num_of_lanes = getLaneWidth(wps_props)

  wps_props.lane_width = lane_width
  wps_props.num_of_lanes = num_of_lanes

  local my_veh_side_of_wp = getWhichSideOfWaypointsCarIsOn(veh_props, start_wp_pos, end_wp_pos)

  if my_veh_side_of_wp == "left" then
    wps_props.lat_dist_from_wp = -wps_props.lat_dist_from_wp
  end

  wps_props.veh_side_of_wp = my_veh_side_of_wp

  return wps_props
end

--Get start and end waypoints relative to my vehicle nearest to a position
local function getWaypointStartEnd(my_veh_props, veh_props, position)
  local start_wp = nil
  local end_wp = nil

  local start_wp_pos = nil
  local end_wp_pos = nil

  local wp1, wp2, lat_dist_from_wp = findClosestRoad(position)

  if wp1 == nil or wp2 == nil then
    return nil
  end

  local wp1_pos = getWaypointPosition(wp1)
  local wp2_pos = getWaypointPosition(wp2)

  if not wp1_pos or not wp2_pos then
    return nil      -- (nodes the graph does not have (any more): no road segment this frame)
  end

  --Relative to my car
  local origin = my_veh_props.dir * -9999

  --Figure out which waypoints are the start and end waypoint
  if abs((origin - wp1_pos):length()) < abs((origin - wp2_pos):length()) then
    start_wp = wp1
    end_wp = wp2

    start_wp_pos = wp1_pos
    end_wp_pos = wp2_pos
  else
    start_wp = wp2
    end_wp = wp1

    start_wp_pos = wp2_pos
    end_wp_pos = wp1_pos
  end

  local wps_props = getWaypointsProperties(veh_props, start_wp, end_wp, start_wp_pos, end_wp_pos, lat_dist_from_wp)

  return wps_props
end

local wps_reusing = {}

--Uses past wps to find most suitable waypoints to use
local function getWaypointStartEndAdvanced(my_veh_props, veh_props, position, past_wps_props)
  for k in pairs(wps_reusing) do
    wps_reusing[k] = nil
  end

  local wps_props = getWaypointStartEnd(my_veh_props, veh_props, position)

  table.insert(wps_reusing, wps_props)

  if past_wps_props then
    table.insert(wps_reusing, past_wps_props)
  end

  local angle_between_vehs = acos(my_veh_props.dir:dot(veh_props.dir))

  if angle_between_vehs > pi / 2.0 then
    angle_between_vehs = pi
  else
    angle_between_vehs = 0
  end

  local min_wp_props_angle = {pi, nil}

  for _, curr_wps_props in pairs(wps_reusing) do
    --Get direction between our waypoints and one of its linked waypoints
  local wp_dir = (curr_wps_props.end_wp_pos - curr_wps_props.start_wp_pos):normalized()

    --Angle between waypoint dir and car dir
    local angle = acos(wp_dir:dot(veh_props.dir))

    --print(angle * 180.0 / pi)

    angle = abs(angle_between_vehs - angle)

    if angle > pi / 2.0 then
      angle = pi - angle
    end

    if angle < min_wp_props_angle[1] then
      min_wp_props_angle[1] = angle
      min_wp_props_angle[2] = curr_wps_props
    end

    --debugDrawer:drawSphere((curr_wps_props.start_wp_pos + vec3(0,0,2)), 0.5, ColorF(1,1,0,1))
    --debugDrawer:drawTextAdvanced((wp1_pos + vec3(0,0,3)), String("ID: " .. tostring(i)),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))

    --debugDrawer:drawSphere((curr_wps_props.end_wp_pos + vec3(0,0,2)), 0.5, ColorF(1,1,0,1))
    --debugDrawer:drawTextAdvanced((wp2_pos + vec3(0,0,3)), String("ID: " .. tostring(i + 1)),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))
  end

  return min_wp_props_angle[2]
end

local function getWaypointSegmentFromNodes(my_veh_props, veh_props, start_wp, end_wp)
  if not start_wp or not end_wp then return nil end

  local start_wp_pos = getWaypointPosition(start_wp)
  local end_wp_pos = getWaypointPosition(end_wp)

  if not start_wp_pos or not end_wp_pos then
    return nil
  end

  local lat_dist_from_wp = 0

  if veh_props and veh_props.center_pos then
    local start_xy = start_wp_pos:z0()
    local end_xy = end_wp_pos:z0()
    local veh_xy = veh_props.center_pos:z0()
    local seg_vec = end_xy - start_xy
    local seg_len_sq = seg_vec:squaredLength()

    if seg_len_sq > 1e-9 then
      local xnorm = clamp((veh_xy - start_xy):dot(seg_vec) / seg_len_sq, 0, 1)
      local lane_point = start_xy + seg_vec * xnorm
      local seg_dir = toNormXYVec(seg_vec)
      if seg_dir:length() > 1e-6 then
        local right = vec3(seg_dir.y, -seg_dir.x, 0)
        lat_dist_from_wp = (veh_xy - lane_point):dot(right)
      end
    end
  end

  return getWaypointsProperties(veh_props or my_veh_props, start_wp, end_wp, start_wp_pos, end_wp_pos, lat_dist_from_wp)
end

--Check if other car is on the same road as me (not lane)
local function checkIfOtherCarOnSameRoad(my_veh_props, other_veh_props, wps_props)
  --Calculate distance to get from my waypoint to other vehicle's waypoint using graphpath
  --and if that distance is equal or less than shortest distance * 1.05 between two then
  --vehicle is in path

  local other_wps_props_in_other_dir = getWaypointStartEnd(other_veh_props, other_veh_props, other_veh_props.center_pos)

  -- Either car can sit over a node the (rebuilding) graph has no road for: no shared road can be decided this frame.
  if not wps_props or not other_wps_props_in_other_dir then return false end

  local path = map.getPath(wps_props.start_wp, other_wps_props_in_other_dir.start_wp, 0, 100)
  local path_len = getPathLen(path)
  if not path_len then return false end     -- (disconnected on the live graph: no path)

  --debugDrawer:drawTextAdvanced((other_veh_props.front_pos), String(path_len),  ColorF(1,1,1,1), true, false, ColorI(0,0,0,192))

  return path_len <= (wps_props.start_wp_pos - other_wps_props_in_other_dir.start_wp_pos):length() * 1.05
end

-- Half extents of a vehicle props table: cached numbers when built by
-- getVehicleProperties, one getHalfExtents() fetch otherwise.
local function halfExtentsOf(props)
  if props.half_x ~= nil then
    return props.half_x, props.half_y, props.half_z
  end
  local h = props.bb:getHalfExtents()
  return h.x, h.y, h.z
end

local function getCircularDistance(my_veh_props, other_veh_props)
  local other_bb = other_veh_props.bb
  local ohx, ohy, ohz = halfExtentsOf(other_veh_props)

  local other_x = ohx * vec3(other_bb:getAxis(0))
  local other_y = ohy * vec3(other_bb:getAxis(1))
  local other_z = ohz * vec3(other_bb:getAxis(2))

  local shoot_ray_dir = (other_veh_props.center_pos - my_veh_props.front_pos):normalized()

  local min_distance, max_distance = intersectsRay_OBB(my_veh_props.front_pos, shoot_ray_dir, other_veh_props.center_pos, other_x, other_y, other_z)

  if min_distance < 0 then
    min_distance = 0
  end

  --Convert to circular distance
  local turning_radius = abs(my_veh_props.speed / angular_speed_angelo234)

  local angle = acos(
    (min_distance * min_distance) / (-2 * turning_radius * turning_radius) + 1)

  local cir_dist = angle * turning_radius

  return cir_dist
end

local function getStraightDistance(my_veh_props, other_veh_props, front, in_my_vehs_straight_path)
  local other_bb = other_veh_props.bb
  local ohx, ohy, ohz = halfExtentsOf(other_veh_props)
  local mhx = halfExtentsOf(my_veh_props)

  local other_x = ohx * vec3(other_bb:getAxis(0))
  local other_y = ohy * vec3(other_bb:getAxis(1))
  local other_z = ohz * vec3(other_bb:getAxis(2))

  local ray_pos = nil

  if front then
    ray_pos = my_veh_props.front_pos
  else
    ray_pos = my_veh_props.rear_pos
  end

  local min_distance = 9999
  local shoot_ray_dir = nil

  if in_my_vehs_straight_path then
    if front then
      shoot_ray_dir = my_veh_props.dir
    else
      shoot_ray_dir = -my_veh_props.dir
    end

    local min_distance1, max_distance1 = intersectsRay_OBB(ray_pos + my_veh_props.dir_right * mhx * 0.75, shoot_ray_dir, other_veh_props.center_pos, other_x, other_y, other_z)
    local min_distance2, max_distance2 = intersectsRay_OBB(ray_pos - my_veh_props.dir_right * mhx * 0.75, shoot_ray_dir, other_veh_props.center_pos, other_x, other_y, other_z)
    local min_distance3, max_distance3 = intersectsRay_OBB(ray_pos, shoot_ray_dir, other_veh_props.center_pos, other_x, other_y, other_z)

    min_distance = math.min(min_distance1, min_distance2, min_distance3)
  else
    shoot_ray_dir = (other_veh_props.center_pos - ray_pos):normalized()

    local min_distance1, max_distance1 = intersectsRay_OBB(ray_pos, shoot_ray_dir, other_veh_props.center_pos, other_x, other_y, other_z)

    min_distance = min_distance1
  end

  if min_distance < -0.1 then
    min_distance = 9999
  end

  return min_distance
end

local function onClientPostStartMission(levelpath)
  map_nodes = map.getMap().nodes
  findClosestRoad = map.findClosestRoad
  refreshGraphData()
end

M.getPart = getPart

local adas_behavior_sounds = nil

local function alertChoice(id)
  if not adas_behavior_sounds then
    adas_behavior_sounds = require('scripts/driver_assistance_angelo234/adasBehavior')
  end
  local vehData = resolvePlayerVehData()
  if not vehData then return 'beep' end
  if not (part_cache.valid and part_cache.set ~= nil and part_cache.vehData == vehData) then
    part_cache.set = collectInstalledParts(vehData)
    part_cache.vehData = vehData
    part_cache.valid = true
  end
  local choice = adas_behavior_sounds.alertChoice(id, part_cache.set)
  if choice ~= 'beep' or part_cache.set[id .. '_sound_beep_angelo234'] then
    return choice
  end
  -- The slot was cleared in the vehicle config. A missing key still means
  -- the jbeam default, which is the original beep.
  local slotId = id .. '_sound_angelo234'
  local parts = type(vehData.config) == 'table' and vehData.config.parts or nil
  if type(parts) == 'table' then
    local chosen = parts[slotId]
    if chosen == nil then
      for key, partName in pairs(parts) do
        if key == slotId or (type(key) == 'string' and key:sub(-#slotId - 1) == '/' .. slotId) then
          chosen = partName
          break
        end
      end
    end
    if chosen == '' or chosen == 'none' then return 'none' end
  end
  return 'beep'
end

M.alertChoice = alertChoice
M.getVehicleProperties = getVehicleProperties
M.toNormXYVec = toNormXYVec
M.getFuturePosition = getFuturePosition
M.getFuturePositionXY = getFuturePositionXY
M.getFuturePositionXYInto = getFuturePositionXYInto
M.getFuturePositionXYWithAcc = getFuturePositionXYWithAcc
M.getWaypointPosition = getWaypointPosition
M.getLaneWidth = getLaneWidth
M.getWhichSideOfWaypointsCarIsOn = getWhichSideOfWaypointsCarIsOn
M.getWaypointStartEnd = getWaypointStartEnd
M.getWaypointsProperties = getWaypointsProperties
M.getWaypointStartEndAdvanced = getWaypointStartEndAdvanced
M.getWaypointSegmentFromNodes = getWaypointSegmentFromNodes
local function getClosestRoadInfo(position)
  if not position or not findClosestRoad then return nil end
  local wp1, wp2, distance = findClosestRoad(position)
  if not wp1 or not wp2 then return nil end
  return wp1, wp2, distance
end

M.getGraphData = function()
  if not graph_data or not graph_links then
    refreshGraphData()
  end
  return graph_data
end
M.getGraphLinks = function(node)
  if not graph_links then
    refreshGraphData()
  end
  if graph_links and graph_links[node] then
    return graph_links[node]
  end
  if map_nodes and map_nodes[node] then
    return map_nodes[node].links
  end
  return nil
end
M.getGraphLinkData = function(node, neighbor)
  if not node or not neighbor then return nil end
  if graph_links and graph_links[node] then
    return graph_links[node][neighbor]
  end
  if map_nodes and map_nodes[node] and map_nodes[node].links then
    return map_nodes[node].links[neighbor]
  end
  return nil
end
M.getMapNode = function(id)
  if not map_nodes then return nil end
  return map_nodes[id]
end
M.getClosestRoadInfo = getClosestRoadInfo
M.getClosestRoadDistance = function(position)
  local _, _, distance = getClosestRoadInfo(position)
  if distance == nil then return nil end
  return math.abs(distance)
end
M.checkIfOtherCarOnSameRoad = checkIfOtherCarOnSameRoad
M.getCircularDistance = getCircularDistance
M.getStraightDistance = getStraightDistance
M.onClientPostStartMission = onClientPostStartMission
M.isVehicleGhost = isVehicleGhost
M.getRoadRules = getRoadRules
M.getTrafficSide = getTrafficSide
M.beginFrame = beginFrame
M.invalidatePartCache = invalidatePartCache
M.resetVehicleMotionState = resetVehicleMotionState
M.resetAllMotionStates = resetAllMotionStates

return M
