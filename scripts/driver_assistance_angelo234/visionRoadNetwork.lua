-- Static minimap road graph for Autopilot Vision. A spatial index stores WORLD
-- coordinates only: never cache coordinates in the moving vehicle's frame.
-- The official minimap reads these same map.getMap().nodes links and node
-- radii (lua/ge/extensions/ui/apps/minimap/roads.lua).
local M = {}

local CELL = 32
local ELEVATION_TOLERANCE = 3.0
local REFERENCE_MAX_DISTANCE = 35

local function finiteNumber(value)
  local n = tonumber(value)
  if not n or n ~= n or n == math.huge or n == -math.huge then return nil end
  return n
end

local function radius(value)
  local n = tonumber(value)
  if not n or n <= 0 then return 3.5 end
  return math.max(1.5, math.min(18, n))
end

local function addCell(index, x, y, segment)
  local key = x .. ':' .. y
  local bucket = index[key]
  if not bucket then
    bucket = {}
    index[key] = bucket
  end
  bucket[#bucket + 1] = segment
end

local function degree(node)
  local n = 0
  for _, data in pairs(node.links or {}) do
    if not (data and data.hiddenInNavi) then n = n + 1 end
  end
  return n
end

-- BeamNG lane string for an edge without stored lanes, mirroring
-- ai.getEdgeLaneConfig. One-way edges are all '+'. Two-way edges split
-- evenly. The string is in inNode -> outNode order: right-hand traffic
-- (rightHandDrive false, BeamNG's default) is '-' lanes then '+' lanes.
-- When inNode is missing the string is already in this segment's a -> b
-- order and inFirst stays true.
local function synthesizeLanes(oneWay, r1, r2, rightHandDrive)
  local total = math.max(1, math.floor(math.min(r1, r2) * 2 / 3.61 + 0.5))
  if oneWay then return string.rep('+', total) end
  local perDirection = math.max(1, math.floor(total * 0.5))
  if rightHandDrive then
    return string.rep('+', perDirection) .. string.rep('-', perDirection)
  end
  return string.rep('-', perDirection) .. string.rep('+', perDirection)
end
M._synthesizeLanes = synthesizeLanes

function M.build(nodes, rightHandDrive)
  local result = {source = nodes, segments = {}, cells = {}, longLinks = {}}
  if not nodes then return result end
  local seen = {}
  local degreeByNode = {}
  for id, node in pairs(nodes) do degreeByNode[id] = node and degree(node) or 0 end
  for nid, node in pairs(nodes) do
    if node and node.pos and node.links then
      for lid, link in pairs(node.links) do
        local other = nodes[lid]
        if other and other.pos and not (link and link.hiddenInNavi) then
          -- Each undirected link normally appears twice in map.nodes.
          local a, b = tostring(nid), tostring(lid)
          local key = a < b and (a .. '|' .. b) or (b .. '|' .. a)
          if not seen[key] then
            seen[key] = true
            local p1, p2 = node.pos, other.pos
            local r1, r2 = radius(node.radius), radius(other.radius)
            local oneWay = link and link.oneWay or false
            -- Lane string in canonical inNode -> outNode order plus whether
            -- this segment's a endpoint is that inNode (inFirst), so the UI
            -- can orient lanes to its drawn a -> b direction. Missing lane
            -- data is synthesized exactly like BeamNG does.
            local lanes = link and type(link.lanes) == 'string' and link.lanes ~= '' and link.lanes or nil
            if not lanes then
              lanes = synthesizeLanes(oneWay, r1, r2, rightHandDrive)
            end
            -- inFirst: endpoint a is the inNode, so the inNode -> outNode
            -- string already matches the drawn a -> b direction.
            local inFirst = not (link and link.inNode ~= nil) or tostring(link.inNode) == a
            local segment = {
              id = key,
              -- Endpoint node ids let the UI chain links into continuous
              -- (curved) roads instead of drawing isolated straight quads.
              n1 = a, n2 = b,
              x1 = p1.x, y1 = p1.y, z1 = p1.z or 0,
              x2 = p2.x, y2 = p2.y, z2 = p2.z or 0,
              r1 = r1, r2 = r2,
              d1 = degreeByNode[nid] or 0, d2 = degreeByNode[lid] or 0,
              drivability = link and tonumber(link.drivability) or 1,
              oneWay = oneWay,
              lanes = lanes, inFirst = inFirst,
            }
            result.segments[#result.segments + 1] = segment
            local extent = math.max(segment.r1, segment.r2)
            local minX = math.floor((math.min(segment.x1, segment.x2) - extent) / CELL)
            local maxX = math.floor((math.max(segment.x1, segment.x2) + extent) / CELL)
            local minY = math.floor((math.min(segment.y1, segment.y2) - extent) / CELL)
            local maxY = math.floor((math.max(segment.y1, segment.y2) + extent) / CELL)
            if (maxX - minX + 1) * (maxY - minY + 1) > 256 then
              result.longLinks[#result.longLinks + 1] = segment
            else
              for ix = minX, maxX do
                for iy = minY, maxY do addCell(result.cells, ix, iy, segment) end
              end
            end
          end
        end
      end
    end
  end
  return result
end

local function nearSegment(s, x, y, radiusSq)
  local vx, vy = s.x2 - s.x1, s.y2 - s.y1
  local lenSq = vx * vx + vy * vy
  local t = lenSq > 1e-8 and math.max(0, math.min(1,
    ((x - s.x1) * vx + (y - s.y1) * vy) / lenSq)) or 0
  local dx, dy = s.x1 + vx * t - x, s.y1 + vy * t - y
  return dx * dx + dy * dy <= radiusSq
end

-- Closest point and interpolated height on a world-space path. This is used
-- both for the minimap graph and signal fixtures so stacked roads are matched
-- against the route/Lane Centering path, not merely against x/y proximity.
function M.samplePolyline(points, x, y)
  x, y = finiteNumber(x), finiteNumber(y)
  if type(points) ~= 'table' or not x or not y or #points == 0 then return nil end

  local best = nil
  for i = 1, #points - 1 do
    local a, b = points[i], points[i + 1]
    local ax, ay = a and finiteNumber(a.x), a and finiteNumber(a.y)
    local bx, by = b and finiteNumber(b.x), b and finiteNumber(b.y)
    if ax and ay and bx and by then
      local vx, vy = bx - ax, by - ay
      local lenSq = vx * vx + vy * vy
      local t = lenSq > 1e-8 and math.max(0, math.min(1,
        ((x - ax) * vx + (y - ay) * vy) / lenSq)) or 0
      local px, py = ax + vx * t, ay + vy * t
      local dx, dy = x - px, y - py
      local distanceSq = dx * dx + dy * dy
      if not best or distanceSq < best.distanceSq then
        local len = math.sqrt(lenSq)
        local az = finiteNumber(a.z) or 0
        local bz = finiteNumber(b.z) or 0
        best = {
          x = px, y = py, z = az + (bz - az) * t,
          distance = math.sqrt(distanceSq), distanceSq = distanceSq,
          dx = len > 1e-6 and vx / len or 0,
          dy = len > 1e-6 and vy / len or 0,
        }
      end
    end
  end

  if best then return best end
  local p = points[1]
  local px, py = p and finiteNumber(p.x), p and finiteNumber(p.y)
  if not px or not py then return nil end
  local dx, dy = x - px, y - py
  return {
    x = px, y = py, z = finiteNumber(p.z) or 0,
    distance = math.sqrt(dx * dx + dy * dy),
    distanceSq = dx * dx + dy * dy, dx = 0, dy = 0,
  }
end

-- Test a signal/fixture against a road path's elevation and direction. When
-- no path sample is close enough, fall back to the current road plane and
-- vehicle heading with a small distance allowance for grades.
function M.matchesPath(position, direction, reference, fallbackPose, maxDistance)
  if not position then return false end
  local px, py = finiteNumber(position.x), finiteNumber(position.y)
  if not px or not py then return false end

  maxDistance = finiteNumber(maxDistance) or REFERENCE_MAX_DISTANCE
  local sample = reference and M.samplePolyline(reference, px, py) or nil
  local useReference = sample and sample.distance <= maxDistance
  local expectedZ = useReference and sample.z or nil
  local posZ = finiteNumber(position.z)
  local horizontalDistance = 0
  if not useReference and fallbackPose then
    local fx, fy = finiteNumber(fallbackPose.x), finiteNumber(fallbackPose.y)
    if fx and fy then
      local dx, dy = px - fx, py - fy
      horizontalDistance = math.sqrt(dx * dx + dy * dy)
    end
    expectedZ = finiteNumber(fallbackPose.gz) or finiteNumber(fallbackPose.z)
  end

  if posZ and expectedZ then
    local tolerance = useReference
      and (ELEVATION_TOLERANCE + math.min(1.5, sample.distance * 0.05))
      or (3.5 + math.min(2.5, horizontalDistance * 0.02))
    if math.abs(posZ - expectedZ) > tolerance then return false, sample end
  end

  local hx, hy
  if useReference and (math.abs(sample.dx) + math.abs(sample.dy) > 1e-6) then
    hx, hy = sample.dx, sample.dy
  elseif fallbackPose then
    hx = finiteNumber(fallbackPose.fx) or finiteNumber(fallbackPose.dir and fallbackPose.dir.x)
    hy = finiteNumber(fallbackPose.fy) or finiteNumber(fallbackPose.dir and fallbackPose.dir.y)
  end
  local dx = direction and finiteNumber(direction.x)
  local dy = direction and finiteNumber(direction.y)
  if hx and hy and dx and dy then
    local hl, dl = math.sqrt(hx * hx + hy * hy), math.sqrt(dx * dx + dy * dy)
    if hl > 1e-6 and dl > 1e-6 and (hx * dx + hy * dy) / (hl * dl) < 0.3 then
      return false, sample
    end
  end
  return true, sample
end

-- Vehicle poses are reported at the body centre, while road paths describe
-- the ground plane. Compare the vehicle's estimated ground height and omit
-- heading here: crossing traffic on the same-level junction must remain
-- visible even when it is travelling perpendicular to the ego lane.
function M.matchesVehicleRoadLevel(vehicleProps, reference, fallbackPose)
  local center = vehicleProps and vehicleProps.center_pos
  if not center then return false end
  local x, y, centerZ = finiteNumber(center.x), finiteNumber(center.y), finiteNumber(center.z)
  if not x or not y or not centerZ then return false end
  local halfHeight = finiteNumber(vehicleProps.half_z) or 0.8
  return M.matchesPath({x = x, y = y, z = centerZ - halfHeight},
    nil, reference, fallbackPose)
end

local function segmentHeightMatches(s, x, y, z, reference)
  local vx, vy = s.x2 - s.x1, s.y2 - s.y1
  local lenSq = vx * vx + vy * vy
  local t = lenSq > 1e-8 and math.max(0, math.min(1,
    ((x - s.x1) * vx + (y - s.y1) * vy) / lenSq)) or 0
  local px, py = s.x1 + vx * t, s.y1 + vy * t
  local roadZ = s.z1 + ((s.z2 or s.z1) - s.z1) * t
  local sample = reference and M.samplePolyline(reference, px, py) or nil
  if sample and sample.distance <= REFERENCE_MAX_DISTANCE then
    local tolerance = ELEVATION_TOLERANCE + math.min(1.5, sample.distance * 0.05)
    return math.abs(roadZ - sample.z) <= tolerance
  end
  z = finiteNumber(z)
  if z then
    local dx, dy = px - x, py - y
    local distance = math.sqrt(dx * dx + dy * dy)
    local tolerance = 3.5 + math.min(4.5, distance * 0.025)
    return math.abs(roadZ - z) <= tolerance
  end
  return true
end

-- Complete set of nearby links, including long links crossing the view even
-- if their midpoint is outside the radius. Nothing is sorted/truncated by
-- arbitrary graph iteration order. Querying the grid avoids scanning the
-- entire level's graph on every UI poll.
function M.query(network, x, y, range, z, reference)
  if not network then return {} end
  range = range or 145
  local minX = math.floor((x - range) / CELL)
  local maxX = math.floor((x + range) / CELL)
  local minY = math.floor((y - range) / CELL)
  local maxY = math.floor((y + range) / CELL)
  local out, seen = {}, {}
  local function consider(s)
    if seen[s.id] then return end
    seen[s.id] = true
    local extent = math.max(s.r1, s.r2)
    if nearSegment(s, x, y, (range + extent) * (range + extent))
      and segmentHeightMatches(s, x, y, z, reference) then
      out[#out + 1] = s
    end
  end
  for ix = minX, maxX do
    for iy = minY, maxY do
      local bucket = network.cells[ix .. ':' .. iy]
      if bucket then for i = 1, #bucket do consider(bucket[i]) end end
    end
  end
  for i = 1, #network.longLinks do consider(network.longLinks[i]) end
  table.sort(out, function(a, b) return a.id < b.id end)
  return out
end

return M
