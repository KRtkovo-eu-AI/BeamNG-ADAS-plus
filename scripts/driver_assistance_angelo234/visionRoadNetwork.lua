-- Static minimap road graph for Autopilot Vision. A spatial index stores WORLD
-- coordinates only: never cache coordinates in the moving vehicle's frame.
-- The official minimap reads these same map.getMap().nodes links and node
-- radii (lua/ge/extensions/ui/apps/minimap/roads.lua).
local M = {}

local CELL = 32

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

function M.build(nodes)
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
            local segment = {
              id = key,
              x1 = p1.x, y1 = p1.y, z1 = p1.z or 0,
              x2 = p2.x, y2 = p2.y, z2 = p2.z or 0,
              r1 = radius(node.radius), r2 = radius(other.radius),
              d1 = degreeByNode[nid] or 0, d2 = degreeByNode[lid] or 0,
              drivability = link and tonumber(link.drivability) or 1,
              oneWay = link and link.oneWay or false,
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

-- Complete set of nearby links, including long links crossing the view even
-- if their midpoint is outside the radius. Nothing is sorted/truncated by
-- arbitrary graph iteration order. Querying the grid avoids scanning the
-- entire level's graph on every UI poll.
function M.query(network, x, y, range)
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
    if nearSegment(s, x, y, (range + extent) * (range + extent)) then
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
