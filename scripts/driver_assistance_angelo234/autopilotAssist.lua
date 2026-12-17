-- Autopilot supervision helpers (BeamNG 0.40):
--  * route analysis from the navigation planner; Autopilot finishes at
--    the last *named* waypoint ("route done"), as the base AI does,
--  * turn-signal (blinker) control from the planned route geometry,
--  * traffic-signal handling (red/yellow/stop/yield) via GE
--    core_trafficSignals, which the manual-mode AI does not process itself
--    (that logic only runs in the AI's 'traffic' mode),
--  * weather adaptation (precipitation / fog / temperature) through speed
--    caps and AI aggression,
--  * wrong-way prevention (heading-vs-route alignment watchdog).
--
-- The extension owns engaging/disengaging and the base speed mode; this
-- module only analyses and returns a decision table (and queues blinker /
-- aggression / lights commands on transitions). Pure helpers are exported
-- with a leading underscore for unit tests.
--
-- luacheck: globals ui_message core_groundMarkers core_trafficSignals core_environment core_weather map be

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local visionRoadNetwork = require('scripts/driver_assistance_angelo234/visionRoadNetwork')

local abs = math.abs
local max = math.max
local min = math.min
local sqrt = math.sqrt
local huge = math.huge
local atan2 = math.atan2 or function(y, x) return math.atan(y, x) end

local function clamp(value, low, high)
  if value < low then return low end
  if value > high then return high end
  return value
end

local function isNum(v) return type(v) == 'number' and v == v end

-- ---------------------------------------------------------------------------
-- Pure helpers (also used by tests)
-- ---------------------------------------------------------------------------

-- Weather classification -> speed factor / absolute cap / AI aggression.
-- precip: numDrops from Precipitation object (0 = dry), fog: fogDensity,
-- tempK: Kelvin, preset: core_weather preset name (may contain snow/rain).
local function classifyWeather(precip, fog, tempK, preset)
  local label = 'dry'
  local factor = 1.0
  local cap = huge
  local aggression = 0.3
  local presetLower = type(preset) == 'string' and preset:lower() or ''
  local wet = (isNum(precip) and precip > 0) or presetLower:find('rain', 1, true) ~= nil
  local snowy = presetLower:find('snow', 1, true) ~= nil
    or (wet and isNum(tempK) and tempK <= 272.0)
  local foggy = (isNum(fog) and fog > 0.004) or presetLower:find('fog', 1, true) ~= nil

  if snowy then
    label, factor, cap, aggression = 'snow', 0.55, 13.0, 0.22
  elseif wet then
    label, factor, cap, aggression = 'rain', 0.78, 22.0, 0.3
  end
  if foggy then
    if label == 'dry' then
      label, factor, cap, aggression = 'fog', 0.8, 18.0, 0.3
    else
      factor = min(factor, 0.75)
      cap = min(cap, 16.0)
      label = label .. '+fog'
    end
  end
  return { label = label, factor = factor, capMs = cap, aggression = aggression }
end

-- Distance along polyline points ({x,y,z} tables or vec3-like) to each point.
local function cumulativeDistances(points)
  local cum = { 0 }
  for i = 2, #points do
    local dx = points[i].x - points[i - 1].x
    local dy = points[i].y - points[i - 1].y
    cum[i] = cum[i - 1] + sqrt(dx * dx + dy * dy)
  end
  return cum
end

-- Interpolated point at arc distance d from points[1] (d clamped to range).
local function pointAtDistance(points, cum, d)
  local n = #points
  if n == 0 then return nil end
  if n == 1 or d <= 0 then return { x = points[1].x, y = points[1].y, z = points[1].z or 0 } end
  local total = cum[n]
  if d >= total then local p = points[n]; return { x = p.x, y = p.y, z = p.z or 0 } end
  for i = 2, n do
    if cum[i] >= d then
      local segLen = cum[i] - cum[i - 1]
      local t = segLen > 1e-9 and (d - cum[i - 1]) / segLen or 0
      local a, b = points[i - 1], points[i]
      return {
        x = a.x + (b.x - a.x) * t,
        y = a.y + (b.y - a.y) * t,
        z = (a.z or 0) + ((b.z or 0) - (a.z or 0)) * t,
      }
    end
  end
  local p = points[n]
  return { x = p.x, y = p.y, z = p.z or 0 }
end

-- First significant bend ahead. Headings are compared between a point
-- `window` metres before the bend and `window` metres after it, so a single
-- intersection node (dense graph nodes, lane offsets) does not trigger it.
-- Returns dir (-1 = left, +1 = right, matching electrics turnsignal sign),
-- dist (arc distance to the bend) and the bend position, or nil.
local function findTurn(points, cum, maxDist, window)
  window = window or 12
  if not points or #points < 3 then return nil end
  local total = cum[#cum]
  for i = 2, #points - 1 do
    local dist = cum[i]
    if dist > maxDist then break end
    local before = pointAtDistance(points, cum, max(0, dist - window))
    local after = pointAtDistance(points, cum, min(total, dist + window))
    local hx, hy = points[i].x - before.x, points[i].y - before.y
    local hl = sqrt(hx * hx + hy * hy)
    local ox, oy = after.x - points[i].x, after.y - points[i].y
    local ol = sqrt(ox * ox + oy * oy)
    if hl < 1e-6 or ol < 1e-6 then
      -- bend within `window` of the route start or end; use raw segments
      hx, hy = points[i].x - points[i - 1].x, points[i].y - points[i - 1].y
      hl = sqrt(hx * hx + hy * hy)
      ox, oy = points[i + 1].x - points[i].x, points[i + 1].y - points[i].y
      ol = sqrt(ox * ox + oy * oy)
      if hl < 1e-6 or ol < 1e-6 then
        -- skip degenerate segment
      else
        local cross = (hx / hl) * (oy / ol) - (hy / hl) * (ox / ol)
        local dot = (hx / hl) * (ox / ol) + (hy / hl) * (oy / ol)
        local angle = atan2(cross, dot)
        if abs(angle) > 0.35 then
          return { dir = cross > 0 and -1 or 1, dist = dist, pos = points[i], angle = angle }
        end
      end
    else
      local cross = (hx / hl) * (oy / ol) - (hy / hl) * (ox / ol)
      local dot = (hx / hl) * (ox / ol) + (hy / hl) * (oy / ol)
      local angle = atan2(cross, dot)
      if abs(angle) > 0.35 then
        return { dir = cross > 0 and -1 or 1, dist = dist, pos = points[i], angle = angle }
      end
    end
  end
  return nil
end

-- Signal decision from a traffic-signal state/action.
-- kind: 'stop' (red), 'alert' (yellow), 'briefStop' (stop sign / flashing
-- red), 'yield', 'slow', 'go'. stopDist: metres to the stop line ahead
-- (negative when already past). Returns {hold, capMs, profile} where
-- profile=true means capMs is a braking profile towards the line.
local function signalDecision(kind, stopDist, speed)
  if not kind or kind == 'go' or kind == 'none' then return nil end
  if stopDist == nil or stopDist < -2 then return nil end
  local dist = max(stopDist, 0)
  if kind == 'stop' or kind == 'briefStop' then
    -- Comfortable braking profile to a stop point 3 m before the line,
    -- with a hard hold near the line (the previous gentler profile let
    -- the car creep through red lights at walking pace).
    local cap = sqrt(2 * 1.5 * max(dist - 3, 0))
    local hold = dist <= 5 or cap <= 0.7
    return { hold = hold, capMs = cap, profile = true, kind = kind }
  elseif kind == 'alert' then
    -- Yellow: stop comfortably if possible, otherwise proceed.
    local brakeDist = speed * speed / (2 * 3.0) + 4
    if dist > brakeDist then
      local cap = sqrt(2 * 1.5 * max(dist - 3, 0))
      return { hold = dist <= 5 or cap <= 0.7, capMs = cap, profile = true, kind = kind }
    end
    return nil
  elseif kind == 'yield' then
    if dist < 25 then return { hold = false, capMs = 2.8, profile = false, kind = kind } end
    return nil
  elseif kind == 'slow' then
    if dist < 60 then return { hold = false, capMs = 8.0, profile = false, kind = kind } end
    return nil
  end
  return nil
end

-- Map a controller state name / numeric action to a decision kind.
-- Alignment of the vehicle heading with the route direction ahead:
-- dot(heading, direction to the point `aheadDist` along the route).
-- +1 aligned, -1 facing opposite to the planned route, 0 perpendicular.
local function routeAlignment(headingX, headingY, egoX, egoY, points, cum, aheadDist)
  if not points or #points < 2 then return nil end
  local target = pointAtDistance(points, cum, min(aheadDist or 20, cum[#cum]))
  if not target then return nil end
  local dx, dy = target.x - egoX, target.y - egoY
  local dl = sqrt(dx * dx + dy * dy)
  local hl = sqrt(headingX * headingX + headingY * headingY)
  if dl < 1e-6 or hl < 1e-6 then return nil end
  return (dx / dl) * (headingX / hl) + (dy / dl) * (headingY / hl)
end

-- Speed cap while a lane change is planned/active (pure). When the target
-- lane is clear alongside there is deliberately NO cap: the previous
-- 11 m/s cap shrank BeamNG AI's speed-dependent lane-change commit point
-- (it commits at roughly 0.7*v^2 metres before the lane-change node), so
-- capping the speed actually postponed the lane change and made it abrupt.
-- When the target lane is occupied alongside, slow down progressively to
-- let the blocking vehicle clear before committing to the lane change.
local function laneChangeCap(dist, blocked)
  if blocked then
    if dist == nil or dist < 60 then return 2.5 end
    if dist < 130 then return 5.0 end
    return nil
  end
  return nil
end

-- Planned lane-change timing (pure), speed in m/s, dist in metres to the
-- lane-change node reported by the AI's route plan:
--  * maneuverDist: start the lateral lane change no later than this far
--    before the node (roughly a 6 s window at speed, at least 70 m in town
--    so the change is well underway before a divergence/merge, not started
--    at the last moment);
--  * signalDist: turn the indicator on this far before the node, i.e. at
--    least ~3 s of visible signalling before the lateral movement starts.
-- The extension may ask the vehicle AI to commit its planned lane change
-- once the car is within maneuverDist, the signal has been on for the
-- lead time, and the target lane is clear (see laneChangeTiming).
local function laneChangeManeuverDist(speed)
  local s = max(speed or 0, 0)
  return clamp(40 + s * 6.0, 70, 300)
end

local function laneChangeSignalDist(speed)
  local s = max(speed or 0, 0)
  return laneChangeManeuverDist(s) + clamp(s * 3.0, 25, 90)
end

-- signalAgeSec: how long the indicator for THIS lane change has already
-- been on (tracked by the caller). Returns {signal, earlyCommit,
-- maneuverDist, signalDist}. A lane change whose distance is not known yet
-- (path length not computed by the AI yet) neither signals nor commits
-- early, unless the AI has already committed it.
local function laneChangeTiming(speed, dist, blocked, committed, signalAgeSec)
  local maneuverDist = laneChangeManeuverDist(speed)
  local signalDist = laneChangeSignalDist(speed)
  local signal = committed and true or (dist ~= nil and dist <= signalDist)
  local earlyCommit = (not committed) and (not blocked) and dist ~= nil
    and dist <= maneuverDist and (signalAgeSec or 0) >= 2.0
  return {
    signal = signal and true or false,
    earlyCommit = earlyCommit and true or false,
    maneuverDist = maneuverDist,
    signalDist = signalDist,
  }
end

-- Curb side for pulling over at the destination: +1 = right-hand curb
-- (right-hand traffic, the default), -1 = left-hand curb on left-hand
-- traffic maps.
local function curbSideSign()
  if type(extra_utils.getRoadRules) == 'function' then
    local ok, rules = pcall(extra_utils.getRoadRules)
    if ok and type(rules) == 'table' and rules.rightHandDrive == false then
      return -1
    end
  end
  return 1
end

-- Distance from a point to the route polyline (pure): returns unsigned
-- distance, signed lateral offset (positive = right of the route
-- direction) and the arc length at the nearest point.
local function routeLateral(points, cum, px, py)
  if not points or #points == 0 or not isNum(px) or not isNum(py) then return nil end
  if #points == 1 then
    local dx, dy = px - points[1].x, py - points[1].y
    return sqrt(dx * dx + dy * dy), 0, 0
  end
  local bestDist2, bestSigned, bestArc = nil, 0, 0
  for i = 1, #points - 1 do
    local ax, ay = points[i].x, points[i].y
    local vx, vy = points[i + 1].x - ax, points[i + 1].y - ay
    local len2 = vx * vx + vy * vy
    local t = 0
    if len2 > 1e-9 then
      t = clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0, 1)
    end
    local cx, cy = ax + vx * t, ay + vy * t
    local rx, ry = px - cx, py - cy
    local dist2 = rx * rx + ry * ry
    if bestDist2 == nil or dist2 < bestDist2 then
      local segLen = sqrt(len2)
      local signed = 0
      if segLen > 1e-9 then
        -- signed lateral to the right of the segment direction: rel . (dy,-dx)/len
        signed = (rx * vy - ry * vx) / segLen
      end
      bestDist2, bestSigned = dist2, signed
      bestArc = (cum and cum[i] or 0) + t * segLen
    end
  end
  return sqrt(bestDist2), bestSigned, bestArc
end

local function pointSegmentDistance(ax, ay, bx, by, px, py)
  local vx, vy = bx - ax, by - ay
  local len2 = vx * vx + vy * vy
  local t = 0
  if len2 > 1e-9 then
    t = clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0, 1)
  end
  local dx, dy = px - (ax + vx * t), py - (ay + vy * t)
  return sqrt(dx * dx + dy * dy)
end

-- Plan an off-road escape back onto the route (pure): candidate rejoin
-- points ahead of the nearest route point are scored by heading deviation
-- and checked against vehicle obstacles (corridor distance) and ray hits
-- (clearance along the bearing). Returns {point, speed, dir} for the best
-- clear candidate, or nil when every candidate is blocked.
local function planOffRoadEscape(px, py, hx, hy, points, cum, nearestArc, latAbs, obstacles, rays)
  if not points or #points < 2 or not cum then return nil end
  local hl = sqrt(hx * hx + hy * hy)
  if hl < 1e-6 then return nil end
  hx, hy = hx / hl, hy / hl
  local total = cum[#cum]
  local baseLead = max(14, (latAbs or 0) * 1.15)
  local best = nil
  local bestShallow = nil
  for _, extra in ipairs({ 0, 10, 22, 38 }) do
    local arc = nearestArc + baseLead + extra
    if arc > total then arc = total end
    local cand = pointAtDistance(points, cum, arc)
    if cand then
      local tx, ty = cand.x - px, cand.y - py
      local distToCand = sqrt(tx * tx + ty * ty)
      if distToCand > 1e-6 then
        local ux, uy = tx / distToCand, ty / distToCand
        local cross = hx * uy - hy * ux
        local dot = hx * ux + hy * uy
        local angDeg = atan2(cross, dot) * 180 / math.pi
        local clear = true
        if obstacles then
          for _, ob in ipairs(obstacles) do
            if pointSegmentDistance(px, py, cand.x, cand.y, ob.x, ob.y) <= (ob.radius or 1.5) + 1.7 then
              clear = false
              break
            end
          end
        end
        local rayMin = nil
        if rays then
          rayMin = 25
          for _, ray in ipairs(rays) do
            if abs(ray.angle - angDeg) <= 18 and ray.dist < rayMin then
              rayMin = ray.dist
            end
          end
          -- rayMin == 25 is the scan limit (no hit found), not an obstacle:
          -- it verifies the first 25 m towards the candidate; the escape
          -- is replanned every update as the vehicle advances.
          if rayMin < 25 and rayMin <= distToCand + 2 then clear = false end
        end
        if clear then
          local dir = 0
          if cross > 0.18 then dir = -1 elseif cross < -0.18 then dir = 1 end
          local spd = 3.2
          if rayMin ~= nil then
            if rayMin < 12 then spd = 1.8 elseif rayMin < 20 then spd = 2.6 end
          end
          local candidate = {
            point = { x = cand.x, y = cand.y, z = cand.z or 0 },
            speed = spd, dir = dir, angDeg = angDeg,
          }
          -- Candidates are generated nearest-first. The first clear one at a
          -- shallow heading deviation is the natural rejoin point; farther
          -- points only win when every nearer option needs a sharp turn.
          if not bestShallow and abs(angDeg) <= 60 then
            bestShallow = candidate
          end
          local score = abs(angDeg) * 2 + distToCand * 0.05
          candidate.score = score
          if not best or score < best.score then best = candidate end
        end
      end
    end
    if arc >= total then break end
  end
  return bestShallow or best
end

-- Fan of clearance rays around the vehicle heading (GE castRay when
-- available; ctx.castRay may be injected by the caller/tests). Returns
-- {{angle=<deg, + = left>, dist=<m>}} or nil when no raycast is available.
local function scanOffRoadRays(ctx, props, maxDist)
  local cast = (ctx and ctx.castRay) or rawget(_G, 'castRay')
  if type(cast) ~= 'function' or not props or not props.center_pos or not props.dir then
    return nil
  end
  local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  if fl < 1e-6 then return nil end
  local fx, fy = props.dir.x / fl, props.dir.y / fl
  local halfLen = tonumber(props.half_y) or 2.2
  local ox = props.center_pos.x + fx * halfLen
  local oy = props.center_pos.y + fy * halfLen
  local oz = (props.center_pos.z or 0) + 0.8
  local rays = {}
  for _, deg in ipairs({ -60, -40, -20, 0, 20, 40, 60 }) do
    local a = deg * math.pi / 180
    local ca, sa = math.cos(a), math.sin(a)
    local dx, dy = fx * ca - fy * sa, fx * sa + fy * ca
    local origin, dest = nil, nil
    if type(vec3) == 'function' then
      local okO, vo = pcall(vec3, ox, oy, oz)
      local okD, vd = pcall(vec3, ox + dx * maxDist, oy + dy * maxDist, oz)
      if okO and okD then origin, dest = vo, vd end
    end
    if not origin then
      origin = { x = ox, y = oy, z = oz }
      dest = { x = ox + dx * maxDist, y = oy + dy * maxDist, z = oz }
    end
    local dist = maxDist
    local ok, hit = pcall(cast, origin, dest, true, true)
    if ok and type(hit) == 'table' and isNum(tonumber(hit.dist)) then
      dist = min(maxDist, tonumber(hit.dist))
    end
    rays[#rays + 1] = { angle = deg, dist = dist }
  end
  return rays
end

-- Approximate road half width at a position from the closest road node's
-- radius (BeamNG graph nodes carry the road radius); nil when unavailable
-- (tests, off-network positions), caller falls back to a fixed offset.
local function roadHalfWidthAt(pos)
  if not pos or type(extra_utils.getClosestRoadInfo) ~= 'function'
    or type(extra_utils.getMapNode) ~= 'function' then
    return nil
  end
  local query = pos
  if type(vec3) == 'function' then
    local okVec, v = pcall(vec3, pos.x, pos.y, pos.z or 0)
    if okVec and v then query = v end
  end
  local ok, n1 = pcall(extra_utils.getClosestRoadInfo, query)
  if not ok or not n1 then return nil end
  local node = extra_utils.getMapNode(n1)
  local radius = node and tonumber(node.radius)
  if radius and radius > 1.5 then return radius end
  return nil
end

-- Wrong-way watchdog step (pure): accumulate while clearly facing against
-- the route at speed; triggers after ~1.2 s sustained.
local function wrongWayStep(timer, alignment, speed, dt)
  if alignment ~= nil and alignment < -0.35 and (speed or 0) > 2 then
    timer = (timer or 0) + (dt or 0)
  else
    timer = 0
  end
  return timer, timer >= 1.2
end

-- Actual indicator state from electrics values (pure): -1 left, +1 right,
-- 0 off, 'hazard' when both sides are on (leave hazards alone), nil when
-- the values carry no usable indicator information.
local function actualBlinkerDir(ev)
  if type(ev) ~= 'table' then return nil end
  local left = ev.signal_left_input == true or ev.signal_left_input == 1
  local right = ev.signal_right_input == true or ev.signal_right_input == 1
  if left and right then return 'hazard' end
  if left then return -1 end
  if right then return 1 end
  if ev.signal_left_input == nil and ev.signal_right_input == nil then
    local ts = tonumber(ev.turnsignal)
    if ts == nil then return nil end
    if ts < 0 then return -1 end
    if ts > 0 then return 1 end
    return 0
  end
  return 0
end

-- Actual headlight state from electrics values (pure): 0 off, 1 low beam,
-- 2 high beam, nil when the values carry no usable light information.
local function actualLightsState(ev)
  if type(ev) ~= 'table' then return nil end
  local v = ev.lights_state
  if v == nil then v = ev.lights end
  if type(v) == 'string' then
    local s = v:lower()
    if s == 'off' then return 0 elseif s == 'high' then return 2 elseif s == 'low' or s == 'on' then return 1 end
    return nil
  elseif type(v) == 'boolean' then
    return v and 1 or 0
  elseif isNum(tonumber(v)) then
    local n = tonumber(v)
    if n >= 2 then return 2 elseif n >= 1 then return 1 else return 0 end
  end
  if ev.highbeam == true or ev.highbeam == 1 then return 2 end
  if ev.lowbeam == true or ev.lowbeam == 1 or ev.lowhighbeam == true or ev.lowhighbeam == 1 then return 1 end
  return nil
end

-- Whether the hazard (warn) signal is currently on, from electrics values
-- (pure): true/false, or nil when only the pulsing `hazard` value exists
-- (it is 0 during the off half of every blink cycle, so it cannot prove
-- the warn state either way).
local function actualHazardOn(ev)
  if type(ev) ~= 'table' then return nil end
  if ev.hazard_enabled ~= nil then
    return ev.hazard_enabled == true or ev.hazard_enabled == 1
  end
  if actualBlinkerDir(ev) == 'hazard' then return true end
  return nil
end

-- Target headlight state while Autopilot is active (pure): always at
-- least low beam; high beam at night. With Auto Headlight Dimming active
-- the dimming module owns the 1<->2 switching at night, so Autopilot only
-- ensures the lights are on (state 2 arms the dimming logic) and then
-- leaves 1/2 entirely to it. Returns nil when no command is needed.
local function autopilotLightsTarget(actual, isNight, dimmingActive)
  if isNight then
    if dimmingActive and actual ~= nil and actual > 0 then return nil end
    return 2
  end
  return 1
end

-- Emergency-braking hazard step (pure state machine): strong deceleration
-- from speed switches the hazards on for the braking manoeuvre; they stay
-- on while rolling and for 2 s after the car stops, then switch off.
local function emergencyHazardStep(hazard, speed, dt, now)
  if type(hazard) ~= 'table' then return false end
  speed = max(0, tonumber(speed) or 0)
  dt = clamp(tonumber(dt) or 0, 0, 0.5)
  now = tonumber(now) or os.clock()
  local prev = tonumber(hazard.previousSpeed)
  local triggered = false
  if prev ~= nil and dt > 0.03 and prev >= 8 and speed < prev then
    triggered = ((prev - speed) / dt) >= 4.5
  end
  hazard.previousSpeed = speed
  if triggered then
    hazard.active = true
    hazard.stoppedSince = speed <= 0.5 and now or nil
  end
  if hazard.active then
    if speed > 0.5 then
      hazard.stoppedSince = nil
    else
      if hazard.stoppedSince == nil then hazard.stoppedSince = now end
      if now - hazard.stoppedSince >= 2.0 then
        hazard.active = false
        hazard.stoppedSince = nil
      end
    end
  end
  return hazard.active and true or false
end

-- Velocity vector of a vehicle-props table (pure): the real velocity when
-- present, otherwise heading * speed.
local function propsVelocityXY(p)
  if not p then return nil, nil end
  local v = p.velocity
  if type(v) == 'table' and isNum(tonumber(v.x)) and isNum(tonumber(v.y)) then
    return tonumber(v.x), tonumber(v.y)
  end
  if p.dir and isNum(tonumber(p.speed)) then
    local dl = sqrt((tonumber(p.dir.x) or 0) ^ 2 + (tonumber(p.dir.y) or 0) ^ 2)
    if dl > 1e-6 then
      return tonumber(p.dir.x) / dl * tonumber(p.speed),
        tonumber(p.dir.y) / dl * tonumber(p.speed)
    end
  end
  return nil, nil
end

-- Dangerous-vehicle detection for the horn (pure): a threat is a real
-- collision course (closest approach within the combined vehicle widths
-- within 2.5 s), an urgent same-lane rear-end closing situation, or a
-- vehicle cutting sideways into the ego lane. Ordinary traffic -- a queue
-- ahead, an oncoming car in its own lane, a vehicle merely being yielded
-- to -- is not a threat and must not trigger the horn.
local function hornThreat(ctx, props)
  if not ctx or not props or not props.center_pos or not props.dir then return nil end
  local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  local rl = props.dir_right
    and sqrt(props.dir_right.x * props.dir_right.x + props.dir_right.y * props.dir_right.y) or nil
  if fl < 1e-6 or not rl or rl < 1e-6 then return nil end
  local fx, fy = props.dir.x / fl, props.dir.y / fl
  local rx, ry = props.dir_right.x / rl, props.dir_right.y / rl
  local egoHalfX = tonumber(props.half_x) or 0.9
  local egoHalfY = tonumber(props.half_y) or 2.2
  local egoGroundZ = (props.center_pos.z or 0) - (tonumber(props.half_z) or 0.8)
  local evx, evy = propsVelocityXY(props)
  if evx == nil then evx, evy = fx * (tonumber(props.speed) or 0), fy * (tonumber(props.speed) or 0) end
  local ownId = props.id
  if ownId == nil and ctx.veh and ctx.veh.getID then
    local ok, id = pcall(function() return ctx.veh:getID() end)
    if ok then ownId = id end
  end

  local best = nil
  local seen = {}
  local function consider(otherProps, objectId)
    if type(otherProps) ~= 'table' or not otherProps.center_pos then return end
    local id = otherProps.id or objectId
    if id ~= nil and (id == ownId or seen[id]) then return end
    if id ~= nil then seen[id] = true end
    local dx = otherProps.center_pos.x - props.center_pos.x
    local dy = otherProps.center_pos.y - props.center_pos.y
    if dx * dx + dy * dy > 4900 then return end
    local otherGroundZ = (otherProps.center_pos.z or 0) - (tonumber(otherProps.half_z) or 0.8)
    if abs(otherGroundZ - egoGroundZ) > 3 then return end
    local lon = dx * fx + dy * fy
    local lat = dx * rx + dy * ry
    local otherHalfX = tonumber(otherProps.half_x) or 0.9
    local otherHalfY = tonumber(otherProps.half_y) or 2.2
    local widthSum = egoHalfX + otherHalfX
    local ovx, ovy = propsVelocityXY(otherProps)
    if ovx == nil then ovx, ovy = 0, 0 end
    local rvx, rvy = ovx - evx, ovy - evy
    local relSpeed2 = rvx * rvx + rvy * rvy

    local headingDot = nil
    if otherProps.dir then
      local odl = sqrt((tonumber(otherProps.dir.x) or 0) ^ 2 + (tonumber(otherProps.dir.y) or 0) ^ 2)
      if odl > 1e-6 then
        headingDot = fx * (tonumber(otherProps.dir.x) / odl)
          + fy * (tonumber(otherProps.dir.y) / odl)
      end
    end
    local sameDirection = headingDot ~= nil and headingDot > 0.5

    local threat = nil
    if relSpeed2 > 0.04 then
      local tca = -(dx * rvx + dy * rvy) / relSpeed2
      if tca >= 0 and tca <= 2.5 then
        local fdx, fdy = dx + rvx * tca, dy + rvy * tca
        local dca = sqrt(fdx * fdx + fdy * fdy)
        if dca <= widthSum + 0.7 then
          if sameDirection and lon > 0 and abs(lat) <= widthSum + 0.4 then
            -- Plain rear-end closing: only horn when genuinely urgent
            -- (imminent impact by bumper gap, or the lead vehicle braking hard).
            local otherBraking = otherProps.acceleration
              and tonumber(otherProps.acceleration.y) or 0
            local gap = lon - egoHalfY - otherHalfY
            local closing = (evx * fx + evy * fy) - (ovx * fx + ovy * fy)
            local gapTtc = closing > 0.1 and gap / closing or huge
            if gapTtc < 0.9 or otherBraking >= 3 then
              threat = { vehicleId = id, kind = 'rear-end', ttc = gapTtc, dca = dca }
            end
          else
            threat = { vehicleId = id, kind = 'collision-course', ttc = tca, dca = dca }
          end
        end
      end
    end

    if not threat and sameDirection and lon > -2 and lon < 30 and abs(lat) < 5 then
      -- Cutting sideways into the ego lane from alongside/ahead.
      local latRate = rvx * rx + rvy * ry
      local closingSideways = lat ~= 0 and (-latRate * (lat > 0 and 1 or -1)) or 0
      if closingSideways > 1.2 and abs(lat) <= widthSum + 2.4 then
        threat = { vehicleId = id, kind = 'cut-in', ttc = nil, dca = abs(lat) }
      end
    end

    if threat and (not best or (threat.ttc or 99) < (best.ttc or 99)) then
      best = threat
    end
  end

  local gaveCandidates = false
  local front = ctx.frontData
  if type(front) == 'table' then
    for _, slot in ipairs({ 2, 3 }) do
      local detections = front[slot]
      if type(detections) == 'table' and #detections > 0 then
        gaveCandidates = true
        for _, d in ipairs(detections) do
          local op = type(d) == 'table' and d.other_veh_props or nil
          consider(op, op and op.id)
        end
      end
    end
  end
  if type(front) ~= 'table' and ctx.scanVehicles
    and type(extra_utils.getVehicleProperties) == 'function'
    and type(extra_utils.isVehicleGhost) == 'function' then
    local objects = rawget(_G, 'be')
    if objects and type(objects.getObjectCount) == 'function'
      and type(objects.getObject) == 'function' then
      local okCount, count = pcall(function() return objects:getObjectCount() end)
      if okCount and type(count) == 'number' then
        for i = 0, count - 1 do
          local okObject, other = pcall(function() return objects:getObject(i) end)
          local okId, id = pcall(function() return other and other:getID() end)
          if okObject and other and okId and id ~= ownId then
            local okProps, otherProps = pcall(extra_utils.getVehicleProperties, other)
            if okProps and otherProps then
              local okGhost, ghost = pcall(extra_utils.isVehicleGhost, other, otherProps)
              if okGhost and not ghost then consider(otherProps, id) end
            end
          end
        end
      end
    end
  end
  return best
end

-- Horn blast gate (pure state machine): a threat starts one short blast
-- (0.7 s); the cooldown (7 s) prevents repeated honking in continuing
-- traffic. Returns sounding, started.
local function hornStep(horn, threat, now)
  if type(horn) ~= 'table' then return false, false end
  now = tonumber(now) or os.clock()
  local started = false
  if threat and now >= (horn.cooldownUntil or -9) and now >= (horn.untilAt or -9) then
    horn.untilAt = now + 0.7
    horn.cooldownUntil = now + 7.0
    started = true
  end
  return (horn.untilAt ~= nil and now < horn.untilAt), started
end

-- Graduated response while Autopilot is stopped mid-route with no signal
-- hold (e.g. waiting to turn left across an oncoming vehicle that is also
-- stuck turning): wait briefly, creep around the blocker, reverse a
-- little to free space, reroute, and finally give up to the driver.
local function stuckPhaseFor(timer)
  timer = timer or 0
  if timer < 4 then return 'none' end
  if timer < 7 then return 'wait' end
  if timer < 12 then return 'nudge' end
  if timer < 15 then return 'reverse' end
  if timer < 22 then return 'reroute' end
  return 'giveup'
end

-- Rate-limited speed target (pure): ramp towards target with bounded
-- acceleration/braking so supervision caps do not jerk the car between
-- brake and throttle.
local function rampSpeed(current, target, dt, accel, decel)
  if current == nil then return target end
  dt = clamp(dt or 0, 0, 0.5)
  local diff = target - current
  local maxUp = (accel or 1.2) * dt
  local maxDown = (decel or 2.5) * dt
  if diff > maxUp then diff = maxUp elseif diff < -maxDown then diff = -maxDown end
  return current + diff
end

local function signalKindFromState(stateName, action)
  if type(stateName) == 'string' and stateName ~= '' and stateName ~= 'none' then
    if stateName:find('red', 1, true) and not stateName:find('Flashing', 1, true) then return 'stop' end
    if stateName:find('Flashing', 1, true) and stateName:find('red', 1, true) then return 'briefStop' end
    if stateName:find('yellow', 1, true) or stateName:find('Yellow', 1, true) then return 'alert' end
    if stateName:find('green', 1, true) then return 'go' end
    if stateName:find('Stop', 1, true) or stateName:find('stop', 1, true) then return 'briefStop' end
    if stateName:find('Slow', 1, true) or stateName:find('slow', 1, true) then return 'slow' end
  end
  local a = tonumber(action) or 0
  if a == 2 then return 'stop' end
  if a == 3 then return 'briefStop' end
  if a == 4 then return 'yield' end
  if a == 5 then return 'slow' end
  if a == 1 then return 'alert' end
  return 'go'
end

-- Lane-centering steering correction to apply on top of the AI steering
-- (pure): pass the LC assist delta through, but suppress it while
-- Autopilot is turning at an intersection, changing lanes, or creeping
-- around a blocker -- the LC path (straight-through preference) would
-- fight those manoeuvres. Bounded to the LC steer limit.
local function lcCorrectionFor(decision, appliedDelta, steerLimit)
  if type(appliedDelta) ~= 'number' or appliedDelta ~= appliedDelta then return 0 end
  if decision then
    if decision.turnDir and decision.turnDir ~= 0 then return 0 end
    if decision.laneChange then return 0 end
    if decision.stuckPhase == 'nudge' then return 0 end
  end
  local limit = steerLimit or 0.15
  return clamp(appliedDelta, -limit, limit)
end

-- BeamNG's AI uses currentRoute.laneChanges[1].side for both the lateral
-- maneuver and its own indicator (ai.lua: side<0 toggles left, side>0 right).
-- Keep that sign unchanged; a velocity-derived correction can be stale or
-- transient and must not make Autopilot fight the AI's own lane-change lamp.
-- A zero side is BeamNG's "cancelled/no change" marker, not a right change.
local function laneChangeDir(side)
  side = tonumber(side)
  if not side or side == 0 then return nil end
  return side < 0 and -1 or 1
end

local function signalStopActive(signal)
  return signal ~= nil and not signal.infoOnly
    and (signal.kind == 'stop' or signal.kind == 'briefStop')
    and isNum(signal.stopDist) and signal.stopDist >= -2
end

-- A stopped lead car at an active stop signal is a queue, not an obstacle to
-- pass. Return a gradual speed cap to a 3 m bumper gap and a hard hold once the
-- car reaches that gap. Prefer the sensor's same-road list; use a vehicle
-- scan only when the extension explicitly opts in and that list has no match.
local function stoppedLeadAhead(ctx, props)
  if not ctx or not props or not props.center_pos or not props.dir or not props.dir_right then return nil end
  local fx, fy = props.dir.x, props.dir.y
  local rx, ry = props.dir_right.x, props.dir_right.y
  local fl, rl = sqrt(fx * fx + fy * fy), sqrt(rx * rx + ry * ry)
  if fl < 1e-6 or rl < 1e-6 then return nil end
  fx, fy, rx, ry = fx / fl, fy / fl, rx / rl, ry / rl

  local halfX = tonumber(props.half_x) or 1.0
  local halfY = tonumber(props.half_y) or 2.2
  local groundZ = (props.center_pos.z or 0) - (tonumber(props.half_z) or 0.8)
  local candidates = nil
  if type(ctx.frontData) == 'table' then
    candidates = type(ctx.frontData[3]) == 'table' and ctx.frontData[3] or ctx.frontData[2]
  end

  local best = nil
  local function consider(otherProps)
    local pos = otherProps and otherProps.center_pos
    local otherSpeed = otherProps and tonumber(otherProps.speed)
    if not pos or not otherSpeed or otherSpeed > 1.5 then return end
    local dx, dy = pos.x - props.center_pos.x, pos.y - props.center_pos.y
    local longitudinal = dx * fx + dy * fy
    local lateral = dx * rx + dy * ry
    if longitudinal <= 0 or longitudinal >= 80 then return end

    local otherHalfX = tonumber(otherProps.half_x) or 1.0
    local otherHalfY = tonumber(otherProps.half_y) or 2.2
    if abs(lateral) > halfX + otherHalfX + 0.6 then return end
    local otherGroundZ = (pos.z or 0) - (tonumber(otherProps.half_z) or 0.8)
    if abs(otherGroundZ - groundZ) > 3.0 then return end

    if otherProps.dir then
      local ohx, ohy = otherProps.dir.x, otherProps.dir.y
      local ohl = sqrt(ohx * ohx + ohy * ohy)
      if ohl > 1e-6 and (fx * ohx + fy * ohy) / ohl < 0.5 then return end
    end

    if not best or longitudinal < best.longitudinal then
      local safeDistance = longitudinal - halfY - otherHalfY - 3.0
      local cap = sqrt(2 * 1.5 * max(safeDistance - 0.8, 0))
      best = {
        longitudinal = longitudinal,
        distance = safeDistance,
        speedCapMs = cap,
        hold = safeDistance <= 1.2 or cap <= 0.7,
        vehicleId = otherProps.id,
      }
    end
  end

  if type(candidates) == 'table' then
    for _, data in ipairs(candidates) do
      consider(type(data) == 'table' and data.other_veh_props or nil)
    end
  end

  if not best and ctx.scanVehicles
    and type(extra_utils.getVehicleProperties) == 'function'
    and type(extra_utils.isVehicleGhost) == 'function' then
    local objects = rawget(_G, 'be')
    if objects and type(objects.getObjectCount) == 'function' and type(objects.getObject) == 'function' then
      local okCount, count = pcall(function() return objects:getObjectCount() end)
      local ownId = ctx.veh and ctx.veh.getID and ctx.veh:getID()
      if okCount and type(count) == 'number' then
        for i = 0, count - 1 do
          local okObject, other = pcall(function() return objects:getObject(i) end)
          local otherId = okObject and other and other.getID and other:getID() or nil
          if other and otherId ~= ownId then
            local okProps, otherProps = pcall(extra_utils.getVehicleProperties, other)
            if okProps and otherProps then
              local okGhost, ghost = pcall(extra_utils.isVehicleGhost, other, otherProps)
              if okGhost and not ghost then consider(otherProps) end
            end
          end
        end
      end
    end
  end
  return best
end

-- ---------------------------------------------------------------------------
-- Runtime state
-- ---------------------------------------------------------------------------

local S = {
  timer = 0,
  blinker = 0,          -- currently commanded: -1 left, +1 right, 0 off
  blinkerSent = nil,    -- last indicator dir actually sent to the vehicle
  blinkerSentAt = -9,   -- os.clock() of that send (in-flight guard)
  activeTurn = nil,     -- {dir, pos={x,y}, dist}
  weatherLabel = nil,
  briefStops = {},      -- instance name -> {holdUntil=.. , done=bool}
  activeStop = nil,     -- latched red-light instance {instance,pos,state}
  lastSignal = nil,     -- last signal seen {instance,pos,state,kind} (fixture latch)
  stuck = nil,          -- {timer, reverseRequested, rerouteRequested}
  signalActivatedAttempt = false,
  reachedTimer = 0,
  wrongWayTimer = 0,
  finalApproach = false,
  exactTarget = nil,    -- {x,y,z} numbers, captured while a route exists
  laneChangeSignal = nil, -- {key, dir, since} indicator lead-time tracking for the pending lane change
  hazard = { active = false, stoppedSince = nil, previousSpeed = nil,
    owned = false, sent = nil, sentAt = -9 }, -- emergency-braking hazards
  lightsSent = nil,     -- last headlight state commanded by Autopilot
  lightsSentAt = -9,
  nightHighSent = false, -- high beam already requested once to arm dimming
  horn = { untilAt = nil, cooldownUntil = -9, sent = false }, -- horn blast gate
  decision = nil,
}
M._state = S

local function queueCmd(veh, cmd)
  if veh and veh.queueLuaCommand then
    local ok = pcall(function() veh:queueLuaCommand(cmd) end)
    return ok
  end
  return false
end

-- Indicators must come on well before the intersection, not when entering
-- it: activate roughly 60 m ahead in town, up to ~140 m at highway speed
-- (several seconds of visible signalling before the turn).
local function blinkerActivationDist(speed)
  return clamp(40 + (speed or 0) * 4.0, 60, 140)
end

local function applyBlinker(veh, dir, ev, forceResend)
  S.blinker = dir
  local actual = actualBlinkerDir(ev)
  -- forceResend is used right after Autopilot switched its own hazards off:
  -- the electrics snapshot still shows the hazard state from before that
  -- command, but the queued hazard-off runs first, so the desired
  -- indicator can (and must) be sent immediately behind it.
  if actual == 'hazard' and not forceResend then return end
  if actual ~= nil then
    if actual == dir then
      S.blinkerSent = dir
      return
    end
    if S.blinkerSent == dir and (os.clock() - S.blinkerSentAt) < 0.3 then return end
  elseif S.blinkerSent == dir then
    return
  end
  if dir < 0 then
    -- Sent only on a real mismatch (see function head): re-sending every
    -- tick would reset the indicator pulse and freeze the lamp on.
    -- also repairs desync if the AI's own lane-change logic toggled it off.
    queueCmd(veh, "if electrics and electrics.set_left_signal then electrics.set_left_signal(true, true) end")
  elseif dir > 0 then
    queueCmd(veh, "if electrics and electrics.set_right_signal then electrics.set_right_signal(true, true) end")
  else
    queueCmd(veh, "if electrics and electrics.stop_turn_signal then electrics.stop_turn_signal() end")
  end
  S.blinkerSent = dir
  S.blinkerSentAt = os.clock()
end

-- Headlights while Autopilot is active: send only on a real mismatch (or
-- once when the electrics snapshot has no light information), so the
-- Auto Headlight Dimming module is not fought every update cycle.
local function applyLights(veh, state, ev)
  if not veh or state == nil then return end
  local actual = actualLightsState(ev)
  if actual ~= nil then
    if actual == state then
      S.lightsSent = state
      return
    end
    if S.lightsSent == state and (os.clock() - S.lightsSentAt) < 0.3 then return end
  elseif S.lightsSent == state then
    return
  end
  queueCmd(veh, string.format("if electrics and electrics.setLightsState then electrics.setLightsState(%d) end", state))
  S.lightsSent = state
  S.lightsSentAt = os.clock()
end

local function applyHazards(veh, on, ev)
  if not veh then return end
  local actual = actualHazardOn(ev)
  if actual ~= nil then
    if actual == on then
      S.hazard.sent = on
      return
    end
    if S.hazard.sent == on and (os.clock() - S.hazard.sentAt) < 0.3 then return end
  elseif S.hazard.sent == on then
    return
  end
  queueCmd(veh, string.format(
    "if electrics and electrics.set_warn_signal then electrics.set_warn_signal(%s) end",
    on and 'true' or 'false'))
  S.hazard.sent = on
  S.hazard.sentAt = os.clock()
end

-- Drive the emergency hazards for this update (returns true while hazards
-- should be shown). Hazards the driver switched on before the emergency
-- are left alone and are never switched off by Autopilot.
local function updateHazards(veh, active, ev)
  if active then
    local actual = actualHazardOn(ev)
    if actual == true and not S.hazard.owned and S.hazard.sent ~= true then
      return true -- pre-existing driver hazards; do not claim ownership
    end
    applyHazards(veh, true, ev)
    if S.hazard.sent == true then S.hazard.owned = true end
    return true
  end
  if S.hazard.owned then
    applyHazards(veh, false, ev)
    S.hazard.owned = false
  end
  return false
end

-- Night/darkness from GE core_environment (ctx.night may override it in
-- tests or when the extension already resolved it).
local function readIsNight(ctx)
  if ctx and type(ctx.night) == 'boolean' then return ctx.night end
  local env = rawget(_G, 'core_environment')
  if type(env) == 'table' and type(env.getLightState) == 'function' then
    local ok, state = pcall(env.getLightState)
    if ok and type(state) == 'table' then
      if type(state.isNight) == 'boolean' then return state.isNight end
      if state.phase == 'night' then return true end
      if state.phase == 'day' then return false end
    end
  end
  return false
end

local function applyHorn(veh, sounding)
  if not veh or type(S.horn) ~= 'table' then return end
  if sounding and not S.horn.sent then
    queueCmd(veh, "if electrics and electrics.horn then electrics.horn(true) end")
    S.horn.sent = true
  elseif not sounding and S.horn.sent then
    queueCmd(veh, "if electrics and electrics.horn then electrics.horn(false) end")
    S.horn.sent = false
  end
end

function M.stopBlinker(veh)
  S.blinker = 0
  S.blinkerSent = 0
  S.blinkerSentAt = os.clock()
  S.activeTurn = nil
  if veh then
    queueCmd(veh, "if electrics and electrics.stop_turn_signal then electrics.stop_turn_signal() end")
  end
end

local function resetEffects(veh)
  -- Switch off only hazards Autopilot itself switched on; hazards the
  -- driver enabled independently are left exactly as they are.
  if S.hazard and S.hazard.owned then
    applyHazards(veh, false, nil)
  end
  S.hazard = { active = false, stoppedSince = nil, previousSpeed = nil,
    owned = false, sent = nil, sentAt = -9 }
  S.lightsSent = nil
  S.lightsSentAt = -9
  S.nightHighSent = false
  if S.horn and S.horn.sent then
    queueCmd(veh, "if electrics and electrics.horn then electrics.horn(false) end")
  end
  S.horn = { untilAt = nil, cooldownUntil = -9, sent = false }
  M.stopBlinker(veh)
  S.briefStops = {}
  S.activeStop = nil
  S.lastSignal = nil
  S.stuck = nil
  S.reachedTimer = 0
  S.finalApproach = false
  S.laneChangeSignal = nil
  if S.weatherLabel ~= nil then
    S.weatherLabel = nil
    if veh then
      queueCmd(veh, "if ai and ai.setAggression then ai.setAggression(0.3) end")
    end
  end
end
M.resetEffects = resetEffects

-- ---------------------------------------------------------------------------
-- Route analysis (GE core_groundMarkers.routePlanner)
-- ---------------------------------------------------------------------------

local ROUTE_COPY_MAX_DIST = 260

local function analyzeRoute()
  local gm = rawget(_G, 'core_groundMarkers')
  if type(gm) ~= 'table' then return nil end
  local planner = gm.routePlanner
  if type(planner) ~= 'table' then return nil end
  local path = planner.path
  if type(path) ~= 'table' or #path < 1 then return nil end

  local points = {}
  local cum = {}
  local acc = 0
  for i = 1, #path do
    local node = path[i]
    if type(node) == 'table' and node.pos then
      if #points > 0 then
        local prev = points[#points]
        local dx, dy = node.pos.x - prev.x, node.pos.y - prev.y
        acc = acc + sqrt(dx * dx + dy * dy)
      end
      points[#points + 1] = { x = node.pos.x, y = node.pos.y, z = node.pos.z or 0 }
      cum[#cum + 1] = acc
      if acc > ROUTE_COPY_MAX_DIST then break end
    end
  end
  if #points == 0 then return nil end
  -- Last named waypoint: scan backwards from the route end (cheap).
  -- This is where Autopilot finishes ("route done"), as with the base AI.
  local lastWp = nil
  local lastWpPos = nil
  for i = #path, 1, -1 do
    local node = path[i]
    if type(node) == 'table' and type(node.wp) == 'string' and node.wp ~= '' then
      lastWp = node.wp
      if node.pos then
        lastWpPos = { x = node.pos.x, y = node.pos.y, z = node.pos.z or 0 }
      end
      break
    end
  end

  -- Exact destination: the fixed target node appended by the route planner
  -- (last path point), which may be an arbitrary clicked position, not a
  -- named waypoint. Fall back to getNextFixedWP()/getTargetPos().
  local exact = nil
  local okFixed, fixedPos = pcall(function()
    if planner.getNextFixedWP then return planner:getNextFixedWP() end
  end)
  if okFixed and fixedPos and isNum(fixedPos.x) then
    exact = { x = fixedPos.x, y = fixedPos.y, z = fixedPos.z or 0 }
  end
  if not exact and type(gm.getTargetPos) == 'function' then
    local ok, tp = pcall(gm.getTargetPos)
    if ok and tp and isNum(tp.x) then exact = { x = tp.x, y = tp.y, z = tp.z or 0 } end
    if ok and type(tp) == 'string' and tp ~= '' then
      lastWp = lastWp or tp
    end
  end
  if not exact then
    local lastNode = path[#path]
    if type(lastNode) == 'table' and lastNode.pos then
      exact = { x = lastNode.pos.x, y = lastNode.pos.y, z = lastNode.pos.z or 0 }
    else
      local lp = points[#points]
      exact = { x = lp.x, y = lp.y, z = lp.z }
    end
  end

  -- Remaining distance: prefer planner's maintained distToTarget, else
  -- sum the copied prefix and add the straight remainder to the exact point.
  local remaining = nil
  local first = path[1]
  if type(first) == 'table' and isNum(first.distToTarget) and first.distToTarget >= 0 then
    remaining = first.distToTarget
  elseif isNum(planner.distance) then
    remaining = planner.distance
  else
    remaining = cum[#cum]
    local lp = points[#points]
    local dx, dy = exact.x - lp.x, exact.y - lp.y
    remaining = remaining + sqrt(dx * dx + dy * dy)
  end
  -- When we only copied a prefix, remaining from distToTarget is the full
  -- remainder; keep points as the prefix (enough for turns/final approach).
  return { points = points, cum = cum, exact = exact, remaining = remaining, lastWp = lastWp, lastWpPos = lastWpPos }
end
M._analyzeRoute = analyzeRoute

-- Waypoint name list for ai.driveUsingPath, taken from the navigation
-- planner's (legal-direction biased) route instead of a single destination
-- waypoint. The manual AI's own first leg (getPointNodePath with
-- dirMult=nil) has no wrong-way penalty and can set off against traffic
-- along the current segment; feeding it the planner route ahead of the
-- vehicle avoids that. The first entry is the first named node at least
-- `minAhead` metres along the route.
local function buildRouteWpList(minAhead)
  local gm = rawget(_G, 'core_groundMarkers')
  if type(gm) ~= 'table' then return nil end
  local planner = gm.routePlanner
  if type(planner) ~= 'table' or type(planner.path) ~= 'table' or #planner.path == 0 then return nil end
  minAhead = minAhead or 35
  local named = {}
  local acc = 0
  local prev = nil
  for i = 1, #planner.path do
    local node = planner.path[i]
    if type(node) == 'table' and node.pos then
      if prev then
        local dx, dy = node.pos.x - prev.x, node.pos.y - prev.y
        acc = acc + sqrt(dx * dx + dy * dy)
      end
      prev = node.pos
      if type(node.wp) == 'string' and node.wp ~= '' then
        named[#named + 1] = { wp = node.wp, cum = acc }
      end
    end
  end
  if #named == 0 then return nil end
  local startIdx = 1
  for i = 1, #named do
    if named[i].cum >= minAhead then startIdx = i; break end
    startIdx = i
  end
  local list = {}
  for i = startIdx, #named do list[#list + 1] = named[i].wp end
  if #list > 600 then
    local stride = math.ceil(#list / 600)
    local decimated = {}
    for i = 1, #list, stride do decimated[#decimated + 1] = list[i] end
    if decimated[#decimated] ~= list[#list] then decimated[#decimated + 1] = list[#list] end
    list = decimated
  end
  return list
end
M.buildRouteWpList = buildRouteWpList

-- Alignment of the vehicle heading with the planned route (used before
-- engaging). Returns nil when it cannot be determined. A vehicle well off
-- the route (yard/parking area) may legitimately face away from it while
-- Autopilot manoeuvres back to the road, so engagement is allowed there;
-- the off-road escape planner in update() takes over from that point.
function M.checkEngageAlignment(veh)
  if not veh then return nil end
  local props = extra_utils.getVehicleProperties and extra_utils.getVehicleProperties(veh)
  if not props or not props.dir or not props.center_pos then return nil end
  local route = analyzeRoute()
  if not route or not route.points then return nil end
  local latAbs = routeLateral(route.points, route.cum, props.center_pos.x, props.center_pos.y)
  if latAbs and latAbs > 4.5 then return 1 end
  return routeAlignment(props.dir.x, props.dir.y, props.center_pos.x, props.center_pos.y,
    route.points, route.cum, 20)
end

-- ---------------------------------------------------------------------------
-- Traffic signals (GE)
-- ---------------------------------------------------------------------------

local function checkSignal(veh, props, route)
  local ts = rawget(_G, 'core_trafficSignals')
  if type(ts) ~= 'table' or type(ts.getMapNodeSignals) ~= 'function' then return nil end
  if not props or not props.center_pos or not props.dir then return nil end
  if not (extra_utils.getClosestRoadInfo) then return nil end

  local okActive, data = pcall(function() return ts.getData() end)
  if not okActive or type(data) ~= 'table' then return nil end
  if not data.active then
    -- Freeroam maps may load signals without activating the simulation;
    -- supervision needs live states, so activate once (no autoRun: when
    -- loaded, sequences are already set up and this only resumes timers).
    if data.loaded and not S.signalActivatedAttempt and type(ts.setActive) == 'function' then
      S.signalActivatedAttempt = true
      pcall(ts.setActive, true)
      local ok2, data2 = pcall(function() return ts.getData() end)
      if ok2 and type(data2) == 'table' then data = data2 end
    end
    if not data.active then return nil end
  end

  -- A red stop is latched while the vehicle waits so a junction-road lookup
  -- cannot drop the stop line. The latch must not freeze its color: the
  -- signal can change while we are stopped and its node entry may disappear
  -- for several frames. Refresh the live instance before any synthetic result
  -- is built; otherwise the cached red would keep commanding a hold forever.
  local function refreshCachedSignal(src)
    if not src or not src.instance or type(ts.getSignalByName) ~= 'function' then return nil end
    local ok, stateName = pcall(function()
      local instance = ts.getSignalByName(src.instance)
      if instance and instance.getState then return instance:getState() end
    end)
    if not ok or type(stateName) ~= 'string' or stateName == '' then return nil end
    src.state = stateName
    src.kind = stateName == 'none' and 'go' or signalKindFromState(stateName, src.action)
    return src.kind
  end

  local activeStopKind = refreshCachedSignal(S.activeStop)
  refreshCachedSignal(S.lastSignal)
  if S.activeStop and activeStopKind and activeStopKind ~= 'stop'
    and activeStopKind ~= 'briefStop' then
    S.activeStop = nil
  end

  local okMap, mapSignals = pcall(ts.getMapNodeSignals)
  if not okMap or type(mapSignals) ~= 'table' then return nil end

  -- Candidate positions: ego vehicle plus route lookahead points. Near an
  -- intersection findClosestRoad can already return the crossing segment,
  -- so also check the segments the car is about to enter along its route.
  local candidates = { props.center_pos }
  if route and route.points and route.cum and #route.points >= 2 then
    for _, d in ipairs({ 18, 35 }) do
      if route.cum[#route.cum] > d then
        local p = pointAtDistance(route.points, route.cum, d)
        if p then
          if type(vec3) == 'function' then
            candidates[#candidates + 1] = vec3(p.x, p.y, p.z or 0)
          else
            candidates[#candidates + 1] = p
          end
        end
      end
    end
  end

  local vehId = veh and veh.getID and veh:getID()
  local speed = props.speed or 0
  local fallbackPose = {
    x = props.center_pos.x, y = props.center_pos.y,
    gz = (props.center_pos.z or 0) - (props.half_z or 0.8),
    fx = props.dir.x, fy = props.dir.y,
  }
  local best = nil
  local seen = {}

  local function consider(dec)
    if not dec then return end
    if best == nil then
      best = dec
    else
      local rank = { stop = 5, briefStop = 4, alert = 3, yield = 2, slow = 1 }
      if (rank[dec.kind] or 0) > (rank[best.kind] or 0) then best = dec end
    end
  end

  local function copyPos(pos, fallback)
    local src = pos or fallback
    if src and isNum(src.x) and isNum(src.y) then
      return { x = src.x, y = src.y, z = src.z or 0 }
    end
    return nil
  end

  for _, candPos in ipairs(candidates) do
    local n1, n2 = extra_utils.getClosestRoadInfo(candPos)
    if n1 and n2 then
      local entries = (mapSignals[n1] and mapSignals[n1][n2]) or (mapSignals[n2] and mapSignals[n2][n1])
      if type(entries) == 'table' then
        for _, entry in ipairs(entries) do
          if type(entry) == 'table' and entry.instance and not seen[entry.instance] then
            local instance = nil
            if type(ts.getSignalByName) == 'function' then
              local ok, inst = pcall(ts.getSignalByName, entry.instance)
              if ok then instance = inst end
            end
            local signalPos = (instance and instance.pos) or entry.pos
            local sameRoad = not signalPos or visionRoadNetwork.matchesPath(
              signalPos, instance and instance.dir, route and route.points, fallbackPose)
            if sameRoad then
              seen[entry.instance] = true
            local relDist, aheadDot = nil, nil
            if instance and instance.getVehPlacement and vehId ~= nil then
              local ok, placement = pcall(function() return instance:getVehPlacement(vehId) end)
              if ok and type(placement) == 'table' and isNum(placement.relDist) then
                relDist = placement.relDist
                aheadDot = placement.dot
              end
            end
            if relDist == nil and entry.pos and props.center_pos then
              local dx, dy = entry.pos.x - props.center_pos.x, entry.pos.y - props.center_pos.y
              local dist = sqrt(dx * dx + dy * dy)
              local fdx, fdy = props.dir.x, props.dir.y
              local flen = sqrt(fdx * fdx + fdy * fdy)
              if flen > 1e-6 and dist > 1e-6 then
                aheadDot = (dx * fdx + dy * fdy) / (dist * flen)
                relDist = -((props.center_pos.x - entry.pos.x) * (fdx / flen) + (props.center_pos.y - entry.pos.y) * (fdy / flen))
              end
            end
            if isNum(relDist) and (aheadDot == nil or aheadDot > 0.3 or relDist >= 0) then
              local stateName = entry.state
              local liveStateRead = false
              if instance and instance.getState then
                local ok, st = pcall(function() return instance:getState() end)
                if ok and type(st) == 'string' and st ~= '' then
                  stateName = st
                  liveStateRead = true
                end
              end
              local kind = liveStateRead and stateName == 'none' and 'go'
                or signalKindFromState(stateName, entry.action)
              local stopDist = -relDist
              local posCopy = copyPos(entry.pos, instance and instance.pos)
              if posCopy then
                S.lastSignal = {
                  instance = entry.instance, pos = posCopy, state = stateName,
                  kind = kind, action = entry.action,
                }
              end
              if relDist >= 0 then
                -- Stop line just passed: information-only fixture (no braking),
                -- kept until ~6 m past the signal so it stays visible while
                -- crossing the intersection.
                if S.activeStop and S.activeStop.instance == entry.instance then
                  S.activeStop = nil
                end
                local latch = S.briefStops[entry.instance]
                if latch and latch.done then S.briefStops[entry.instance] = nil end
                consider({
                  hold = false, capMs = nil, profile = false, kind = kind, infoOnly = true,
                  instance = entry.instance, state = stateName, pos = posCopy, stopDist = stopDist,
                })
              elseif relDist < 5 or (kind == 'go' and relDist < 12) then
                if kind == 'stop' or kind == 'briefStop' then
                  -- Latch stop lines (red AND stop signs) so braking does not
                  -- drop out when the closest-road lookup switches to the
                  -- crossing segment inside the junction area.
                  S.activeStop = {
                    instance = entry.instance,
                    pos = posCopy,
                    state = stateName,
                    action = entry.action,
                    kind = kind,
                  }
                elseif S.activeStop and S.activeStop.instance == entry.instance then
                  S.activeStop = nil
                end
                local latch = S.briefStops[entry.instance]
                if not (latch and latch.done) then
                  local dec = signalDecision(kind, stopDist, speed)
                  if dec then
                    dec.instance = entry.instance
                    dec.state = stateName
                    dec.pos = posCopy
                    dec.stopDist = stopDist
                    dec.kind = kind
                    consider(dec)
                  elseif kind == 'go' then
                    -- Green light: no braking, but still reported so the
                    -- vision app shows the fixture (like Tesla FSD).
                    consider({
                      hold = false, capMs = nil, profile = false, kind = 'go', infoOnly = true,
                      instance = entry.instance, state = stateName, pos = posCopy, stopDist = stopDist,
                    })
                  end
                end
              end
            end
            end
          end
        end
      end
    end
  end

  -- Latched signals: keep braking to a red line even when the current
  -- segment no longer reports it (junction area), and keep ANY signal
  -- (including green) visible as a fixture until ~6 m past it.
  local function synthetic(src, brakingKind)
    if not src or not src.pos or not props.center_pos or not props.dir then return nil end
    local sp = src.pos
    if not (isNum(sp.x) and isNum(sp.y)) then return nil end
    local dx, dy = sp.x - props.center_pos.x, sp.y - props.center_pos.y
    local dist = sqrt(dx * dx + dy * dy)
    local flen = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
    if flen < 1e-6 or dist < 1e-6 or dist >= 180 then return nil end
    local fwdDist = (dx * (props.dir.x / flen) + dy * (props.dir.y / flen))
    if fwdDist < -6 then return nil end -- passed and gone: caller clears latch
    if brakingKind and fwdDist >= 0 then
      local dec = signalDecision(brakingKind, fwdDist, speed)
      if dec then
        dec.instance = src.instance
        dec.state = src.state
        dec.pos = { x = sp.x, y = sp.y, z = sp.z or 0 }
        dec.stopDist = fwdDist
        dec.kind = brakingKind
        dec.latched = true
        return dec
      end
    end
    return {
      hold = false, capMs = nil, profile = false, kind = src.kind or brakingKind,
      infoOnly = true, latched = true, instance = src.instance, state = src.state,
      pos = { x = sp.x, y = sp.y, z = sp.z or 0 }, stopDist = fwdDist,
    }
  end

  if best == nil and S.activeStop then
    local dec = synthetic(S.activeStop, S.activeStop.kind or 'stop')
    if dec then
      best = dec
    else
      S.activeStop = nil
    end
  end
  if best == nil and S.lastSignal then
    local dec = synthetic(S.lastSignal, nil)
    if dec then
      best = dec
    else
      S.lastSignal = nil
    end
  end
  return best
end
M._checkSignal = checkSignal

-- ---------------------------------------------------------------------------
-- Weather (GE)
-- ---------------------------------------------------------------------------

local function readWeather()
  local precip, fog, tempK, preset = nil, nil, nil, nil
  local env = rawget(_G, 'core_environment')
  if type(env) == 'table' then
    if type(env.getPrecipitation) == 'function' then
      local ok, v = pcall(env.getPrecipitation); if ok then precip = v end
    end
    if type(env.getFogDensity) == 'function' then
      local ok, v = pcall(env.getFogDensity); if ok then fog = v end
    end
    if type(env.getTemperatureK) == 'function' then
      local ok, v = pcall(env.getTemperatureK); if ok then tempK = v end
    end
  end
  local weather = rawget(_G, 'core_weather')
  if type(weather) == 'table' and type(weather.getCurrentWeatherPreset) == 'function' then
    local ok, v = pcall(weather.getCurrentWeatherPreset); if ok then preset = v end
  end
  return classifyWeather(precip, fog, tempK, preset)
end
M._readWeather = readWeather

-- Is a vehicle alongside in the target lane (blind-spot check from the
-- front-sensor vehicle list)? dirSign: -1 left lane, +1 right lane.
local function adjacentLaneBlocked(ctx, dirSign, props)
  if not ctx or not props or not props.center_pos or not props.dir or not props.dir_right then return false end
  local front = ctx.frontData
  if type(front) ~= 'table' or type(front[2]) ~= 'table' then return false end
  local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  local rl = sqrt(props.dir_right.x * props.dir_right.x + props.dir_right.y * props.dir_right.y)
  if fl < 1e-6 or rl < 1e-6 then return false end
  local fx, fy = props.dir.x / fl, props.dir.y / fl
  local rx, ry = props.dir_right.x / rl, props.dir_right.y / rl
  for _, d in ipairs(front[2]) do
    local op = type(d) == 'table' and d.other_veh_props or nil
    if op and op.center_pos then
      local relx, rely = op.center_pos.x - props.center_pos.x, op.center_pos.y - props.center_pos.y
      local lon = relx * fx + rely * fy
      local lat = relx * rx + rely * ry
      local inBand = dirSign > 0
        and (lat > 1.2 and lat < 5.5)
        or (lat < -1.2 and lat > -5.5)
      if inBand and lon > -4 and lon < 20 then return true end
    end
  end
  return false
end

-- Left turns cross the opposing through lane. BeamNG's traffic AI follows
-- its route target but does not consistently yield to live opposing traffic,
-- so supervise that conflict explicitly using the same GE vehicle records as
-- the vision app. Only approaching, same-level vehicles whose predicted
-- intersection occupancy overlaps ours are considered; crossing traffic and
-- vehicles that have already cleared the turn point are ignored. Stationary
-- opposing vehicles only block when they physically occupy the conflict
-- zone: a queue stopped upstream or a vehicle waiting in an offset
-- merge/acceleration lane is not traffic to yield to here (ego would
-- otherwise stop before the merge lane and wait indefinitely).
local function leftTurnConflict(ctx, props, turn)
  if not ctx or not props or not props.center_pos or not props.dir
    or not props.dir_right or not turn or turn.dir ~= -1 or not turn.pos
    or (isNum(turn.angle) and abs(turn.angle) < 0.55) then
    return nil
  end

  local fx, fy = props.dir.x, props.dir.y
  local rx, ry = props.dir_right.x, props.dir_right.y
  local fl, rl = sqrt(fx * fx + fy * fy), sqrt(rx * rx + ry * ry)
  if fl < 1e-6 or rl < 1e-6 then return nil end
  fx, fy, rx, ry = fx / fl, fy / fl, rx / rl, ry / rl

  local toTurnX = turn.pos.x - props.center_pos.x
  local toTurnY = turn.pos.y - props.center_pos.y
  local egoDistance = toTurnX * fx + toTurnY * fy
  local egoLateral = toTurnX * rx + toTurnY * ry
  if egoDistance < -2 or egoDistance > 150 or abs(egoLateral) > 18 then return nil end

  local egoHalfLength = max(tonumber(props.half_y) or 2.2, 1.5)
  local egoHalfWidth = tonumber(props.half_x) or 0.9
  local egoGroundZ = (props.center_pos.z or 0) - (tonumber(props.half_z) or 0.8)
  local egoSpeed = max(0, tonumber(props.speed) or 0)
  -- Use a cautious minimum approach speed when stopped. Otherwise a stopped
  -- car would appear to have infinite time to reach the turn and miss a fast
  -- opposing vehicle that arrives while we accelerate from rest.
  local egoPlanSpeed = max(egoSpeed, 5)
  local egoEntryTime = max(0, egoDistance - egoHalfLength - 3) / egoPlanSpeed
  local egoOccupancy = clamp(3.0 + egoHalfLength / egoPlanSpeed, 3.5, 5.0)
  local ownId = props.id
  if ownId == nil and ctx.veh and ctx.veh.getID then
    local ok, id = pcall(function() return ctx.veh:getID() end)
    if ok then ownId = id end
  end

  local best = nil
  local seen = {}
  local function consider(otherProps, objectId)
    if type(otherProps) ~= 'table' or not otherProps.center_pos or not otherProps.dir then return end
    local id = otherProps.id or objectId
    if id ~= nil and (id == ownId or seen[id]) then return end

    local odx, ody = otherProps.dir.x, otherProps.dir.y
    if not isNum(odx) or not isNum(ody) then return end
    local otherHeadingLength = sqrt(odx * odx + ody * ody)
    if otherHeadingLength < 1e-6 then return end
    odx, ody = odx / otherHeadingLength, ody / otherHeadingLength
    if fx * odx + fy * ody > -0.55 then return end

    local relX = otherProps.center_pos.x - props.center_pos.x
    local relY = otherProps.center_pos.y - props.center_pos.y
    if abs(relX * rx + relY * ry) > 16 then return end
    local otherHalfLength = max(tonumber(otherProps.half_y) or 2.2, 1.5)
    local otherHalfHeight = tonumber(otherProps.half_z) or 0.8
    local otherGroundZ = (otherProps.center_pos.z or 0) - otherHalfHeight
    if abs(otherGroundZ - egoGroundZ) > 3 then return end

    local otherToTurnX = turn.pos.x - otherProps.center_pos.x
    local otherToTurnY = turn.pos.y - otherProps.center_pos.y
    local otherDistance = otherToTurnX * odx + otherToTurnY * ody
    local crossTrack = abs(otherToTurnX * ody - otherToTurnY * odx)
    if crossTrack > 12 or otherDistance > 160
      or otherDistance < -(otherHalfLength + 3) then return end
    if id ~= nil then seen[id] = true end

    local otherSpeed = tonumber(otherProps.speed)
    if otherSpeed == nil and otherProps.velocity then
      local vx, vy = tonumber(otherProps.velocity.x) or 0, tonumber(otherProps.velocity.y) or 0
      otherSpeed = sqrt(vx * vx + vy * vy)
    end
    otherSpeed = max(0, otherSpeed or 0)
    local otherHalfWidth = tonumber(otherProps.half_x) or 0.9
    local blockedAtJunction = otherSpeed < 1.2
      and otherDistance <= otherHalfLength + 8
      and otherDistance >= -(otherHalfLength + 2)
      and crossTrack <= max(3.0, egoHalfWidth + otherHalfWidth + 1.2)
    local otherEntryTime = huge
    local conflict = blockedAtJunction
    if otherSpeed >= 1.2 then
      otherEntryTime = max(0, otherDistance - otherHalfLength - 1.5) / max(otherSpeed, 2)
      local otherOccupancy = (otherHalfLength * 2 + 4) / max(otherSpeed, 5) + 0.75
      conflict = otherEntryTime <= egoEntryTime + egoOccupancy + 1.5
        and otherEntryTime + otherOccupancy >= max(0, egoEntryTime - 1.5)
    end

    if conflict and (not best or otherEntryTime < best.otherEntryTime) then
      best = {
        vehicleId = id,
        otherDistance = otherDistance,
        otherEntryTime = otherEntryTime,
        egoDistance = egoDistance,
        egoEntryTime = egoEntryTime,
      }
    end
  end

  -- Sensor detections provide an inexpensive first source; scan the vehicle
  -- manager as well so an opposing car outside the narrow forward beam cannot
  -- disappear from the right-of-way decision.
  local front = ctx.frontData
  if type(front) == 'table' then
    for _, slot in ipairs({2, 3}) do
      local detections = front[slot]
      if type(detections) == 'table' then
        for _, detection in ipairs(detections) do
          local otherProps = type(detection) == 'table' and detection.other_veh_props or nil
          consider(otherProps, otherProps and otherProps.id)
        end
      end
    end
  end

  if ctx.scanVehicles and type(extra_utils.getVehicleProperties) == 'function'
    and type(extra_utils.isVehicleGhost) == 'function' then
    local objects = rawget(_G, 'be')
    if objects and type(objects.getObjectCount) == 'function' and type(objects.getObject) == 'function' then
      local okCount, count = pcall(function() return objects:getObjectCount() end)
      if okCount and type(count) == 'number' then
        for i = 0, count - 1 do
          local okObject, other = pcall(function() return objects:getObject(i) end)
          local okId, id = pcall(function() return other and other:getID() end)
          if okObject and other and okId and id ~= ownId then
            local okProps, otherProps = pcall(extra_utils.getVehicleProperties, other)
            if okProps and otherProps then
              local okGhost, ghost = pcall(extra_utils.isVehicleGhost, other, otherProps)
              if okGhost and not ghost then consider(otherProps, id) end
            end
          end
        end
      end
    end
  end
  return best
end

-- ---------------------------------------------------------------------------
-- Main update
-- ---------------------------------------------------------------------------

-- ctx: { veh, props, frontData (sensor_state.front), userMaxSpeed, tsrLimitMs }
-- Returns decision (also stored in S.decision):
-- { blinker, route, exact, remaining, lastWp, finalApproach, lookahead,
--   lookaheadSpeed, hold, speedCapMs, weather, signal, reached, turnDir }
function M.update(dt, ctx)
  dt = dt or 0
  ctx = ctx or {}
  local veh = ctx.veh
  local props = ctx.props
  S.timer = S.timer + dt
  if S.timer < 0.15 and S.decision then return S.decision end
  S.timer = 0
  local stepDt = 0.15

  local decision = { blinker = 0, hold = false, speedCapMs = huge, reached = false }

  local route = analyzeRoute()
  decision.route = route
  if route then
    decision.exact = route.exact
    decision.remaining = route.remaining
    decision.lastWp = route.lastWp
    if route.exact then
      S.exactTarget = { x = route.exact.x, y = route.exact.y, z = route.exact.z }
    end
  elseif S.exactTarget then
    decision.exact = S.exactTarget
  end

  local speed = (props and props.speed) or 0

  -- Emergency-braking hazards -------------------------------------------------
  -- Strong deceleration from speed switches the hazard lights on for the
  -- manoeuvre (and briefly after stopping); updateHazards below owns the
  -- lamp commands so a pre-existing driver hazard is never taken over.
  local hazardWasActive = S.hazard.active and true or false
  local hazardActive = emergencyHazardStep(S.hazard, speed, stepDt, os.clock())
  local hazardJustEnded = hazardWasActive and not hazardActive
  decision.hazards = hazardActive or nil

  -- Off-road escape -----------------------------------------------------------
  -- When the vehicle is well off the planned route (yard, parking lot, ...),
  -- do not let the base AI cut straight back to its first waypoint through
  -- whatever stands in the way. Plan a clear rejoin point ahead on the
  -- route using a ray-cast clearance fan plus detected vehicles, signal
  -- towards it, and let the extension drive there at creep speed. When no
  -- candidate is clear, hold still instead of driving into the obstacle.
  local offRoadActive = false
  local offRoadPoint = nil
  local offRoadSpeed = nil
  local offRoadDir = 0
  local offRoadBlocked = false
  if route and route.points and #route.points >= 2 and props and props.center_pos
    and props.dir then
    local latAbs, latSigned, nearestArc = routeLateral(
      route.points, route.cum, props.center_pos.x, props.center_pos.y)
    decision.routeLatDist = latSigned
    local endPos = route.lastWpPos or route.exact
    local nearDestination = false
    if endPos then
      local edx = endPos.x - props.center_pos.x
      local edy = endPos.y - props.center_pos.y
      nearDestination = sqrt(edx * edx + edy * edy) <= 45
    end
    if latAbs and latAbs > 4.5 and not nearDestination then
      local obstacles = {}
      local seenObs = {}
      local front = ctx.frontData
      if type(front) == 'table' then
        for _, slot in ipairs({ 2, 3 }) do
          local detections = front[slot]
          if type(detections) == 'table' then
            for _, d in ipairs(detections) do
              local op = type(d) == 'table' and d.other_veh_props or nil
              if op and op.center_pos then
                local oid = op.id or string.format('%.0f,%.0f', op.center_pos.x, op.center_pos.y)
                if oid == nil or not seenObs[oid] then
                  if oid ~= nil then seenObs[oid] = true end
                  local odx = op.center_pos.x - props.center_pos.x
                  local ody = op.center_pos.y - props.center_pos.y
                  if odx * odx + ody * ody < 1600 then
                    obstacles[#obstacles + 1] = {
                      x = op.center_pos.x, y = op.center_pos.y,
                      radius = sqrt((tonumber(op.half_x) or 0.9) ^ 2
                        + (tonumber(op.half_y) or 2.2) ^ 2),
                    }
                  end
                end
              end
            end
          end
        end
      end
      local rays = scanOffRoadRays(ctx, props, 25)
      local plan = planOffRoadEscape(props.center_pos.x, props.center_pos.y,
        props.dir.x, props.dir.y, route.points, route.cum, nearestArc,
        latAbs, obstacles, rays)
      offRoadActive = true
      if plan then
        offRoadPoint = plan.point
        offRoadSpeed = plan.speed
        offRoadDir = plan.dir
      else
        offRoadBlocked = true
        decision.hold = true
      end
    end
  end
  decision.offRoad = offRoadActive or nil
  decision.offRoadPoint = offRoadPoint
  decision.offRoadSpeed = offRoadSpeed
  decision.offRoadBlocked = offRoadBlocked or nil

  -- Wrong-way watchdog --------------------------------------------------------
  -- Compare the heading with the route direction ahead; sustained driving
  -- against the planned (legal) route must never happen.
  if route and props and props.dir and props.center_pos then
    decision.alignment = routeAlignment(props.dir.x, props.dir.y,
      props.center_pos.x, props.center_pos.y, route.points, route.cum, 20)
  end
  -- While escaping off-road back to the route the vehicle may legitimately
  -- face against the route direction ahead (turning around in a yard), so
  -- the wrong-way watchdog stays silent during the escape manoeuvre.
  S.wrongWayTimer, decision.wrongWay = wrongWayStep(S.wrongWayTimer,
    offRoadActive and nil or decision.alignment, speed, stepDt)

  -- Weather ---------------------------------------------------------------
  local weather = readWeather()
  decision.weather = weather
  if weather.label ~= S.weatherLabel then
    local first = S.weatherLabel ~= nil
    S.weatherLabel = weather.label
    if veh then
      queueCmd(veh, string.format("if ai and ai.setAggression then ai.setAggression(%.3f) end", weather.aggression))
      -- Headlights are owned by the lights logic below (low beam always
      -- while Autopilot is active, high beam at night).
    end
    if first and ui_message then
      local names = { dry = 'dry', rain = 'rain', snow = 'snow/ice', fog = 'fog', ['rain+fog'] = 'rain and fog', ['snow+fog'] = 'snow and fog' }
      ui_message('Autopilot weather mode: ' .. (names[weather.label] or weather.label)
        .. string.format(' (speed %.0f%%)', weather.factor * 100))
    end
  end
  if weather.capMs < huge then
    decision.speedCapMs = min(decision.speedCapMs, weather.capMs)
  end

  -- Headlights ----------------------------------------------------------------
  -- Autopilot always drives with lights on: low beam by day/in bad weather,
  -- high beam at night. When Auto Headlight Dimming is active it owns the
  -- 1<->2 switching after Autopilot has requested high beam once (that is
  -- what arms the dimming logic), so Autopilot does not fight it afterwards.
  local isNight = readIsNight(ctx)
  local dimmingActive = ctx.autoHeadlightDimming and true or false
  local actualLights = actualLightsState(ctx.ev)
  local lightsTarget = autopilotLightsTarget(actualLights, isNight, dimmingActive)
  if isNight and dimmingActive and lightsTarget == nil and not S.nightHighSent then
    lightsTarget = 2 -- one request to arm the dimming system
  end
  if not isNight then S.nightHighSent = false end
  if veh and lightsTarget ~= nil then
    applyLights(veh, lightsTarget, ctx.ev)
    if lightsTarget == 2 and isNight and dimmingActive then
      S.nightHighSent = true
    end
  end
  decision.night = isNight or nil
  decision.lightsState = lightsTarget or actualLights

  -- Horn ----------------------------------------------------------------------
  -- One short blast when another vehicle genuinely endangers/limits the
  -- ego vehicle; the gate enforces a long cooldown between blasts.
  local horn = hornThreat(ctx, props)
  local hornSounding, hornStarted = hornStep(S.horn, horn, os.clock())
  if veh then applyHorn(veh, hornSounding) end
  decision.hornThreat = horn
  decision.horn = hornSounding or nil
  decision.hornStarted = hornStarted or nil

  -- Traffic signals ---------------------------------------------------------
  local signal = checkSignal(veh, props, route)
  if signal then
    decision.signal = signal
    if signal.infoOnly then
      -- Fixture-only report (green light, or a signal just passed): shown
      -- in the vision app, never brakes or holds the car.
    elseif signal.kind == 'briefStop' then
      local latch = S.briefStops[signal.instance] or {}
      S.briefStops[signal.instance] = latch
      if signal.stopDist <= 5.5 and speed < 0.5 then
        latch.holdTimer = (latch.holdTimer or 0) + stepDt
        if latch.holdTimer >= 1.2 then latch.done = true end
      end
      if latch.done then
        signal = nil
        decision.signal = nil
      else
        decision.hold = decision.hold or signal.hold
        if signal.capMs then decision.speedCapMs = min(decision.speedCapMs, signal.capMs) end
      end
    else
      decision.hold = decision.hold or signal.hold
      if signal.capMs then decision.speedCapMs = min(decision.speedCapMs, signal.capMs) end
    end
  end
  decision.signalStopActive = signalStopActive(signal)
  if decision.signalStopActive then
    local queue = stoppedLeadAhead(ctx, props)
    if queue then
      decision.signalQueueVehicle = true
      decision.signalQueueDistance = queue.distance
      decision.signalQueueVehicleId = queue.vehicleId
      decision.speedCapMs = min(decision.speedCapMs, queue.speedCapMs)
      decision.hold = decision.hold or queue.hold
    end
  end
  -- (finished brief-stop latches are cleared in checkSignal once the
  -- vehicle has passed the stop line)

  -- Turn signals ------------------------------------------------------------
  -- Stateless per analysis: signal for the first significant bend within
  -- the (generous) activation distance, keep signalling through the turn
  -- until the heading has aligned with the outgoing road, then stop.
  local turnDir = 0
  local turn = nil
  if route and route.points and #route.points >= 3 then
    local actDist = blinkerActivationDist(speed)
    turn = findTurn(route.points, route.cum, actDist, 20)
    if turn then
      if turn.dist > 4 then
        turnDir = turn.dir
      elseif props and props.dir then
        local total = route.cum[#route.cum]
        local out = pointAtDistance(route.points, route.cum, min(total, turn.dist + 15))
        local headingErr = nil
        if out then
          local ox, oy = out.x - turn.pos.x, out.y - turn.pos.y
          local ol = sqrt(ox * ox + oy * oy)
          local hx, hy = props.dir.x, props.dir.y
          local hl = sqrt(hx * hx + hy * hy)
          if ol > 1e-6 and hl > 1e-6 then
            local cross = (hx / hl) * (oy / ol) - (hy / hl) * (ox / ol)
            local dot = (hx / hl) * (ox / ol) + (hy / hl) * (oy / ol)
            headingErr = abs(atan2(cross, dot))
          end
        end
        if headingErr == nil or headingErr > 0.2 then
          turnDir = turn.dir
        end
      else
        turnDir = turn.dir
      end
    end
  end
  decision.turnDir = turnDir
  decision.turnDist = (turnDir ~= 0 and turn) and turn.dist or nil

  -- Yield before crossing an opposing through lane on a left turn. Start a
  -- comfortable braking profile early, then hold before the conflict point
  -- until the opposing vehicle has cleared it.
  if turnDir == -1 and turn then
    local conflict = leftTurnConflict(ctx, props, turn)
    if conflict then
      decision.leftTurnYield = true
      decision.leftTurnYieldVehicleId = conflict.vehicleId
      decision.leftTurnYieldDistance = conflict.otherDistance
      local halfLength = max(tonumber(props and props.half_y) or 2.2, 1.5)
      local stopDistance = max(0, conflict.egoDistance - halfLength - 3)
      local safeSpeed = sqrt(2 * 2.5 * stopDistance)
      decision.speedCapMs = min(decision.speedCapMs, safeSpeed)
      if conflict.egoDistance <= halfLength + 5 then
        decision.hold = true
      end
    end
  end

  -- Pull over to the curb at the destination: within 45 m of the route end
  -- (last named waypoint, else the exact target), plan a stop point at the
  -- curb side of the road, signal towards the curb, and let the extension
  -- drive there with a slot traffic target at creep speed. Stateless per
  -- analysis (the point is recomputed from the stable route end), latched
  -- in practice by the proximity trigger.
  local pullOverActive = false
  local pullOverPoint = nil
  local pullOverCurbDir = 1
  local pullOverSpeed = nil
  do
    local endPos = (route and route.lastWpPos) or (route and route.exact) or nil
    if route and route.points and #route.points >= 2 and endPos
      and props and props.center_pos then
      local edx = endPos.x - props.center_pos.x
      local edy = endPos.y - props.center_pos.y
      local distEnd = sqrt(edx * edx + edy * edy)
      if distEnd <= 45 then
        local total = route.cum[#route.cum]
        local pEnd = pointAtDistance(route.points, route.cum, total)
        local pBefore = pointAtDistance(route.points, route.cum, max(0, total - 15))
        if pEnd and pBefore then
          local ddx, ddy = pEnd.x - pBefore.x, pEnd.y - pBefore.y
          local dl = sqrt(ddx * ddx + ddy * ddy)
          if dl < 1e-6 and props.dir then
            ddx, ddy = props.dir.x, props.dir.y
            dl = sqrt(ddx * ddx + ddy * ddy)
          end
          if dl > 1e-6 then
            ddx, ddy = ddx / dl, ddy / dl
            pullOverCurbDir = curbSideSign()
            local vehHalf = tonumber(props.half_x) or 0.9
            local halfW = roadHalfWidthAt(endPos)
            local lateralMag = halfW
              and clamp(halfW - vehHalf - 0.4, 1.2, 5.5) or 2.4
            local lateral = pullOverCurbDir * lateralMag
            -- Right vector of the route direction is (dy, -dx); the signed
            -- lateral above already accounts for the curb side.
            local rx, ry = ddy, -ddx
            local baseX = endPos.x - ddx * 3
            local baseY = endPos.y - ddy * 3
            pullOverPoint = {
              x = baseX + rx * lateral,
              y = baseY + ry * lateral,
              z = endPos.z or 0,
            }
            local pdx = pullOverPoint.x - props.center_pos.x
            local pdy = pullOverPoint.y - props.center_pos.y
            local distToPoint = sqrt(pdx * pdx + pdy * pdy)
            pullOverSpeed = clamp(distToPoint * 0.35, 1.5, 5.0)
            pullOverActive = true
          end
        end
      end
    end
  end

  -- Lane change (planned by the AI, reported via extension ctx): Autopilot
  -- owns the indicator here. Signal well before the lateral movement starts
  -- (laneChangeTiming), keep/repair the signal while the manoeuvre runs,
  -- and ask the extension to commit the AI's planned lane change early --
  -- once the indicator lead time has elapsed and the target lane is clear
  -- alongside -- instead of waiting for BeamNG AI's own late commit point.
  local finalBlinkerDir = turnDir
  local lcDir = laneChangeDir(ctx.laneChange and ctx.laneChange.side)
  if lcDir then
    local lcDist = ctx.laneChange.dist
    local lcCommitted = ctx.laneChange.commit and true or false
    local blocked = adjacentLaneBlocked(ctx, lcDir, props)
    -- Stable identity for this planned lane change (the alternate node
    -- survives the AI's path-index shifts during its path cleanup).
    local lcKey = tostring(lcDir) .. '|' .. tostring(ctx.laneChange.alternate or '')
    local signalAge = 0
    if S.laneChangeSignal and S.laneChangeSignal.key == lcKey then
      signalAge = os.clock() - S.laneChangeSignal.since
    end
    local timing = laneChangeTiming(speed, lcDist, blocked, lcCommitted, signalAge)
    if lcCommitted then
      -- Manoeuvre already running: its indicator wins over a turn signal.
      finalBlinkerDir = lcDir
    elseif timing.signal then
      -- The lane-change indicator wins over an opposite turn signal too:
      -- signalling the (later) bend while the car is already moving sideways
      -- into the other lane shows exactly the wrong blinker. Only an
      -- imminent turn (within 25 m) outranks a not-yet-committed lane change.
      local turnImminent = turnDir ~= 0 and turnDir ~= lcDir
        and decision.turnDist ~= nil and decision.turnDist <= 25
      if not turnImminent then
        finalBlinkerDir = lcDir
      end
    end
    -- Track how long this lane change's indicator has actually been on;
    -- the lead time must elapse before we ask the AI to move over.
    if finalBlinkerDir == lcDir and timing.signal then
      if not S.laneChangeSignal or S.laneChangeSignal.key ~= lcKey then
        S.laneChangeSignal = { key = lcKey, dir = lcDir, since = os.clock() }
      end
    else
      S.laneChangeSignal = nil
    end
    if S.laneChangeSignal and S.laneChangeSignal.key == lcKey then
      signalAge = os.clock() - S.laneChangeSignal.since
    else
      signalAge = 0
    end
    timing = laneChangeTiming(speed, lcDist, blocked, lcCommitted, signalAge)
    local earlyCommit = timing.earlyCommit
      and not pullOverActive
      and not decision.hold and not decision.signalStopActive
      -- A nearer opposite turn takes precedence; do not move over into a
      -- lane change that only becomes relevant after that turn.
      and not (turnDir ~= 0 and turnDir ~= lcDir and decision.turnDist ~= nil
        and lcDist ~= nil and decision.turnDist < lcDist)
    decision.laneChange = {
      dir = lcDir, dist = lcDist, blocked = blocked, commit = lcCommitted,
      signal = timing.signal, earlyCommit = earlyCommit and true or false,
      alternate = ctx.laneChange.alternate, pathIdx = ctx.laneChange.pathIdx,
    }
    local cap = laneChangeCap(lcDist, blocked)
    if cap then decision.speedCapMs = min(decision.speedCapMs, cap) end
  else
    S.laneChangeSignal = nil
  end
  -- Pulling over outranks both lane-change and turn signals: the car is
  -- moving towards the curb now, so signal towards the curb. An off-road
  -- escape likewise outranks them while it moves towards its rejoin point.
  if pullOverActive then
    finalBlinkerDir = pullOverCurbDir
  elseif offRoadActive and offRoadDir ~= 0 then
    finalBlinkerDir = offRoadDir
  end
  decision.pullOver = pullOverActive or nil
  decision.pullOverPoint = pullOverPoint
  decision.pullOverSpeed = pullOverSpeed
  decision.blinker = finalBlinkerDir
  -- Always drive the indicator from here, including during a planned lane
  -- change: applyBlinker only sends on a real mismatch, so it pre-signals
  -- before the AI starts moving over and repairs the lamp if the AI's
  -- auto-cancel toggles it off mid-manoeuvre. While the emergency hazards
  -- are on they replace the indicator; when they switch off, the desired
  -- indicator (turn/lane-change/pull-over above) is restored right behind
  -- the hazard-off command.
  if veh then
    if hazardActive then
      updateHazards(veh, true, ctx.ev)
    elseif hazardJustEnded then
      updateHazards(veh, false, ctx.ev)
      applyBlinker(veh, finalBlinkerDir, ctx.ev, true)
    else
      applyBlinker(veh, finalBlinkerDir, ctx.ev)
    end
  end
  decision.hazardOwned = S.hazard.owned or nil

  -- Route done at the last waypoint ----------------------------------------
  -- Autopilot finishes at the final named waypoint of the navigation route
  -- (where the base AI reports "route done"), not at the exact clicked
  -- point beyond it. This was the original, correct behaviour.
  local exact = decision.exact
  local lastWpPos = (route and route.lastWpPos) or nil
  decision.lastWpPos = lastWpPos
  local distToExact = huge
  if exact and props and props.center_pos then
    local dx, dy = exact.x - props.center_pos.x, exact.y - props.center_pos.y
    distToExact = sqrt(dx * dx + dy * dy)
  end
  decision.distToExact = distToExact
  local distToLastWp = huge
  if lastWpPos and props and props.center_pos then
    local dx, dy = lastWpPos.x - props.center_pos.x, lastWpPos.y - props.center_pos.y
    distToLastWp = sqrt(dx * dx + dy * dy)
  end
  decision.distToLastWp = distToLastWp
  decision.finalApproach = pullOverActive or false

  local distToPullOver = huge
  if pullOverPoint and props and props.center_pos then
    local pdx = pullOverPoint.x - props.center_pos.x
    local pdy = pullOverPoint.y - props.center_pos.y
    distToPullOver = sqrt(pdx * pdx + pdy * pdy)
  end
  decision.distToPullOver = distToPullOver

  -- Reached: stopped at the last waypoint (original behaviour), or stopped
  -- at the pull-over point by the curb. The waypoint check doubles as the
  -- fallback when the curb point cannot be reached exactly.
  if (lastWpPos and distToLastWp <= 3.5 and speed < 0.6)
    or (pullOverActive and distToPullOver <= 4 and speed < 0.6) then
    S.reachedTimer = S.reachedTimer + stepDt
    if S.reachedTimer >= 0.7 then decision.routeDone = true end
  else
    S.reachedTimer = 0
  end
  decision.reached = decision.routeDone and true or false

  -- Stuck in an intersection (deadlock) handling -----------------------------
  -- Stopped mid-route with plenty of route left and no signal hold: e.g.
  -- waiting to turn left while an oncoming vehicle also waits to turn.
  -- Graduated escape: wait -> creep around the blocker (nudge point offset
  -- away from the nearest vehicle ahead, from the front-sensor data) ->
  -- reverse a little to free space -> reroute -> hand back to the driver.
  -- The extension executes nudge/reverse/reroute; this module decides.
  if ctx.stuckRecovered then S.stuck = nil end
  local stuckTimer = 0
  if route and props and props.center_pos and props.dir
    and isNum(decision.remaining) and decision.remaining > 10
    and distToLastWp > 10 and not decision.routeDone and not decision.hold
    and not decision.signalStopActive and not pullOverActive and not offRoadActive
    and speed < 0.4 then
    if not S.stuck then
      S.stuck = { timer = 0, reverseRequested = false, rerouteRequested = false }
    end
    S.stuck.timer = S.stuck.timer + stepDt
    stuckTimer = S.stuck.timer
  else
    S.stuck = nil
  end
  if S.stuck then
    local phase = stuckPhaseFor(stuckTimer)
    decision.stuck = true
    decision.stuckPhase = phase
    decision.stuckTimer = stuckTimer
    if phase == 'nudge' and route.points and #route.points >= 2 then
      local base = pointAtDistance(route.points, route.cum, 8)
      local offset = 0
      local front = ctx.frontData
      if base and type(front) == 'table' and type(front[2]) == 'table'
        and props.dir_right then
        local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
        local rl = sqrt(props.dir_right.x * props.dir_right.x + props.dir_right.y * props.dir_right.y)
        if fl > 1e-6 and rl > 1e-6 then
          local fx, fy = props.dir.x / fl, props.dir.y / fl
          local rx, ry = props.dir_right.x / rl, props.dir_right.y / rl
          local best = nil
          for _, d in ipairs(front[2]) do
            local op = type(d) == 'table' and d.other_veh_props or nil
            if op and op.center_pos then
              local relx, rely = op.center_pos.x - props.center_pos.x, op.center_pos.y - props.center_pos.y
              local lon, lat = relx * fx + rely * fy, relx * rx + rely * ry
              if lon > -2 and lon < 22 and abs(lat) < 4.5 and (not best or lon < best.lon) then
                best = { lon = lon, lat = lat }
              end
            end
          end
          if best then
            offset = (best.lat >= 0 and -2.2) or 2.2 -- away from the blocker
          end
          decision.escapePoint = {
            x = base.x + rx * offset, y = base.y + ry * offset, z = base.z or 0,
          }
          decision.escapeSpeed = 1.8
        end
      end
    elseif phase == 'reverse' and not S.stuck.reverseRequested then
      decision.shouldReverse = true
      S.stuck.reverseRequested = true
    elseif phase == 'reroute' and not S.stuck.rerouteRequested then
      decision.shouldReroute = true
      S.stuck.rerouteRequested = true
    elseif phase == 'giveup' then
      decision.shouldDisengageStuck = true
    end
  end

  S.decision = decision
  return decision
end

function M.reset()
  S.timer = 0
  S.activeTurn = nil
  S.blinker = 0
  S.blinkerSent = nil
  S.blinkerSentAt = -9
  S.weatherLabel = nil
  S.briefStops = {}
  S.activeStop = nil
  S.lastSignal = nil
  S.stuck = nil
  S.signalActivatedAttempt = false
  S.reachedTimer = 0
  S.wrongWayTimer = 0
  S.finalApproach = false
  S.laneChangeSignal = nil
  S.hazard = { active = false, stoppedSince = nil, previousSpeed = nil,
    owned = false, sent = nil, sentAt = -9 }
  S.lightsSent = nil
  S.lightsSentAt = -9
  S.nightHighSent = false
  S.horn = { untilAt = nil, cooldownUntil = -9, sent = false }
  S.exactTarget = nil
  S.decision = nil
end

function M.clearStuck()
  S.stuck = nil
end

-- Exports for tests
M._classifyWeather = classifyWeather
M._cumulativeDistances = cumulativeDistances
M._pointAtDistance = pointAtDistance
M._findTurn = findTurn
M._signalDecision = signalDecision
M._signalStopActive = signalStopActive
M._stoppedLeadAhead = stoppedLeadAhead
M._leftTurnConflict = leftTurnConflict
M._signalKindFromState = signalKindFromState
M._routeAlignment = routeAlignment
M._wrongWayStep = wrongWayStep
M._blinkerActivationDist = blinkerActivationDist
M._laneChangeCap = laneChangeCap
M._actualBlinkerDir = actualBlinkerDir
M._applyBlinker = applyBlinker
M._stuckPhaseFor = stuckPhaseFor
M._rampSpeed = rampSpeed
M._lcCorrectionFor = lcCorrectionFor
M._laneChangeDir = laneChangeDir
M._laneChangeManeuverDist = laneChangeManeuverDist
M._laneChangeSignalDist = laneChangeSignalDist
M._laneChangeTiming = laneChangeTiming
M._actualLightsState = actualLightsState
M._actualHazardOn = actualHazardOn
M._autopilotLightsTarget = autopilotLightsTarget
M._emergencyHazardStep = emergencyHazardStep
M._hornThreat = hornThreat
M._hornStep = hornStep
M._routeLateral = routeLateral
M._planOffRoadEscape = planOffRoadEscape
M._scanOffRoadRays = scanOffRoadRays

return M
