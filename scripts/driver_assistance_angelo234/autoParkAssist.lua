-- Auto Park Assist: finds suitable parking spaces (parallel AND
-- perpendicular) and executes the autonomous parking maneuver.
--
-- Workflow: the driver cruises slowly alongside parked rows while the
-- module scans the other (stationary) vehicles; when a suitable space is
-- found, the module takes over: it drives to a staging point and then
-- follows a closed-loop pure-pursuit path into the space -- reversing
-- along a two-arc S-curve for parallel gaps between parked cars beside
-- the curb, or driving forward through a quarter-arc into a
-- perpendicular bay between perpendicular-parked cars -- and finally
-- centres the car in the space. Control is issued as vehicle-Lua
-- commands (input.event steering, throttle/brake overrides,
-- shiftToGearIndex) because electrics.values.steeringOverride does not
-- exist in BeamNG 0.40.
--
-- luacheck: globals ui_message be Engine vehiclesIterator
-- luacheck: globals input_steering_driver_angelo234 input_throttle_angelo234

local M = {}

local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local logger = require('scripts/driver_assistance_angelo234/logger')
local virtual_lidar = require('scripts/driver_assistance_angelo234/virtualLidar')

local abs = math.abs
local max = math.max
local min = math.min
local sqrt = math.sqrt
local atan2 = math.atan2 or function(y, x) return math.atan(y, x) end
local huge = math.huge

local function clamp(v, lo, hi)
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function wrapAngle(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

-- ---------------------------------------------------------------------------
-- Pure helpers (exported for tests)
-- ---------------------------------------------------------------------------

-- Find a parallel-parking gap between parked cars.
-- parked: array of {sMin, sMax, t, halfW} in ego frame (s=forward, t=right of
-- the *scanning* vehicle). Returns gap table or nil. Only gaps *between*
-- two parked cars are considered (a row of cars beside the curb).
local function findParallelGap(parked, egoLen)
  if type(parked) ~= 'table' or #parked == 0 then return nil end
  local need = (egoLen or 4.2) + 1.6
  local best = nil
  for _, sideSign in ipairs({ 1, -1 }) do
    local row = {}
    for _, p in ipairs(parked) do
      -- Entries without classification (tests/legacy) count as parallel;
      -- explicitly angled/perpendicular cars are bay neighbours, not a row.
      if p.parallel ~= false and p.t * sideSign > 1.2 and p.t * sideSign < 5.5 then
        row[#row + 1] = p
      end
    end
    table.sort(row, function(a, b) return (a.sMin + a.sMax) < (b.sMin + b.sMax) end)
    for i = 1, #row - 1 do
      local a, b = row[i], row[i + 1]
      local gapLen = b.sMin - a.sMax
      if gapLen >= need then
        local centerS = (a.sMax + b.sMin) * 0.5
        local score = abs(centerS - 2.0)
        if not best or score < best._score then
          best = {
            sideSign = sideSign,
            gapSMin = a.sMax,
            gapSMax = b.sMin,
            gapLen = gapLen,
            rowT = (a.t + b.t) * 0.5,
            rowHalfW = (a.halfW + b.halfW) * 0.5,
            _score = score,
          }
        end
      end
    end
  end
  return best
end

-- Two-arc reverse trajectory in the (s,t) frame: starts at (stageS, stageT)
-- heading +s, ends at (finalS, finalT) heading +s after reversing through
-- arc1 (rear swings toward the curb side) and arc2 (counter-steer).
-- Points are {s,t} sampled every ~0.35 m. Returns points, radius, theta.
local function buildParallelArc(stageS, stageT, finalS, finalT, sideSign, radius)
  radius = radius or 6.5
  local dtLat = abs(finalT - stageT)
  local theta = math.acos(clamp(1 - dtLat / (2 * radius), -1, 1))
  local points = { { s = stageS, t = stageT } }
  local function arcPoint(u, second)
    if not second then
      return {
        s = stageS - radius * math.sin(u),
        t = stageT + sideSign * radius * (1 - math.cos(u)),
      }
    end
    local s1 = stageS - radius * math.sin(theta)
    local t1 = stageT + sideSign * radius * (1 - math.cos(theta))
    return {
      s = s1 - radius * (math.sin(theta) - math.sin(theta - u)),
      t = t1 + sideSign * radius * (math.cos(theta - u) - math.cos(theta)),
    }
  end
  local steps = max(2, math.ceil(radius * theta / 0.35))
  for i = 1, steps do
    points[#points + 1] = arcPoint(theta * i / steps, false)
  end
  for i = 1, steps do
    points[#points + 1] = arcPoint(theta * i / steps, true)
  end
  points[#points + 1] = { s = finalS, t = finalT }
  return points, radius, theta
end

-- Find a perpendicular/angled bay between two bay-parked cars (heading
-- across or diagonal to ego travel). parked entries carry classification
-- flags (perpendicular/angled), s-extents along ego forward and halfT
-- (extent along ego right). Returns a spot table or nil. The bay needs
-- egoWid + clearance width along s and enough depth (t-extent) for the car.
local function findBaySpot(parked, egoLen, egoWid)
  if type(parked) ~= 'table' or #parked < 2 then return nil end
  egoLen = egoLen or 4.2
  egoWid = egoWid or 1.8
  local needW = egoWid + 1.1
  local best = nil
  local function turnOf(p)
    if type(p.turnMag) == 'number' then return p.turnMag end
    return p.perpendicular and (math.pi / 2) or (math.pi / 4)
  end
  for _, sideSign in ipairs({ 1, -1 }) do
    local row = {}
    for _, p in ipairs(parked) do
      if (p.perpendicular or p.angled) and p.t * sideSign > 1.2 and p.t * sideSign < 7.0 then
        row[#row + 1] = p
      end
    end
    table.sort(row, function(a, b) return (a.sMin + a.sMax) < (b.sMin + b.sMax) end)
    for i = 1, #row - 1 do
      local a, b = row[i], row[i + 1]
      local width = b.sMin - a.sMax
      local turnA, turnB = turnOf(a), turnOf(b)
      local turnAvg = (turnA + turnB) * 0.5
      local depth = min((a.halfT or 2.2) * 2, (b.halfT or 2.2) * 2)
      if width >= needW and abs(a.t - b.t) < 1.4 and abs(turnA - turnB) < 0.35
        and depth >= egoLen - 1.2 then
        local centerS = (a.sMax + b.sMin) * 0.5
        local halfDepth = ((a.halfT or 2.2) + (b.halfT or 2.2)) * 0.5
        local rowT = (a.t + b.t) * 0.5
        local edgeT = rowT - sideSign * halfDepth
        local along = egoLen * 0.5 + 0.3
        local finalS = centerS + math.cos(turnAvg) * along
        local finalT = edgeT + sideSign * math.sin(turnAvg) * along
        local farT = edgeT + sideSign * depth
        if (finalT - farT) * sideSign <= egoLen * 0.4 then
          local score = abs(centerS - 4.0)
          if not best or score < best._score then
            best = {
              type = turnAvg > 1.22 and 'perpendicular' or 'angled',
              sideSign = sideSign,
              centerS = centerS, width = width,
              gapSMin = a.sMax, gapSMax = b.sMin, gapLen = width,
              rowT = edgeT, rowHalfW = halfDepth, edgeT = edgeT,
              finalS = finalS, finalT = finalT, turnAngle = turnAvg, depth = depth,
              neighbourA = a, neighbourB = b,
              _score = score,
            }
          end
        end
      end
    end
  end
  return best
end

-- Forward entry path into a perpendicular/angled bay, in the (s,t) frame:
-- a constant-radius arc from heading +s (at stageS/stageT on the road)
-- rotating by turnAngle toward the bay side, then straight along the bay
-- direction to the final pose. Points are {s,t} every ~0.35 m.
local function buildAngledPath(stageS, stageT, finalS, finalT, sideSign, radius, turnAngle)
  radius = radius or 6.5
  turnAngle = turnAngle or (math.pi / 2)
  local side = sideSign
  local points = { { s = stageS, t = stageT } }
  local sinT, cosT = math.sin(turnAngle), math.cos(turnAngle)
  local arcEndS = stageS + radius * sinT
  local arcEndT = stageT + side * radius * (1 - cosT)
  local arcLen = radius * turnAngle
  local steps = max(2, math.ceil(arcLen / 0.35))
  for i = 1, steps do
    local u = turnAngle * i / steps
    points[#points + 1] = {
      s = stageS + radius * math.sin(u),
      t = stageT + side * radius * (1 - math.cos(u)),
    }
  end
  local dx, dy = finalS - arcEndS, finalT - arcEndT
  local straightLen = sqrt(dx * dx + dy * dy)
  if straightLen > 0.05 then
    local ssteps = max(1, math.ceil(straightLen / 0.35))
    for i = 1, ssteps - 1 do
      local f = i / ssteps
      points[#points + 1] = { s = arcEndS + dx * f, t = arcEndT + dy * f }
    end
  end
  points[#points + 1] = { s = finalS, t = finalT }
  return points, radius, turnAngle
end

-- Perpendicular entry is the 90-degree special case of the angled path.
local function buildPerpendicularPath(centerS, stageT, finalT, sideSign, radius)
  radius = radius or 6.5
  local points = buildAngledPath(centerS - radius, stageT, centerS, finalT, sideSign, radius, math.pi / 2)
  return points, radius, math.pi / 2
end

-- Reverse-in entry path into a perpendicular/angled bay, in the (s,t)
-- frame: the car stops on the road at (stageS, stageT) heading +s, then
-- reverses: centre velocity initially -s, rotating by (pi - turnAngle)
-- toward the bay direction, then straight along the bay direction into
-- the final pose (nose ends pointing back toward the road). Points are
-- {s,t} centre positions every ~0.35 m, traversed with reverse=true.
local function buildRearInPath(stageS, stageT, finalS, finalT, sideSign, radius, turnAngle)
  radius = radius or 6.5
  turnAngle = turnAngle or (math.pi / 2)
  local side = sideSign
  local total = math.pi - turnAngle
  local points = { { s = stageS, t = stageT } }
  local steps = max(2, math.ceil(radius * total / 0.35))
  for i = 1, steps do
    local u = total * i / steps
    points[#points + 1] = {
      s = stageS - radius * math.sin(u),
      t = stageT + side * radius * (1 - math.cos(u)),
    }
  end
  local arcEnd = points[#points]
  local dx, dy = finalS - arcEnd.s, finalT - arcEnd.t
  local straightLen = sqrt(dx * dx + dy * dy)
  if straightLen > 0.05 then
    local ssteps = max(1, math.ceil(straightLen / 0.35))
    for i = 1, ssteps - 1 do
      local f = i / ssteps
      points[#points + 1] = { s = arcEnd.s + dx * f, t = arcEnd.t + dy * f }
    end
  end
  points[#points + 1] = { s = finalS, t = finalT }
  return points, radius, turnAngle
end

-- Oriented-box overlap (2D SAT) for collision aborts while parking.
-- Headings are CCW+ angles; len along heading, wid across.
local function obbOverlap(ax, ay, ah, al, aw, bx, by, bh, bl, bw)
  local function corners(x, y, h, len, wid)
    local fx, fy = math.cos(h), math.sin(h)
    local rx, ry = fy, -fx
    local hl, hw = len * 0.5, wid * 0.5
    return {
      { x + fx * hl + rx * hw, y + fy * hl + ry * hw },
      { x + fx * hl - rx * hw, y + fy * hl - ry * hw },
      { x - fx * hl - rx * hw, y - fy * hl - ry * hw },
      { x - fx * hl + rx * hw, y - fy * hl + ry * hw },
    }
  end
  local ca, cb = corners(ax, ay, ah, al, aw), corners(bx, by, bh, bl, bw)
  local axes = {
    { math.cos(ah), math.sin(ah) }, { math.sin(ah), -math.cos(ah) },
    { math.cos(bh), math.sin(bh) }, { math.sin(bh), -math.cos(bh) },
  }
  for _, axis in ipairs(axes) do
    local minA, maxA, minB, maxB = huge, -huge, huge, -huge
    for i = 1, 4 do
      local da = ca[i][1] * axis[1] + ca[i][2] * axis[2]
      local db = cb[i][1] * axis[1] + cb[i][2] * axis[2]
      if da < minA then minA = da end
      if da > maxA then maxA = da end
      if db < minB then minB = db end
      if db > maxB then maxB = db end
    end
    if maxA < minB or maxB < minA then return false end
  end
  return true
end

-- Pure-pursuit steering input (-1 left .. +1 right) towards a target point.
-- heading: vehicle heading angle (rad, CCW+ in XY). reverse: travelling
-- backwards (target following uses the travel direction -heading).
local function purePursuitSteerInput(px, py, heading, tx, ty, reverse, wheelbase, maxSteer)
  local dx, dy = tx - px, ty - py
  local dist = sqrt(dx * dx + dy * dy)
  local travelHeading = reverse and (heading + math.pi) or heading
  local alpha = wrapAngle(atan2(dy, dx) - travelHeading)
  local ld = max(dist, 0.8)
  local deltaVirtual = atan2(2 * wheelbase * math.sin(alpha), ld)
  -- Forward vehicles steer opposite to the CCW+ virtual angle; in reverse
  -- the same wheel angle yaws the car the other way, hence the sign flip.
  local input = reverse and (deltaVirtual / maxSteer) or (-deltaVirtual / maxSteer)
  return clamp(input, -1, 1), dist, alpha
end

-- ---------------------------------------------------------------------------
-- Runtime state machine
-- ---------------------------------------------------------------------------

local STATE = {
  IDLE = 'idle',
  SCANNING = 'scanning',
  POSITIONING = 'positioning',
  REVERSING = 'reversing',
  PARKING = 'parking_forward',
  EXITING = 'exiting',
  CENTERING = 'centering',
  COMPLETE = 'complete',
  ABORTED = 'aborted',
}

local S = {
  state = STATE.IDLE,
  veh = nil,
  status = '',
  abortReason = nil,
  scanTimer = 0,
  phaseTimer = 0,
  totalTimer = 0,
  frame = nil,       -- {ox,oy, fx,fy, rx,ry}
  gap = nil,
  finalPose = nil,   -- {x,y} world centre target
  stagePose = nil,   -- {x,y}
  arcPoints = nil,   -- world {x,y} list
  arcIndex = 1,
  gear = 0,
  tookControl = false,
  lastParked = nil,
  lastSteer = 0,
  lastTargetSpeed = 0,
  arcRemaining = nil,
  distStage = nil,
  egoNums = nil,
  parkType = nil,       -- 'parallel' | 'perpendicular' | 'angled'
  finalHeading = nil,   -- world heading target for bay parking
  planNeighbours = nil, -- bay neighbour cars {wx,wy,heading,len,wid}
  entryMode = 'rear',   -- bay entry: 'rear' (reverse in, default) or 'front'
  planReverse = false,  -- bay plan traverses its path reversing (rear-in)
  exitReverse = false,  -- exit maneuver traverses reversing
  planObstacles = nil,  -- world obstacle points {x,y} for lot/free-space bays
  obstacleScanAt = 0,
  _decalCache = nil,
}

local MAX_STEER_RAD = 0.55
local SCAN_SPEED_MAX = 5.5
local FWD_SPEED = 2.2
local REV_SPEED = 1.2
local CENTER_SPEED = 0.9
local PHASE_TIMEOUT = 60
local TOTAL_TIMEOUT = 150

local function logMsg(level, msg)
  logger.log(level, 'park', msg)
end

local function queueCmd(veh, cmd)
  if veh and veh.queueLuaCommand then
    pcall(function() veh:queueLuaCommand(cmd) end)
  end
end

local CONTROL_TAKEOVER_CMD = [[
  if ai and ai.setState then ai.setState({mode='disabled'}) end
  if controller and controller.mainController then
    parkPrevGearboxModeAngelo234 = electrics and electrics.values and electrics.values.gearboxMode or nil
    controller.mainController.setGearboxMode('arcade')
  end
  if input and input.setAllowedInputSource then
    input.setAllowedInputSource('steering', 'ai', false)
    input.setAllowedInputSource('steering', 'local', true)
    input.setAllowedInputSource('throttle', 'ai', false)
    input.setAllowedInputSource('throttle', 'local', false)
    input.setAllowedInputSource('brake', 'ai', false)
    input.setAllowedInputSource('brake', 'local', false)
    input.setAllowedInputSource('parkingbrake', 'ai', false)
    input.setAllowedInputSource('parkingbrake', 'local', false)
  end
  if electrics and electrics.set_warn_signal then electrics.set_warn_signal(true) end
]]

local CONTROL_RELEASE_CMD = [[
  if input and input.event then input.event('steering', 0, 0, nil, nil, nil, 'local') end
  if electrics then
    electrics.values.throttleOverride = nil
    electrics.values.brakeOverride = nil
    electrics.values.clutchOverride = nil
    if electrics.set_warn_signal then electrics.set_warn_signal(false) end
  end
  if controller and controller.mainController and controller.mainController.setGearboxMode and parkPrevGearboxModeAngelo234 then
    controller.mainController.setGearboxMode(parkPrevGearboxModeAngelo234)
  end
  if input and input.setAllowedInputSource then
    for _, t in ipairs({'steering', 'throttle', 'brake', 'parkingbrake'}) do
      input.setAllowedInputSource(t, nil)
    end
  end
]]

local function releaseControl(veh)
  veh = veh or S.veh
  if S.tookControl and veh then
    queueCmd(veh, CONTROL_RELEASE_CMD)
  end
  S.tookControl = false
  S.gear = 0
end

local function takeControl(veh)
  if S.tookControl then return end
  S.tookControl = true
  queueCmd(veh, CONTROL_TAKEOVER_CMD)
end

local function setGear(veh, gearIndex)
  if S.gear == gearIndex then return end
  S.gear = gearIndex
  queueCmd(veh, string.format(
    "if controller and controller.mainController and controller.mainController.shiftToGearIndex then controller.mainController.shiftToGearIndex(%d) end",
    gearIndex))
end

local function sendDrive(veh, steerInput, throttle, brake)
  S.lastSteer = steerInput or 0
  queueCmd(veh, string.format(
    "if input and input.event then input.event('steering', %.3f, 0, nil, nil, nil, 'local') end\nif electrics then electrics.values.throttleOverride = %.3f; electrics.values.brakeOverride = %.3f end",
    clamp(steerInput or 0, -1, 1), clamp(throttle or 0, 0, 1), clamp(brake or 0, 0, 1)))
end

local function stopDrive(veh, brake)
  S.lastTargetSpeed = 0
  sendDrive(veh, 0, 0, brake or 0.7)
end

local function fail(reason)
  S.state = STATE.ABORTED
  S.abortReason = reason
  S.status = 'Auto Park Assist aborted: ' .. reason
  logMsg('I', 'Auto park aborted: ' .. reason)
  releaseControl()
end

-- Frame helpers ---------------------------------------------------------------

local function makeFrame(props)
  if not props or not props.center_pos or not props.dir or not props.dir_right then return nil end
  local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  local rl = sqrt(props.dir_right.x * props.dir_right.x + props.dir_right.y * props.dir_right.y)
  if fl < 1e-6 or rl < 1e-6 then return nil end
  return {
    ox = props.center_pos.x, oy = props.center_pos.y,
    fx = props.dir.x / fl, fy = props.dir.y / fl,
    rx = props.dir_right.x / rl, ry = props.dir_right.y / rl,
  }
end

local function frameToWorld(fr, s, t)
  return { x = fr.ox + fr.fx * s + fr.rx * t, y = fr.oy + fr.fy * s + fr.ry * t }
end

local function worldToFrame(fr, x, y)
  local dx, dy = x - fr.ox, y - fr.oy
  return dx * fr.fx + dy * fr.fy, dx * fr.rx + dy * fr.ry
end

local function egoDimensions(props)
  local len, wid = 4.2, 1.8
  if props then
    if props.half_y and props.half_y > 0.5 then len = props.half_y * 2 end
    if props.half_x and props.half_x > 0.3 then wid = props.half_x * 2 end
  end
  return len, wid
end

-- Parked-car scan ----------------------------------------------------------------

local function scanParkedCars(props)
  local parked = {}
  local frame = makeFrame(props)
  if not frame then return parked end
  local myId = props.id
  local function consider(other)
    if not other or not other.getID then return end
    if other.getJBeamFilename and other:getJBeamFilename() == 'unicycle' then return end
    local okCall, p2 = pcall(extra_utils.getVehicleProperties, other)
    if not okCall or not p2 or p2.id == myId then return end
    if (p2.speed or 0) > 0.6 then return end
    local dx, dy = p2.center_pos.x - props.center_pos.x, p2.center_pos.y - props.center_pos.y
    if dx * dx + dy * dy > 35 * 35 then return end
    if extra_utils.isVehicleGhost and extra_utils.isVehicleGhost(other, p2) then return end
    -- Classify by heading relative to ego travel: parallel (<20 deg),
    -- angled (20..70 deg, diagonal bays) or perpendicular (>70 deg).
    local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
    local fwdx, fwdy = props.dir.x / fl, props.dir.y / fl
    local ol = sqrt(p2.dir.x * p2.dir.x + p2.dir.y * p2.dir.y)
    if ol < 1e-6 then return end
    local along = (p2.dir.x / ol) * fwdx + (p2.dir.y / ol) * fwdy
    local turnMag = math.atan2(abs((p2.dir.x / ol) * frame.rx + (p2.dir.y / ol) * frame.ry), abs(along))
    local parallel = abs(along) >= 0.94
    local perpendicular = abs(along) <= 0.34
    local s, t = worldToFrame(frame, p2.center_pos.x, p2.center_pos.y)
    local halfLenS = 2.1
    local halfW = p2.half_x or 0.9
    local halfT = halfW
    if p2.half_y then
      local rightAlong = abs((p2.dir_right.x * fwdx + p2.dir_right.y * fwdy))
      halfLenS = abs(along) * p2.half_y + rightAlong * (p2.half_x or 0.9)
      local olr = sqrt(p2.dir_right.x * p2.dir_right.x + p2.dir_right.y * p2.dir_right.y)
      if olr > 1e-6 then
        halfT = abs((p2.dir.x / ol) * frame.rx + (p2.dir.y / ol) * frame.ry) * p2.half_y
          + abs((p2.dir_right.x / olr) * frame.rx + (p2.dir_right.y / olr) * frame.ry) * (p2.half_x or 0.9)
      end
    end
    parked[#parked + 1] = {
      sMin = s - halfLenS, sMax = s + halfLenS, t = t, halfW = halfW, id = p2.id,
      wx = p2.center_pos.x, wy = p2.center_pos.y, wz = p2.center_pos.z or 0,
      heading = atan2(p2.dir.y, p2.dir.x),
      len = (p2.half_y or 2.1) * 2, wid = (p2.half_x or 0.9) * 2,
      parallel = parallel, perpendicular = perpendicular, angled = not parallel and not perpendicular,
      turnMag = turnMag, halfT = halfT,
    }
  end
  if type(vehiclesIterator) == 'function' and be then
    for _, other in vehiclesIterator() do consider(other) end
  elseif be and be.getObjectCount and be.getObject then
    for i = 0, be:getObjectCount() - 1 do consider(be:getObject(i)) end
  end
  S.lastParked = parked
  return parked
end

-- Plan (stage/final poses + arc) from a detected gap ---------------------------

local function buildPlan(props, gap)
  local egoLen, egoWid = egoDimensions(props)
  local frame = makeFrame(props)
  if not frame then return nil end
  local side = gap.sideSign
  local finalS = (gap.gapSMin + gap.gapSMax) * 0.5
  local finalT = gap.rowT
  local rowEdgeT = finalT - side * gap.rowHalfW
  -- staging lateral: enough clearance from the parked row to pass it
  local stageT = rowEdgeT - side * (egoWid * 0.5 + 0.7)
  local dtLat = abs(finalT - stageT)
  local wheelbase = egoLen * 0.62
  local radius = clamp(wheelbase / math.tan(0.62), 5.0, 8.5)
  local theta = math.acos(clamp(1 - dtLat / (2 * radius), -1, 1))
  local stageS = finalS + 2 * radius * math.sin(theta) + 0.3
  local arcST, usedRadius = buildParallelArc(stageS, stageT, finalS, finalT, side, radius)
  local arcWorld = {}
  for i, p in ipairs(arcST) do
    arcWorld[i] = frameToWorld(frame, p.s, p.t)
  end
  return {
    frame = frame,
    gap = gap,
    stagePose = frameToWorld(frame, stageS, stageT),
    finalPose = frameToWorld(frame, finalS, finalT),
    arcPoints = arcWorld,
    radius = usedRadius,
    wheelbase = wheelbase,
  }
end

-- Plan for a perpendicular/angled bay: staging point on the road, entry
-- path and final pose. entryMode 'front' drives nose-in along an arc;
-- 'rear' (default) reverses in so the car later exits forwards.
local function buildPlanBay(props, spot, entryMode)
  local egoLen, egoWid = egoDimensions(props)
  local frame = makeFrame(props)
  if not frame then return nil end
  local side = spot.sideSign
  local turn = spot.turnAngle or (math.pi / 2)
  local sinT, cosT = math.sin(turn), math.cos(turn)
  local wheelbase = egoLen * 0.62
  local stageT = spot.edgeT - side * (egoWid * 0.5 + 1.0)
  local radius = clamp(wheelbase / math.tan(0.55), 4.5, 8.5)
  local rearIn = entryMode == 'rear'
  local stageS, straightLen = nil, nil
  for _ = 1, 5 do
    if rearIn then
      local arcEndT = stageT + side * radius * (1 + cosT)
      local l2 = (spot.finalT - arcEndT) / (side * sinT)
      if l2 >= 0.4 then
        straightLen = l2
        -- arc end s = finalS - cosT*l2; stageS = arcEndS + R*sin(turn)
        stageS = (spot.finalS - cosT * l2) + radius * sinT
        break
      end
    else
      local arcEndT = stageT + side * radius * (1 - cosT)
      local l2 = (spot.finalT - arcEndT) / (side * sinT)
      if l2 >= 0.4 then
        straightLen = l2
        stageS = (spot.finalS - cosT * l2) - radius * sinT
        break
      end
    end
    radius = math.max(radius * 0.7, 3.2)
  end
  if not stageS or not straightLen then return nil end
  local arcST = nil
  if rearIn then
    arcST = buildRearInPath(stageS, stageT, spot.finalS, spot.finalT, side, radius, turn)
  else
    arcST = buildAngledPath(stageS, stageT, spot.finalS, spot.finalT, side, radius, turn)
  end
  local arcWorld = {}
  for i, p in ipairs(arcST) do arcWorld[i] = frameToWorld(frame, p.s, p.t) end
  local frameAngle = atan2(frame.fy, frame.fx)
  local finalHeading = frameAngle - side * turn
  if rearIn then finalHeading = wrapAngle(finalHeading + math.pi) end
  local neighbours = {}
  for _, n in ipairs({ spot.neighbourA, spot.neighbourB }) do
    if n and n.wx then
      neighbours[#neighbours + 1] = {
        wx = n.wx, wy = n.wy, heading = n.heading or 0,
        len = n.len or 4.4, wid = n.wid or 1.8,
      }
    end
  end
  return {
    frame = frame,
    spot = spot,
    stagePose = frameToWorld(frame, stageS, stageT),
    finalPose = frameToWorld(frame, spot.finalS, spot.finalT),
    finalHeading = finalHeading,
    arcPoints = arcWorld,
    radius = radius,
    wheelbase = wheelbase,
    neighbours = neighbours,
    reverseEntry = rearIn or false,
    obstaclePoints = spot.obstaclePoints,
  }
end

-- Control helpers --------------------------------------------------------------

local function headingAngle(props)
  return atan2(props.dir.y, props.dir.x)
end

local function speedControl(currentSpeed, targetSpeed)
  local err = targetSpeed - currentSpeed
  if err >= 0 then
    return clamp(err * 0.7, 0, 0.45), 0
  end
  return 0, clamp(-err * 0.9, 0, 0.6)
end

local function steeringToPoint(props, tx, ty, reverse, wheelbase)
  local steer, dist = purePursuitSteerInput(
    props.center_pos.x, props.center_pos.y, headingAngle(props), tx, ty,
    reverse, wheelbase or 2.7, MAX_STEER_RAD)
  return steer, dist
end

-- Abort if the ego rectangle (in frame coords) gets too close to the two
-- gap-neighbour cars while reversing. Conservative: only checks when the
-- ego longitudinal range overlaps a neighbour's range.
local function tooCloseToNeighbour(props, plan)
  if not plan or not plan.frame or not plan.gap then return false end
  local egoLen, egoWid = egoDimensions(props)
  local s, t = worldToFrame(plan.frame, props.center_pos.x, props.center_pos.y)
  local side = plan.gap.sideSign
  local egoNearEdge = t + side * egoWid * 0.5
  local rowEdgeT = plan.gap.rowT - side * plan.gap.rowHalfW
  local egoSMin, egoSMax = s - egoLen * 0.5, s + egoLen * 0.5
  -- Longitudinally inside a neighbour's range (beyond the gap ends) while
  -- laterally intruding into the parked row band means we would clip it.
  local intoRow = (egoNearEdge - rowEdgeT) * side
  local pastRearCar = egoSMin < plan.gap.gapSMin - 0.3
  local pastFrontCar = egoSMax > plan.gap.gapSMax + 0.3
  return intoRow > 0.25 and (pastRearCar or pastFrontCar)
end

-- Bay entry collision check: ego OBB (shrunk by margins) vs neighbour cars.
local function neighboursOverlap(props, neighbours)
  if not neighbours or not props or not props.center_pos then return false end
  local egoLen, egoWid = egoDimensions(props)
  local h = headingAngle(props)
  for _, n in ipairs(neighbours) do
    if obbOverlap(props.center_pos.x, props.center_pos.y, h, egoLen - 0.3, egoWid - 0.2,
      n.wx, n.wy, n.heading, (n.len or 4.4) - 0.2, (n.wid or 1.8) - 0.2) then
      return true
    end
  end
  return false
end

-- Marking-based bay detection (parking lots without neighbours/graph):
-- painted bay lines exist as Decal scene objects on many maps. They are
-- enumerated once and cached; if the API/fields differ or no lines are
-- found, detection simply falls back to neighbour/lidar free-space spots.
local function getDecalCache()
  if S._decalCache ~= nil then return S._decalCache end
  local list = {}
  pcall(function()
    if not scenetree or not scenetree.findClassObjects then return end
    local names = scenetree.findClassObjects('Decal')
    if type(names) ~= 'table' then return end
    for i = 1, math.min(#names, 6000) do
      local info = nil
      local obj = scenetree.findObject and scenetree.findObject(names[i])
      if obj then
        local okPos, pos = pcall(function() return obj:getPosition() end)
        if okPos and pos and tonumber(pos.x) ~= nil then
          local sizeX, sizeY = 0, 0
          local okSize, sz = pcall(function() return obj.size end)
          if okSize and sz then
            sizeX, sizeY = tonumber(sz.x) or 0, tonumber(sz.y) or 0
          end
          local ang = nil
          local okRot, rot = pcall(function() return obj:getRotation() end)
          if okRot and rot then ang = tonumber(rot.z) end
          if ang == nil then
            local okR, r = pcall(function() return obj.rotation end)
            if okR and type(r) == 'number' then ang = math.rad(r) end
          end
          if ang ~= nil and math.max(sizeX, sizeY) >= 2.6 then
            if sizeY > sizeX then ang = ang + math.pi / 2 end
            info = { x = pos.x, y = pos.y, ang = ang, len = math.max(sizeX, sizeY) }
          end
        end
      end
      if info then list[#list + 1] = info end
    end
  end)
  S._decalCache = list
  return list
end

local function findDecalBay(props, egoLen, egoWid)
  local frame = makeFrame(props)
  if not frame then return nil end
  local decals = getDecalCache()
  if #decals == 0 then return nil end
  local frameAngle = atan2(frame.fy, frame.fx)
  local cands = {}
  for _, d in ipairs(decals) do
    local dx, dy = d.x - props.center_pos.x, d.y - props.center_pos.y
    if dx * dx + dy * dy < 32 * 32 then
      local s, t = worldToFrame(frame, d.x, d.y)
      local dirx, diry = math.cos(d.ang), math.sin(d.ang)
      local cs = dirx * frame.fx + diry * frame.fy
      local ct = dirx * frame.rx + diry * frame.ry
      local angF = atan2(ct, cs)
      local a = abs(wrapAngle(angF))
      local turnMag = math.min(a, math.pi - a)
      if turnMag >= 0.35 then
        cands[#cands + 1] = { s = s, t = t, angF = angF, turnMag = turnMag, len = d.len }
      end
    end
  end
  local best = nil
  local needMin, needMax = egoWid + 0.3, egoWid + 1.7
  for i = 1, #cands do
    for j = i + 1, #cands do
      local a, b = cands[i], cands[j]
      if abs(a.turnMag - b.turnMag) < 0.3 then
        local turn = (a.turnMag + b.turnMag) * 0.5
        local side = (a.t + b.t) >= 0 and 1 or -1
        if (a.t * side > 0.8) and (b.t * side > 0.8) then
          local angF = (a.angF + b.angF) * 0.5
          local ps, pt = -math.sin(angF), math.cos(angF)
          local sep = abs((b.s - a.s) * ps + (b.t - a.t) * pt)
          if sep >= needMin and sep <= needMax then
            local ms, mt = (a.s + b.s) * 0.5, (a.t + b.t) * 0.5
            local depth = clamp((a.len + b.len) * 0.5, egoLen, egoLen + 1.6)
            local sinT, cosT = math.sin(turn), math.cos(turn)
            local edgeT = mt - side * sinT * depth * 0.5
            local centerS = ms - cosT * depth * 0.5
            local along = egoLen * 0.5 + 0.3
            local finalS = centerS + cosT * along
            local finalT = edgeT + side * sinT * along
            local score = abs(centerS - 4.0)
            if not best or score < best._score then
              best = {
                type = turn > 1.22 and 'perpendicular' or 'angled',
                sideSign = side, centerS = centerS, width = sep,
                gapSMin = centerS - sep * 0.5, gapSMax = centerS + sep * 0.5, gapLen = sep,
                rowT = edgeT, rowHalfW = depth * 0.5, edgeT = edgeT,
                finalS = finalS, finalT = finalT, turnAngle = turn, depth = depth,
                fromMarkings = true, _score = score,
              }
            end
          end
        end
      end
    end
  end
  return best
end

-- Lidar free-space bay (empty lot / roadside without neighbours or
-- markings): scan a wide fan, classify ground vs obstacle cells in the
-- ego frame, and look for a car-sized rectangle of lane-height ground
-- beside the driving path with a clear entry corridor.
local function senseLidarGrid(props)
  if not props or not props.front_pos or not props.dir or not props.dir_up then return nil end
  local frame = makeFrame(props)
  if not frame then return nil end
  local origin = props.front_pos + props.dir_up * 0.5
  local ok, pts = pcall(virtual_lidar.scan, origin, props.dir, props.dir_up,
    32, math.rad(150), math.rad(26), 56, 5, 0.6, props.id, { includeDynamic = true, maxRays = 800 })
  if not ok or type(pts) ~= 'table' then return nil end
  local cell = 0.55
  local ground, obstacle = {}, {}
  local laneVerts = {}
  local obstaclePoints = {}
  for _, pt in ipairs(pts) do
    local rel = pt - origin
    local fwd = rel:dot(props.dir)
    local lat = rel:dot(props.dir_right)
    local vert = rel:dot(props.dir_up)
    if fwd > -4 and fwd < 30 and abs(lat) < 14 then
      local ci, cj = math.floor(fwd / cell), math.floor(lat / cell)
      local key = ci .. ',' .. cj
      if vert > 0.15 then
        obstacle[key] = true
        if #obstaclePoints < 260 then obstaclePoints[#obstaclePoints + 1] = { x = pt.x, y = pt.y } end
      elseif vert > -1.6 then
        if not ground[key] or vert < ground[key] then ground[key] = vert end
        if abs(lat) < 2.0 then laneVerts[#laneVerts + 1] = vert end
      end
    end
  end
  if #laneVerts == 0 then return nil end
  table.sort(laneVerts)
  local laneVert = laneVerts[math.floor(#laneVerts / 2)]
  return { frame = frame, cell = cell, ground = ground, obstacle = obstacle, laneVert = laneVert, obstaclePoints = obstaclePoints }
end

local function senseFreeSpaceBay(props, egoLen, egoWid)
  local grid = senseLidarGrid(props)
  if not grid then return nil end
  local cell = grid.cell
  local bayW, bayD = egoWid + 1.1, egoLen + 0.7
  local function rectFree(s0, s1, t0, t1, requireRatio)
    local total, good = 0, 0
    for ci = math.floor(s0 / cell), math.floor(s1 / cell) do
      for cj = math.floor(t0 / cell), math.floor(t1 / cell) do
        local key = ci .. ',' .. cj
        if grid.obstacle[key] then return false end
        total = total + 1
        local gv = grid.ground[key]
        if gv ~= nil and abs(gv - grid.laneVert) <= 0.1 then good = good + 1 end
      end
    end
    return total > 0 and (good / total) >= requireRatio
  end
  local best = nil
  for _, side in ipairs({ 1, -1 }) do
    local nearT = side * (egoWid * 0.5 + 1.2)
    local farT = nearT + side * bayD
    local t0, t1 = math.min(nearT, farT), math.max(nearT, farT)
    local corrT1 = side * egoWid * 0.5
    for centerS = -2, 24, cell do
      local s0, s1 = centerS - bayW * 0.5, centerS + bayW * 0.5
      if rectFree(s0, s1, t0, t1, 0.55)
        and rectFree(s0 - 0.6, s1 + 0.6, math.min(corrT1, nearT), math.max(corrT1, nearT), 0.3) then
        local score = abs(centerS - 5.0)
        if not best or score < best._score then
          local edgeT = nearT
          local finalT = edgeT + side * (egoLen * 0.5 + 0.3)
          best = {
            type = 'perpendicular', sideSign = side, centerS = centerS, width = bayW,
            gapSMin = s0, gapSMax = s1, gapLen = bayW,
            rowT = edgeT, rowHalfW = bayD * 0.5, edgeT = edgeT,
            finalS = centerS, finalT = finalT, turnAngle = math.pi / 2, depth = bayD,
            fromLidar = true, obstaclePoints = grid.obstaclePoints, _score = score,
          }
        end
      end
    end
  end
  return best
end

-- Point-cloud collision check for lot bays without neighbour cars:
-- abort if any scanned obstacle point enters the inflated ego rectangle.
local function obstaclePointsOverlap(props, points)
  if not points or not props or not props.center_pos or not props.dir or not props.dir_right then return false end
  local egoLen, egoWid = egoDimensions(props)
  local fl = sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  local rl = sqrt(props.dir_right.x * props.dir_right.x + props.dir_right.y * props.dir_right.y)
  if fl < 1e-6 or rl < 1e-6 then return false end
  local fx, fy = props.dir.x / fl, props.dir.y / fl
  local rx, ry = props.dir_right.x / rl, props.dir_right.y / rl
  local hl, hw = egoLen * 0.5 + 0.3, egoWid * 0.5 + 0.3
  for _, p in ipairs(points) do
    local dx, dy = p.x - props.center_pos.x, p.y - props.center_pos.y
    if abs(dx * fx + dy * fy) < hl and abs(dx * rx + dy * ry) < hw then
      return true
    end
  end
  return false
end

-- Exit planning: figure out whether the ego car is currently parked in a
-- parallel gap or a bay (from the surrounding stationary cars / marked
-- lines / free space) and build the exit path back to the road.
local function detectExitPlan(props)
  local egoLen, egoWid = egoDimensions(props)
  local frame = makeFrame(props)
  if not frame then return nil end
  local heading = headingAngle(props)
  local parked = scanParkedCars(props)
  local function reversedPath(worldPts)
    local rev = {}
    for i = #worldPts, 1, -1 do rev[#rev + 1] = worldPts[i] end
    return rev
  end
  local function exitReverseFor(points)
    if #points < 2 then return false end
    local dx, dy = points[2].x - points[1].x, points[2].y - points[1].y
    local dl = sqrt(dx * dx + dy * dy)
    if dl < 1e-6 then return false end
    return (math.cos(heading) * dx + math.sin(heading) * dy) / dl < 0
  end

  -- Perpendicular/angled bay: ego inside a detected bay rectangle.
  local bay = findBaySpot(parked, egoLen, egoWid)
  if bay then
    local s0, t0 = worldToFrame(frame, props.center_pos.x, props.center_pos.y)
    local depthInto = (t0 - bay.edgeT) * bay.sideSign
    if abs(s0 - bay.centerS) < 2.4 and depthInto > 0.2 and depthInto < bay.depth + 0.6 then
      local planFront = buildPlanBay(props, bay, 'front')
      local planRear = buildPlanBay(props, bay, 'rear')
      local plan = nil
      if planFront and planRear then
        local ef = abs(wrapAngle(heading - planFront.finalHeading))
        local er = abs(wrapAngle(heading - planRear.finalHeading))
        plan = er <= ef and planRear or planFront
      else
        plan = planFront or planRear
      end
      if plan then
        local exitPts = reversedPath(plan.arcPoints)
        return {
          type = bay.type, frame = frame, gap = bay,
          arcPoints = exitPts, finalPose = plan.stagePose, stagePose = plan.finalPose,
          finalHeading = plan.finalHeading, neighbours = plan.neighbours,
          exitReverse = exitReverseFor(exitPts), wheelbase = plan.wheelbase, radius = plan.radius,
        }
      end
    end
  end

  -- Parallel gap: ego between two consecutive parallel-parked cars.
  for _, sideSign in ipairs({ 1, -1 }) do
    local row = {}
    for _, p in ipairs(parked) do
      if p.parallel ~= false and p.t * sideSign > 1.2 and p.t * sideSign < 5.5 then
        row[#row + 1] = p
      end
    end
    table.sort(row, function(a, b) return (a.sMin + a.sMax) < (b.sMin + b.sMax) end)
    for i = 1, #row - 1 do
      local a, b = row[i], row[i + 1]
      local gapLen = b.sMin - a.sMax
      if gapLen >= egoLen * 0.95 and a.sMax < 1.5 and b.sMin > -1.5 then
        local gap = {
          type = 'parallel', sideSign = sideSign,
          gapSMin = a.sMax, gapSMax = b.sMin, gapLen = gapLen,
          rowT = (a.t + b.t) * 0.5, rowHalfW = ((a.halfW or 0.9) + (b.halfW or 0.9)) * 0.5,
        }
        local plan = buildPlan(props, gap)
        if plan then
          local exitPts = reversedPath(plan.arcPoints)
          return {
            type = 'parallel', frame = frame, gap = gap,
            arcPoints = exitPts, finalPose = plan.stagePose, stagePose = plan.finalPose,
            exitReverse = exitReverseFor(exitPts), wheelbase = plan.wheelbase, radius = plan.radius,
          }
        end
      end
    end
  end
  return nil
end

-- Public API -------------------------------------------------------------------

function M.isActive()
  return S.state == STATE.SCANNING or S.state == STATE.POSITIONING
    or S.state == STATE.REVERSING or S.state == STATE.PARKING or S.state == STATE.EXITING or S.state == STATE.CENTERING
end

function M.getState() return S.state end

function M.getParkType()
  if S.state == STATE.IDLE then return nil end
  return S.parkType
end

function M.getStatusText()
  if S.state == STATE.IDLE then return 'Park Assist: Off' end
  if S.abortReason and S.state == STATE.ABORTED then
    return 'Auto Park Assist aborted: ' .. S.abortReason
  end
  return S.status or ''
end

function M.startScanning(veh)
  S.veh = veh
  S.state = STATE.SCANNING
  S.status = 'Scanning for a parking spot...'
  S.abortReason = nil
  S.scanTimer = 0
  S.phaseTimer = 0
  S.totalTimer = 0
  S.frame = nil
  S.gap = nil
  S.arcPoints = nil
  S.parkType = nil
  S.finalHeading = nil
  S.planNeighbours = nil
  logMsg('I', 'Auto park: scanning for parallel/perpendicular/angled spots')
  return true
end

-- Bay entry mode: 'rear' reverses into perpendicular/angled bays
-- (default, so exiting is forwards), 'front' drives nose-in.
function M.setEntryMode(mode)
  if mode == 'front' or mode == 'rear' then
    S.entryMode = mode
    return true
  end
  return false
end

function M.getEntryMode()
  return S.entryMode
end

-- Start exiting the spot the car is currently parked in (detected from
-- neighbouring cars / bay geometry). Returns true when a plan was found.
function M.startExit(veh, props)
  if not veh or not props or M.isActive() then return false end
  local plan = detectExitPlan(props)
  if not plan then return false end
  S.veh = veh
  S.state = STATE.EXITING
  S.phaseTimer = 0
  S.totalTimer = 0
  S.frame = plan.frame
  S.gap = plan.gap
  S.parkType = plan.type
  S.finalPose = plan.finalPose
  S.stagePose = plan.stagePose
  S.arcPoints = plan.arcPoints
  S.arcIndex = 1
  S.wheelbase = plan.wheelbase
  S.planRadius = plan.radius
  S.finalHeading = plan.finalHeading
  S.planNeighbours = plan.neighbours
  S.exitReverse = plan.exitReverse or false
  S.planReverse = false
  S.planObstacles = nil
  S.abortReason = nil
  S.status = 'Exiting parking spot...'
  logMsg('I', string.format('Auto park: exit plan (%s, %s)', plan.type, S.exitReverse and 'reversing out' or 'driving out'))
  takeControl(veh)
  return true
end

function M.abort()
  if S.state == STATE.IDLE then return end
  S.state = STATE.ABORTED
  S.abortReason = 'driver cancelled'
  S.status = 'Auto Park Assist aborted'
  logMsg('I', 'Auto park: aborted by driver')
  releaseControl()
end

function M.reset()
  S.state = STATE.IDLE
  S.veh = nil
  S.status = ''
  S.abortReason = nil
  S.frame = nil
  S.gap = nil
  S.finalPose = nil
  S.stagePose = nil
  S.arcPoints = nil
  S.arcIndex = 1
  S.tookControl = false
  S.gear = 0
  S.parkType = nil
  S.finalHeading = nil
  S.planNeighbours = nil
  S.finalPose = nil
  S.stagePose = nil
end

-- Snapshot of numeric debug values for the park debug UI app.
local function updateDebugNums(props)
  if not props or not props.center_pos or not props.dir then return end
  local heading = atan2(props.dir.y, props.dir.x)
  local _len, _wid = egoDimensions(props)
  local nums = {
    egoX = props.center_pos.x, egoY = props.center_pos.y,
    headingDeg = heading * 180 / math.pi,
    speedMs = props.speed or 0,
    egoLen = _len, egoWid = _wid,
  }
  if S.frame and S.finalPose then
    local dx, dy = S.finalPose.x - props.center_pos.x, S.finalPose.y - props.center_pos.y
    nums.lonErr = dx * S.frame.fx + dy * S.frame.fy
    nums.latErr = dx * S.frame.rx + dy * S.frame.ry
    local frameHeading = atan2(S.frame.fy, S.frame.fx)
    nums.headingErrDeg = wrapAngle(heading - frameHeading) * 180 / math.pi
    if S.gap then
      local s, _t = worldToFrame(S.frame, props.center_pos.x, props.center_pos.y)
      local egoLen = egoDimensions(props)
      nums.frontClear = S.gap.gapSMax - (s + egoLen * 0.5)
      nums.rearClear = (s - egoLen * 0.5) - S.gap.gapSMin
      nums.gapLen = S.gap.gapLen
    end
  end
  S.egoNums = nums
end

function M.getDebugData()
  local data = {
    state = S.state,
    status = S.status,
    parkType = S.parkType,
    entryMode = S.entryMode,
    exitReverse = S.exitReverse or false,
    active = M.isActive(),
    gear = S.gear,
    steer = S.lastSteer or 0,
    targetSpeed = S.lastTargetSpeed or 0,
    parked = S.lastParked or {},
    arc = S.arcPoints or {},
    nums = {},
  }
  if S.egoNums then
    for k, v in pairs(S.egoNums) do data.nums[k] = v end
  end
  data.nums.arcRemaining = S.arcRemaining
  data.nums.distStage = S.distStage
  if S.frame and S.gap then
    local centerS = (S.gap.gapSMin + S.gap.gapSMax) * 0.5
    local c = frameToWorld(S.frame, centerS, S.gap.rowT)
    local a = frameToWorld(S.frame, S.gap.gapSMin, S.gap.rowT)
    local b = frameToWorld(S.frame, S.gap.gapSMax, S.gap.rowT)
    data.gap = {
      sideSign = S.gap.sideSign, gapLen = S.gap.gapLen,
      centerX = c.x, centerY = c.y, startX = a.x, startY = a.y, endX = b.x, endY = b.y,
      rowT = S.gap.rowT,
    }
  end
  if S.finalPose then data.finalPose = { x = S.finalPose.x, y = S.finalPose.y } end
  if S.stagePose then data.stagePose = { x = S.stagePose.x, y = S.stagePose.y } end
  return data
end

local function planFromSpot(props, spot)
  local plan = nil
  if spot.type == 'parallel' then
    plan = buildPlan(props, spot)
  else
    -- Refine a neighbour-based bay centre onto painted bay lines when
    -- they are available (parking lots): shift to the decal pair centre.
    if not spot.fromMarkings and not spot.fromLidar then
      local eLen, eWid = egoDimensions(props)
      local decalBay = findDecalBay(props, eLen, eWid)
      if decalBay and decalBay.sideSign == spot.sideSign
        and abs(decalBay.centerS - spot.centerS) < 1.6 then
        local shift = clamp(decalBay.centerS - spot.centerS, -1.2, 1.2)
        spot = {
          type = spot.type, sideSign = spot.sideSign,
          centerS = spot.centerS + shift, width = spot.width,
          gapSMin = spot.gapSMin + shift, gapSMax = spot.gapSMax + shift, gapLen = spot.gapLen,
          rowT = spot.rowT, rowHalfW = spot.rowHalfW, edgeT = spot.edgeT,
          finalS = spot.finalS + shift, finalT = spot.finalT,
          turnAngle = spot.turnAngle, depth = spot.depth,
          neighbourA = spot.neighbourA, neighbourB = spot.neighbourB,
          fromMarkings = true,
        }
      end
    end
    plan = buildPlanBay(props, spot, S.entryMode)
  end
  if not plan then return false end
  S.frame = plan.frame
  S.gap = spot
  S.parkType = spot.type
  S.finalPose = plan.finalPose
  S.stagePose = plan.stagePose
  S.arcPoints = plan.arcPoints
  S.arcIndex = 1
  S.planRadius = plan.radius
  S.wheelbase = plan.wheelbase
  S.finalHeading = plan.finalHeading
  S.planNeighbours = plan.neighbours
  S.planReverse = plan.reverseEntry or false
  S.planObstacles = plan.obstaclePoints or spot.obstaclePoints
  S.obstacleScanAt = 0
  return true
end

-- Shared arc-following step (bay entry and exit maneuvers): advances the
-- path index, steers to a ~1.6 m lookahead point, returns steer, remaining
-- path length and distance to S.finalPose.
local function followArcStep(props, reverseFlag, wheelbase)
  local cx, cy = props.center_pos.x, props.center_pos.y
  while S.arcIndex < #S.arcPoints do
    local p = S.arcPoints[S.arcIndex]
    local q = S.arcPoints[S.arcIndex + 1]
    local d1 = (p.x - cx) ^ 2 + (p.y - cy) ^ 2
    local d2 = (q.x - cx) ^ 2 + (q.y - cy) ^ 2
    if d2 < d1 then S.arcIndex = S.arcIndex + 1 else break end
  end
  local acc, li = 0, S.arcIndex
  while li < #S.arcPoints do
    local a, b = S.arcPoints[li], S.arcPoints[li + 1]
    acc = acc + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
    li = li + 1
    if acc >= 1.6 then break end
  end
  local target = S.arcPoints[li]
  if S.arcIndex >= #S.arcPoints then target = S.finalPose end
  local steer = steeringToPoint(props, target.x, target.y, reverseFlag, wheelbase)
  local rem = 0
  for i = S.arcIndex, #S.arcPoints - 1 do
    local a, b = S.arcPoints[i], S.arcPoints[i + 1]
    rem = rem + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
  end
  S.arcRemaining = rem
  local distFinal = huge
  if S.finalPose then
    local dx, dy = S.finalPose.x - cx, S.finalPose.y - cy
    distFinal = sqrt(dx * dx + dy * dy)
  end
  return steer, rem, distFinal
end

local function refreshPlanObstacles(props)
  if not S.planObstacles then return end
  local now = os.clock()
  if now - (S.obstacleScanAt or 0) < 1.0 then return end
  S.obstacleScanAt = now
  local grid = senseLidarGrid(props)
  if grid then S.planObstacles = grid.obstaclePoints end
end

function M.update(dt, veh, props)
  if not veh or not props then return 0, S.status end
  S.veh = veh
  if S.state == STATE.IDLE or S.state == STATE.COMPLETE or S.state == STATE.ABORTED then
    return 0, S.status
  end

  dt = dt or 0
  S.phaseTimer = S.phaseTimer + dt
  S.totalTimer = S.totalTimer + dt
  if S.phaseTimer > PHASE_TIMEOUT or S.totalTimer > TOTAL_TIMEOUT then
    fail('timeout')
    return 0, S.status
  end

  -- driver override: steering input while we hold control
  if S.tookControl then
    local driverSteer = abs(rawget(_G, 'input_steering_driver_angelo234') or 0)
    if driverSteer > 0.35 then
      fail('driver steering override')
      return 0, S.status
    end
  end

  local speed = props.speed or 0
  updateDebugNums(props)
  local egoLen, egoWid = egoDimensions(props)
  local wheelbase = S.wheelbase or (egoLen * 0.62)

  if S.state == STATE.SCANNING then
    if speed > SCAN_SPEED_MAX then
      S.status = 'Parallel parking scan: drive slower than 20 km/h...'
      return 0, S.status
    end
    S.scanTimer = S.scanTimer + dt
    if S.scanTimer < 0.25 then return 0, S.status end
    S.scanTimer = 0
    local parked = scanParkedCars(props)
    local gap = findParallelGap(parked, egoLen)
    if gap then gap.type = 'parallel' end
    local bay = findBaySpot(parked, egoLen, egoWid)
    local spot = nil
    if gap and bay then
      local gapCenter = (gap.gapSMin + gap.gapSMax) * 0.5
      spot = abs(gapCenter - 3.0) <= abs(bay.centerS - 3.0) and gap or bay
    else
      spot = gap or bay
    end
    if not spot then
      -- No neighbour-defined space: painted markings on a lot, then
      -- lidar free-space (empty lot / roadside lay-by).
      spot = findDecalBay(props, egoLen, egoWid)
      if spot then logMsg('I', 'Auto park: marked bay found (decal lines)') end
    end
    if not spot then
      spot = senseFreeSpaceBay(props, egoLen, egoWid)
      if spot then logMsg('I', 'Auto park: free-space bay found (lidar)') end
    end
    if spot then
      if planFromSpot(props, spot) then
        S.state = STATE.POSITIONING
        S.phaseTimer = 0
        local sideName = spot.sideSign > 0 and 'right' or 'left'
        local typeName = spot.type == 'parallel' and 'Parallel'
          or (spot.type == 'perpendicular' and 'Perpendicular' or 'Angled')
        S.status = string.format('%s parking spot found (%s side) - positioning...', typeName, sideName)
        logMsg('I', string.format('Auto park: %s spot %.1f m on %s side',
          spot.type, spot.gapLen or spot.width or 0, sideName))
        takeControl(veh)
        if ui_message then
          ui_message(typeName .. ' parking spot found - Auto Park Assist taking over')
        end
      end
    else
      S.status = 'Scanning for a parking spot...'
    end
    return 0, S.status
  end

  if S.state == STATE.POSITIONING then
    if not S.stagePose then fail('no staging target'); return 0, S.status end
    if speed < 0.3 then setGear(veh, 1) end
    local steer, dist = steeringToPoint(props, S.stagePose.x, S.stagePose.y, false, wheelbase)
    S.distStage = dist
    local targetSpeed = FWD_SPEED
    S.lastTargetSpeed = targetSpeed
    if dist < 3 then targetSpeed = 1.1 end
    if dist <= 0.4 and speed < 0.5 then
      stopDrive(veh, 0.7)
      S.phaseTimer = 0
      S.arcIndex = 1
      if S.parkType == 'parallel' then
        S.state = STATE.REVERSING
        S.status = 'Reversing into the parking spot...'
      else
        S.state = STATE.PARKING
        S.status = 'Driving into the parking spot...'
      end
      return 0, S.status
    end
    local throttle, brake = speedControl(speed, targetSpeed)
    if dist < 0.8 then throttle = 0; brake = 0.5 end
    sendDrive(veh, steer, throttle, brake)
    return steer, S.status
  end

  if S.state == STATE.REVERSING then
    if not S.arcPoints or #S.arcPoints < 2 then fail('no parking path'); return 0, S.status end
    if tooCloseToNeighbour(props, { frame = S.frame, gap = S.gap }) then
      fail('too close to parked cars')
      return 0, S.status
    end
    if speed < 0.3 then
      setGear(veh, -1)
    elseif S.gear ~= -1 then
      -- still rolling: stop first, shift only at standstill
      sendDrive(veh, 0, 0, 0.6)
      return 0, S.status
    end
    -- advance path index (monotonic nearest-ahead)
    local cx, cy = props.center_pos.x, props.center_pos.y
    while S.arcIndex < #S.arcPoints do
      local p = S.arcPoints[S.arcIndex]
      local q = S.arcPoints[S.arcIndex + 1]
      local d1 = (p.x - cx) ^ 2 + (p.y - cy) ^ 2
      local d2 = (q.x - cx) ^ 2 + (q.y - cy) ^ 2
      if d2 < d1 then S.arcIndex = S.arcIndex + 1 else break end
    end
    local target = S.arcPoints[min(S.arcIndex + 5, #S.arcPoints)]
    if S.arcIndex >= #S.arcPoints then target = S.finalPose end
    local steer, dist = steeringToPoint(props, target.x, target.y, true, wheelbase)
    -- remaining arc length approx
    local rem = 0
    for i = S.arcIndex, #S.arcPoints - 1 do
      local a, b = S.arcPoints[i], S.arcPoints[i + 1]
      rem = rem + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
    end
    S.arcRemaining = rem
    local targetSpeed = REV_SPEED
    if rem < 2.5 then targetSpeed = 0.7 end
    S.lastTargetSpeed = targetSpeed
    if rem < 0.5 and dist < 0.6 then
      stopDrive(veh, 0.7)
      S.state = STATE.CENTERING
      S.phaseTimer = 0
      S.status = 'Centring in the parking spot...'
      return 0, S.status
    end
    local throttle, brake = speedControl(speed, targetSpeed)
    sendDrive(veh, steer, throttle, brake)
    return steer, S.status
  end

  if S.state == STATE.PARKING then
    -- Bay entry along the arc+straight path: forwards (front-in) or
    -- reversing (rear-in, default for perpendicular/angled bays).
    if not S.arcPoints or #S.arcPoints < 2 then fail('no parking path'); return 0, S.status end
    refreshPlanObstacles(props)
    if neighboursOverlap(props, S.planNeighbours) or obstaclePointsOverlap(props, S.planObstacles) then
      fail('too close to parked cars')
      return 0, S.status
    end
    local wantGear = S.planReverse and -1 or 1
    if speed < 0.3 then
      setGear(veh, wantGear)
    elseif S.gear ~= wantGear then
      sendDrive(veh, 0, 0, 0.6)
      return 0, S.status
    end
    local steer, rem, distFinal = followArcStep(props, S.planReverse, wheelbase)
    local targetSpeed = REV_SPEED
    if rem < 2.5 then targetSpeed = 0.7 end
    S.lastTargetSpeed = targetSpeed
    if rem < 0.5 and distFinal < 0.6 then
      stopDrive(veh, 0.7)
      S.state = STATE.CENTERING
      S.phaseTimer = 0
      S.status = 'Centring in the parking spot...'
      return 0, S.status
    end
    local throttle, brake = speedControl(speed, targetSpeed)
    sendDrive(veh, steer, throttle, brake)
    return steer, S.status
  end

  if S.state == STATE.EXITING then
    if not S.arcPoints or #S.arcPoints < 2 then fail('no exit path'); return 0, S.status end
    refreshPlanObstacles(props)
    if neighboursOverlap(props, S.planNeighbours) or obstaclePointsOverlap(props, S.planObstacles) then
      fail('too close to parked cars')
      return 0, S.status
    end
    local wantGear = S.exitReverse and -1 or 1
    if speed < 0.3 then
      setGear(veh, wantGear)
    elseif S.gear ~= wantGear then
      sendDrive(veh, 0, 0, 0.6)
      return 0, S.status
    end
    local steer, rem, distFinal = followArcStep(props, S.exitReverse, wheelbase)
    local targetSpeed = FWD_SPEED
    if S.exitReverse then targetSpeed = REV_SPEED end
    if rem < 2.5 then targetSpeed = math.min(targetSpeed, 0.9) end
    S.lastTargetSpeed = targetSpeed
    if rem < 0.5 and distFinal < 0.7 then
      stopDrive(veh, 0.7)
      if speed < 0.2 then setGear(veh, 0) end
      S.state = STATE.COMPLETE
      S.status = 'Exited parking spot'
      logMsg('I', 'Auto park: exit complete')
      if ui_message then ui_message('Auto Park Assist: exited parking spot') end
      releaseControl(veh)
      return 0, S.status
    end
    local throttle, brake = speedControl(speed, targetSpeed)
    sendDrive(veh, steer, throttle, brake)
    return steer, S.status
  end

  if S.state == STATE.CENTERING then
    if not S.finalPose then fail('no final target'); return 0, S.status end
    if speed < 0.3 then setGear(veh, S.planReverse and -1 or 1) end
    local steer, dist = steeringToPoint(props, S.finalPose.x, S.finalPose.y, S.planReverse, wheelbase)
    S.lastTargetSpeed = CENTER_SPEED
    local headingOk = true
    if S.finalHeading then
      headingOk = abs(wrapAngle(headingAngle(props) - S.finalHeading)) < 0.35 or dist <= 0.2
    end
    if dist <= 0.35 and speed < 0.4 and headingOk then
      stopDrive(veh, 0.7)
      if speed < 0.2 then setGear(veh, 0) end
      S.state = STATE.COMPLETE
      local typeName = S.parkType == 'parallel' and 'Parallel parking'
        or (S.parkType == 'perpendicular' and 'Perpendicular parking' or 'Angled parking')
      S.status = typeName .. ' complete!'
      logMsg('I', 'Auto park: ' .. typeName .. ' complete')
      if ui_message then ui_message(typeName .. ' complete') end
      releaseControl(veh)
      return 0, S.status
    end
    local throttle, brake = speedControl(speed, CENTER_SPEED)
    if dist < 0.7 then throttle = 0; brake = 0.5 end
    sendDrive(veh, steer, throttle, brake)
    return steer, S.status
  end

  return 0, S.status
end

-- Exports for tests
M._findParallelGap = findParallelGap
M._findBaySpot = findBaySpot
M._buildParallelArc = buildParallelArc
M._buildAngledPath = buildAngledPath
M._buildPerpendicularPath = buildPerpendicularPath
M._buildRearInPath = buildRearInPath
M._buildPlanBay = buildPlanBay
M._detectExitPlan = detectExitPlan
M._findDecalBay = findDecalBay
M._senseFreeSpaceBay = senseFreeSpaceBay
M._obbOverlap = obbOverlap
M._purePursuitSteerInput = purePursuitSteerInput
M._buildPlan = buildPlan
M._scanParkedCars = scanParkedCars

return M
