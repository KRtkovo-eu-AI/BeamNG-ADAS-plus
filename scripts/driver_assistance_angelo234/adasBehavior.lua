-- Pure driving policy used by the ADAS systems.
-- No BeamNG globals: the game modules pass numbers in and get decisions out.
-- Arc sign matches BeamNG yaw: a positive yaw rate turns toward the vehicle's right.
local M = {}

local function clamp(value, low, high)
  if value < low then return low end
  if value > high then return high end
  return value
end

-- Constant-turn prediction. ax/ay are world-frame accelerations (m/s^2).
-- Returns x, y, headingX, headingY.
function M.predictArcXY(x, y, vx, vy, yawRate, ax, ay, time)
  x, y = x or 0, y or 0
  vx, vy = vx or 0, vy or 0
  ax, ay = ax or 0, ay or 0
  yawRate = yawRate or 0
  time = time or 0
  local speed = math.sqrt(vx * vx + vy * vy)
  local function headingOf(uvx, uvy, fallbackX, fallbackY)
    local mag = math.sqrt(uvx * uvx + uvy * uvy)
    if mag < 1e-6 then
      local fb = math.sqrt((fallbackX or 0) ^ 2 + (fallbackY or 0) ^ 2)
      if fb < 1e-6 then return 1, 0 end
      return fallbackX / fb, fallbackY / fb
    end
    return uvx / mag, uvy / mag
  end
  if time == 0 or speed < 0.15 or math.abs(yawRate) < 1e-3 then
    local nx = x + (vx + ax * time) * time
    local ny = y + (vy + ay * time) * time
    local hx, hy = headingOf(vx + ax * time, vy + ay * time, vx, vy)
    return nx, ny, hx, hy
  end

  local angle = yawRate * time
  local cosA, sinA = math.cos(angle), math.sin(angle)
  local radius = speed / yawRate
  local hx, hy = vx / speed, vy / speed
  -- dir cross up: right of a heading (hx, hy) is (hy, -hx).
  local rx, ry = hy, -hx
  local along = radius * sinA + 0.5 * (ax * hx + ay * hy) * time * time
  local side = radius * (1 - cosA)
  local nx = x + hx * along + rx * side
  local ny = y + hy * along + ry * side
  local nhx = hx * cosA + rx * sinA
  local nhy = hy * cosA + ry * sinA
  local nlen = math.sqrt(nhx * nhx + nhy * nhy)
  if nlen < 1e-6 then return nx, ny, hx, hy end
  return nx, ny, nhx / nlen, nhy / nlen
end

-- Kinematic AEB. fullDecel is the strongest comfortable deceleration (m/s^2).
-- partialFactor is the fraction used for the earlier, softer brake.
-- Returns stage, metric (metres of margin, or seconds of warning).
function M.aebStage(distance, relSpeed, fullDecel, partialFactor, margin, warningTime)
  relSpeed = relSpeed or 0
  distance = distance or 0
  if relSpeed <= 0.2 or distance >= 9000 then
    return 'SAFE', 999
  end
  fullDecel = fullDecel or 8
  if fullDecel < 1 then fullDecel = 1 end
  partialFactor = partialFactor or 0.55
  if partialFactor < 0.25 then partialFactor = 0.25 end
  if partialFactor > 0.9 then partialFactor = 0.9 end
  margin = margin or 1.5
  warningTime = warningTime or 1.1
  local partialDecel = fullDecel * partialFactor
  local stoppingFull = (relSpeed * relSpeed) / (2 * fullDecel)
  local stoppingPartial = (relSpeed * relSpeed) / (2 * partialDecel)
  local marginFull = distance - stoppingFull - margin
  local marginPartial = distance - stoppingPartial - margin
  if marginFull <= 0 then return 'FULL', marginFull end
  if marginPartial <= 0 then return 'PARTIAL', marginPartial end
  local ttb = marginPartial / relSpeed
  if ttb <= warningTime then return 'WARNING', ttb end
  return 'SAFE', ttb
end

function M.jerkStep(current, target, dt, jerkUp, jerkDown)
  current = current or 0
  target = target or 0
  dt = dt or 0
  if dt < 0 then dt = 0 end
  local diff = target - current
  local rate = diff >= 0 and (jerkUp or 4) or (jerkDown or 2.2)
  if rate < 0 then rate = 0 end
  local step = rate * dt
  if math.abs(diff) <= step then return target end
  if diff > 0 then return current + step end
  return current - step
end

-- True when the driver's own brake already covers the stopping distance.
function M.driverBrakingCovers(relSpeed, distance, driverBrake, availableDecel)
  driverBrake = driverBrake or 0
  if driverBrake < 0.08 then return false end
  relSpeed = relSpeed or 0
  distance = distance or 0
  if relSpeed <= 0 or distance <= 0 then return false end
  local required = (relSpeed * relSpeed) / math.max(2 * distance, 0.5)
  local requested = math.max(2.8, availableDecel or 8) * math.max(driverBrake, 0.08)
  return requested >= required * 0.92
end

-- Time until a crossing vehicle and our bumper occupy the same box.
-- longDist/latDist are in the ego frame (forward, right). crossSpeed is the
-- other's velocity along our right axis. Returns the overlap start, or nil.
function M.crossTrafficConflict(longDist, latDist, egoSpeed, crossSpeed, egoHalfLen, egoHalfWid, otherHalfLen, otherHalfWid, ttcMax)
  egoSpeed = egoSpeed or 0
  crossSpeed = crossSpeed or 0
  if egoSpeed < 0.8 or math.abs(crossSpeed) < 1.0 then return nil end
  longDist = longDist or 0
  latDist = latDist or 0
  egoHalfLen = egoHalfLen or 2.2
  egoHalfWid = egoHalfWid or 0.9
  otherHalfLen = otherHalfLen or 2.2
  otherHalfWid = otherHalfWid or 0.9
  ttcMax = ttcMax or 2.4
  if longDist < 0.8 or longDist > 28 or math.abs(latDist) > 14 then return nil end
  -- Heading across us: the lateral velocity must be toward our centre,
  -- unless the vehicle is already overlapping our width.
  local lateralMargin = egoHalfWid + otherHalfWid
  local closing = (latDist * crossSpeed) < 0 or math.abs(latDist) <= lateralMargin + 0.25
  if not closing then return nil end
  local absCross = math.max(math.abs(crossSpeed), 0.1)
  local lateralGap = math.max(0, math.abs(latDist) - lateralMargin)
  local tLatEnter = lateralGap / absCross
  local tLatExit = (math.abs(latDist) + lateralMargin) / absCross
  local longNear = math.max(0, longDist - (egoHalfLen + otherHalfLen))
  local longFar = longDist + egoHalfLen + otherHalfLen
  local absEgo = math.max(egoSpeed, 0.1)
  local tLongEnter = longNear / absEgo
  local tLongExit = longFar / absEgo
  local overlapStart = math.max(tLatEnter, tLongEnter, 0.05)
  local overlapEnd = math.min(tLatExit, tLongExit)
  if overlapEnd <= overlapStart or overlapStart >= ttcMax then return nil end
  local ourNoseAtStart = egoSpeed * overlapStart + egoHalfLen
  if ourNoseAtStart >= (longDist + otherHalfLen + 0.35) then return nil end
  if egoSpeed * overlapStart <= 0 then return nil end
  return overlapStart
end

function M.pointToBox(px, py, cx, cy, dx, dy, rx, ry, halfL, halfW)
  local ox, oy = (px or 0) - (cx or 0), (py or 0) - (cy or 0)
  local along = ox * (dx or 1) + oy * (dy or 0)
  local side = ox * (rx or 0) + oy * (ry or 1)
  local ca = clamp(along, -(halfL or 0), halfL or 0)
  local cb = clamp(side, -(halfW or 0), halfW or 0)
  local qx = (cx or 0) + (dx or 0) * ca + (rx or 0) * cb
  local qy = (cy or 0) + (dy or 0) * ca + (ry or 0) * cb
  local ex, ey = (px or 0) - qx, (py or 0) - qy
  return math.sqrt(ex * ex + ey * ey)
end

-- Minimum distance from bumper sample points to an oriented box.
function M.bumperGap(samples, cx, cy, dx, dy, rx, ry, halfL, halfW)
  if type(samples) ~= 'table' or #samples == 0 then return nil end
  local best = nil
  for i = 1, #samples do
    local sample = samples[i]
    local gap = M.pointToBox(sample[1], sample[2], cx, cy, dx, dy, rx, ry, halfL, halfW)
    if not best or gap < best then best = gap end
  end
  return best
end

local function solve3(m)
  for col = 1, 3 do
    local pivot = col
    local best = math.abs(m[col][col])
    for row = col + 1, 3 do
      local value = math.abs(m[row][col])
      if value > best then
        best = value
        pivot = row
      end
    end
    if best < 1e-9 then return nil end
    m[col], m[pivot] = m[pivot], m[col]
    local div = m[col][col]
    for k = col, 4 do m[col][k] = m[col][k] / div end
    for row = 1, 3 do
      if row ~= col then
        local factor = m[row][col]
        for k = col, 4 do
          m[row][k] = m[row][k] - factor * m[col][k]
        end
      end
    end
  end
  return m[1][4], m[2][4], m[3][4]
end

-- Signed curvature of x = A y^2 + B y + C, with y forward and x right.
-- Evaluated at yQuery metres ahead. Radius is 1/|curvature|.
function M.curvatureFromSamples(points, yQuery)
  if type(points) ~= 'table' then return 0 end
  local n, sy, sy2, sy3, sy4 = 0, 0, 0, 0, 0
  local sx, sxy, sxy2 = 0, 0, 0
  for i = 1, #points do
    local point = points[i]
    local py = type(point) == 'table' and point.y or nil
    local px = type(point) == 'table' and point.x or nil
    if px and py and py > -2 and py < 90 then
      local y2 = py * py
      n = n + 1
      sy = sy + py
      sy2 = sy2 + y2
      sy3 = sy3 + y2 * py
      sy4 = sy4 + y2 * y2
      sx = sx + px
      sxy = sxy + px * py
      sxy2 = sxy2 + px * y2
    end
  end
  if n < 3 then return 0 end
  local _, b, a = solve3({
    {n, sy, sy2, sx},
    {sy, sy2, sy3, sxy},
    {sy2, sy3, sy4, sxy2},
  })
  if not a then return 0 end
  local y = yQuery or 0
  local slope = 2 * a * y + b
  local denom = (1 + slope * slope) ^ 1.5
  if denom < 1e-6 then return 0 end
  return (2 * a) / denom
end

function M.safeSpeedForCurvature(curvature, latAccel)
  local radius = 1 / math.max(math.abs(curvature or 0), 1e-4)
  if radius > 400 then return nil end
  latAccel = latAccel or 2.5
  if latAccel < 0.5 then latAccel = 0.5 end
  return math.sqrt(latAccel * radius)
end

-- Closing speed of ego relative to a lead, along ego's forward axis.
function M.alongTrackSpeed(vx, vy, dirX, dirY)
  local len = math.sqrt((dirX or 0) ^ 2 + (dirY or 0) ^ 2)
  if len < 1e-6 then return 0 end
  return ((vx or 0) * dirX + (vy or 0) * dirY) / len
end

function M.alongTrackClosing(myVx, myVy, otherVx, otherVy, dirX, dirY)
  return M.alongTrackSpeed((myVx or 0) - (otherVx or 0), (myVy or 0) - (otherVy or 0), dirX, dirY)
end

-- Stop-and-go. phase is cruise, holding, or ready.
function M.stopGoStep(state, dt, speed, gap, leadSpeed, throttleTap, autoDelay)
  local phase = state and state.phase or 'cruise'
  local timer = state and state.timer or 0
  speed = speed or 0
  gap = gap or 1e9
  leadSpeed = leadSpeed or 0
  dt = dt or 0
  autoDelay = autoDelay or 1.5
  local leadWaiting = leadSpeed < 0.7 and gap < 12
  local leadMoving = leadSpeed > 1.0 or gap > 14
  local launched = state and state.launched or false
  if throttleTap and phase ~= 'cruise' then
    return {phase = 'cruise', timer = 0, hold = false, resumed = true, launched = true}
  end
  if phase == 'cruise' then
    -- A throttle confirmation has to stick, otherwise the next frame sees
    -- the same stopped lead and grabs the brake again.
    if launched and speed < 1.2 then
      return {phase = 'cruise', timer = 0, hold = false, launched = true}
    end
    if speed < 0.45 and leadWaiting then
      return {phase = 'holding', timer = 0, hold = true}
    end
    return {phase = 'cruise', timer = 0, hold = false}
  end
  if phase == 'holding' then
    if leadMoving then
      return {phase = 'ready', timer = dt, hold = true, ready = true}
    end
    return {phase = 'holding', timer = 0, hold = true}
  end
  if not leadMoving then
    return {phase = 'holding', timer = 0, hold = true}
  end
  timer = timer + dt
  if timer >= autoDelay then
    return {phase = 'cruise', timer = 0, hold = false, resumed = true}
  end
  return {phase = 'ready', timer = timer, hold = true, ready = true}
end

function M.inBlindSpot(lon, lat)
  lon = lon or 0
  lat = lat or 0
  if lon > 0.4 or lon < -9 then return false end
  local alat = math.abs(lat)
  return alat >= 1.15 and alat <= 4.0
end

-- Positive steer is to the right. Returns a small opposite correction.
function M.blindSpotCountersteer(steer, leftOccupied, rightOccupied)
  steer = steer or 0
  if rightOccupied and steer > 0.08 then return -0.06 end
  if leftOccupied and steer < -0.08 then return 0.06 end
  return 0
end

-- Lower is better. A hard block returns a cost at or above 1000.
function M.laneChangeCost(gapAhead, gapBehind, ownSpeed)
  gapAhead = gapAhead or 1e9
  gapBehind = gapBehind or 1e9
  ownSpeed = math.max(ownSpeed or 0, 0)
  if gapAhead < 12 or gapBehind < 8 then return 1000 end
  local needAhead = math.max(18, ownSpeed * 1.6)
  local needBehind = math.max(10, ownSpeed * 0.8)
  local cost = 0
  if gapAhead < needAhead then cost = cost + (needAhead - gapAhead) end
  if gapBehind < needBehind then cost = cost + (needBehind - gapBehind) * 1.5 end
  return cost
end

function M.laneChangeAffordable(gapAhead, gapBehind, ownSpeed)
  return M.laneChangeCost(gapAhead, gapBehind, ownSpeed) < 40
end

-- Lateral swing of the body at `distance` metres along a bicycle arc.
function M.sweptOffset(steerAngle, wheelbase, distance)
  steerAngle = steerAngle or 0
  wheelbase = wheelbase or 2.6
  distance = distance or 0
  if wheelbase < 0.5 or math.abs(steerAngle) < 1e-3 then return 0 end
  local curvature = math.tan(steerAngle) / wheelbase
  return 0.5 * curvature * distance * distance
end

function M.rearApproach(speed, behind, lat, closing, egoHalfLen, otherHalfLen)
  speed = speed or 0
  if speed > 1.2 then return false end
  behind = behind or 0
  lat = lat or 0
  closing = closing or 0
  if behind < 1 or behind > 14 or math.abs(lat) > 1.7 or closing < 2 then return false end
  local gap = math.max(0.2, behind - (egoHalfLen or 2.2) - (otherHalfLen or 2.2))
  return gap / closing < 1.8
end

-- pitch is radians, nose up positive. Returns hold (bool) and the new timer.
function M.hillStartStep(pitch, speed, brake, throttle, clutchRatio, forwardGear, active, timer, dt, holdTime, pitchOn)
  pitch = pitch or 0
  speed = speed or 0
  brake = brake or 0
  throttle = throttle or 0
  dt = dt or 0
  timer = timer or 0
  holdTime = holdTime or 2.5
  pitchOn = pitchOn or math.rad(4)
  local uphill = (forwardGear and pitch > pitchOn) or ((not forwardGear) and pitch < -pitchOn)
  if not active then
    if uphill and speed < 0.15 and brake > 0.1 and throttle <= 0 then
      return true, 0
    end
    return false, 0
  end
  local clutched = clutchRatio == nil or clutchRatio >= 0.35
  if throttle > 0.05 and clutched then return false, 0 end
  if not uphill then return false, 0 end
  if brake <= 0 then timer = timer + dt end
  if timer > holdTime then return false, 0 end
  return true, timer
end

function M.hillDescentBrake(pitch, speed, targetSpeed, throttle, brake, pitchOn, gain, maxBrake)
  pitch = pitch or 0
  pitchOn = pitchOn or math.rad(4)
  if throttle and throttle > 0.05 then return 0 end
  if brake and brake > 0.05 then return 0 end
  if pitch > -pitchOn then return 0 end
  local over = (speed or 0) - (targetSpeed or 0)
  if over <= 0 then return 0 end
  return clamp(over * (gain or 0.15), 0, maxBrake or 0.45)
end

function M.autoHoldStep(speed, brake, throttle, clutchRatio, parkingBrake, active)
  speed = speed or 0
  brake = brake or 0
  throttle = throttle or 0
  parkingBrake = parkingBrake or 0
  if parkingBrake > 0.2 then return false end
  if not active then
    return speed < 0.12 and brake > 0.15 and throttle <= 0
  end
  local clutched = clutchRatio == nil or clutchRatio >= 0.35
  if throttle > 0.05 and clutched then return false end
  return true
end

-- dark: true at night, false in daylight, nil when unknown.
-- vehicleLit: true, false, or nil when the other car's lamps are unknown.
function M.shouldDimHighBeam(dark, vehicleLit, blocked)
  if blocked or dark == false or vehicleLit == false then return false end
  if vehicleLit == true then return true end
  return dark == nil
end

function M.handsOnStep(state, dt, steer, speed, assisted)
  local phase = state and state.phase or 'idle'
  local timer = state and state.timer or 0
  dt = dt or 0
  steer = steer or 0
  speed = speed or 0
  if not assisted or speed < 5 or math.abs(steer) > 0.035 then
    return {phase = 'idle', timer = 0, stop = false}
  end
  timer = timer + dt
  if timer >= 18 then return {phase = 'stopping', timer = timer, stop = true} end
  if timer >= 12 then return {phase = 'urgent', timer = timer, stop = false} end
  if timer >= 6 then return {phase = 'warn', timer = timer, stop = false} end
  return {phase = 'idle', timer = timer, stop = false}
end

-- BeamNG ignitionLevel: 0 off, 1 accessory, 2 run, 3 crank. Warnings stay
-- silent until the key is in run. A missing level is off, so a payload that
-- forgot the field cannot keep a parked car chirping.
function M.ignitionOn(values)
  if type(values) ~= 'table' then
    values = rawget(_G, 'electrics_values_angelo234')
  end
  if type(values) ~= 'table' then return false end
  local level = tonumber(values.ignitionLevel)
  return level ~= nil and level >= 2
end

M.CHIME_WAVE = 'art/sound/chime.wav'

-- Installed sound part for one assistant. Missing parts keep the original
-- beep, so an older configuration does not go silent.
function M.alertChoice(id, installed)
  if type(id) ~= 'string' or type(installed) ~= 'table' then return 'beep' end
  if installed[id .. '_sound_chime_angelo234'] then return 'chime' end
  if installed[id .. '_sound_none_angelo234'] then return 'none' end
  return 'beep'
end

function M.alertWave(choice, beepPath)
  if choice == 'none' then return nil end
  if choice == 'chime' then return M.CHIME_WAVE end
  return beepPath
end

-- Lane departure is a moving-car warning. Sitting in another lane of a wide
-- road, with the key off, is not a departure.
function M.laneDepartureActive(speed, values)
  return M.ignitionOn(values) and (tonumber(speed) or 0) >= 10
end

-- offset is metres to the right of the lane centre. blinkerSign +1 is right.
function M.laneDeparture(offset, halfWidth, blinkerSign)
  if type(offset) ~= 'number' or type(halfWidth) ~= 'number' or halfWidth <= 0.4 then
    return 'none'
  end
  local side = offset >= 0 and 1 or -1
  local mag = math.abs(offset)
  if mag < halfWidth * 0.82 then return 'none' end
  if blinkerSign and blinkerSign ~= 0 and blinkerSign == side then return 'none' end
  if mag > halfWidth then return 'departed' end
  return 'warn'
end

function M.laneColor(hasLane, active, departure, handsStop)
  if handsStop or departure == 'departed' then return 'red' end
  if departure == 'warn' then return 'yellow' end
  if active and hasLane then return 'green' end
  return 'grey'
end

function M.equipmentPackage(flags)
  flags = flags or {}
  local premium = flags.hands or flags.predictive or flags.centering
  local advanced = flags.acc or flags.bsm or flags.tsr or flags.rcta
  if premium and (flags.aeb or flags.acc or flags.centering) then return 'premium' end
  if advanced then return 'advanced' end
  if flags.aeb or flags.ldw or flags.parking then return 'basic' end
  return 'none'
end

return M
