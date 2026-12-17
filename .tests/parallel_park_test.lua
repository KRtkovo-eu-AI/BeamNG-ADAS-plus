local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/autoParkAssist'

local function load()
  package.loaded[MODULE] = nil
  package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {}
  package.loaded['scripts/driver_assistance_angelo234/logger'] = { log = function() end }
  return require(MODULE)
end

local function wrapAngle(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

describe('parallel parking gap detection', function()
  it('finds a gap between parked cars on the right', function()
    local m = load()
    local parked = {
      { sMin = -9, sMax = -4.5, t = 3.0, halfW = 0.9 },
      { sMin = 3.5, sMax = 8, t = 3.1, halfW = 0.9 },
    }
    local gap = m._findParallelGap(parked, 4.2)
    expect(gap ~= nil).toEqual(true)
    expect(gap.sideSign).toEqual(1)
    expect(gap.gapLen).toEqual(8.0)
    expect(gap.gapSMin).toEqual(-4.5)
    expect(gap.gapSMax).toEqual(3.5)
  end)

  it('rejects gaps shorter than the vehicle plus margin', function()
    local m = load()
    local parked = {
      { sMin = -9, sMax = -4.5, t = 3.0, halfW = 0.9 },
      { sMin = 0.0, sMax = 4.5, t = 3.0, halfW = 0.9 },
    }
    expect(m._findParallelGap(parked, 4.2)).toEqual(nil)
  end)

  it('finds gaps on the left side too', function()
    local m = load()
    local parked = {
      { sMin = -8, sMax = -3.5, t = -3.0, halfW = 0.9 },
      { sMin = 4.5, sMax = 9, t = -3.0, halfW = 0.9 },
    }
    local gap = m._findParallelGap(parked, 4.2)
    expect(gap ~= nil).toEqual(true)
    expect(gap.sideSign).toEqual(-1)
  end)
end)

describe('parallel park debug data', function()
  it('returns an idle debug table after reset', function()
    local m = load()
    m.reset()
    local d = m.getDebugData()
    expect(d.state).toEqual('idle')
    expect(type(d.parked)).toEqual('table')
    expect(type(d.arc)).toEqual('table')
    expect(type(d.nums)).toEqual('table')
  end)
end)

describe('parallel parking arc + closed-loop reverse simulation', function()
  -- Simulate a bicycle model reversing along the generated arc with the
  -- same pure-pursuit controller the module uses in game.
  local function simulate(m, sideSign)
    local radius = 6.5
    local finalS, finalT = 0, sideSign * 2.6
    local stageT = finalT - sideSign * 3.1
    local dtLat = math.abs(finalT - stageT)
    local theta = math.acos(1 - dtLat / (2 * radius))
    local stageS = finalS + 2 * radius * math.sin(theta) + 0.3
    local points = m._buildParallelArc(stageS, stageT, finalS, finalT, sideSign, radius)
    local L = 2.7
    local maxSteer = 0.55
    local px, py, heading = stageS, stageT, 0
    local v = -1.1
    local dt = 0.05
    local idx = 1
    for _ = 1, 4000 do
      -- advance along the path like the runtime: while the next point is
      -- closer than the current one
      while idx < #points do
        local p, q = points[idx], points[idx + 1]
        local d1 = (p.s - px) ^ 2 + (p.t - py) ^ 2
        local d2 = (q.s - px) ^ 2 + (q.t - py) ^ 2
        if d2 < d1 then idx = idx + 1 else break end
      end
      -- lookahead: walk ~1.6 m along remaining points
      local acc, li = 0, idx
      while li < #points do
        local a, b = points[li], points[li + 1]
        acc = acc + math.sqrt((b.s - a.s) ^ 2 + (b.t - a.t) ^ 2)
        li = li + 1
        if acc >= 1.6 then break end
      end
      local target = points[li]
      if idx >= #points then target = points[#points] end
      local steer = m._purePursuitSteerInput(px, py, heading, target.s, target.t, true, L, maxSteer)
      local deltaCCW = -steer * maxSteer
      heading = heading + (v / L) * math.tan(deltaCCW) * dt
      px = px + math.cos(heading) * v * dt
      py = py + math.sin(heading) * v * dt
      local distFinal = math.sqrt((finalS - px) ^ 2 + (finalT - py) ^ 2)
      if idx >= #points and distFinal < 0.5 then
        return px, py, heading, true
      end
    end
    local distFinal = math.sqrt((finalS - px) ^ 2 + (finalT - py) ^ 2)
    return px, py, heading, distFinal < 0.6
  end

  it('parks on the right side (curb on the right)', function()
    local m = load()
    local px, py, heading, ok = simulate(m, 1)
    expect(ok).toEqual(true)
    expect(math.abs(wrapAngle(heading)) < 0.15).toEqual(true)
    expect(math.abs(py - 2.6) < 0.6).toEqual(true)
  end)

  it('parks on the left side (curb on the left)', function()
    local m = load()
    local px, py, heading, ok = simulate(m, -1)
    expect(ok).toEqual(true)
    expect(math.abs(wrapAngle(heading)) < 0.15).toEqual(true)
    expect(math.abs(py + 2.6) < 0.6).toEqual(true)
  end)

  it('finds a perpendicular bay between nose-in cars on the right', function()
    local m = load()
    local parked = {
      { sMin = -6.0, sMax = -3.9, t = 4.4, halfW = 0.9, perpendicular = true, halfT = 2.2 },
      { sMin = -0.6, sMax = 1.5, t = 4.3, halfW = 0.9, perpendicular = true, halfT = 2.2 },
    }
    local spot = m._findBaySpot(parked, 4.2, 1.8)
    expect(spot ~= nil).toEqual(true)
    expect(spot.type).toEqual('perpendicular')
    expect(spot.sideSign).toEqual(1)
    expect(spot.width >= 3.3).toEqual(true)
    expect(math.abs(spot.turnAngle - math.pi / 2) < 0.01).toEqual(true)
    -- parallel finder must ignore perpendicular cars
    expect(m._findParallelGap(parked, 4.2)).toEqual(nil)
  end)

  it('rejects bays that are too narrow for the car', function()
    local m = load()
    local parked = {
      { sMin = -6.0, sMax = -3.9, t = 4.4, halfW = 0.9, perpendicular = true, halfT = 2.2 },
      { sMin = -2.2, sMax = -0.1, t = 4.4, halfW = 0.9, perpendicular = true, halfT = 2.2 },
    }
    expect(m._findBaySpot(parked, 4.2, 1.8)).toEqual(nil)
  end)

  it('finds an angled (45 deg) bay on the left', function()
    local m = load()
    local parked = {
      { sMin = -6.5, sMax = -3.4, t = -4.2, halfW = 0.9, angled = true, turnMag = math.pi / 4, halfT = 2.2 },
      { sMin = 0.2, sMax = 3.3, t = -4.1, halfW = 0.9, angled = true, turnMag = math.pi / 4, halfT = 2.2 },
    }
    local spot = m._findBaySpot(parked, 4.2, 1.8)
    expect(spot ~= nil).toEqual(true)
    expect(spot.type).toEqual('angled')
    expect(spot.sideSign).toEqual(-1)
    expect(math.abs(spot.turnAngle - math.pi / 4) < 0.01).toEqual(true)
  end)

  it('angled path ends at the final pose turning by the bay angle', function()
    local m = load()
    -- final pose lies along the bay direction from the arc end:
    -- arc end = (5*sin45, 2.2 + 5*(1-cos45)) = (3.54, 3.66), + bayDir*2.5
    local pts = m._buildAngledPath(0, 2.2, 5.30, 5.43, 1, 5.0, math.pi / 4)
    local last = pts[#pts]
    expect(last.s).toEqual(5.30)
    expect(last.t).toEqual(5.43)
    expect(pts[1].s).toEqual(0)
    expect(pts[1].t).toEqual(2.2)
    -- monotonic toward the bay side and forward
    local mono = true
    for i = 2, #pts do
      if pts[i].t < pts[i - 1].t - 1e-9 or pts[i].s < pts[i - 1].s - 1e-9 then mono = false end
    end
    expect(mono).toEqual(true)
    -- perpendicular wrapper ends centred on the bay axis
    local perp = m._buildPerpendicularPath(10, 2.2, 6.0, 1, 5.0)
    local pl = perp[#perp]
    expect(pl.s).toEqual(10)
    expect(pl.t).toEqual(6.0)
  end)

  it('OBB overlap detects bay neighbours and clear space', function()
    local m = load()
    -- ego in bay centre heading +t (90 deg), neighbours either side in s
    expect(m._obbOverlap(0, 4, math.pi / 2, 4.2, 1.8, -1.6, 4.4, math.pi / 2, 4.4, 1.8)).toEqual(true)
    expect(m._obbOverlap(0, 4, math.pi / 2, 4.2, 1.8, -3.6, 4.4, math.pi / 2, 4.4, 1.8)).toEqual(false)
    expect(m._obbOverlap(0, 0, 0, 4.2, 1.8, 10, 0, 0, 4.4, 1.8)).toEqual(false)
    expect(m._obbOverlap(0, 0, 0, 4.2, 1.8, 3, 0, 0, 4.4, 1.8)).toEqual(true)
  end)

  it('arc ends exactly at the final pose with parallel heading travel', function()
    local m = load()
    local pts = m._buildParallelArc(8.4, -0.5, 0, 2.6, 1, 6.5)
    local last = pts[#pts]
    expect(last.s).toEqual(0)
    expect(last.t).toEqual(2.6)
    expect(pts[1].s).toEqual(8.4)
    -- t must move monotonically toward the curb side during the arcs
    local mono = true
    for i = 2, #pts do
      if pts[i].t < pts[i - 1].t - 1e-9 then mono = false end
    end
    expect(mono).toEqual(true)
  end)
end)

describe('mapped parking stalls', function()
  it('reads a parallel stall beside the car', function()
    local m = load()
    local spot = m._boxToSpot(6, 3.2, 1, 0, 2.4, 7, 4.2, 1.8, false)
    expect(spot ~= nil).toEqual(true)
    expect(spot.type).toEqual('parallel')
    expect(spot.sideSign).toEqual(1)
    expect(math.abs(spot.gapSMin - 2.5) < 0.01).toEqual(true)
  end)

  it('reads a perpendicular stall and ignores one that is taken', function()
    local m = load()
    local bay = m._boxToSpot(5, 6, 0, 1, 2.7, 5.2, 4.2, 1.8, false)
    expect(bay ~= nil).toEqual(true)
    expect(bay.type).toEqual('perpendicular')
    expect(bay.sideSign).toEqual(1)
    local spot = m._bestBoxSpot({
      { s = 5, t = 3.2, axisS = 1, axisT = 0, width = 2.4, length = 7, occupied = true },
      { s = 9, t = 3.4, axisS = 1, axisT = 0, width = 2.4, length = 7, occupied = false },
    }, 4.2, 1.8)
    expect(spot ~= nil).toEqual(true)
    expect(math.abs(spot.centerS - 9) < 0.01).toEqual(true)
  end)

  it('reads an angled stall and rejects the stall the car is already in', function()
    local m = load()
    local angled = m._boxToSpot(6, -5, 0.7071, -0.7071, 2.6, 5.4, 4.2, 1.8, false)
    expect(angled ~= nil).toEqual(true)
    expect(angled.type).toEqual('angled')
    expect(angled.sideSign).toEqual(-1)
    expect(m._boxToSpot(0, 0, 1, 0, 2.4, 7, 4.2, 1.8, false)).toEqual(nil)
    expect(m._boxToSpot(0, 0, 1, 0, 2.4, 7, 4.2, 1.8, true) ~= nil).toEqual(true)
  end)
end)

describe('park entry mode', function()
  it('defaults to rear-in and accepts front/rear switching', function()
    local m = load()
    expect(m.getEntryMode()).toEqual('rear')
    expect(m.setEntryMode('front')).toEqual(true)
    expect(m.getEntryMode()).toEqual('front')
    expect(m.setEntryMode('sideways')).toEqual(false)
    expect(m.getEntryMode()).toEqual('front')
  end)
end)

describe('rear-in bay entry path', function()
  it('ends at the final pose with nose pointing back to the road', function()
    local m = load()
    local pts = m._buildRearInPath(8, 2.2, 4, 8.0, 1, 4.0, math.pi / 2)
    local last = pts[#pts]
    expect(last.s).toEqual(4)
    expect(last.t).toEqual(8.0)
    expect(pts[1].s).toEqual(8)
    expect(pts[1].t).toEqual(2.2)
  end)

  it('closed-loop reverse simulation parks rear-in perpendicular', function()
    local m = load()
    local pts = m._buildRearInPath(8, 2.2, 3, 8.6, 1, 5.0, math.pi / 2)
    local L, maxSteer = 2.7, 0.55
    local px, py, heading = pts[1].s, pts[1].t, 0
    local dt = 0.05
    local idx = 1
    local ok = false
    for _ = 1, 4000 do
      while idx < #pts do
        local p, q = pts[idx], pts[idx + 1]
        local d1 = (p.s - px) ^ 2 + (p.t - py) ^ 2
        local d2 = (q.s - px) ^ 2 + (q.t - py) ^ 2
        if d2 < d1 then idx = idx + 1 else break end
      end
      local acc, li = 0, idx
      while li < #pts do
        local a, b = pts[li], pts[li + 1]
        acc = acc + math.sqrt((b.s - a.s) ^ 2 + (b.t - a.t) ^ 2)
        li = li + 1
        if acc >= 1.6 then break end
      end
      local target = pts[li]
      if idx >= #pts then target = pts[#pts] end
      local steer = m._purePursuitSteerInput(px, py, heading, target.s, target.t, true, L, maxSteer)
      local deltaCCW = -steer * maxSteer
      local v = -1.1
      heading = heading + (v / L) * math.tan(deltaCCW) * dt
      px = px + math.cos(heading) * v * dt
      py = py + math.sin(heading) * v * dt
      local distFinal = math.sqrt((3 - px) ^ 2 + (8.6 - py) ^ 2)
      if idx >= #pts and distFinal < 0.5 then ok = true; break end
    end
    expect(ok).toEqual(true)
    -- nose pointing back toward the road (-t): heading ~ -pi/2 in frame coords
    expect(math.abs(wrapAngle(heading + math.pi / 2)) < 0.25).toEqual(true)
  end)
end)

describe('bay entry (perpendicular/angled) forward simulation', function()
  local function simulateBay(m, sideSign, turnAngle)
    local radius = turnAngle == math.pi / 2 and 4.0 or 5.0
    local stageT = 2.2
    local centerS = 0
    local finalT = stageT + sideSign * 4.2
    local finalS = centerS
    local pts = m._buildPerpendicularPath(centerS, stageT, finalT, sideSign, radius)
    if turnAngle ~= math.pi / 2 then
      -- angled variant: final pose offset along the bay direction
      local along = 2.4
      finalS = centerS + math.cos(turnAngle) * along
      finalT = stageT + sideSign * (4.2 - radius * (1 - math.cos(turnAngle)) + math.sin(turnAngle) * along - sideSign * (finalT - stageT) * 0 + (math.sin(turnAngle) * along) - (finalT - stageT))
      -- simpler: recompute final from the arc end + straight along bay dir
      local arcEndS = pts[1].s + radius * math.sin(turnAngle)
      local arcEndT = stageT + sideSign * radius * (1 - math.cos(turnAngle))
      finalS = arcEndS + math.cos(turnAngle) * along
      finalT = arcEndT + sideSign * math.sin(turnAngle) * along
      pts = m._buildAngledPath(pts[1].s, stageT, finalS, finalT, sideSign, radius, turnAngle)
    end
    local L = 2.7
    local maxSteer = 0.55
    local px, py, heading = pts[1].s, pts[1].t, 0
    local dt = 0.05
    local idx = 1
    for _ = 1, 4000 do
      while idx < #pts do
        local p, q = pts[idx], pts[idx + 1]
        local d1 = (p.s - px) ^ 2 + (p.t - py) ^ 2
        local d2 = (q.s - px) ^ 2 + (q.t - py) ^ 2
        if d2 < d1 then idx = idx + 1 else break end
      end
      local acc, li = 0, idx
      while li < #pts do
        local a, b = pts[li], pts[li + 1]
        acc = acc + math.sqrt((b.s - a.s) ^ 2 + (b.t - a.t) ^ 2)
        li = li + 1
        if acc >= 1.6 then break end
      end
      local target = pts[li]
      if idx >= #pts then target = pts[#pts] end
      local steer = m._purePursuitSteerInput(px, py, heading, target.s, target.t, false, L, maxSteer)
      local deltaCCW = -steer * maxSteer
      local v = 1.1
      heading = heading + (v / L) * math.tan(deltaCCW) * dt
      px = px + math.cos(heading) * v * dt
      py = py + math.sin(heading) * v * dt
      local distFinal = math.sqrt((finalS - px) ^ 2 + (finalT - py) ^ 2)
      if idx >= #pts and distFinal < 0.5 then
        return px, py, heading, finalS, finalT, true
      end
    end
    local distFinal = math.sqrt((finalS - px) ^ 2 + (finalT - py) ^ 2)
    return px, py, heading, finalS, finalT, distFinal < 0.6
  end

  it('drives forward into a perpendicular bay on the right', function()
    local m = load()
    local px, py, heading, fs, ft, ok = simulateBay(m, 1, math.pi / 2)
    expect(ok).toEqual(true)
    expect(math.abs(wrapAngle(heading - math.pi / 2)) < 0.2).toEqual(true)
    expect(math.abs(py - ft) < 0.6).toEqual(true)
  end)

  it('drives forward into an angled bay on the left', function()
    local m = load()
    local px, py, heading, fs, ft, ok = simulateBay(m, -1, math.pi / 4)
    expect(ok).toEqual(true)
    expect(math.abs(wrapAngle(heading + math.pi / 4)) < 0.25).toEqual(true)
    expect(math.abs(py - ft) < 0.7).toEqual(true)
  end)
end)
