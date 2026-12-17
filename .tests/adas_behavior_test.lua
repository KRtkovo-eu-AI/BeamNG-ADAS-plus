local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local brakes = require('scripts/driver_assistance_angelo234/brakeAuthority')

describe('arc prediction', function()
  it('coasts in a straight line when yaw is zero', function()
    local x, y = behavior.predictArcXY(1, 2, 0, 10, 0, 0, 0, 0.5)
    expect(x).toEqual(1)
    expect(y).toEqual(7)
  end)

  it('turns right for a positive yaw rate', function()
    local x, y, hx, hy = behavior.predictArcXY(0, 0, 0, 10, 0.5, 0, 0, 0.2)
    expect(x > 0.05 and x < 0.2).toBeTruthy()
    expect(y > 1.9 and y < 2.1).toBeTruthy()
    expect(hx > 0.05).toBeTruthy()
    expect(hy > 0.9).toBeTruthy()
  end)
end)

describe('AEB stages', function()
  it('steps from full brake to a warning as the gap grows', function()
    expect(behavior.aebStage(20, 20, 8, 0.55, 2, 1.1)).toEqual('FULL')
    expect(behavior.aebStage(30, 20, 8, 0.55, 2, 1.1)).toEqual('PARTIAL')
    expect(behavior.aebStage(60, 20, 8, 0.55, 2, 1.1)).toEqual('WARNING')
    expect(behavior.aebStage(200, 2, 8, 0.55, 2, 1.1)).toEqual('SAFE')
    expect(behavior.aebStage(10, 0, 8, 0.55, 2, 1.1)).toEqual('SAFE')
  end)

  it('limits brake jerk in both directions', function()
    local up = behavior.jerkStep(0, 1, 0.1, 8, 2.4)
    expect(math.abs(up - 0.8) < 1e-6).toBeTruthy()
    local down = behavior.jerkStep(1, 0, 0.1, 8, 2.4)
    expect(math.abs(down - 0.76) < 1e-6).toBeTruthy()
  end)

  it('lets a strong driver brake cover the stop', function()
    expect(behavior.driverBrakingCovers(10, 20, 0.5, 8)).toBeTruthy()
    expect(behavior.driverBrakingCovers(10, 20, 0, 8)).toBeFalsy()
  end)
end)

describe('cross traffic', function()
  it('ignores a crosser that clears before we arrive', function()
    local when = behavior.crossTrafficConflict(20, 8, 10, -8, 2, 1, 2, 1, 2.4)
    expect(when).toEqual(nil)
  end)

  it('brakes when the two time windows overlap', function()
    local when = behavior.crossTrafficConflict(8, 6, 10, -6, 2, 1, 2, 1, 2.4)
    expect(when ~= nil and when > 0.5 and when < 0.8).toBeTruthy()
  end)
end)

describe('map curvature', function()
  it('reads the radius of a parabola', function()
    local points = {}
    for y = 0, 40, 5 do
      points[#points + 1] = {x = 0.01 * y * y, y = y}
    end
    local curvature = behavior.curvatureFromSamples(points, 0)
    expect(math.abs(curvature - 0.02) < 0.004).toBeTruthy()
  end)

  it('stays flat on a straight centerline', function()
    local points = {}
    for y = 0, 40, 5 do
      points[#points + 1] = {x = 0, y = y}
    end
    expect(math.abs(behavior.curvatureFromSamples(points, 10)) < 1e-4).toBeTruthy()
  end)
end)

describe('stop and go', function()
  it('holds a stopped lead and resumes after the delay', function()
    local held = behavior.stopGoStep({phase = 'cruise'}, 0.1, 0.1, 6, 0, false, 1.5)
    expect(held.phase).toEqual('holding')
    expect(held.hold).toBeTruthy()
    local ready = behavior.stopGoStep(held, 0.1, 0.1, 8, 2, false, 1.5)
    expect(ready.phase).toEqual('ready')
    expect(ready.hold).toBeTruthy()
    local go = behavior.stopGoStep(ready, 2, 0.1, 8, 2, false, 1.5)
    expect(go.phase).toEqual('cruise')
    expect(go.hold).toBeFalsy()
  end)

  it('releases the hold when the driver taps the throttle', function()
    local held = {phase = 'holding', timer = 0}
    local go = behavior.stopGoStep(held, 0.1, 0, 6, 0, true, 1.5)
    expect(go.phase).toEqual('cruise')
    local stayed = behavior.stopGoStep(go, 0.1, 0.2, 6, 0, false, 1.5)
    expect(stayed.phase).toEqual('cruise')
    expect(stayed.hold).toBeFalsy()
  end)
end)

describe('blind spot and lane change', function()
  it('covers the area beside and just behind the car', function()
    expect(behavior.inBlindSpot(-3, 2)).toBeTruthy()
    expect(behavior.inBlindSpot(2, 2)).toBeFalsy()
    expect(behavior.inBlindSpot(-3, 0.4)).toBeFalsy()
  end)

  it('nudges the wheel away from an occupied side', function()
    expect(behavior.blindSpotCountersteer(0.2, false, true) < 0).toBeTruthy()
    expect(behavior.blindSpotCountersteer(-0.2, true, false) > 0).toBeTruthy()
    expect(behavior.blindSpotCountersteer(0.01, false, true)).toEqual(0)
  end)

  it('prices a lane change instead of a binary block', function()
    expect(behavior.laneChangeAffordable(100, 100, 20)).toBeTruthy()
    expect(behavior.laneChangeAffordable(5, 100, 20)).toBeFalsy()
    expect(behavior.laneChangeCost(20, 100, 30) < 40).toBeTruthy()
  end)
end)

describe('cabin policy', function()
  it('dims only for a visible lit car at night', function()
    expect(behavior.shouldDimHighBeam(nil, nil, false)).toBeTruthy()
    expect(behavior.shouldDimHighBeam(false, true, false)).toBeFalsy()
    expect(behavior.shouldDimHighBeam(true, false, false)).toBeFalsy()
    expect(behavior.shouldDimHighBeam(true, true, true)).toBeFalsy()
    expect(behavior.shouldDimHighBeam(true, true, false)).toBeTruthy()
  end)

  it('escalates a quiet steering wheel to a stop', function()
    local warn = behavior.handsOnStep({phase = 'idle', timer = 0}, 7, 0, 20, true)
    expect(warn.phase).toEqual('warn')
    local urgent = behavior.handsOnStep(warn, 6, 0, 20, true)
    expect(urgent.phase).toEqual('urgent')
    local stop = behavior.handsOnStep(urgent, 6, 0, 20, true)
    expect(stop.stop).toBeTruthy()
    local idle = behavior.handsOnStep(stop, 0.1, 0.1, 20, true)
    expect(idle.phase).toEqual('idle')
  end)

  it('paints the lane from the departure', function()
    expect(behavior.laneDeparture(0, 1.8, 0)).toEqual('none')
    expect(behavior.laneDeparture(1.6, 1.8, 0)).toEqual('warn')
    expect(behavior.laneDeparture(1.6, 1.8, 1)).toEqual('none')
    expect(behavior.laneDeparture(2.0, 1.8, 0)).toEqual('departed')
    expect(behavior.laneColor(true, true, 'departed', false)).toEqual('red')
    expect(behavior.laneColor(true, true, 'warn', false)).toEqual('yellow')
    expect(behavior.laneColor(true, true, 'none', false)).toEqual('green')
    expect(behavior.laneColor(false, false, 'none', false)).toEqual('grey')
  end)

  it('names the equipment package from the fitted parts', function()
    expect(behavior.equipmentPackage({})).toEqual('none')
    expect(behavior.equipmentPackage({aeb = true})).toEqual('basic')
    expect(behavior.equipmentPackage({acc = true})).toEqual('advanced')
    expect(behavior.equipmentPackage({hands = true, aeb = true})).toEqual('premium')
  end)
end)

describe('hill and hold', function()
  it('holds an uphill stop until the clutch bites', function()
    local hold, timer = behavior.hillStartStep(0.1, 0, 0.4, 0, 0.2, true, false, 0, 0.1, 2.5, math.rad(4))
    expect(hold).toBeTruthy()
    local released = behavior.hillStartStep(0.1, 0, 0, 0.2, 0.5, true, true, timer, 0.1, 2.5, math.rad(4))
    expect(released).toBeFalsy()
  end)

  it('brakes a downhill crawl and holds after a stop', function()
    local brake = behavior.hillDescentBrake(-0.1, 8, 3, 0, 0, math.rad(4), 0.15, 0.45)
    expect(brake > 0 and brake <= 0.45).toBeTruthy()
    expect(behavior.hillDescentBrake(-0.1, 8, 3, 0.2, 0, math.rad(4), 0.15, 0.45)).toEqual(0)
    expect(behavior.autoHoldStep(0, 0.4, 0, nil, 0, false)).toBeTruthy()
    expect(behavior.autoHoldStep(0, 0, 0.2, nil, 0, true)).toBeFalsy()
  end)

  it('warns when a car closes from behind while we are stopped', function()
    expect(behavior.rearApproach(0.2, 8, 0.2, 5, 2.2, 2.2)).toBeTruthy()
    expect(behavior.rearApproach(5, 8, 0.2, 5, 2.2, 2.2)).toBeFalsy()
  end)
end)

describe('brake authority', function()
  it('keeps the highest priority demand', function()
    brakes.reset()
    local sent = {}
    local veh = {
      queueLuaCommand = function(_, cmd) sent[#sent + 1] = cmd end,
    }
    brakes.demand('acc', 10, 0.3)
    brakes.demand('aeb', 20, 1)
    brakes.apply(veh)
    expect(sent[#sent]:find('1.0000') ~= nil).toBeTruthy()
    brakes.demand('aeb', nil)
    brakes.apply(veh)
    expect(sent[#sent]:find('0.3000') ~= nil).toBeTruthy()
    brakes.demand('acc', nil)
    brakes.apply(veh)
    expect(sent[#sent]:find('nil') ~= nil).toBeTruthy()
    local count = #sent
    brakes.apply(veh)
    expect(#sent).toEqual(count)
  end)
end)
