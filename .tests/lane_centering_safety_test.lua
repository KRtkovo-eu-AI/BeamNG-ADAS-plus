local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/laneCenteringAssistSystem'

local function load()
  package.loaded[MODULE] = nil
  package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {}
  package.loaded['scripts/driver_assistance_angelo234/laneSensor'] = {}
  package.loaded['controlSystems'] = {}
  return require(MODULE)
end

describe('Lane Centering junction and steering safeguards', function()
  it('keeps lane spacing from graph metadata instead of shrinking it to selected-lane bounds', function()
    local system = load()
    local offsets, bounds = system._buildLaneLayout({-3.5, 0, 3.5}, 3.5, nil, 0)

    expect(offsets).toDeepEqual({-3.5, 0, 3.5})
    expect(bounds.left).toEqual(-5.25)
    expect(bounds.right).toEqual(5.25)
    expect(bounds.width).toEqual(10.5)
  end)

  it('accepts a confirmed straight continuation', function()
    local system = load()
    local path = {dir = {x = 0, y = 1}, future_dir = {x = 0.1, y = 1}}
    expect(system._isPathTurnSafe(path, {lane_branch_min_alignment = 0.82})).toEqual(true)
  end)

  it('rejects a sharp future direction instead of steering into the branch', function()
    local system = load()
    local path = {dir = {x = 0, y = 1}, future_dir = {x = 1, y = 0}}
    expect(system._isPathTurnSafe(path, {lane_branch_min_alignment = 0.82})).toEqual(false)
  end)

  it('detects a sharp turn inside the lookahead even if the end tangent is straight', function()
    local system = load()
    local path = {
      dir = {x = 0, y = 1}, future_dir = {x = 0, y = 1},
      center = {
        {x = 0, y = 0}, {x = 0, y = 8}, {x = 0, y = 16},
        {x = 8, y = 16}, {x = 16, y = 16}
      }
    }
    expect(system._isPathTurnSafe(path, {
      lane_branch_min_alignment = 0.82,
      lane_branch_check_distance = 36
    })).toEqual(false)
  end)

  it('limits steering growth and releases it without a discontinuous jump', function()
    local system = load()
    local params = {
      steer_hard_limit = 0.08,
      steer_output_rate = 0.2,
      steer_release_rate = 0.8
    }
    local first = system._rateLimitLaneSteering(1, 0.1, params, false)
    local second = system._rateLimitLaneSteering(1, 0.1, params, false)
    local released = system._rateLimitLaneSteering(0, 0.1, params, true)
    expect(math.abs(first) <= 0.020001).toEqual(true)
    expect(math.abs(second - first) <= 0.020001).toEqual(true)
    expect(math.abs(second) <= 0.08).toEqual(true)
    expect(released).toEqual(0)
  end)
end)
