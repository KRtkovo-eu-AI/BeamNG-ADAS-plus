local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/laneSensor'

local function load()
  package.loaded[MODULE] = nil
  package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {}
  package.loaded['scripts/driver_assistance_angelo234/virtualLidar'] = { scan = function() return {} end }
  return require(MODULE)
end

describe('laneSensor helpers', function()
  it('fits a straight line through boundary points', function()
    local m = load()
    local a, b = m._fitLine({ { 0, 1.8 }, { 10, 1.8 }, { 20, 1.8 } })
    expect(b > 1.79 and b < 1.81).toEqual(true)
    expect(a > -0.001 and a < 0.001).toEqual(true)
  end)

  it('fits a sloped boundary (road heading offset)', function()
    local m = load()
    -- lat grows with forward distance: boundary angled away
    local a, b = m._fitLine({ { 0, 0 }, { 10, 1 }, { 20, 2 } })
    expect(a > 0.099 and a < 0.101).toEqual(true)
    expect(b > -0.001 and b < 0.001).toEqual(true)
  end)

  it('clamps per-step deltas', function()
    local m = load()
    expect(m._clampDelta(0, 5, 1)).toEqual(1)
    expect(m._clampDelta(0, -5, 1)).toEqual(-1)
    expect(m._clampDelta(0, 0.5, 1)).toEqual(0.5)
    expect(m._clampDelta(nil, 3, 1)).toEqual(3)
  end)

  it('reset clears the smoothed state', function()
    local m = load()
    m.prev_width = 3.5
    m._cacheAt = 123
    m.reset()
    expect(m.prev_width).toEqual(nil)
    expect(m._cacheAt).toEqual(nil)
  end)
end)
