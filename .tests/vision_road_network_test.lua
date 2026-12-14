local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/visionRoadNetwork'

local function load()
  package.loaded[MODULE] = nil
  return require(MODULE)
end

describe('Autopilot Vision minimap road graph', function()
  it('deduplicates bidirectional links and omits hidden navigation links', function()
    local graph = load().build({
      a = {pos = {x = 0, y = 0, z = 0}, radius = 5, links = {
        b = {drivability = 1}, hidden = {hiddenInNavi = true}
      }},
      b = {pos = {x = 10, y = 0, z = 0}, radius = 6, links = {a = {drivability = 1}}},
      hidden = {pos = {x = 0, y = 10, z = 0}, radius = 4, links = {}}
    })
    expect(#graph.segments).toEqual(1)
    expect(graph.segments[1].r1 >= 1.5 and graph.segments[1].r2 >= 1.5).toEqual(true)
  end)

  it('queries links that cross the visible range even when both nodes are far away', function()
    local graph = load().build({
      a = {pos = {x = -5000, y = 2, z = 0}, radius = 4, links = {b = {drivability = 1}}},
      b = {pos = {x = 5000, y = 2, z = 0}, radius = 4, links = {}}
    })
    local nearby = load().query(graph, 0, 0, 10)
    expect(#nearby).toEqual(1)
    expect(nearby[1].x1 == -5000 or nearby[1].x2 == -5000).toEqual(true)
  end)

  it('returns the same unique nearby graph links on repeated queries', function()
    local network = load()
    local graph = network.build({
      a = {pos = {x = 0, y = 0, z = 0}, radius = 3, links = {b = {drivability = 1}}},
      b = {pos = {x = 0, y = 30, z = 0}, radius = 3, links = {a = {drivability = 1}, c = {drivability = 1}}},
      c = {pos = {x = 30, y = 30, z = 0}, radius = 4, links = {b = {drivability = 1}}}
    })
    local first = network.query(graph, 0, 0, 40)
    local second = network.query(graph, 0, 0, 40)
    expect(#first).toEqual(2)
    expect(#second).toEqual(2)
    expect(first[1].id).toEqual(second[1].id)
    expect(first[2].id).toEqual(second[2].id)
  end)
end)
