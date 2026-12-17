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
    -- endpoint node ids are preserved for UI-side road chaining/curvature
    expect((graph.segments[1].n1 == 'a' and graph.segments[1].n2 == 'b')
      or (graph.segments[1].n1 == 'b' and graph.segments[1].n2 == 'a')).toEqual(true)
    -- no lane data and no inNode: BeamNG's default is right-hand traffic
    -- (radii 5/6 -> one lane each way, '-' then '+') in a -> b order
    expect(graph.segments[1].lanes).toEqual('-+')
    expect(graph.segments[1].inFirst).toEqual(true)
  end)

  it('preserves real lane strings and canonical orientation, and synthesizes one-way lanes', function()
    local network = load()
    local graph = network.build({
      a = {pos = {x = 0, y = 0, z = 0}, radius = 7, links = {
        b = {drivability = 1, lanes = '++--', inNode = 'b', outNode = 'a'}}},
      b = {pos = {x = 10, y = 0, z = 0}, radius = 7, links = {}},
      c = {pos = {x = 20, y = 0, z = 0}, radius = 7, links = {d = {drivability = 1, oneWay = true}}},
      d = {pos = {x = 30, y = 0, z = 0}, radius = 7, links = {}},
    })
    expect(#graph.segments).toEqual(2)
    local byId = {}
    for _, s in ipairs(graph.segments) do byId[s.id] = s end
    local ab = byId['a|b']
    expect(ab.lanes).toEqual('++--')
    -- canonical direction is b -> a, so a segment drawn a -> b (or b -> a,
    -- depending on iteration order) must say which endpoint is the inNode
    if ab.n1 == 'a' then expect(ab.inFirst).toEqual(false) else expect(ab.inFirst).toEqual(true) end
    local cd = byId['c|d']
    expect(cd.lanes:sub(1, 1)).toEqual('+')
    expect(cd.lanes:find('-', 1, true)).toEqual(nil)
    expect(network._synthesizeLanes(false, 7, 7, false)).toEqual('--++')
    expect(network._synthesizeLanes(false, 7, 7, nil)).toEqual('--++')
    expect(network._synthesizeLanes(false, 7, 7, true)).toEqual('++--')
  end)

  it('orients synthesized one-way lanes by inNode instead of draw order', function()
    local graph = load().build({
      a = {pos = {x = 0, y = 0, z = 0}, radius = 4, links = {
        b = {drivability = 1, oneWay = true, inNode = 'b', outNode = 'a'}}},
      b = {pos = {x = 12, y = 0, z = 0}, radius = 4, links = {}},
    }, false)
    expect(#graph.segments).toEqual(1)
    local segment = graph.segments[1]
    expect(segment.lanes:find('-', 1, true)).toEqual(nil)
    if segment.n1 == 'a' then
      expect(segment.inFirst).toEqual(false)
    else
      expect(segment.inFirst).toEqual(true)
    end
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

  it('filters overlapping links to the vehicle elevation', function()
    local network = load()
    local graph = network.build({
      groundA = {pos = {x = -10, y = 0, z = 0}, radius = 4, links = {groundB = {drivability = 1}}},
      groundB = {pos = {x = 10, y = 0, z = 0}, radius = 4, links = {}},
      bridgeA = {pos = {x = -10, y = 0, z = 9}, radius = 4, links = {bridgeB = {drivability = 1}}},
      bridgeB = {pos = {x = 10, y = 0, z = 9}, radius = 4, links = {}},
    })

    local bridge = network.query(graph, 0, 0, 20, 9)
    local ground = network.query(graph, 0, 0, 20, 0)
    expect(#bridge).toEqual(1)
    expect(bridge[1].id).toEqual('bridgeA|bridgeB')
    expect(#ground).toEqual(1)
    expect(ground[1].id).toEqual('groundA|groundB')
  end)

  it('uses route height and heading for stacked-road fixture matching', function()
    local network = load()
    local route = {{x = -20, y = 0, z = 8}, {x = 20, y = 0, z = 8}}
    local pose = {x = 0, y = 0, gz = 8, fx = 1, fy = 0}
    local position = {x = 10, y = 1, z = 8}

    expect(network.matchesPath(position, {x = 1, y = 0}, route, pose)).toEqual(true)
    expect(network.matchesPath({x = 10, y = 1, z = 0}, {x = 1, y = 0}, route, pose)).toEqual(false)
    expect(network.matchesPath(position, {x = -1, y = 0}, route, pose)).toEqual(false)
  end)

  it('matches vehicle ground height without rejecting same-level crossing traffic', function()
    local network = load()
    local bridge = {{x = -20, y = 0, z = 8}, {x = 20, y = 0, z = 8}}
    local pose = {x = 0, y = 0, gz = 8, fx = 1, fy = 0}

    expect(network.matchesVehicleRoadLevel({
      center_pos = {x = 8, y = 1, z = 8.8}, half_z = 0.8,
      dir = {x = 0, y = 1, z = 0},
    }, bridge, pose)).toEqual(true)
    expect(network.matchesVehicleRoadLevel({
      center_pos = {x = 8, y = 1, z = 0.8}, half_z = 0.8,
      dir = {x = 0, y = 1, z = 0},
    }, bridge, pose)).toEqual(false)
  end)

  it('uses the ego road plane when no route or lane reference is available', function()
    local network = load()
    local pose = {x = 0, y = 0, gz = 8}

    expect(network.matchesVehicleRoadLevel({
      center_pos = {x = 25, y = 0, z = 8.8}, half_z = 0.8,
    }, nil, pose)).toEqual(true)
    expect(network.matchesVehicleRoadLevel({
      center_pos = {x = 25, y = 0, z = 0.8}, half_z = 0.8,
    }, nil, pose)).toEqual(false)
  end)
end)
