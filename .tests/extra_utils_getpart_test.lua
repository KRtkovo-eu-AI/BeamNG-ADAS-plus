local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

-- getPart() must work on the BeamNG 0.40 slots2/partsTree system, where a
-- chosen part is not guaranteed to be reachable through the legacy
-- vdata.activePartsData[partName] lookup alone (configurator respawns,
-- cached bundles, renamed slots). It resolves from activePartsData,
-- activeParts, slotPartMap, config.parts and config.partsTree, is nil-safe,
-- and must never reuse a stale set after a vehicle switch.
local MODULE = 'scripts/driver_assistance_angelo234/extraUtils'

local function load(world)
  package.loaded[MODULE] = nil
  package.loaded['lua/common/luaProfiler'] = true
  package.loaded['lua/vehicle/mapmgr'] = world.mapmgr or {}
  _G.vec3 = function(p) return { x = p and p.x or 0, y = p and p.y or 0, z = p and p.z or 0 } end
  _G.map = { getMap = function() return { nodes = {} } end, findClosestRoad = function() return nil end }
  _G.extensions = world.extensions
  _G.core_vehicle_manager = world.cvm
  _G.be = { getPlayerVehicleID = function() return 1 end }
  return require(MODULE)
end

local function worldWith(vehData)
  return {
    vehData = vehData,
    cvm = { getPlayerVehicleData = function() return vehData end },
  }
end

describe('extraUtils getPart on the slots2/partsTree system', function()
  it('finds a part in activePartsData (legacy shape)', function()
    local utils = load(worldWith({
      vdata = { activePartsData = { autopilot_angelo234 = { partName = 'autopilot_angelo234' } } },
    }))
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    expect(utils.getPart('acc_angelo234')).toEqual(nil)
  end)

  it('finds a part recorded only in slotPartMap', function()
    local utils = load(worldWith({
      vdata = {
        activePartsData = {},
        slotPartMap = { ['/licenseplate_design_2_1/obstacle_collision_mitigation_angelo234/autopilot_angelo234/'] = 'autopilot_angelo234' },
      },
    }))
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    expect(utils.getPart('lane_centering_assist_system_angelo234')).toEqual(nil)
  end)

  it('finds a part recorded only in activeParts paths', function()
    local utils = load(worldWith({
      vdata = {
        activeParts = { ['/licenseplate_design_2_1/obstacle_collision_mitigation_angelo234/lane_centering_assist_system_angelo234/lane_centering_assist_system_angelo234'] = 'lane_centering_assist_system_angelo234' },
      },
    }))
    expect(utils.getPart('lane_centering_assist_system_angelo234') ~= nil).toEqual(true)
  end)

  it('finds nested parts in config.partsTree and ignores empty slots', function()
    local utils = load(worldWith({
      vdata = {},
      config = {
        partsTree = {
          id = 'main', chosenPartName = 'kuba_fabia22',
          children = {
            licenseplate_design_2_1 = {
              id = 'licenseplate_design_2_1', chosenPartName = 'driver_assistance_angelo234_mainslot',
              children = {
                obstacle_collision_mitigation_angelo234 = {
                  id = 'obstacle_collision_mitigation_angelo234', chosenPartName = 'obstacle_collision_mitigation_angelo234',
                  children = {
                    autopilot_angelo234 = { id = 'autopilot_angelo234', chosenPartName = 'autopilot_angelo234' },
                    lane_centering_assist_system_angelo234 = { id = 'lane_centering_assist_system_angelo234', chosenPartName = '' },
                    acc_angelo234 = { id = 'acc_angelo234', chosenPartName = 'none' },
                  },
                },
              },
            },
          },
        },
      },
    }))
    expect(utils.getPart('driver_assistance_angelo234_mainslot') ~= nil).toEqual(true)
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    expect(utils.getPart('lane_centering_assist_system_angelo234')).toEqual(nil)
    expect(utils.getPart('acc_angelo234')).toEqual(nil)
  end)

  it('finds parts in the flat config.parts map by chosen value', function()
    local utils = load(worldWith({
      vdata = {},
      config = { parts = { autopilot_angelo234 = 'autopilot_angelo234', acc_angelo234 = '' } },
    }))
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    expect(utils.getPart('acc_angelo234')).toEqual(nil)
  end)

  it('does not confuse the aerial LiDAR variant with the ground LiDAR', function()
    local utils = load(worldWith({
      vdata = {
        activePartsData = {
          lidar_aerial_angelo234 = { partName = 'lidar_aerial_angelo234', slotType = 'lidar_angelo234' },
        },
        slotPartMap = { ['/lidar_angelo234/'] = 'lidar_aerial_angelo234' },
      },
      config = { parts = { lidar_angelo234 = 'lidar_aerial_angelo234' } },
    }))
    expect(utils.getPart('lidar_aerial_angelo234') ~= nil).toEqual(true)
    expect(utils.getPart('lidar_angelo234')).toEqual(nil)
  end)

  it('returns nil (not an error) when there is no player vehicle or vdata', function()
    local utils = load(worldWith(nil))
    expect(function() return utils.getPart('autopilot_angelo234') end).notToFail()
    expect(utils.getPart('autopilot_angelo234')).toEqual(nil)

    local utils2 = load(worldWith({}))
    expect(function() return utils2.getPart('autopilot_angelo234') end).notToFail()
    expect(utils2.getPart('autopilot_angelo234')).toEqual(nil)
  end)

  it('does not reuse a stale set after a vehicle switch', function()
    local vehA = { vdata = { activePartsData = { autopilot_angelo234 = {} } } }
    local vehB = { vdata = { activePartsData = {} } }
    local world = worldWith(vehA)
    local utils = load(world)
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    -- vehicle switch / parts respawn: new vehicle-data table, same frame, no beginFrame
    world.vehData = vehB
    world.cvm = { getPlayerVehicleData = function() return world.vehData end }
    _G.core_vehicle_manager = world.cvm
    expect(utils.getPart('autopilot_angelo234')).toEqual(nil)
    world.vehData = vehA
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
  end)

  it('rebuilds after beginFrame when parts change in place', function()
    local vehData = { vdata = { activePartsData = { autopilot_angelo234 = {} } } }
    local utils = load(worldWith(vehData))
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
    vehData.vdata.activePartsData = {}
    utils.beginFrame(0.016)
    expect(utils.getPart('autopilot_angelo234')).toEqual(nil)
  end)

  it('resolves the vehicle manager through extensions when the global is absent', function()
    local vehData = { vdata = { activePartsData = { autopilot_angelo234 = {} } } }
    local world = worldWith(vehData)
    world.cvm = nil
    world.extensions = { core_vehicle_manager = { getPlayerVehicleData = function() return vehData end } }
    local utils = load(world)
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
  end)

  it('falls back to getVehicleData(player id)', function()
    local vehData = { vdata = { slotPartMap = { ['/autopilot_angelo234/'] = 'autopilot_angelo234' } } }
    local world = {
      cvm = {
        getPlayerVehicleData = function() return nil end,
        getVehicleData = function(id) if id == 1 then return vehData end end,
      },
    }
    local utils = load(world)
    expect(utils.getPart('autopilot_angelo234') ~= nil).toEqual(true)
  end)
end)
