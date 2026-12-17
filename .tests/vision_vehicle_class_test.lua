local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local function load()
  package.loaded['scripts/driver_assistance_angelo234/visionVehicleClass'] = nil
  return dofile('scripts/driver_assistance_angelo234/visionVehicleClass.lua')
end

describe('Autopilot Vision vehicle categories', function()
  it('keeps passenger categories on the car mesh and maps the other BeamNG types', function()
    local kind = load()
    expect(kind.classify(nil, nil)).toEqual('car')
    expect(kind.classify('Car')).toEqual('car')
    expect(kind.classify('Automation')).toEqual('car')
    expect(kind.classify('Concept')).toEqual('car')
    expect(kind.classify('Unknown')).toEqual('car')
    expect(kind.classify('Spaceship')).toEqual('car')
    expect(kind.classify('Truck')).toEqual('truck')
    expect(kind.classify('Truck', 'Bus')).toEqual('bus')
    expect(kind.classify('Truck', 'Pickup', 'Transit Bus')).toEqual('bus')
    expect(kind.classify('Heavy Machinery')).toEqual('heavy')
    expect(kind.classify('Aircraft')).toEqual('aircraft')
    expect(kind.classify('Boat')).toEqual('boat')
    expect(kind.classify('Trailer')).toEqual('trailer')
    expect(kind.classify('Prop')).toEqual('prop')
    expect(kind.classify('PropTraffic')).toEqual('prop')
    expect(kind.classify('Traffic')).toEqual('prop')
    expect(kind.classify('Utility')).toEqual('utility')
  end)

  it('reads Type and Body Style from core_vehicles and caches the result', function()
    local kind = load()
    local calls = 0
    _G.core_vehicles = {
      getModel = function(name)
        calls = calls + 1
        if name == 'citybus' then
          return {model = {Type = 'Truck', ['Body Style'] = 'Bus'}}
        end
        if name == 'semi' then
          return {model = {Type = 'Truck', ['Body Style'] = 'Cabover'}}
        end
        return {}
      end
    }
    expect(kind.forJBeam('citybus')).toEqual('bus')
    expect(kind.forJBeam('citybus')).toEqual('bus')
    expect(kind.forJBeam('semi')).toEqual('truck')
    expect(kind.forJBeam('missing')).toEqual('car')
    expect(kind.forJBeam('missing')).toEqual('car')
    expect(calls).toEqual(4)
    _G.core_vehicles = nil
  end)
end)
