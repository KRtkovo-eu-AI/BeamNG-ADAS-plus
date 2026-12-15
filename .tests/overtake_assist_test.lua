local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/overtakeAssist'
local EXTRA = 'scripts/driver_assistance_angelo234/extraUtils'
local LOGGER = 'scripts/driver_assistance_angelo234/logger'

local Vec = {}
Vec.__index = Vec
function Vec.__sub(a, b)
  return setmetatable({x = a.x - b.x, y = a.y - b.y, z = (a.z or 0) - (b.z or 0)}, Vec)
end
function Vec:dot(other)
  return self.x * other.x + self.y * other.y + (self.z or 0) * (other.z or 0)
end

local function vec(x, y, z)
  return setmetatable({x = x, y = y, z = z or 0}, Vec)
end

describe('overtake assist signal stop protection', function()
  it('cancels an overtake during a red hold and resumes after release', function()
    local oldModule, oldExtra, oldLogger = package.loaded[MODULE], package.loaded[EXTRA], package.loaded[LOGGER]
    local oldBe = rawget(_G, 'be')
    local commands, desiredOffset = {}, 0
    local vehicle = {
      props = {
        id = 1, center_pos = vec(0, 0, 0), dir = vec(0, 1, 0),
        dir_right = vec(1, 0, 0), speed = 15, half_x = 1,
      },
      getID = function() return 1 end,
      getJBeamFilename = function() return 'test_car' end,
      queueLuaCommand = function(_, command) commands[#commands + 1] = command end,
    }
    local lead = {
      props = {
        id = 2, center_pos = vec(0, 20, 0), dir = vec(0, 1, 0),
        speed = 0, half_x = 1,
      },
      getID = function() return 2 end,
      getJBeamFilename = function() return 'test_car' end,
    }
    local objects = {vehicle, lead}
    _G.be = {
      getPlayerVehicle = function() return vehicle end,
      getObjectCount = function() return #objects end,
      getObject = function(_, index) return objects[index + 1] end,
    }
    package.loaded[EXTRA] = {
      getVehicleProperties = function(object) return object.props end,
      isVehicleGhost = function() return false end,
    }
    package.loaded[LOGGER] = {log = function() end}
    package.loaded[MODULE] = nil

    local ok, err = pcall(function()
      local overtake = require(MODULE)
      local lcas = {
        getDesiredOffset = function() return desiredOffset end,
        getLaneOffsets = function() return {-3.75, 3.75} end,
        setDesiredOffset = function(value) desiredOffset = value end,
      }
      overtake.update(0.1, vehicle, vehicle.props, lcas, {}, false)
      expect(overtake.getState()).toEqual('signaling')

      overtake.update(0.1, vehicle, vehicle.props, lcas, {}, true)
      expect(overtake.getState()).toEqual('idle')
      expect(desiredOffset).toEqual(nil)
      expect(#commands > 0).toEqual(true)

      overtake.update(0.1, vehicle, vehicle.props, lcas, {}, false)
      expect(overtake.getState()).toEqual('signaling')
    end)

    package.loaded[MODULE] = oldModule
    package.loaded[EXTRA] = oldExtra
    package.loaded[LOGGER] = oldLogger
    rawset(_G, 'be', oldBe)
    if not ok then error(err, 0) end
  end)
end)
