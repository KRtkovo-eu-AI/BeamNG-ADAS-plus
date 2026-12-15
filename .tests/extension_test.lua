local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect
local hooks = laura.hooks

describe('extension', function()
  hooks.beforeEach(function()
    -- clear loaded module to allow fresh environment per test
    package.loaded['scripts/driver_assistance_angelo234/extension'] = nil
    package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = nil
    package.loaded['scripts/driver_assistance_angelo234/sensorSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/forwardCollisionMitigationSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/reverseCollisionMitigationSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/accSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/hillStartAssistSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/autoHeadlightSystem'] = nil
    package.loaded['scripts/driver_assistance_angelo234/laneCenteringAssistSystem'] = nil
    package.loaded['controlSystems'] = nil
  end)

  it('does not call missing init functions on first update', function()
    -- stub dependencies with minimal placeholders
    package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {}
    package.loaded['scripts/driver_assistance_angelo234/sensorSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/forwardCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/reverseCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/accSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/hillStartAssistSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/autoHeadlightSystem'] = {
      onHeadlightsOff = function() end,
      onHeadlightsOn = function() end,
      systemSwitchedOn = function() end,
      update = function() end,
    }
    package.loaded['scripts/driver_assistance_angelo234/laneCenteringAssistSystem'] = { getLaneData = function() return nil end }

    _G.be = { getPlayerVehicle = function() return nil end }

    _G.newExponentialSmoothing = function()
      return { get = function(self, v) return v end }
    end

    local extension = require('scripts/driver_assistance_angelo234/extension')
    extension._setFrontLidarThread(nil)
    expect(function() extension.onUpdate(0.1) end).notToFail()
  end)

  it('initializes lidar buffers for both sweeps', function()
    package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {}
    package.loaded['scripts/driver_assistance_angelo234/sensorSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/forwardCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/reverseCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/accSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/hillStartAssistSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/autoHeadlightSystem'] = {
      onHeadlightsOff = function() end,
      onHeadlightsOn = function() end,
      systemSwitchedOn = function() end,
      update = function() end,
    }
    package.loaded['scripts/driver_assistance_angelo234/laneCenteringAssistSystem'] = { getLaneData = function() return nil end }

    _G.be = { getPlayerVehicle = function() return nil end }
    _G.newExponentialSmoothing = function() return { get = function(self, v) return v end } end

    local extension = require('scripts/driver_assistance_angelo234/extension')
    extension._resetVirtualLidarPointCloud()
    extension._setFrontLidarThread(nil)
    expect(#extension._virtual_lidar_point_cloud()).toEqual(8)
    expect(#extension._front_lidar_point_cloud()).toEqual(4)
    expect(function() extension.onUpdate(0.1) end).notToFail()
  end)

  it('polls front sensors when only auto headlight system is active', function()
    -- track calls to front sensors and auto headlight update
    local poll_called = 0
    local passed_vehs

    local sample_front_data = {0, { {other_veh = 'dummy', shortest_dist = 1} }, {}}

    package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {
      getPart = function(part)
        if part == 'auto_headlight_angelo234' then return true end
        return nil
      end,
      getVehicleProperties = function() return {id = 1} end
    }
    package.loaded['scripts/driver_assistance_angelo234/sensorSystem'] = {
      pollFrontSensors = function()
        poll_called = poll_called + 1
        return sample_front_data
      end,
      pollRearSensors = function() return {} end,
    }
    package.loaded['scripts/driver_assistance_angelo234/forwardCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/reverseCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/accSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/hillStartAssistSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/autoHeadlightSystem'] = {
      onHeadlightsOff = function() end,
      onHeadlightsOn = function() end,
      systemSwitchedOn = function() end,
      update = function(_, _, vehs) passed_vehs = vehs end,
    }
    package.loaded['scripts/driver_assistance_angelo234/laneCenteringAssistSystem'] = { getLaneData = function() return nil end }

    _G.be = {
      getPlayerVehicle = function()
        return { getJBeamFilename = function() return 'common' end, queueLuaCommand = function() end }
      end,
      getObjectCount = function() return 0 end,
      getObject = function() return nil end,
      getEnabled = function() return true end
    }
    _G.FS = { fileExists = function() return false end }
    _G.ui_message = function() end

    _G.newExponentialSmoothing = function() return { get = function(self, v) return v end } end
    _G.jsonDecode = function(x) return x end
    _G.jsonEncode = function(x) return x end

    -- globals required for sensor data gathering
    _G.veh_accs_angelo234 = { [1] = {0,0,0} }
    _G.electrics_values_angelo234 = { [1] = 0, lights_state = 0 }
    _G.angular_speed_angelo234 = 0
    _G.input_throttle_angelo234 = 0
    _G.input_brake_angelo234 = 0
    _G.input_clutch_angelo234 = 0
    _G.input_parkingbrake_angelo234 = 0
    _G.gearbox_mode_angelo234 = 'dummy'

    local extension = require('scripts/driver_assistance_angelo234/extension')
    extension._setFrontLidarThread(nil)
    extension.onExtensionLoaded()

    extension.onUpdate(0.3)
    extension.onUpdate(0.3)

    expect(poll_called > 0).toBeTruthy()
    expect(passed_vehs).toEqual(sample_front_data[2])
  end)

  it('does not run obstacle AEB without the part installed', function()
    local aeb_called = 0

    package.loaded['scripts/driver_assistance_angelo234/extraUtils'] = {
      getPart = function(part)
        if part == 'obstacle_collision_mitigation_angelo234' then return true end
        if part == 'obstacle_aeb_angelo234' then return false end
        if part == 'auto_headlight_angelo234' then return false end
        return nil
      end,
      getVehicleProperties = function() return {id = 1} end
    }
    package.loaded['scripts/driver_assistance_angelo234/sensorSystem'] = {
      pollFrontSensors = function() return {0, {}, {}} end,
      pollRearSensors = function() return {nil} end,
    }
    package.loaded['scripts/driver_assistance_angelo234/forwardCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/reverseCollisionMitigationSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/accSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/hillStartAssistSystem'] = {}
    package.loaded['scripts/driver_assistance_angelo234/autoHeadlightSystem'] = {
      onHeadlightsOff = function() end,
      onHeadlightsOn = function() end,
      systemSwitchedOn = function() end,
      update = function() end,
    }
    package.loaded['scripts/driver_assistance_angelo234/obstacleBrakingSystem'] = {
      update = function() aeb_called = aeb_called + 1 end
    }
    package.loaded['scripts/driver_assistance_angelo234/laneCenteringAssistSystem'] = { getLaneData = function() return nil end }

    _G.be = {
      getPlayerVehicle = function()
        return { getJBeamFilename = function() return 'common' end, queueLuaCommand = function() end }
      end,
      getObjectCount = function() return 0 end,
      getObject = function() return nil end,
      getEnabled = function() return true end
    }
    _G.FS = { fileExists = function() return false end }
    _G.ui_message = function() end

    _G.newExponentialSmoothing = function() return { get = function(self, v) return v end } end
    _G.jsonDecode = function(x) return x end
    _G.jsonEncode = function(x) return x end

    _G.veh_accs_angelo234 = { [1] = {0,0,0} }
    _G.electrics_values_angelo234 = { [1] = 0, lights_state = 0 }
    _G.angular_speed_angelo234 = 0
    _G.input_throttle_angelo234 = 0
    _G.input_brake_angelo234 = 0
    _G.input_clutch_angelo234 = 0
    _G.input_parkingbrake_angelo234 = 0
    _G.gearbox_mode_angelo234 = 'dummy'

    local extension = require('scripts/driver_assistance_angelo234/extension')
    extension._setFrontLidarThread(nil)
    extension.onExtensionLoaded()
    extension.onUpdate(0.3)
    extension.onUpdate(0.3)

    expect(aeb_called).toEqual(0)
  end)

  it('keeps the native vision vehicle layer updated while Vehicle Lua data is pending', function()
    local captured_veh, captured_props
    local props = {
      center_pos = {x = 4, y = 8, z = 1},
      dir = {x = 0, y = 1, z = 0},
      half_z = 0.8,
    }
    local veh = {queueLuaCommand = function() end}
    local modules = {
      extraUtils = {
        beginFrame = function() end,
        getVehicleProperties = function() return props end,
      },
      sensorSystem = {},
      forwardCollisionMitigationSystem = {},
      reverseCollisionMitigationSystem = {},
      accSystem = {},
      hillStartAssistSystem = {},
      autoHeadlightSystem = {},
      logger = {},
      obstacleBrakingSystem = {},
      laneCenteringAssistSystem = {},
      virtualLidar = {},
      driftProximity = {},
      lidarPcdPublisher = {
        configure = function() end,
        setEnabled = function() end,
      },
      lidarPcdStreamServer = {
        update = function() end,
        isRunning = function() return false end,
        start = function() return true end,
        stop = function() end,
      },
      trafficSignRecognition = {},
      drivingProfiles = {},
      evasiveSteering = {},
      autoParkAssist = {},
      overtakeAssist = {},
      visionRoadNetwork = {},
      autopilotAssist = {},
      inputActionRegistration = {register = function() end},
      autopilotVisionVehicleLayer = {
        update = function(_, player_veh, vehicle_props)
          captured_veh, captured_props = player_veh, vehicle_props
        end,
      },
    }
    for name, module in pairs(modules) do
      package.loaded['scripts/driver_assistance_angelo234/' .. name] = module
    end
    package.loaded['controlSystems'] = {}
    _G.be = {getPlayerVehicle = function() return veh end}
    _G.newExponentialSmoothing = function() return {get = function(_, value) return value end} end
    _G.electrics_values_angelo234 = nil

    local extension = require('scripts/driver_assistance_angelo234/extension')
    extension._setFrontLidarThread(nil)
    extension.onUpdate(0.1) -- the Vehicle Lua payload is still nil on first fetch

    expect(captured_veh).toEqual(veh)
    expect(captured_props).toEqual(props)
  end)

  it('publishes the live ego vehicle light mode from electrics', function()
    local live_electrics = {
      lights_state = 2, lowbeam = false, highbeam = true,
      brake = 0, brakelights = false,
    }
    local veh = {
      getElectrics = function() return live_electrics end,
    }
    local modules = {
      extraUtils = {
        getPart = function() return false end,
        getVehicleProperties = function() return nil end,
      },
      sensorSystem = {},
      forwardCollisionMitigationSystem = {},
      reverseCollisionMitigationSystem = {},
      accSystem = {},
      hillStartAssistSystem = {},
      autoHeadlightSystem = {},
      logger = {},
      obstacleBrakingSystem = {},
      laneCenteringAssistSystem = {},
      virtualLidar = {},
      driftProximity = {},
      lidarPcdPublisher = {
        configure = function() end,
        setEnabled = function() end,
      },
      lidarPcdStreamServer = {stop = function() end},
      trafficSignRecognition = {
        getDisplaySpeedLimit = function() return nil end,
        getSpeedLimit = function() return nil end,
        isSpeedLimitActive = function() return false end,
        getSpeedLimitSource = function() return nil end,
      },
      drivingProfiles = {getProfileLabel = function() return 'Comfort' end},
      autoParkAssist = {
        isActive = function() return false end,
        getState = function() return 'idle' end,
        getStatusText = function() return '' end,
      },
      overtakeAssist = {
        getState = function() return 'idle' end,
        isActive = function() return false end,
        getDirection = function() return nil end,
      },
      visionRoadNetwork = {},
      autopilotAssist = {},
      inputActionRegistration = {},
      autopilotVisionVehicleLayer = {
        isActive = function() return false end,
      },
    }
    for name, module in pairs(modules) do
      package.loaded['scripts/driver_assistance_angelo234/' .. name] = module
    end
    package.loaded['controlSystems'] = {}
    _G.be = {getPlayerVehicle = function() return veh end}
    _G.newExponentialSmoothing = function() return {get = function(_, value) return value end} end
    -- A fresh Vehicle-Lua lights_state must override a conflicting GE value.
    local cached_lights = {lights_state = 0, lowbeam = 1, highbeam = 1}
    _G.electrics_values_angelo234 = cached_lights
    _G.electrics_values_received_at_angelo234 = os.clock()

    local extension = require('scripts/driver_assistance_angelo234/extension')
    local status = extension.getADASStatus()

    expect(status.ego_lights).toEqual(0)
    expect(status.ego_lowbeam).toEqual(0)
    expect(status.ego_highbeam).toEqual(0)
    expect(status.ego_lights_on).toEqual(false)
    cached_lights.lights_state = 1
    _G.electrics_values_received_at_angelo234 = os.clock()
    status = extension.getADASStatus()
    expect(status.ego_lights).toEqual(1)
    expect(status.ego_lowbeam).toEqual(1)
    expect(status.ego_highbeam).toEqual(0)
    expect(status.ego_lights_on).toEqual(true)
    cached_lights.lights_state = 2
    _G.electrics_values_received_at_angelo234 = os.clock()
    status = extension.getADASStatus()
    expect(status.ego_lights).toEqual(2)
    expect(status.ego_lowbeam).toEqual(0)
    expect(status.ego_highbeam).toEqual(1)
    expect(status.ego_lights_on).toEqual(true)
    expect(status.ego_brakelights).toEqual(0)

    -- An explicit off mode wins over stale beam/brakelight flags.
    cached_lights.lights_state = 0
    cached_lights.brakelights = 1
    _G.electrics_values_received_at_angelo234 = os.clock()
    status = extension.getADASStatus()
    expect(status.ego_lights_on).toEqual(false)

    -- A fresh response that has not yet been decoded by onUpdate is still
    -- parsed by the status request, and the canonical mode beats stale GE data.
    local decoded_lights = {lights_state = 1, lowbeam = true}
    _G.electrics_values_angelo234 = 'cached-electrics-json'
    _G.electrics_values_received_at_angelo234 = os.clock()
    _G.jsonDecode = function(value)
      if value == 'cached-electrics-json' then return decoded_lights end
      return nil
    end
    status = extension.getADASStatus()
    expect(status.ego_lights).toEqual(1)
    expect(status.ego_lights_on).toEqual(true)

    -- Once that cache expires, the live GE state is used instead.
    live_electrics.lights_state = 0
    live_electrics.highbeam = false
    _G.electrics_values_received_at_angelo234 = os.clock() - 1
    status = extension.getADASStatus()
    expect(status.ego_lights).toEqual(0)
    expect(status.ego_lights_on).toEqual(false)
  end)

  it('filters other-level vehicles from Vision while retaining same-level crossing traffic', function()
    local function vector(x, y, z)
      local value = {x = x, y = y, z = z}
      function value:dot(other) return self.x * other.x + self.y * other.y + self.z * other.z end
      function value:length() return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z) end
      return setmetatable(value, {__sub = function(a, b)
        return vector(a.x - b.x, a.y - b.y, a.z - b.z)
      end})
    end

    local ego = {getID = function() return 1 end,
      getJBeamFilename = function() return 'ego' end,
      getElectrics = function() return {} end}
    local crossing = {getID = function() return 2 end,
      getJBeamFilename = function() return 'traffic' end,
      getElectrics = function() return {} end}
    local underpass = {getID = function() return 3 end,
      getJBeamFilename = function() return 'traffic' end,
      getElectrics = function() return {} end}
    local properties = {
      [ego] = {id = 1, center_pos = vector(0, 0, 8.8), dir = vector(1, 0, 0),
        dir_right = vector(0, -1, 0), speed = 0, half_x = 0.9, half_y = 2.2, half_z = 0.8},
      [crossing] = {id = 2, center_pos = vector(20, 0, 8.8), dir = vector(0, 1, 0),
        speed = 5, half_x = 0.9, half_y = 2.2, half_z = 0.8},
      [underpass] = {id = 3, center_pos = vector(20, 0, 0.8), dir = vector(0, 1, 0),
        speed = 5, half_x = 0.9, half_y = 2.2, half_z = 0.8},
    }
    local roadNetwork = dofile('scripts/driver_assistance_angelo234/visionRoadNetwork.lua')
    local modules = {
      extraUtils = {
        getPart = function() return false end,
        getVehicleProperties = function(object) return properties[object] end,
        isVehicleGhost = function() return false end,
      },
      sensorSystem = {}, forwardCollisionMitigationSystem = {},
      reverseCollisionMitigationSystem = {}, accSystem = {}, hillStartAssistSystem = {},
      autoHeadlightSystem = {}, logger = {}, obstacleBrakingSystem = {},
      laneCenteringAssistSystem = {getLaneData = function() return nil end},
      virtualLidar = {}, driftProximity = {},
      lidarPcdPublisher = {configure = function() end, setEnabled = function() end},
      lidarPcdStreamServer = {stop = function() end},
      trafficSignRecognition = {
        getDisplaySpeedLimit = function() return nil end,
        getSpeedLimit = function() return nil end,
        isSpeedLimitActive = function() return false end,
        getSpeedLimitSource = function() return nil end,
      },
      drivingProfiles = {getProfileLabel = function() return 'Comfort' end},
      autoParkAssist = {
        isActive = function() return false end,
        getState = function() return 'idle' end,
        getStatusText = function() return '' end,
      },
      overtakeAssist = {
        getState = function() return 'idle' end,
        isActive = function() return false end,
        getDirection = function() return nil end,
      },
      visionRoadNetwork = roadNetwork,
      autopilotAssist = {},
      inputActionRegistration = {},
      autopilotVisionVehicleLayer = {isActive = function() return false end},
    }
    for name, module in pairs(modules) do
      package.loaded['scripts/driver_assistance_angelo234/' .. name] = module
    end
    package.loaded['controlSystems'] = {}
    _G.be = {
      getPlayerVehicle = function() return ego end,
      getObjectCount = function() return 3 end,
      getObject = function(_, index) return ({ego, crossing, underpass})[index + 1] end,
    }
    _G.newExponentialSmoothing = function() return {get = function(_, value) return value end} end
    _G.electrics_values_angelo234 = nil

    local extension = require('scripts/driver_assistance_angelo234/extension')
    local status = extension.getADASStatus()
    expect(#status.nearby_vehicles).toEqual(1)
    expect(status.nearby_vehicles[1].id).toEqual(2)
    expect(status.nearby_vehicles[1].heading).toEqual(0)
  end)
end)
