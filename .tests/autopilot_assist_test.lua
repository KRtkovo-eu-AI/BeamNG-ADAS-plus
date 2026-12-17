local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/autopilotAssist'
local EXTRA = 'scripts/driver_assistance_angelo234/extraUtils'

local function load(world)
  world = world or {}
  package.loaded[MODULE] = nil
  package.loaded[EXTRA] = {
    getClosestRoadInfo = function() return world.roadN1, world.roadN2, 0 end,
    getVehicleProperties = world.getVehicleProperties or function(veh) return veh and veh.props end,
    isVehicleGhost = world.isVehicleGhost or function() return false end,
  }
  _G.core_groundMarkers = world.groundMarkers
  _G.core_trafficSignals = world.trafficSignals
  _G.core_environment = world.environment
  _G.core_weather = world.weather
  _G.be = world.be
  _G.ui_message = function() end
  return require(MODULE)
end

local function pts(list)
  local out = {}
  for i, p in ipairs(list) do out[i] = { x = p[1], y = p[2], z = 0 } end
  return out
end

describe('autopilotAssist weather classification', function()
  it('is dry with no precipitation, fog or snow preset', function()
    local m = load()
    local w = m._classifyWeather(0, 0, 293, 'clear')
    expect(w.label).toEqual('dry')
    expect(w.factor).toEqual(1.0)
  end)

  it('caps speed in rain', function()
    local m = load()
    local w = m._classifyWeather(6000, 0, 285, 'rain')
    expect(w.label).toEqual('rain')
    expect(w.factor).toEqual(0.78)
    expect(w.capMs).toEqual(22.0)
  end)

  it('treats cold precipitation as snow/ice with a lower cap', function()
    local m = load()
    local w = m._classifyWeather(6000, 0, 265, nil)
    expect(w.label).toEqual('snow')
    expect(w.capMs).toEqual(13.0)
    local w2 = m._classifyWeather(0, 0, 290, 'snowy')
    expect(w2.label).toEqual('snow')
  end)

  it('caps speed in fog', function()
    local m = load()
    local w = m._classifyWeather(0, 0.02, 285, nil)
    expect(w.label).toEqual('fog')
    expect(w.capMs).toEqual(18.0)
  end)
end)

describe('autopilotAssist route geometry', function()
  it('detects a left turn ahead from route points', function()
    local m = load()
    local p = pts({ { 0, 0 }, { 25, 0 }, { 50, 0 }, { 50, 25 }, { 50, 50 } })
    local cum = m._cumulativeDistances(p)
    local turn = m._findTurn(p, cum, 75, 12)
    expect(turn ~= nil).toEqual(true)
    expect(turn.dir).toEqual(-1)
    expect(turn.dist > 40 and turn.dist < 60).toEqual(true)
  end)

  it('detects a right turn', function()
    local m = load()
    local p = pts({ { 0, 0 }, { 25, 0 }, { 50, 0 }, { 75, -25 }, { 100, -50 } })
    local cum = m._cumulativeDistances(p)
    local turn = m._findTurn(p, cum, 75, 12)
    expect(turn ~= nil).toEqual(true)
    expect(turn.dir).toEqual(1)
  end)

  it('ignores a straight route', function()
    local m = load()
    local p = pts({ { 0, 0 }, { 30, 0 }, { 60, 0 }, { 90, 0 } })
    local cum = m._cumulativeDistances(p)
    expect(m._findTurn(p, cum, 75, 12)).toEqual(nil)
  end)

  it('activates indicators well before the intersection', function()
    local m = load()
    expect(m._blinkerActivationDist(0)).toEqual(60)
    expect(m._blinkerActivationDist(8)).toEqual(72)
    expect(m._blinkerActivationDist(14)).toEqual(96)
    expect(m._blinkerActivationDist(30)).toEqual(140)
  end)

  it('detects a turn spread over several nodes with the wider window', function()
    local m = load()
    -- gradual left curve: heading rotates ~30 deg per segment over 3 segments
    local p = pts({ { 0, 0 }, { 20, 0 }, { 37, 6 }, { 49, 18 }, { 54, 35 }, { 54, 55 } })
    local cum = m._cumulativeDistances(p)
    local turn = m._findTurn(p, cum, 140, 20)
    expect(turn ~= nil).toEqual(true)
    expect(turn.dir).toEqual(-1)
  end)

  it('interpolates a point at arc distance', function()
    local m = load()
    local p = pts({ { 0, 0 }, { 10, 0 }, { 10, 10 } })
    local cum = m._cumulativeDistances(p)
    local mid = m._pointAtDistance(p, cum, 15)
    expect(mid.x).toEqual(10)
    expect(mid.y).toEqual(5)
  end)
end)

describe('autopilotAssist left-turn right-of-way', function()
  it('slows for opposing through traffic, holds before the turn, then releases when it clears', function()
    local ownObject = {getID = function() return 1 end}
    local opposing = {
      getID = function() return 2 end,
      props = {
        id = 2, center_pos = {x = 35, y = 0, z = 0},
        dir = {x = -1, y = 0, z = 0}, speed = 12,
        half_x = 0.9, half_y = 2.2, half_z = 0.8,
      },
    }
    local objects = {ownObject, opposing}
    local gm = {
      routePlanner = {
        path = {
          {pos = {x = 0, y = 0, z = 0}, distToTarget = 80},
          {pos = {x = 10, y = 0, z = 0}},
          {pos = {x = 20, y = 0, z = 0}, wp = 'junction'},
          {pos = {x = 20, y = 10, z = 0}},
          {pos = {x = 20, y = 30, z = 0}, wp = 'destination'},
        },
        getNextFixedWP = function() return {x = 20, y = 30, z = 0} end,
      },
    }
    local m = load({
      groundMarkers = gm,
      be = {
        getObjectCount = function() return #objects end,
        getObject = function(_, index) return objects[index + 1] end,
      },
      getVehicleProperties = function(vehicle) return vehicle and vehicle.props end,
    })
    local veh = {getID = function() return 1 end, queueLuaCommand = function() end}
    local props = {
      id = 1, center_pos = {x = 0, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0}, dir_right = {x = 0, y = -1, z = 0},
      speed = 10, half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local function update()
      return m.update(0.15, {veh = veh, props = props, scanVehicles = true})
    end

    local approach = update()
    expect(approach.turnDir).toEqual(-1)
    expect(approach.leftTurnYield).toEqual(true)
    expect(approach.leftTurnYieldVehicleId).toEqual(2)
    expect(approach.speedCapMs < props.speed).toEqual(true)
    expect(approach.hold).toEqual(false) -- brake early; do not stop far from the junction

    props.center_pos.x = 5
    props.speed = 2
    opposing.props.center_pos.x = 15
    local atTurn = update()
    expect(atTurn.leftTurnYield).toEqual(true)
    expect(atTurn.hold).toEqual(true)

    opposing.props.center_pos.x = -10 -- has passed the conflict point and cleared the intersection
    local clear = update()
    expect(clear.leftTurnYield).toEqual(nil)
    expect(clear.hold).toEqual(false)
  end)

  it('does not apply left-turn yielding to a right turn or a vehicle arriving too late', function()
    local m = load()
    local props = {
      id = 1, center_pos = {x = 0, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0}, dir_right = {x = 0, y = -1, z = 0},
      speed = 10, half_y = 2.2, half_z = 0.8,
    }
    local ctx = {scanVehicles = false, frontData = {[3] = {{other_veh_props = {
      id = 2, center_pos = {x = 40, y = 0, z = 0},
      dir = {x = -1, y = 0, z = 0}, speed = 1.4,
      half_y = 2.2, half_z = 0.8,
    }}}}}
    expect(m._leftTurnConflict(ctx, props, {dir = 1, pos = {x = 10, y = 0}})).toEqual(nil)
    expect(m._leftTurnConflict(ctx, props, {dir = -1, pos = {x = 10, y = 0}})).toEqual(nil)
    expect(m._leftTurnConflict(ctx, props, {dir = -1, angle = 0.4, pos = {x = 10, y = 0}})).toEqual(nil)
  end)

  it('does not yield to stationary opposing vehicles outside the conflict zone', function()
    local m = load()
    local props = {
      id = 1, center_pos = {x = 0, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0}, dir_right = {x = 0, y = -1, z = 0},
      speed = 10, half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local turn = {dir = -1, pos = {x = 20, y = 0}}
    local function conflictAt(x, y, speed)
      local ctx = {scanVehicles = false, frontData = {[3] = {{other_veh_props = {
        id = 2, center_pos = {x = x, y = y, z = 0},
        dir = {x = -1, y = 0, z = 0}, speed = speed,
        half_x = 0.9, half_y = 2.2, half_z = 0.8,
      }}}}}
      return m._leftTurnConflict(ctx, props, turn)
    end
    -- stopped queue 25 m before the turn point: nobody to yield to here
    expect(conflictAt(45, 0, 0)).toEqual(nil)
    -- stopped in an offset (merge) lane at the turn point's longitude
    expect(conflictAt(24, 5.4, 0)).toEqual(nil)
    -- already past the conflict point at speed
    expect(conflictAt(14, 0, 12)).toEqual(nil)
    -- stopped vehicle physically occupying the conflict zone still blocks
    local blocked = conflictAt(24, 0, 0)
    expect(blocked ~= nil).toEqual(true)
    expect(blocked.vehicleId).toEqual(2)
  end)
end)

describe('autopilotAssist traffic signals', function()
  it('maps controller states to decision kinds', function()
    local m = load()
    expect(m._signalKindFromState('redTrafficLight', 0)).toEqual('stop')
    expect(m._signalKindFromState('redYellowTrafficLight', 0)).toEqual('stop')
    expect(m._signalKindFromState('yellowTrafficLight', 0)).toEqual('alert')
    expect(m._signalKindFromState('greenTrafficLight', 0)).toEqual('go')
    expect(m._signalKindFromState('basicStop', 0)).toEqual('briefStop')
    expect(m._signalKindFromState('redFlashingTrafficLight', 0)).toEqual('briefStop')
    expect(m._signalKindFromState(nil, 2)).toEqual('stop')
    expect(m._signalKindFromState(nil, 3)).toEqual('briefStop')
  end)

  it('profiles braking to a red light and holds at the line', function()
    local m = load()
    local far = m._signalDecision('stop', 10, 8)
    expect(far.hold).toEqual(false)
    expect(far.capMs > 4 and far.capMs < 5.2).toEqual(true)
    local atLine = m._signalDecision('stop', 2, 0.2)
    expect(atLine.hold).toEqual(true)
    -- hard hold near the line even when still rolling (no creep-through)
    local rolling = m._signalDecision('stop', 4, 6)
    expect(rolling.hold).toEqual(true)
  end)

  it('caps speed cautiously for lane changes, slower when blocked', function()
    local m = load()
    -- No cap while the target lane is clear: slowing down would shrink the
    -- AI's speed-dependent commit point and postpone the lane change.
    expect(m._laneChangeCap(80, false)).toEqual(nil)
    expect(m._laneChangeCap(80, true)).toEqual(5.0)
    expect(m._laneChangeCap(30, true)).toEqual(2.5)
    expect(m._laneChangeCap(nil, true)).toEqual(2.5)
    expect(m._laneChangeCap(200, false)).toEqual(nil)
    expect(m._laneChangeCap(nil, false)).toEqual(nil)
  end)

  it('does not stop for yellow when too close to stop safely', function()
    local m = load()
    expect(m._signalDecision('alert', 5, 10)).toEqual(nil)
    local canStop = m._signalDecision('alert', 60, 10)
    expect(canStop ~= nil).toEqual(true)
  end)

  it('reads a red light ahead from core_trafficSignals', function()
    local instance = {
      getVehPlacement = function() return { dot = 1, dist = 30, relDist = -25 } end,
      getState = function() return 'redTrafficLight' end,
    }
    local m = load({
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return { active = true } end,
        getMapNodeSignals = function()
          return { roadA = { roadB = { { instance = 'sig1', action = 2, state = 'redTrafficLight', pos = { x = 25, y = 0 } } } } }
        end,
        getSignalByName = function() return instance end,
      },
    })
    local veh = { getID = function() return 7 end }
    local props = { center_pos = { x = 0, y = 0 }, dir = { x = 1, y = 0 }, speed = 8 }
    local dec = m._checkSignal(veh, props)
    expect(dec ~= nil).toEqual(true)
    expect(dec.kind).toEqual('stop')
    expect(dec.stopDist).toEqual(25)
    expect(dec.state).toEqual('redTrafficLight')
  end)

  it('keeps braking for a stop sign latched across junction segment dropout', function()
    local instance = {
      getVehPlacement = function() return { dot = 1, dist = 25, relDist = -25 } end,
      getState = function() return 'basicStop' end,
    }
    local world = {
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return { active = true } end,
        getMapNodeSignals = function()
          return { roadA = { roadB = { { instance = 'stop1', action = 3, state = 'basicStop', pos = { x = 25, y = 0 } } } } }
        end,
        getSignalByName = function() return instance end,
      },
    }
    local m = load(world)
    local veh = { getID = function() return 7 end }
    local props = { center_pos = { x = 0, y = 0 }, dir = { x = 1, y = 0 }, speed = 8 }
    local first = m._checkSignal(veh, props)
    expect(first.kind).toEqual('briefStop')
    expect(first.stopDist).toEqual(25)
    -- inside the junction area the closest-road lookup switches to the
    -- crossing segment and the stop-sign entry disappears; the latched
    -- briefStop must keep braking to a hold at the stop line
    world.roadN1 = 'crossing'
    world.roadN2 = 'other'
    local nearProps = { center_pos = { x = 20, y = 0 }, dir = { x = 1, y = 0 }, speed = 5 }
    local second = m._checkSignal(veh, nearProps)
    expect(second ~= nil).toEqual(true)
    expect(second.kind).toEqual('briefStop')
    expect(second.latched).toEqual(true)
    expect(second.hold).toEqual(true)
  end)

  it('ignores a red light on the other vertical road level', function()
    local instance = {
      pos = {x = 25, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0},
      getVehPlacement = function() return {dot = 1, dist = 25, relDist = -25} end,
      getState = function() return 'redTrafficLight' end,
    }
    local m = load({
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return {active = true} end,
        getMapNodeSignals = function()
          return {roadA = {roadB = {{instance = 'lowerSig', action = 2,
            state = 'redTrafficLight', pos = instance.pos}}}}
        end,
        getSignalByName = function() return instance end,
      },
    })
    local veh = {getID = function() return 7 end}
    local props = {center_pos = {x = 0, y = 0, z = 9}, dir = {x = 1, y = 0}, speed = 8, half_z = 1}
    local route = {points = {{x = 0, y = 0, z = 9}, {x = 40, y = 0, z = 9}}}
    expect(m._checkSignal(veh, props, route)).toEqual(nil)
  end)

  it('ignores signals when the signal system is inactive', function()
    local m = load({
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return { active = false } end,
        getMapNodeSignals = function() return {} end,
        getSignalByName = function() return nil end,
      },
    })
    local veh = { getID = function() return 7 end }
    local props = { center_pos = { x = 0, y = 0 }, dir = { x = 1, y = 0 }, speed = 8 }
    expect(m._checkSignal(veh, props)).toEqual(nil)
  end)
end)

describe('autopilotAssist exact destination', function()
  it('resolves the exact (fixed) target instead of the last named waypoint', function()
    local gm = {
      routePlanner = {
        path = {
          { pos = { x = 0, y = 0, z = 0 }, distToTarget = 42 },
          { pos = { x = 20, y = 0, z = 0 }, wp = 'wp_a' },
          { pos = { x = 40, y = 0, z = 0 }, wp = 'wp_dest' },
          { pos = { x = 42, y = 3, z = 0 }, fixed = true },
        },
        getNextFixedWP = function() return { x = 42, y = 3, z = 0 } end,
      },
      getTargetPos = function() return { x = 42, y = 3, z = 0 } end,
    }
    local m = load({ groundMarkers = gm })
    local route = m._analyzeRoute()
    expect(route ~= nil).toEqual(true)
    expect(route.exact.x).toEqual(42)
    expect(route.exact.y).toEqual(3)
    expect(route.remaining).toEqual(42)
    expect(route.lastWp).toEqual('wp_dest')
    expect(route.lastWpPos.x).toEqual(40)
    expect(route.lastWpPos.y).toEqual(0)
  end)

  it('reports route done when stopped at the last waypoint', function()
    local gm = {
      routePlanner = {
        path = {
          { pos = { x = 0, y = 0, z = 0 }, distToTarget = 42 },
          { pos = { x = 20, y = 0, z = 0 }, wp = 'wp_a' },
          { pos = { x = 40, y = 0, z = 0 }, wp = 'wp_dest' },
          { pos = { x = 42, y = 3, z = 0 }, fixed = true },
        },
        getNextFixedWP = function() return { x = 42, y = 3, z = 0 } end,
      },
      getTargetPos = function() return { x = 42, y = 3, z = 0 } end,
    }
    local m = load({ groundMarkers = gm })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = { center_pos = { x = 40, y = 0 }, dir = { x = 1, y = 0 }, speed = 0 }
    local dec = nil
    for _ = 1, 6 do
      dec = m.update(0.15, { veh = veh, props = props })
    end
    expect(dec.routeDone).toEqual(true)
    expect(dec.finalApproach).toEqual(true) -- stopped at the destination: pull-over final approach
  end)

  it('does not report route done while still driving through the last waypoint area', function()
    local gm = {
      routePlanner = {
        path = {
          { pos = { x = 0, y = 0, z = 0 }, distToTarget = 42 },
          { pos = { x = 40, y = 0, z = 0 }, wp = 'wp_dest' },
          { pos = { x = 42, y = 3, z = 0 }, fixed = true },
        },
        getNextFixedWP = function() return { x = 42, y = 3, z = 0 } end,
      },
      getTargetPos = function() return { x = 42, y = 3, z = 0 } end,
    }
    local m = load({ groundMarkers = gm })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = { center_pos = { x = 40, y = 0 }, dir = { x = 1, y = 0 }, speed = 5 }
    local dec = nil
    for _ = 1, 6 do
      dec = m.update(0.15, { veh = veh, props = props })
    end
    expect(dec.routeDone == nil or dec.routeDone == false).toEqual(true)
  end)
end)

describe('autopilotAssist wrong-way prevention', function()
  it('reports alignment +1 along the route, -1 against it, 0 across it', function()
    local m = load()
    local p = pts({ { 0, 0 }, { 25, 0 }, { 50, 0 }, { 75, 0 } })
    local cum = m._cumulativeDistances(p)
    expect(m._routeAlignment(1, 0, 0, 0, p, cum, 20)).toEqual(1)
    expect(m._routeAlignment(-1, 0, 0, 0, p, cum, 20)).toEqual(-1)
    expect(m._routeAlignment(0, 1, 0, 0, p, cum, 20)).toEqual(0)
  end)

  it('triggers the watchdog only after sustained opposite driving at speed', function()
    local m = load()
    local timer, trigger = m._wrongWayStep(0, -1, 8, 0.5)
    expect(trigger).toEqual(false)
    timer, trigger = m._wrongWayStep(timer, -1, 8, 0.5)
    expect(trigger).toEqual(false)
    timer, trigger = m._wrongWayStep(timer, -1, 8, 0.5)
    expect(trigger).toEqual(true)
    -- aligned again resets
    local t2, tr2 = m._wrongWayStep(timer, 0.9, 8, 0.5)
    expect(t2).toEqual(0)
    expect(tr2).toEqual(false)
    -- stationary facing the wrong way does not trigger (pre-engage check handles that)
    local t3, tr3 = m._wrongWayStep(0, -1, 0, 2)
    expect(tr3).toEqual(false)
  end)

  it('builds the waypoint list from ahead of the vehicle to the destination', function()
    local path = {}
    for i = 0, 10 do
      path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 }, wp = 'wp_' .. i }
    end
    path[#path + 1] = { pos = { x = 205, y = 2, z = 0 }, fixed = true }
    local gm = { routePlanner = { path = path } }
    local m = load({ groundMarkers = gm })
    local list = m.buildRouteWpList(35)
    expect(list ~= nil).toEqual(true)
    -- first entry must be at least 35 m along the route (wp_2 at 40 m)
    expect(list[1]).toEqual('wp_2')
    expect(list[#list]).toEqual('wp_10')
    expect(#list).toEqual(9)
  end)
end)

describe('autopilotAssist blinker synchronisation', function()
  it('reads the actual indicator state from electrics values', function()
    local m = load()
    expect(m._actualBlinkerDir({ signal_left_input = true, signal_right_input = false })).toEqual(-1)
    expect(m._actualBlinkerDir({ signal_left_input = false, signal_right_input = 1 })).toEqual(1)
    expect(m._actualBlinkerDir({ signal_left_input = false, signal_right_input = false })).toEqual(0)
    expect(m._actualBlinkerDir({ signal_left_input = true, signal_right_input = true })).toEqual('hazard')
    expect(m._actualBlinkerDir({ turnsignal = -1 })).toEqual(-1)
    expect(m._actualBlinkerDir({ turnsignal = 1 })).toEqual(1)
    expect(m._actualBlinkerDir(nil)).toEqual(nil)
    expect(m._actualBlinkerDir({})).toEqual(nil)
  end)

  it('only sends indicator commands on a real mismatch (no pulse resets)', function()
    local m = load()
    local cmds = {}
    local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end }
    -- already signalling left: nothing to send
    m._applyBlinker(veh, -1, { signal_left_input = true, signal_right_input = false })
    expect(#cmds).toEqual(0)
    -- opposite side is on (AI desync): correct it once
    m._applyBlinker(veh, -1, { signal_left_input = false, signal_right_input = true })
    expect(#cmds).toEqual(1)
    expect(cmds[1]:find('set_left_signal%(true, true%)') ~= nil).toEqual(true)
    -- same mismatch again inside the in-flight guard: no re-send
    m._applyBlinker(veh, -1, { signal_left_input = false, signal_right_input = true })
    expect(#cmds).toEqual(1)
    -- hazards on: leave them alone
    m._applyBlinker(veh, 1, { signal_left_input = true, signal_right_input = true })
    expect(#cmds).toEqual(1)
    -- desired off while left is on: stop it (repairs a stuck indicator)
    m._applyBlinker(veh, 0, { signal_left_input = true, signal_right_input = false })
    expect(#cmds).toEqual(2)
    expect(cmds[2]:find('stop_turn_signal') ~= nil).toEqual(true)
  end)
end)

describe('autopilotAssist stuck handling and speed ramp', function()
  it('escalates wait -> nudge -> reverse -> reroute -> giveup', function()
    local m = load()
    expect(m._stuckPhaseFor(0)).toEqual('none')
    expect(m._stuckPhaseFor(5)).toEqual('wait')
    expect(m._stuckPhaseFor(8)).toEqual('nudge')
    expect(m._stuckPhaseFor(13)).toEqual('reverse')
    expect(m._stuckPhaseFor(18)).toEqual('reroute')
    expect(m._stuckPhaseFor(30)).toEqual('giveup')
  end)

  it('ramps speed changes with bounded accel and braking', function()
    local m = load()
    expect(m._rampSpeed(nil, 5, 0.1)).toEqual(5)
    expect(m._rampSpeed(0, 10, 1.0, 1.2, 2.5)).toEqual(0.6) -- dt clamped to 0.5 s
    expect(m._rampSpeed(10, 0, 0.5, 1.2, 2.5)).toEqual(8.75)
    expect(m._rampSpeed(5, 5.05, 0.5, 1.2, 2.5)).toEqual(5.05)
  end)

  it('produces a nudge point offset away from a stopped blocker ahead', function()
    local path = {}
    for i = 0, 10 do
      path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 }, wp = 'wp_' .. i }
    end
    path[1].distToTarget = 120
    local gm = { routePlanner = { path = path } }
    local m = load({ groundMarkers = gm })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    -- blocker 6 m ahead, 2 m to the right (dir_right is -y here)
    local frontData = { {}, { { other_veh_props = { center_pos = { x = 6, y = -2, z = 0 } } } } }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 0,
    }
    local dec = nil
    for _ = 1, 60 do
      dec = m.update(0.15, { veh = veh, props = props, frontData = frontData })
    end
    expect(dec.stuck).toEqual(true)
    expect(dec.stuckPhase).toEqual('nudge')
    expect(dec.escapePoint ~= nil).toEqual(true)
    expect(dec.escapeSpeed).toEqual(1.8)
    -- offset away from the blocker: towards +y (left)
    expect(dec.escapePoint.y > 2).toEqual(true)
  end)
end)

describe('autopilotAssist lane-centering correction gating', function()
  it('passes the LC delta through when driving straight in lane', function()
    local m = load()
    expect(m._lcCorrectionFor({}, 0.1)).toEqual(0.1)
    expect(m._lcCorrectionFor({}, -0.3)).toEqual(-0.15) -- bounded by steer limit
    expect(m._lcCorrectionFor(nil, 0.05)).toEqual(0.05)
  end)

  it('suppresses correction during turns, lane changes and nudges', function()
    local m = load()
    expect(m._lcCorrectionFor({ turnDir = -1 }, 0.1)).toEqual(0)
    expect(m._lcCorrectionFor({ turnDir = 1 }, -0.1)).toEqual(0)
    expect(m._lcCorrectionFor({ laneChange = { dir = 1 } }, 0.1)).toEqual(0)
    expect(m._lcCorrectionFor({ stuckPhase = 'nudge' }, 0.1)).toEqual(0)
    expect(m._lcCorrectionFor({ stuckPhase = 'wait' }, 0.1)).toEqual(0.1)
  end)
end)

describe('autopilotAssist lane-change blinker direction', function()
  it('uses BeamNG AI lane-change sign directly and rejects the zero-side cancel marker', function()
    local m = load()
    expect(m._laneChangeDir(-1)).toEqual(-1)
    expect(m._laneChangeDir(1)).toEqual(1)
    expect(m._laneChangeDir(0)).toEqual(nil)
    expect(m._laneChangeDir(nil)).toEqual(nil)
  end)

  it('plans signal and manoeuvre distances well ahead of the lane-change node', function()
    local m = load()
    expect(m._laneChangeManeuverDist(0)).toEqual(70)
    expect(m._laneChangeManeuverDist(8)).toEqual(88)
    expect(m._laneChangeManeuverDist(14)).toEqual(124)
    expect(m._laneChangeManeuverDist(25)).toEqual(190)
    expect(m._laneChangeManeuverDist(30)).toEqual(220)
    expect(m._laneChangeSignalDist(14)).toEqual(166)
    -- signalling always starts before the lateral movement
    expect(m._laneChangeSignalDist(25) > m._laneChangeManeuverDist(25)).toEqual(true)
    expect(m._laneChangeSignalDist(8) > m._laneChangeManeuverDist(8)).toEqual(true)
  end)

  it('signals before the manoeuvre and only requests an early commit after the lead time', function()
    local m = load()
    -- speed 14 m/s: manoeuvre at 124 m, signal from 166 m
    local far = m._laneChangeTiming(14, 200, false, false, 10)
    expect(far.signal).toEqual(false)
    expect(far.earlyCommit).toEqual(false)
    local signalling = m._laneChangeTiming(14, 150, false, false, 0)
    expect(signalling.signal).toEqual(true)
    expect(signalling.earlyCommit).toEqual(false)
    local tooSoon = m._laneChangeTiming(14, 120, false, false, 1.0)
    expect(tooSoon.signal).toEqual(true)
    expect(tooSoon.earlyCommit).toEqual(false) -- indicator lead time not elapsed yet
    local ready = m._laneChangeTiming(14, 120, false, false, 2.5)
    expect(ready.earlyCommit).toEqual(true)
    local blocked = m._laneChangeTiming(14, 120, true, false, 5)
    expect(blocked.earlyCommit).toEqual(false) -- target lane occupied alongside
    local committed = m._laneChangeTiming(14, 120, false, true, 0)
    expect(committed.signal).toEqual(true)
    expect(committed.earlyCommit).toEqual(false) -- AI already committing
    local unknown = m._laneChangeTiming(14, nil, false, false, 5)
    expect(unknown.signal).toEqual(false)
    expect(unknown.earlyCommit).toEqual(false)
  end)

  it('pre-signals a planned lane change itself, before the AI starts moving over', function()
    local path = {}
    for i = 0, 15 do path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 } } end
    path[1].distToTarget = 300
    local m = load({ groundMarkers = { routePlanner = { path = path } } })
    local cmds = {}
    local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 14,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    -- 150 m out at 14 m/s: inside the signal distance (166 m), before the
    -- manoeuvre distance (124 m) -- indicator must already be on.
    local dec = m.update(0.15, { veh = veh, props = props,
      laneChange = { side = 1, dist = 150, commit = false, alternate = 'alt1' } })
    expect(dec.blinker).toEqual(1)
    expect(dec.laneChange.signal).toEqual(true)
    expect(dec.laneChange.earlyCommit).toEqual(false)
    local sentRight = false
    for _, c in ipairs(cmds) do
      if c:find('set_right_signal%(true, true%)') then sentRight = true end
    end
    expect(sentRight).toEqual(true)
  end)

  it('does not signal a lane change that is still far ahead, and waits when the target lane is blocked', function()
    local path = {}
    for i = 0, 15 do path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 } } end
    path[1].distToTarget = 300
    local gm = { routePlanner = { path = path } }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 14,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local mFar = load({ groundMarkers = gm })
    local far = mFar.update(0.15, { veh = veh, props = props,
      laneChange = { side = 1, dist = 300, commit = false, alternate = 'alt1' } })
    expect(far.blinker).toEqual(0)
    expect(far.laneChange.signal).toEqual(false)

    local mBlocked = load({ groundMarkers = gm })
    local frontData = { {}, { { other_veh_props = { center_pos = { x = 5, y = -3, z = 0 } } } } }
    local blockedDec = mBlocked.update(0.15, { veh = veh, props = props, frontData = frontData,
      laneChange = { side = 1, dist = 100, commit = false, alternate = 'alt1' } })
    expect(blockedDec.laneChange.blocked).toEqual(true)
    expect(blockedDec.laneChange.earlyCommit).toEqual(false)
    expect(blockedDec.speedCapMs).toEqual(5.0)
  end)

  it('signals the lane-change direction, not an opposite bend, while moving over', function()
    -- right bend at x=75, left lane change signalling at 150 m out
    local path = {
      { pos = { x = 0, y = 0, z = 0 } }, { pos = { x = 25, y = 0, z = 0 } },
      { pos = { x = 50, y = 0, z = 0 } }, { pos = { x = 75, y = 0, z = 0 } },
      { pos = { x = 100, y = -25, z = 0 } }, { pos = { x = 125, y = -50, z = 0 } },
    }
    path[1].distToTarget = 300
    local m = load({ groundMarkers = { routePlanner = { path = path } } })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 14,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local dec = m.update(0.15, { veh = veh, props = props,
      laneChange = { side = -1, dist = 150, commit = false, alternate = 'altL' } })
    expect(dec.turnDir).toEqual(1) -- the bend to the right is detected...
    expect(dec.blinker).toEqual(-1) -- ...but the car is moving left, so it signals left
  end)

  it('lets an imminent opposite turn outrank an uncommitted lane change', function()
    -- right bend at x=25 (imminent), left lane change still 150 m out
    local path = {
      { pos = { x = 0, y = 0, z = 0 } }, { pos = { x = 25, y = 0, z = 0 } },
      { pos = { x = 50, y = -25, z = 0 } }, { pos = { x = 75, y = -50, z = 0 } },
    }
    path[1].distToTarget = 300
    local m = load({ groundMarkers = { routePlanner = { path = path } } })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 14,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local dec = m.update(0.15, { veh = veh, props = props,
      laneChange = { side = -1, dist = 150, commit = false, alternate = 'altL' } })
    expect(dec.blinker).toEqual(1)
  end)

  it('plans a curb pull-over with indicator near the destination and finishes there', function()
    local path = {}
    for i = 0, 10 do
      path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 }, wp = (i == 10 and 'dest' or nil) }
    end
    path[1].distToTarget = 200
    local gm = { routePlanner = { path = path } }
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 170, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 8,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local mFar = load({ groundMarkers = gm })
    props.center_pos.x = 0
    local far = mFar.update(0.15, { veh = veh, props = props })
    expect(far.pullOver).toEqual(nil)

    local m = load({ groundMarkers = gm })
    props.center_pos.x = 170
    props.speed = 8
    local dec = m.update(0.15, { veh = veh, props = props })
    expect(dec.pullOver).toEqual(true)
    expect(dec.finalApproach).toEqual(true)
    expect(dec.blinker).toEqual(1) -- signalling towards the right curb
    expect(dec.pullOverPoint ~= nil).toEqual(true)
    expect(dec.pullOverPoint.x > 190 and dec.pullOverPoint.x < 200).toEqual(true)
    expect(dec.pullOverPoint.y < -2 and dec.pullOverPoint.y > -3).toEqual(true)
    expect(dec.pullOverSpeed >= 1.5 and dec.pullOverSpeed <= 5).toEqual(true)
    -- stopped at the curb point: route done (Autopilot disengages there)
    props.center_pos.x = dec.pullOverPoint.x
    props.center_pos.y = dec.pullOverPoint.y
    props.speed = 0
    local done = nil
    for _ = 1, 8 do done = m.update(0.15, { veh = veh, props = props }) end
    expect(done.routeDone).toEqual(true)
  end)
end)

describe('autopilotAssist green signal reporting', function()
  it('reports a green light as an information-only decision', function()
    local instance = {
      getVehPlacement = function() return { dot = 1, dist = 30, relDist = -20 } end,
      getState = function() return 'greenTrafficLight' end,
    }
    local m = load({
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return { active = true } end,
        getMapNodeSignals = function()
          return { roadA = { roadB = { { instance = 'sig1', action = 0, state = 'greenTrafficLight', pos = { x = 20, y = 0 } } } } }
        end,
        getSignalByName = function() return instance end,
      },
    })
    local veh = { getID = function() return 7 end }
    local props = { center_pos = { x = 0, y = 0 }, dir = { x = 1, y = 0 }, speed = 8 }
    local dec = m._checkSignal(veh, props)
    expect(dec ~= nil).toEqual(true)
    expect(dec.kind).toEqual('go')
    expect(dec.infoOnly).toEqual(true)
    expect(dec.hold).toEqual(false)
    expect(dec.state).toEqual('greenTrafficLight')
  end)

  it('does not start stuck recovery while a red stop line is still active', function()
    local signalState = 'redTrafficLight'
    local instance = {
      pos = {x = 50, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0},
      getVehPlacement = function() return {dot = 1, dist = 50, relDist = -50} end,
      getState = function() return signalState end,
    }
    local gm = {
      routePlanner = {
        path = {
          {pos = {x = 0, y = 0, z = 0}, distToTarget = 130},
          {pos = {x = 60, y = 0, z = 0}, wp = 'wp_a'},
          {pos = {x = 120, y = 0, z = 0}, wp = 'wp_b'},
          {pos = {x = 130, y = 0, z = 0}, fixed = true},
        },
        getNextFixedWP = function() return {x = 130, y = 0, z = 0} end,
      },
      getTargetPos = function() return {x = 130, y = 0, z = 0} end,
    }
    local m = load({
      groundMarkers = gm,
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return {active = true} end,
        getMapNodeSignals = function()
          return {roadA = {roadB = {{instance = 'queueSig', action = 2,
            state = signalState, pos = instance.pos}}}}
        end,
        getSignalByName = function() return instance end,
      },
    })
    local veh = {getID = function() return 1 end, queueLuaCommand = function() end}
    local props = {
      center_pos = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      dir_right = {x = 0, y = -1, z = 0}, speed = 0, half_z = 0.8,
    }

    local red = m.update(0.15, {veh = veh, props = props})
    expect(red.signalStopActive).toEqual(true)
    expect(red.hold).toEqual(false) -- still following the approach braking profile
    expect(red.stuck).toEqual(nil)

    signalState = 'greenTrafficLight'
    local green = m.update(0.15, {veh = veh, props = props})
    expect(green.signalStopActive).toEqual(false)
  end)

  it('releases a latched red hold when the live signal turns green and leaves the current map entry', function()
    local signalState = 'redTrafficLight'
    local signalListed = true
    local instance = {
      pos = {x = 20, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0},
      getVehPlacement = function() return {dot = 1, dist = 20, relDist = -3} end,
      getState = function() return signalState end,
    }
    local gm = {
      routePlanner = {
        path = {
          {pos = {x = 0, y = 0, z = 0}, distToTarget = 130},
          {pos = {x = 60, y = 0, z = 0}, wp = 'wp_a'},
          {pos = {x = 120, y = 0, z = 0}, wp = 'wp_b'},
          {pos = {x = 130, y = 0, z = 0}, fixed = true},
        },
        getNextFixedWP = function() return {x = 130, y = 0, z = 0} end,
      },
      getTargetPos = function() return {x = 130, y = 0, z = 0} end,
    }
    local m = load({
      groundMarkers = gm,
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return {active = true} end,
        getMapNodeSignals = function()
          if not signalListed then return {} end
          return {roadA = {roadB = {{instance = 'latchedSig', action = 2,
            state = 'redTrafficLight', pos = instance.pos}}}}
        end,
        getSignalByName = function() return instance end,
      },
    })
    local veh = {getID = function() return 1 end, queueLuaCommand = function() end}
    local props = {
      center_pos = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      dir_right = {x = 0, y = -1, z = 0}, speed = 0, half_z = 0.8,
    }

    local red = m.update(0.15, {veh = veh, props = props})
    expect(red.signalStopActive).toEqual(true)
    expect(red.hold).toEqual(true)

    -- The vehicle is stationary, the graph lookup drops this signal, and its
    -- controller changes independently. The red latch must query the instance.
    signalListed = false
    signalState = 'greenTrafficLight'
    local green = m.update(0.15, {veh = veh, props = props})
    expect(green.signal ~= nil).toEqual(true)
    expect(green.signal.kind).toEqual('go')
    expect(green.signal.state).toEqual('greenTrafficLight')
    expect(green.signalStopActive).toEqual(false)
    expect(green.hold).toEqual(false)
  end)

  it('brakes to a stopped lead vehicle only while a stop signal is active', function()
    local signalState = 'redTrafficLight'
    local instance = {
      pos = {x = 100, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0},
      getVehPlacement = function() return {dot = 1, dist = 100, relDist = -100} end,
      getState = function() return signalState end,
    }
    local gm = {
      routePlanner = {
        path = {
          {pos = {x = 0, y = 0, z = 0}, distToTarget = 130},
          {pos = {x = 60, y = 0, z = 0}, wp = 'wp_a'},
          {pos = {x = 120, y = 0, z = 0}, wp = 'wp_b'},
          {pos = {x = 130, y = 0, z = 0}, fixed = true},
        },
        getNextFixedWP = function() return {x = 130, y = 0, z = 0} end,
      },
      getTargetPos = function() return {x = 130, y = 0, z = 0} end,
    }
    local m = load({
      groundMarkers = gm,
      roadN1 = 'roadA', roadN2 = 'roadB',
      trafficSignals = {
        getData = function() return {active = true} end,
        getMapNodeSignals = function()
          return {roadA = {roadB = {{instance = 'queueSig', action = 2,
            state = signalState, pos = instance.pos}}}}
        end,
        getSignalByName = function() return instance end,
      },
    })
    local lead = {
      id = 2, center_pos = {x = 20, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0}, speed = 0,
      half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local veh = {getID = function() return 1 end, queueLuaCommand = function() end}
    local props = {
      center_pos = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      dir_right = {x = 0, y = -1, z = 0}, speed = 8,
      half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local dec = m.update(0.15, {
      veh = veh, props = props,
      frontData = {[3] = {{other_veh_props = lead}}},
    })
    local lightOnlyCap = m._signalDecision('stop', 100, 8).capMs
    expect(dec.signalStopActive).toEqual(true)
    expect(dec.signalQueueVehicle).toEqual(true)
    expect(dec.speedCapMs < lightOnlyCap).toEqual(true)
    expect(dec.hold).toEqual(false) -- braking toward the lead-car gap

    signalState = 'greenTrafficLight'
    local green = m.update(0.15, {
      veh = veh, props = props,
      frontData = {[3] = {{other_veh_props = lead}}},
    })
    expect(green.signalStopActive).toEqual(false)
    expect(green.signalQueueVehicle).toEqual(nil)
  end)

  it('holds at the safe gap and rejects moving, adjacent, elevated, or oncoming vehicles', function()
    local m = load()
    local props = {
      center_pos = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      dir_right = {x = 0, y = -1, z = 0}, half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local lead = {
      center_pos = {x = 8, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      speed = 0, half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local frontData = {[3] = {{other_veh_props = lead}}}
    local queue = m._stoppedLeadAhead({frontData = frontData}, props)
    expect(queue ~= nil).toEqual(true)
    expect(queue.hold).toEqual(true)
    expect(queue.speedCapMs < 1).toEqual(true)

    lead.speed = 2
    expect(m._stoppedLeadAhead({frontData = frontData}, props)).toEqual(nil)
    lead.speed = 0
    lead.center_pos.y = 4
    expect(m._stoppedLeadAhead({frontData = frontData}, props)).toEqual(nil)
    lead.center_pos.y = 0
    lead.center_pos.z = 6
    expect(m._stoppedLeadAhead({frontData = frontData}, props)).toEqual(nil)
    lead.center_pos.z = 0
    lead.dir.x = -1
    expect(m._stoppedLeadAhead({frontData = frontData}, props)).toEqual(nil)
  end)

  it('scans for a stopped lead vehicle when front sensor data is unavailable', function()
    local lead = {
      id = 2,
      center_pos = {x = 18, y = 0, z = 0},
      dir = {x = 1, y = 0, z = 0}, speed = 0,
      half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local leadObject = {getID = function() return 2 end, props = lead}
    local ownObject = {getID = function() return 1 end}
    local objects = {ownObject, leadObject}
    local m = load({be = {
      getObjectCount = function() return #objects end,
      getObject = function(_, index) return objects[index + 1] end,
    }})
    local props = {
      center_pos = {x = 0, y = 0, z = 0}, dir = {x = 1, y = 0, z = 0},
      dir_right = {x = 0, y = -1, z = 0}, speed = 8,
      half_x = 0.9, half_y = 2, half_z = 0.8,
    }
    local queue = m._stoppedLeadAhead({scanVehicles = true, veh = ownObject}, props)
    expect(queue ~= nil).toEqual(true)
    expect(queue.vehicleId).toEqual(2)
  end)
end)

describe('autopilotAssist off-road escape', function()
  local function straightRoute()
    local path = {}
    for i = 0, 12 do path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 } } end
    path[1].distToTarget = 240
    return { routePlanner = { path = path } }
  end

  it('measures signed lateral distance and chooses a clear rejoin point', function()
    local m = load({ groundMarkers = straightRoute() })
    local p = pts({ { 0, 0 }, { 50, 0 }, { 100, 0 } })
    local cum = m._cumulativeDistances(p)
    local distRight, signedRight = m._routeLateral(p, cum, 25, -10)
    expect(distRight).toEqual(10)
    expect(signedRight).toEqual(10) -- south of an eastbound route is its right side
    local distLeft, signedLeft = m._routeLateral(p, cum, 25, 10)
    expect(distLeft).toEqual(10)
    expect(signedLeft).toEqual(-10)

    local plan = m._planOffRoadEscape(0, -10, 1, 0, p, cum, 0, 10, nil,
      { { angle = 0, dist = 25 }, { angle = 40, dist = 25 } })
    expect(plan ~= nil).toEqual(true)
    expect(math.abs(plan.point.x - 14) < 1e-6).toEqual(true)
    expect(plan.point.y).toEqual(0)
    expect(plan.dir).toEqual(-1) -- rejoin point is to the left of the heading
  end)

  it('rejects a rejoin corridor blocked by a detected vehicle or a close ray hit', function()
    local m = load({ groundMarkers = straightRoute() })
    local p = pts({ { 0, 0 }, { 50, 0 }, { 100, 0 } })
    local cum = m._cumulativeDistances(p)
    local byVehicle = m._planOffRoadEscape(0, -10, 1, 0, p, cum, 0, 10,
      { { x = 10, y = -3, radius = 2.4 } },
      { { angle = 0, dist = 25 }, { angle = 40, dist = 25 } })
    expect(byVehicle ~= nil).toEqual(true)
    expect(byVehicle.point.x > 14).toEqual(true) -- first candidate is obstructed; a later one is used

    local byRay = m._planOffRoadEscape(0, -10, 1, 0, p, cum, 0, 10, nil,
      { { angle = 0, dist = 3 }, { angle = 40, dist = 3 } })
    expect(byRay).toEqual(nil)
  end)

  it('plans a signalled creep-speed rejoin and holds still when every candidate is blocked', function()
    local gm = straightRoute()
    local clear = load({ groundMarkers = gm })
    local veh = { queueLuaCommand = function() end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = -10, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 0,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local clearCast = function() return nil end
    local dec = clear.update(0.15, { veh = veh, props = props, castRay = clearCast })
    expect(dec.offRoad).toEqual(true)
    expect(dec.offRoadPoint.x).toEqual(14)
    expect(dec.offRoadPoint.y).toEqual(0)
    expect(dec.offRoadSpeed >= 1.5 and dec.offRoadSpeed <= 3.2).toEqual(true)
    expect(dec.blinker).toEqual(-1)
    expect(dec.wrongWay).toEqual(false)

    local blocked = load({ groundMarkers = gm })
    local wallCast = function() return { dist = 3 } end
    local held = blocked.update(0.15, { veh = veh, props = props, castRay = wallCast })
    expect(held.offRoad).toEqual(true)
    expect(held.offRoadBlocked).toEqual(true)
    expect(held.offRoadPoint).toEqual(nil)
    expect(held.hold).toEqual(true)
  end)

  it('allows engaging Autopilot while facing away from the route off-road', function()
    local m = load({ groundMarkers = straightRoute() })
    local veh = { props = {
      center_pos = { x = 0, y = -10, z = 0 }, dir = { x = -1, y = 0, z = 0 },
    } }
    expect(m.checkEngageAlignment(veh)).toEqual(1)
  end)
end)

describe('autopilotAssist lights and emergency hazards', function()
  local function straightRoute()
    local path = {}
    for i = 0, 12 do path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 } } end
    path[1].distToTarget = 240
    return { routePlanner = { path = path } }
  end

  local function countCmds(cmds, needle)
    local n = 0
    for _, c in ipairs(cmds) do
      if c:find(needle, 1, true) then n = n + 1 end
    end
    return n
  end

  it('reads actual light and hazard states from electrics values', function()
    local m = load()
    expect(m._actualLightsState({ lights_state = 0 })).toEqual(0)
    expect(m._actualLightsState({ lights_state = 1 })).toEqual(1)
    expect(m._actualLightsState({ lights_state = 2 })).toEqual(2)
    expect(m._actualLightsState({ lowbeam = true })).toEqual(1)
    expect(m._actualLightsState({ highbeam = 1 })).toEqual(2)
    expect(m._actualLightsState({})).toEqual(nil)
    expect(m._actualLightsState(nil)).toEqual(nil)
    expect(m._actualHazardOn({ hazard_enabled = 1 })).toEqual(true)
    expect(m._actualHazardOn({ hazard_enabled = 0 })).toEqual(false)
    expect(m._actualHazardOn({ hazard = 1 })).toEqual(nil) -- pulsing value cannot prove warn state
    expect(m._autopilotLightsTarget(0, false, false)).toEqual(1)
    expect(m._autopilotLightsTarget(0, true, false)).toEqual(2)
    expect(m._autopilotLightsTarget(1, true, true)).toEqual(nil) -- dimming module owns 1<->2
    expect(m._autopilotLightsTarget(0, true, true)).toEqual(2) -- ...but Autopilot turns them on
  end)

  it('switches hazards on for strong braking from speed and off 2 s after stopping', function()
    local m = load()
    local h = { active = false }
    expect(m._emergencyHazardStep(h, 25, 0.15, 0)).toEqual(false)
    expect(m._emergencyHazardStep(h, 24, 0.15, 0.15)).toEqual(true) -- 6.7 m/s^2
    expect(m._emergencyHazardStep(h, 0, 0.15, 0.3)).toEqual(true)
    expect(m._emergencyHazardStep(h, 0, 0.15, 2.29)).toEqual(true)
    expect(m._emergencyHazardStep(h, 0, 0.15, 2.45)).toEqual(false)
    local gentle = { active = false }
    m._emergencyHazardStep(gentle, 20, 0.15, 0)
    expect(m._emergencyHazardStep(gentle, 19.85, 0.15, 0.15)).toEqual(false) -- 1 m/s^2
    local slow = { active = false }
    m._emergencyHazardStep(slow, 7.9, 0.15, 0)
    expect(m._emergencyHazardStep(slow, 0, 0.15, 0.15)).toEqual(false) -- from too low a speed
  end)

  it('turns low beam on by day and high beam at night', function()
    local gm = straightRoute()
    local function run(extraCtx, ev)
      local m = load({ groundMarkers = gm })
      local cmds = {}
      local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end, getID = function() return 1 end }
      local props = {
        center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
        dir_right = { x = 0, y = -1, z = 0 }, speed = 5,
        half_x = 0.9, half_y = 2.2, half_z = 0.8,
      }
      local ctx = { veh = veh, props = props, ev = ev }
      for k, v in pairs(extraCtx or {}) do ctx[k] = v end
      local dec = m.update(0.15, ctx)
      return dec, cmds
    end
    local dayDec, dayCmds = run({}, { lights_state = 0 })
    expect(dayDec.lightsState).toEqual(1)
    expect(countCmds(dayCmds, 'setLightsState(1)')).toEqual(1)
    local nightDec, nightCmds = run({ night = true }, { lights_state = 0 })
    expect(nightDec.night).toEqual(true)
    expect(nightDec.lightsState).toEqual(2)
    expect(countCmds(nightCmds, 'setLightsState(2)')).toEqual(1)
  end)

  it('requests high beam once to arm dimming, then leaves 1<->2 to the dimming module', function()
    local m = load({ groundMarkers = straightRoute() })
    local cmds = {}
    local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 5,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local ctx = { veh = veh, props = props, night = true, autoHeadlightDimming = true,
      ev = { lights_state = 1 } }
    m.update(0.15, ctx)
    expect(countCmds(cmds, 'setLightsState(2)')).toEqual(1) -- arming request
    m.update(0.15, ctx) -- dimming switched back to low beam: do not fight it
    expect(countCmds(cmds, 'setLightsState(2)')).toEqual(1)
  end)

  it('shows hazards during emergency braking and restores the turn signal afterwards', function()
    local path = {
      { pos = { x = 0, y = 0, z = 0 }, distToTarget = 80 },
      { pos = { x = 20, y = 0, z = 0 } }, { pos = { x = 60, y = 0, z = 0 } },
      { pos = { x = 60, y = 20, z = 0 } }, { pos = { x = 60, y = 40, z = 0 }, wp = 'dest' },
    }
    local m = load({ groundMarkers = { routePlanner = { path = path } } })
    local cmds = {}
    local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end, getID = function() return 1 end }
    local props = {
      center_pos = { x = 0, y = 0, z = 0 }, dir = { x = 1, y = 0, z = 0 },
      dir_right = { x = 0, y = -1, z = 0 }, speed = 25,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    local realClock = os.clock
    local fakeNow = 1000
    os.clock = function() return fakeNow end
    local hazardEv = { lights_state = 1, hazard_enabled = 1,
      signal_left_input = true, signal_right_input = true }
    m.update(0.15, { veh = veh, props = props, ev = { lights_state = 1 } })
    fakeNow = 1000.15
    props.speed = 24
    local braking = m.update(0.15, { veh = veh, props = props, ev = { lights_state = 1 } })
    fakeNow = 1000.3
    props.speed = 0
    m.update(0.15, { veh = veh, props = props, ev = hazardEv })
    local mark = #cmds
    fakeNow = 1002.45
    local after = m.update(0.15, { veh = veh, props = props, ev = hazardEv })
    os.clock = realClock
    expect(braking.hazards).toEqual(true)
    expect(braking.hazardOwned).toEqual(true)
    expect(countCmds(cmds, 'set_warn_signal(true)')).toEqual(1)
    expect(after.hazards).toEqual(nil)
    expect(after.blinker).toEqual(-1) -- the left turn signal is back
    local warnOffAt, leftAt = nil, nil
    for i = mark + 1, #cmds do
      if cmds[i]:find('set_warn_signal(false)', 1, true) and not warnOffAt then warnOffAt = i end
      if cmds[i]:find('set_left_signal(true, true)', 1, true) and not leftAt then leftAt = i end
    end
    expect(warnOffAt ~= nil).toEqual(true)
    expect(leftAt ~= nil and warnOffAt < leftAt).toEqual(true)
  end)
end)

describe('autopilotAssist horn', function()
  local function egoProps(speed)
    return {
      id = 1, center_pos = { x = 0, y = 0, z = 0 },
      dir = { x = 1, y = 0, z = 0 }, dir_right = { x = 0, y = -1, z = 0 },
      velocity = { x = speed, y = 0, z = 0 }, speed = speed,
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
  end

  local function otherProps(x, y, dirX, dirY, vx, vy, extra)
    local p = {
      id = 2, center_pos = { x = x, y = y, z = 0 },
      dir = { x = dirX, y = dirY, z = 0 },
      velocity = { x = vx, y = vy, z = 0 },
      speed = math.sqrt(vx * vx + vy * vy),
      half_x = 0.9, half_y = 2.2, half_z = 0.8,
    }
    if extra then for k, v in pairs(extra) do p[k] = v end end
    return p
  end

  local function threatFor(ego, other)
    local m = load()
    local ctx = { frontData = { {}, { { other_veh_props = other } } } }
    return m._hornThreat(ctx, ego)
  end

  it('detects head-on and crossing collision courses', function()
    local headOn = threatFor(egoProps(10), otherProps(30, 0, -1, 0, -10, 0))
    expect(headOn ~= nil).toEqual(true)
    expect(headOn.kind).toEqual('collision-course')
    local crossing = threatFor(egoProps(10), otherProps(20, -20, 0, 1, 0, 10))
    expect(crossing ~= nil).toEqual(true)
    expect(crossing.kind).toEqual('collision-course')
  end)

  it('does not horn for ordinary traffic, queues or adjacent oncoming lanes', function()
    -- oncoming vehicle properly in its own lane
    expect(threatFor(egoProps(10), otherProps(30, 3.6, -1, 0, -10, 0))).toEqual(nil)
    -- stopped queue ahead while ego is also stopped
    expect(threatFor(egoProps(0), otherProps(15, 0, 1, 0, 0, 0))).toEqual(nil)
    -- same-direction lead vehicle at a comfortable gap (TTC > 2 s)
    expect(threatFor(egoProps(20), otherProps(25, 0, 1, 0, 10, 0))).toEqual(nil)
    -- crossing vehicle whose path misses the ego vehicle by metres
    expect(threatFor(egoProps(10), otherProps(20, -26, 0, 1, 0, 10))).toEqual(nil)
  end)

  it('horns for urgent rear-end closing and for a vehicle cutting into the lane', function()
    local urgent = threatFor(egoProps(20), otherProps(12, 0, 1, 0, 10, 0))
    expect(urgent ~= nil).toEqual(true)
    expect(urgent.kind).toEqual('rear-end')
    local brakingLead = threatFor(egoProps(20), otherProps(20, 0, 1, 0, 10, 0,
      { acceleration = { x = 0, y = 4, z = 0 } }))
    expect(brakingLead ~= nil).toEqual(true)
    local cutIn = threatFor(egoProps(10), otherProps(15, 3, 1, 0, 9, -3))
    expect(cutIn ~= nil).toEqual(true)
    expect(cutIn.kind).toEqual('cut-in')
  end)

  it('gives one short blast and then enforces a long cooldown', function()
    local m = load()
    local horn = { untilAt = nil, cooldownUntil = -9, sent = false }
    local threat = { vehicleId = 2, kind = 'collision-course' }
    local sounding, started = m._hornStep(horn, threat, 0)
    expect(sounding).toEqual(true)
    expect(started).toEqual(true)
    local sounding2, started2 = m._hornStep(horn, threat, 0.3)
    expect(sounding2).toEqual(true)
    expect(started2).toEqual(false)
    local sounding3 = m._hornStep(horn, threat, 0.8)
    expect(sounding3).toEqual(false)
    local sounding4, started4 = m._hornStep(horn, threat, 3)
    expect(sounding4).toEqual(false) -- still in cooldown
    expect(started4).toEqual(false)
    local sounding5, started5 = m._hornStep(horn, threat, 7.1)
    expect(sounding5).toEqual(true)
    expect(started5).toEqual(true)
  end)

  it('sounds the horn once for an oncoming vehicle in our lane', function()
    local path = {}
    for i = 0, 12 do path[#path + 1] = { pos = { x = i * 20, y = 0, z = 0 } } end
    path[1].distToTarget = 240
    local m = load({ groundMarkers = { routePlanner = { path = path } } })
    local cmds = {}
    local veh = { queueLuaCommand = function(_, c) cmds[#cmds + 1] = c end, getID = function() return 1 end }
    local props = egoProps(10)
    props.dir_right = { x = 0, y = -1, z = 0 }
    local oncoming = otherProps(30, 0, -1, 0, -10, 0)
    local ctx = { veh = veh, props = props, ev = { lights_state = 1 },
      frontData = { {}, {}, { { other_veh_props = oncoming } } } }
    local dec = m.update(0.15, ctx)
    expect(dec.hornThreat ~= nil).toEqual(true)
    expect(dec.horn).toEqual(true)
    local onCount = 0
    for _, c in ipairs(cmds) do
      if c:find('electrics.horn(true)', 1, true) then onCount = onCount + 1 end
    end
    expect(onCount).toEqual(1)
    m.update(0.15, ctx) -- same threat inside the cooldown: no second blast
    local onCount2 = 0
    for _, c in ipairs(cmds) do
      if c:find('electrics.horn(true)', 1, true) then onCount2 = onCount2 + 1 end
    end
    expect(onCount2).toEqual(1)
  end)
end)
