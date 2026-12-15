local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/autopilotVisionVehicleLayer'

local function withRenderView(vehicleMask, fn)
  local names = {
    'SOTMVehicle', 'RenderViewManagerInstance', 'ColorF', 'vec3', 'quatFromDir',
    'Point2I', 'RectI', 'Frustum', 'RenderSettings', 'scenetree',
  }
  local old = {}
  for _, name in ipairs(names) do old[name] = rawget(_G, name) end

  local state = {view = nil, destroyed = false, camera = nil, createCount = 0}
  _G.SOTMVehicle = vehicleMask
  _G.ColorF = function(r, g, b, a) return {r = r, g = g, b = b, a = a} end
  _G.vec3 = function(x, y, z) return {x = x, y = y, z = z} end
  _G.quatFromDir = function() return {x = 0, y = 0, z = 0, w = 1} end
  _G.Point2I = function(x, y) return {x = x, y = y} end
  _G.RectI = function(x, y, w, h) return {x = x, y = y, w = w, h = h} end
  _G.Frustum = {construct = function(...) return {...} end}
  _G.RenderViewManagerInstance = {
    getOrCreateView = function(_, name)
      state.createCount = state.createCount + 1
      expect(name).toEqual('adas_autopilot_vision_vehicles')
      state.view = state.view or {
        maskSet = function(_, mask) state.renderViewMask = mask end,
      }
      return state.view
    end,
    getView = function() return {currentExposure = 1} end,
    updateViewCamera = function(_, ...)
      state.camera = {...}
      return true
    end,
    destroyView = function() state.destroyed = true end,
  }

  package.loaded[MODULE] = nil
  local ok, err = pcall(function()
    local layer = require(MODULE)
    fn(layer, state)
  end)
  package.loaded[MODULE] = nil
  for _, name in ipairs(names) do rawset(_G, name, old[name]) end
  if not ok then error(err, 0) end
end

describe('autopilot vision vehicle-only RenderView', function()
  it('restricts the native layer to vehicles and uses transparent compositing', function()
    withRenderView(8, function(layer, state)
      expect(layer.setRect(24, 36, 800, 450)).toEqual(true)
      local props = {
        center_pos = {x = 10, y = 20, z = 1},
        dir = {x = 0, y = 1, z = 0},
        half_z = 1,
      }

      expect(layer.update(1 / 60, {}, props)).toEqual(true)
      expect(layer.isActive()).toEqual(true)
      expect(state.view.objectTypeWhitelistMask).toEqual(8)
      expect(state.renderViewMask).toEqual(1)
      expect(state.view.objectTypeBlacklistMask).toEqual(0)
      expect(state.view.shadowCasterObjectTypeWhitelistMask).toEqual(8)
      expect(state.view.clearColor.a).toEqual(0)
      expect(state.view.compositeRect.x).toEqual(24)
      expect(state.view.compositeRect.y).toEqual(36)
      expect(state.view.compositeRect.w).toEqual(800)
      expect(state.view.compositeRect.h).toEqual(450)
      expect(state.view.resolution.x).toEqual(1280)
      expect(state.view.resolution.y).toEqual(720)
      expect(state.camera[1]).toEqual('adas_autopilot_vision_vehicles')

      expect(layer.setRect(0, 0, 0, 0)).toEqual(false)
      expect(layer.isActive()).toEqual(false)
      layer.destroy()
      expect(state.destroyed).toEqual(true)
    end)
  end)

  it('never creates a full-scene view when BeamNG vehicle filtering is unavailable', function()
    withRenderView(0, function(layer, state)
      expect(layer.setRect(0, 0, 800, 450)).toEqual(true)
      expect(layer.update(1 / 60, {}, {
        center_pos = {x = 0, y = 0, z = 0},
        dir = {x = 0, y = 1, z = 0},
      })).toEqual(false)
      expect(layer.isActive()).toEqual(false)
      expect(state.createCount).toEqual(0)
      expect(layer.getStatusReason()).toEqual('SOTMVehicle vehicle mask is unavailable')
    end)
  end)

  it('resolves the native vehicle mask lazily after the module loads', function()
    withRenderView(nil, function(layer, state)
      _G.SOTMVehicle = 16
      expect(layer.setRect(24, 36, 800, 450)).toEqual(true)
      expect(layer.update(1 / 60, {}, {
        center_pos = {x = 10, y = 20, z = 1},
        dir = {x = 0, y = 1, z = 0},
      })).toEqual(true)
      expect(state.createCount).toEqual(1)
      expect(state.view.objectTypeWhitelistMask).toEqual(16)
      expect(layer.getStatusReason()).toEqual(nil)
    end)
  end)
end)
