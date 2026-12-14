local laura = require('laura')
local describe = laura.describe
local it = laura.it
local expect = laura.expect

local MODULE = 'scripts/driver_assistance_angelo234/inputActionRegistration'
local ACTIONS_PATH = '/lua/ge/extensions/core/input/actions/input_actions_driver_assistance_angelo234.json'
local KEYBOARD_PATH = '/settings/inputmaps/keyboard.diff'

local function makeCoreApis(cachedActions, diskActions)
  local cache = cachedActions
  local calls = { actionInvalidations = {}, bindingReloads = {} }
  local actionsApi = {
    onFileChanged = function(path)
      calls.actionInvalidations[#calls.actionInvalidations + 1] = path
      cache = nil
    end,
    getActiveActions = function()
      if not cache then
        cache = {}
        for name, definition in pairs(diskActions or {}) do
          cache[name] = definition
        end
      end
      return cache
    end,
  }
  local bindingsApi = {
    onFileChanged = function(path)
      calls.bindingReloads[#calls.bindingReloads + 1] = path
    end,
  }
  return actionsApi, bindingsApi, calls
end

describe('late input action registration', function()
  it('refreshes bindings when the mod action becomes visible on disk', function()
    package.loaded[MODULE] = nil
    local registration = require(MODULE)
    local actionFromDisk = { title = 'Toggle Auto Park Assist' }
    local actionsApi, bindingsApi, calls = makeCoreApis(
      { staleCoreAction = { title = 'cached before mod mount' } },
      { toggle_auto_park = actionFromDisk }
    )

    registration.register(actionsApi, bindingsApi, {
      toggle_auto_park = { title = 'fallback definition' },
    })

    expect(actionsApi.getActiveActions().toggle_auto_park).toEqual(actionFromDisk)
    expect(calls.actionInvalidations[1]).toEqual(ACTIONS_PATH)
    expect(calls.bindingReloads[1]).toEqual(KEYBOARD_PATH)
  end)

  it('keeps fallback actions in the refreshed cache and reloads bindings', function()
    package.loaded[MODULE] = nil
    local registration = require(MODULE)
    local fallback = { title = 'Toggle Auto Park Assist' }
    local actionsApi, bindingsApi, calls = makeCoreApis({}, {})

    registration.register(actionsApi, bindingsApi, { toggle_auto_park = fallback })

    expect(actionsApi.getActiveActions().toggle_auto_park).toEqual(fallback)
    expect(#calls.actionInvalidations).toEqual(1)
    expect(calls.bindingReloads[1]).toEqual(KEYBOARD_PATH)
  end)
end)
