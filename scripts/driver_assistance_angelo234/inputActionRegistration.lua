local M = {}

local ACTIONS_JSON_PATH = '/lua/ge/extensions/core/input/actions/input_actions_driver_assistance_angelo234.json'
local KEYBOARD_DIFF_PATH = '/settings/inputmaps/keyboard.diff'

-- The mod action file may be mounted after core_input_actions first built its
-- cache. Invalidate before reading the active actions so the fresh disk scan
-- can see it; if it still cannot, keep the fallback definitions in that new
-- cache. Never clear the cache after injecting those fallbacks.
function M.register(coreInputActions, coreInputBindings, actionDefinitions)
  if type(coreInputActions) ~= 'table' or type(coreInputActions.getActiveActions) ~= 'function' then
    return false
  end

  if type(coreInputActions.onFileChanged) == 'function' then
    coreInputActions.onFileChanged(ACTIONS_JSON_PATH)
  end

  local activeActions = coreInputActions.getActiveActions()
  if type(activeActions) ~= 'table' then return false end

  for name, definition in pairs(actionDefinitions or {}) do
    if not activeActions[name] then
      activeActions[name] = definition
    end
  end

  -- A binding file can have been parsed before the mod action existed. Reload
  -- it on every late registration, even when the fresh action scan succeeded.
  if type(coreInputBindings) == 'table' and type(coreInputBindings.onFileChanged) == 'function' then
    coreInputBindings.onFileChanged(KEYBOARD_DIFF_PATH)
  end

  return true
end

return M
