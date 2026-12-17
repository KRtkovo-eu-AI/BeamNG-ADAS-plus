-- One brake pedal for every ADAS system. The highest priority demand wins,
-- and a system that is idle must clear itself so it does not hold the pedal.
local M = {}

local demands = {}
local owned = false
local last = nil

function M.demand(name, priority, value)
  if type(name) ~= 'string' then return end
  if value == nil then
    demands[name] = nil
    return
  end
  demands[name] = {priority = priority or 0, value = value}
end

function M.resolve()
  local bestValue, bestPriority = nil, -1e9
  for _, demand in pairs(demands) do
    if demand.priority > bestPriority then
      bestPriority = demand.priority
      bestValue = demand.value
    end
  end
  return bestValue
end

function M.apply(veh)
  if not veh or type(veh.queueLuaCommand) ~= 'function' then return nil end
  local value = M.resolve()
  if value == last then return value end
  last = value
  if value ~= nil then
    owned = true
    veh:queueLuaCommand(string.format(
      'if electrics and electrics.values then electrics.values.brakeOverride = %.4f end',
      value))
  elseif owned then
    owned = false
    veh:queueLuaCommand(
      'if electrics and electrics.values then electrics.values.brakeOverride = nil end')
  end
  return value
end

function M.reset()
  demands = {}
  owned = false
  last = nil
end

return M
