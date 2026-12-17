-- Maps a BeamNG vehicle to the Autopilot Vision mesh.
-- Type names are the ones the vehicle selector groups by
-- (ui/vehicleSelector/tileGrouping.lua), plus Body Style "Bus", which
-- BeamNG stores on models whose Type is still "Truck".
local M = {}

local CAR_TYPES = {
  Car = true,
  Automation = true,
  Concept = true,
  Unknown = true,
}

local KIND_BY_TYPE = {
  Truck = 'truck',
  ['Heavy Machinery'] = 'heavy',
  Aircraft = 'aircraft',
  Boat = 'boat',
  Trailer = 'trailer',
  Prop = 'prop',
  PropTraffic = 'prop',
  Traffic = 'prop',
  Utility = 'utility',
}

local function asText(value)
  if type(value) ~= 'string' then return '' end
  return value
end

local function mentionsBus(value)
  return asText(value):lower():find('bus', 1, true) ~= nil
end

function M.classify(typeName, bodyStyle, commercialClass)
  if mentionsBus(bodyStyle) or mentionsBus(commercialClass) then return 'bus' end
  local kind = KIND_BY_TYPE[asText(typeName)]
  if kind then return kind end
  if CAR_TYPES[asText(typeName)] or asText(typeName) == '' then return 'car' end
  -- An unlisted mod type keeps the passenger-car mesh instead of a guess.
  return 'car'
end

local cache = {}

-- Live lookup. A miss is not cached: core_vehicles may not be ready yet.
function M.forJBeam(jbeamName)
  if type(jbeamName) ~= 'string' or jbeamName == '' then return 'car' end
  local cached = cache[jbeamName]
  if cached then return cached end
  if not (core_vehicles and type(core_vehicles.getModel) == 'function') then
    return 'car'
  end
  local ok, model = pcall(core_vehicles.getModel, jbeamName)
  local info = ok and type(model) == 'table' and model.model or nil
  if type(info) ~= 'table' or info.Type == nil then return 'car' end
  local kind = M.classify(info.Type, info['Body Style'], info['Commercial Class'])
  cache[jbeamName] = kind
  return kind
end

return M
