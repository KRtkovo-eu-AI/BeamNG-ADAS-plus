-- The BeamNG RenderView exposes each vehicle's world paint without a per-view
-- material override. Autopilot Vision therefore uses its Canvas renderer for
-- neutral-white traffic and keeps this legacy native layer hidden.
local M = {}

local VIEW_NAME = 'adas_autopilot_vision_vehicles'

local view = nil
local viewLookupAttempted = false
local rect = {x = 0, y = 0, w = 0, h = 0, updatedAt = 0}
local failureReason = nil

local function finiteNumber(value)
  local n = tonumber(value)
  if not n or n ~= n or n == math.huge or n == -math.huge then return nil end
  return n
end

local function hideView()
  if not view and not viewLookupAttempted and RenderViewManagerInstance
    and type(RenderViewManagerInstance.getView) == 'function' then
    viewLookupAttempted = true
    local ok, existing = pcall(function()
      return RenderViewManagerInstance:getView(VIEW_NAME)
    end)
    if ok then view = existing end
  end
  if not view then return end
  pcall(function()
    view.active = false
    view.compositeRect = RectI(0, 0, 0, 0)
  end)
end

function M.setRect(x, y, width, height)
  x, y = finiteNumber(x), finiteNumber(y)
  width, height = finiteNumber(width), finiteNumber(height)
  if not x or not y or not width or not height then return false end

  x, y = math.floor(x + 0.5), math.floor(y + 0.5)
  width, height = math.floor(width + 0.5), math.floor(height + 0.5)
  if width < 32 or height < 32 then
    rect.x, rect.y, rect.w, rect.h = 0, 0, 0, 0
    rect.updatedAt = os.clock()
    hideView()
    failureReason = 'Autopilot Vision viewport is hidden or too small'
    return false
  end

  pcall(function()
    local canvas = scenetree and scenetree.findObject('Canvas')
    if canvas and canvas.getWindowClientSizeXY then
      local screenW, screenH = canvas:getWindowClientSizeXY()
      if screenW and screenH then
        local right, bottom = x + width, y + height
        x, y = math.max(0, x), math.max(0, y)
        width = math.min(right, screenW) - x
        height = math.min(bottom, screenH) - y
      end
    end
  end)

  if width < 32 or height < 32 then
    rect.x, rect.y, rect.w, rect.h = 0, 0, 0, 0
    rect.updatedAt = os.clock()
    hideView()
    failureReason = 'Autopilot Vision viewport is outside the screen'
    return false
  end

  rect.x, rect.y, rect.w, rect.h = x, y, width, height
  rect.updatedAt = os.clock()
  return true
end

function M.update(_dt, _veh, _props)
  -- Native RenderView meshes carry each game's original paint color and there
  -- is no per-view paint override in this API. Keep that colored layer hidden;
  -- the app draws its own neutral-white vehicles without changing world paint.
  hideView()
  failureReason = nil
  return false
end

function M.isActive()
  return false
end

function M.getStatusReason()
  return failureReason
end

function M.destroy()
  hideView()
  if view and RenderViewManagerInstance then
    pcall(function() RenderViewManagerInstance:destroyView(view) end)
  end
  view = nil
  viewLookupAttempted = false
  rect.x, rect.y, rect.w, rect.h = 0, 0, 0, 0
  rect.updatedAt = 0
  failureReason = nil
end

return M
