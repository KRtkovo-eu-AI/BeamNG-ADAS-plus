-- Draw only BeamNG vehicle meshes underneath the synthetic Autopilot Vision
-- canvas. The road, camera model and ADAS overlays remain Canvas-rendered.
local M = {}

local VIEW_NAME = 'adas_autopilot_vision_vehicles'
local BASE_WIDTH, BASE_HEIGHT = 800, 450
local FOCAL_LENGTH = 1150
local HORIZON_Y = 38
local CAMERA_BACK = 34
local CAMERA_HEIGHT = 11.4
local CAMERA_FOV = math.deg(2 * math.atan((BASE_HEIGHT * 0.5) / FOCAL_LENGTH))
local CAMERA_PITCH = math.atan((BASE_HEIGHT * 0.5 - HORIZON_Y) / FOCAL_LENGTH)
local RECT_TIMEOUT = 1.5
local MAX_RENDER_WIDTH, MAX_RENDER_HEIGHT = 1280, 720

local view = nil
local viewSize = {w = 0, h = 0}
local rect = {x = 0, y = 0, w = 0, h = 0, updatedAt = 0}
local failureReason = nil

local function finiteNumber(value)
  local n = tonumber(value)
  if not n or n ~= n or n == math.huge or n == -math.huge then return nil end
  return n
end

local function hideView()
  if not view then return end
  pcall(function()
    view.active = false
    view.compositeRect = RectI(0, 0, 0, 0)
  end)
end

local function ensureView()
  -- Never fall back to rendering the whole scene: the Canvas remains the
  -- autopilot visualization, and this view is strictly a vehicle-only layer.
  local vehicleMask = rawget(_G, 'SOTMVehicle')
  if type(vehicleMask) ~= 'number' or vehicleMask == 0 then
    failureReason = 'SOTMVehicle vehicle mask is unavailable'
    return nil
  end
  if view then return view end
  if not RenderViewManagerInstance then
    failureReason = 'RenderView manager is unavailable'
    return nil
  end

  local ok, result = pcall(function()
    local rv = RenderViewManagerInstance:getOrCreateView(VIEW_NAME)
    if not rv then return nil end
    rv.active = false
    rv.luaOwned = true
    rv.namedTexTargetColor = VIEW_NAME
    rv.renderCubemap = false
    rv.renderEditorIcons = false
    rv.renderEditorGizmo = false
    rv.renderShadows = true
    rv.usePostEffects = true
    -- RenderViews otherwise inherit only the default view bit. Match the
    -- standard in-game vehicle preview so player and traffic meshes are kept.
    if type(rv.maskSet) == 'function' then rv:maskSet(1) end
    rv.objectTypeWhitelistMask = vehicleMask
    rv.objectTypeBlacklistMask = 0
    rv.shadowCasterObjectTypeWhitelistMask = vehicleMask
    rv.shadowCasterObjectTypeBlacklistMask = 0
    rv.clearColor = ColorF(0, 0, 0, 0)
    pcall(function() rv.vehicleMirrorsEnabled = false end)
    return rv
  end)
  if not ok then
    failureReason = 'RenderView setup failed: ' .. tostring(result)
    return nil
  end
  view = result
  if not view then
    failureReason = 'RenderView creation returned no view'
    return nil
  end
  failureReason = nil
  return view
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

function M.update(_dt, veh, props)
  if rect.w < 32 or rect.h < 32 or os.clock() - rect.updatedAt > RECT_TIMEOUT then
    hideView()
    failureReason = 'Autopilot Vision viewport is hidden or expired'
    return false
  end
  if not veh or not props or not props.center_pos or not props.dir then
    hideView()
    failureReason = 'Vehicle pose is unavailable'
    return false
  end

  local forwardLength = math.sqrt(props.dir.x * props.dir.x + props.dir.y * props.dir.y)
  if forwardLength < 1e-6 then
    hideView()
    failureReason = 'Vehicle heading is invalid'
    return false
  end

  local rv = ensureView()
  if not rv then
    hideView()
    return false
  end

  local fx, fy = props.dir.x / forwardLength, props.dir.y / forwardLength
  local groundZ = (props.center_pos.z or 0) - (props.half_z or 0.8)
  local cameraPos = vec3(
    props.center_pos.x - fx * CAMERA_BACK,
    props.center_pos.y - fy * CAMERA_BACK,
    groundZ + CAMERA_HEIGHT
  )
  local cosPitch, sinPitch = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
  local cameraDir = vec3(fx * cosPitch, fy * cosPitch, -sinPitch)
  local cameraRot = quatFromDir(cameraDir, vec3(0, 0, 1))

  -- Supersample small app tiles instead of making the native vehicle mesh
  -- look like a jagged flat icon at its final on-screen size.
  local scale = math.min(2, MAX_RENDER_WIDTH / rect.w, MAX_RENDER_HEIGHT / rect.h)
  local width = math.max(2, math.floor(rect.w * scale + 0.5))
  local height = math.max(2, math.floor(rect.h * scale + 0.5))
  if viewSize.w ~= width or viewSize.h ~= height then
    viewSize.w, viewSize.h = width, height
    rv.resolution = Point2I(width, height)
    rv.viewPort = RectI(0, 0, width, height)
    rv.frustum = Frustum.construct(false, math.rad(CAMERA_FOV), width / height, 0.1, 600)
    rv.fov = CAMERA_FOV
  end
  rv.compositeRect = RectI(rect.x, rect.y, rect.w, rect.h)

  pcall(function()
    local mainView = RenderViewManagerInstance:getView('main')
    if mainView then rv.currentExposure = mainView.currentExposure end
  end)

  local ok, updated = pcall(function()
    return RenderViewManagerInstance:updateViewCamera(
      VIEW_NAME,
      cameraPos.x, cameraPos.y, cameraPos.z,
      cameraRot.x, cameraRot.y, cameraRot.z, cameraRot.w,
      CAMERA_FOV, 0.1, 600, false, 0
    )
  end)
  rv.active = ok and updated and true or false
  if not ok then
    failureReason = 'RenderView camera update failed: ' .. tostring(updated)
  elseif not updated then
    failureReason = 'RenderView camera update returned false'
  else
    failureReason = nil
  end
  return rv.active
end

function M.isActive()
  return view ~= nil and view.active == true
end

function M.getStatusReason()
  return failureReason
end

function M.destroy()
  if view and RenderViewManagerInstance then
    pcall(function() RenderViewManagerInstance:destroyView(view) end)
  end
  view = nil
  viewSize.w, viewSize.h = 0, 0
  rect.x, rect.y, rect.w, rect.h = 0, 0, 0, 0
  rect.updatedAt = 0
  failureReason = nil
end

return M
