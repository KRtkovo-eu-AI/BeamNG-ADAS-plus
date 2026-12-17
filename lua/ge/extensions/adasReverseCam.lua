-- Integrated into ADAS+ (KRtekTM) from the Backup Camera App by kangkang (https://www.beamng.com/resources/authors/kangkang.844165/, BeamNG resource 40324), used with attribution. Original logic preserved; renamed to adasReverseCam so it does not clash with the standalone mod.
-- Reverse Camera v1.1.1 -- panel version of the Driver-Assistance reverse camera
-- Camera + guide lines are a port of driver_assistance_angelo234 (same numbers):
--   fov 100, camera 1.3 m above the OBB rear point, 45 deg down
--   parking lines: red 0.2 / yellow 0.6 / green 1.0, width 0.05, inward caps 0.2
--   trajectory: white bands, turning radius 3.1..4.3 m scaled by steering
-- One RenderView, drawn with ImGui into the app rectangle; collision beeps come from
-- the driver_assistance mod's reverse warning part.
--
-- v1.1.0 只改了「相机高度从哪里来」，功能 / 界面 / 轨迹样式一个像素都没动：
--   旧版用 be:getSurfaceHeightBelow(车顶上方 5 m)，在地下停车场里那条查询会先碰到
--   天花板/上一层楼板（或地面上的街道），相机就被抬进吊顶里；车一开，命中点在地板和
--   楼板之间来回切，于是画面上下乱跳。现在改成在车底附近向下打一条很短的射线，
--   并且任何「比车底还高」的表面一律丢弃。
local M = {}

local LOG = 'adasReverseCam'
local VERSION = '1.2.0'
local VIEW_NAME = 'adas_reversecam_view'
local TEX_NAME  = 'adas_reversecam_tex'   -- 材质渲染目标（和后视镜同一条管线）
local USE_MATERIAL = false            -- true = 不用额外 RenderView，改用 renderCameraToMaterial

-- ---- parameters copied from vehicles/common/parameters.lua of the reference mod
local CAM_FOV = 100
local CAM_DOWN_DEG = 45
local CAM_HEIGHT = 0.9
local PL = {
  line_width = 0.05,
  perp_line_length = 0.2,
  offset_long = 0.2,
  red_len = 0.2,
  yellow_len = 0.6,
  green_len = 1.0,
}
local MIN_STEER_RADIUS = 3.1
local MAX_STEER_RADIUS = 4.3
local MAX_STEER_DEG = 34          -- 前轮最大转角：把 steering_input 换算成真实转弯半径
local NUM_SEGS = 10

local HALF_V = math.rad(CAM_FOV) * 0.5
local TEX_FRAMES = 10

local im = ui_imgui
local active = false
local rect = { x = 120, y = 120, w = 300, h = 200 }
local view = nil
local steer = 0.0
local stamp = 0
local gearStr, gearIdx = '', 0 -- ADAS+ integration: image always on, guide lines/beeps only in reverse
local function gearIsReverse()
  local g = tostring(gearStr or ''):upper()
  if g == 'R' or g == 'REV' then return true end
  return (tonumber(gearIdx) or 0) < 0
end
local quads = nil          -- { {x1,y1,x2,y2,x3,y3,x4,y4,r,g,b,a}, ... } normalised 0..1
local dashSegs = nil       -- 中间白色虚线：{ {x1,y1,x2,y2}, ... } 同样是 0..1 归一化坐标
local MATERIAL_MODE = USE_MATERIAL
local matTex, matFrames = nil, 0
local camS = { init = false, pos = vec3(0, 0, 0), dir = vec3(0, 1, 0), up = vec3(0, 0, 1) }

-- 倒车雷达（和 driver_assistance 一样的蜂鸣逻辑）
local BEEP_SOUND = 'art/sound/reversecam_beep_half.wav'   -- 音量已降到 50%
local extra_utils = require('scripts/driver_assistance_angelo234/extraUtils')
local behavior = require('scripts/driver_assistance_angelo234/adasBehavior')
local BEEP_DIST_PER_HZ = 2.75      -- 距离越近频率越高
local BEEP_MAX_INTERVAL = 0.5      -- 最慢 2 Hz
local beepTimer = 0
local lastBeepDist = nil

local function logI(m) log('I', LOG, m) end
local function logE(m) log('E', LOG, m) end

local function playerVehicle()
  if not be or not be.getPlayerVehicle then return nil end
  return be:getPlayerVehicle(0)
end

-- ------------------------------------------------------------------ view
local function makeView(r)
  local ok, rv = pcall(function() return RenderViewManagerInstance:getOrCreateView(VIEW_NAME) end)
  if not ok or not rv then logE('getOrCreateView failed: ' .. tostring(rv)); return nil end
  pcall(function()
    -- 完全按玛莎拉蒂那台车的做法：不碰 usePostEffects，只关掉立方体贴图/阴影/编辑器图标
    rv.luaOwned = true
    rv.renderCubemap = false
    rv.renderEditorIcons = false
    rv.renderShadows = false
    rv.usePostEffects = true         -- 必须开：否则 HDR 不压暗，面板亮处过曝
    rv.namedTexTargetColor = VIEW_NAME
    rv.resolution = Point2I(r.w, r.h)
    rv.viewPort = RectI(0, 0, r.w, r.h)
    -- 这个视图不需要渲染车辆后视镜：每个视图都会各自跑一遍镜像渲染，
    -- 多一个视图就会抢主视角的镜像纹理（表现为后视镜黑屏/过曝/闪）。
    pcall(function() rv.vehicleMirrorsEnabled = false end)
    pcall(function() rv.settingsOverride = { vehicleMirrorsEnabled = false } end)
  end)
  return { rv = rv, w = r.w, h = r.h, name = VIEW_NAME, tex = nil, frames = 0 }
end

local function sizeView(v, r)
  if not v then return end
  if v.w == r.w and v.h == r.h then return end
  v.w, v.h = r.w, r.h
  pcall(function()
    v.rv.resolution = Point2I(r.w, r.h)
    v.rv.viewPort = RectI(0, 0, r.w, r.h)
  end)
  v.tex, v.frames = nil, 0
end

local function dropView()
  if view and view.rv then pcall(function() RenderViewManagerInstance:destroyView(view.rv) end) end
  view = nil
end

local function place(v, pos, dir, upHint, fov, n, f)
  if not v then return end
  pcall(function()
    local q = quatFromDir(dir, upHint)
    local mat = QuatF(q.x, q.y, q.z, q.w):getMatrix()
    mat:setPosition(pos)
    v.rv.cameraMatrix = mat
    v.rv.frustum = Frustum.construct(false, math.rad(fov), v.w / v.h, n, f)
    v.rv.fov = fov
  end)
end

-- ------------------------------------------------------------------ measure
local dims = { vehId = nil, halfLen = 2.3, halfH = 0.7, width = 0.95, wheelbase = nil, stamp = 0, rearNode = nil }

-- 真实轴距：用车辆自己的轮轴节点（GE 里 getNodePosition 返回车辆本地坐标，X=右 Y=前 Z=上）
local wbCache = { id = nil, wb = nil, stamp = 0 }
local function measureWheelbase(veh, halfLen)
  local id = nil
  pcall(function() id = veh:getID() end)
  local now = os.clock()
  if wbCache.id == id and wbCache.wb and (now - (wbCache.stamp or 0)) < 3.0 then return wbCache.wb end
  local wb = nil
  pcall(function()
    local n = veh:getWheelCount()
    if not n or n <= 0 then return end
    local aMin, aMax = nil, nil
    for i = 0, n - 1 do
      local nodes = veh:getWheelAxisNodes(i)
      if nodes and nodes[1] then
        local p = vec3(veh:getNodePosition(nodes[1]))
        local a = p.y
        if not aMin or a < aMin then aMin = a end
        if not aMax or a > aMax then aMax = a end
      end
    end
    if aMin and aMax and (aMax - aMin) > 0.6 then wb = aMax - aMin end
  end)
  if not wb then wb = 1.22 * halfLen end
  wbCache.id, wbCache.wb, wbCache.stamp = id, wb, now
  return wb
end

local function measureVehicle(veh)
  local id = nil
  pcall(function() id = veh:getID() end)
  local now = os.clock()
  if dims.vehId == id and (now - (dims.stamp or 0)) < 1.0 then return dims end
  pcall(function()
    local obb = veh:getSpawnWorldOOBB()
    if not obb then return end
    local he = obb:getHalfExtents()
    if not he then return end
    dims.halfLen = math.max(1.0, tonumber(he.y) or 2.3)
    dims.width   = math.max(0.4, tonumber(he.x) or 0.95)
    dims.halfH   = math.max(0.3, tonumber(he.z) or 0.7)
    -- 找“最靠后”的节点：相机刚性绑在它上面，高速时不会被车尾挡住
    local n, bestY, bestIdx = 0, -1e9, nil
    pcall(function() n = veh:getNodeCount() end)
    for i = 0, (n or 0) - 1 do
      local okp, pnt = pcall(function() return veh:getNodePosition(i) end)
      if okp and pnt and pnt.y > bestY then bestY, bestIdx = pnt.y, i end
    end
    dims.rearNode = bestIdx
  end)
  dims.vehId, dims.stamp = id, now
  dims.wheelbase = measureWheelbase(veh, dims.halfLen)
  return dims
end

local function basisOf(veh)
  local ok, pos, fwd, upRaw = pcall(function()
    return veh:getPosition(),
           vec3(veh:getDirectionVector()):normalized(),
           vec3(veh:getDirectionVectorUp()):normalized()
  end)
  if not ok or not pos or not fwd then return nil end
  local left = upRaw:cross(fwd)
  if left:length() < 1e-5 then left = vec3(1, 0, 0) end
  left = left:normalized()
  local up = fwd:cross(left):normalized()
  return pos, fwd, up, left
end

local function aimDown(dirH, up, pitchDeg)
  local p = math.rad(pitchDeg or 0)
  return dirH * math.cos(p) - up * math.sin(p)
end

-- 地面高度：只认「相机正下方、车底附近」那一小块真实地面。
-- 旧写法 be:getSurfaceHeightBelow(车顶上方 5 m) 在地下停车场里会先命中天花板 /
-- 上一层楼板 / 地面上的街道，于是相机被抬到吊顶里，而且命中点会在楼板和地板之间
-- 来回跳 —— 这就是画面上下乱跳的原因。这里改成：
--   1) 从车底上方 1.2 m 往下打 2.6 m 的静态射线（地砖、坡道、停车场楼板都算）；
--      起点就在车底附近，物理上不可能碰到天花板。
--   2) 万一射线没结果，再问引擎表面高度，但只接受「在车底下方」的值。
--   3) 都不行就用车体包围盒底面（车本来就停在地上）。
local function groundHeight(x, y, pos, d)
  local halfH = (d and d.halfH) or 0.7
  local bottom = pos.z - halfH            -- 车体包围盒底面 ≈ 轮胎着地面
  local startZ = bottom + 1.20

  local hitZ = nil
  pcall(function()
    local dist = castRayStatic(vec3(x, y, startZ), vec3(0, 0, -1), 2.6, true)
    if type(dist) == 'number' and dist >= 0.05 and dist <= 2.55 then
      hitZ = startZ - dist
    end
  end)
  if hitZ and hitZ >= bottom - 1.30 and hitZ <= bottom + 0.45 then return hitZ end

  local h = nil
  pcall(function() h = be:getSurfaceHeightBelow(vec3(x, y, bottom + 0.05)) end)
  if type(h) == 'number' and h <= bottom + 0.35 and h >= bottom - 1.30 then return h end

  return bottom
end

-- 地面高度平滑：主因（打错表面）已经解决，这里只吸收残余的抖动；
-- 落差超过 1 m 视为换层/传送，直接跟上，不做过渡。
local groundS = nil
local function smoothGround(dt, target)
  if not groundS then groundS = target; return groundS end
  local dd = target - groundS
  if math.abs(dd) > 1.0 then groundS = target; return groundS end
  local a = 1 - math.exp(-math.max(0, dt or 0.016) / 0.08)
  if a > 1 then a = 1 end
  groundS = groundS + dd * a
  return groundS
end

local function lerpVec(cur, target, a)
  return vec3(cur.x + (target.x - cur.x) * a,
              cur.y + (target.y - cur.y) * a,
              cur.z + (target.z - cur.z) * a)
end

local function smoothCamera(dt, rawPos, rawDir, rawUp)
  local dtv = dt or 0.016
  local aPos = 1.0    -- 位置不平滑：倒车时滞后会让相机跑进车里
  local aRot = 1 - math.exp(-dtv / 0.050)
  if aPos < 0.10 then aPos = 0.10 end
  if aRot < 0.10 then aRot = 0.10 end
  if not camS.init then
    camS.pos, camS.dir, camS.up = rawPos, rawDir, rawUp
    camS.init = true
  else
    camS.pos = lerpVec(camS.pos, rawPos, aPos)
    camS.dir = lerpVec(camS.dir, rawDir, aRot):normalized()
    camS.up = lerpVec(camS.up, rawUp, aRot):normalized()
  end
  local f = camS.dir:normalized()
  local r = f:cross(camS.up)
  if r:length() < 1e-5 then r = vec3(1, 0, 0) end
  r = r:normalized()
  local u = r:cross(f):normalized()
  camS.dir, camS.up = f, u
  return camS.pos, camS.dir, camS.up
end

-- ------------------------------------------------------------------ steering
function M.setSteer(v)
  local n = tonumber(v)
  if n then
    if n < -1 then n = -1 elseif n > 1 then n = 1 end
    steer = n
  end
  return steer
end

function M.setSteering(a, b)
  local v = tonumber(a)
  if v == nil then v = tonumber(b) end
  return M.setSteer(v)
end

function M.setGear(g, idx)
  gearStr = tostring(g or '')
  gearIdx = tonumber(idx) or 0
end

-- ------------------------------------------------------------------ geometry
local function project(camPos, f, r, u, halfH, halfV, x, y, z)
  local vx, vy, vz = x - camPos.x, y - camPos.y, z - camPos.z
  local depth = vx * f.x + vy * f.y + vz * f.z
  if depth < 0.12 then return nil end
  local sx = (vx * r.x + vy * r.y + vz * r.z) / (depth * halfH)
  local sy = (vx * u.x + vy * u.y + vz * u.z) / (depth * halfV)
  return (sx * 0.5 + 0.5), (0.5 - sy * 0.5)
end

-- add a world-space quad (4 vec3-ish tables) as a flat band
local function addQuad(out, camPos, f, r, u, halfH, halfV, p1, p2, p3, p4, col)
  local x1, y1 = project(camPos, f, r, u, halfH, halfV, p1.x, p1.y, p1.z)
  local x2, y2 = project(camPos, f, r, u, halfH, halfV, p2.x, p2.y, p2.z)
  local x3, y3 = project(camPos, f, r, u, halfH, halfV, p3.x, p3.y, p3.z)
  local x4, y4 = project(camPos, f, r, u, halfH, halfV, p4.x, p4.y, p4.z)
  if not (x1 and x2 and x3 and x4) then return end
  out[#out + 1] = {
    x1 = x1, y1 = y1, x2 = x2, y2 = y2, x3 = x3, y3 = y3, x4 = x4, y4 = y4,
    r = col[1], g = col[2], b = col[3], a = col[4] or 1,
  }
end

local COL_RED = { 1.0, 0.0, 0.0 }
local COL_YELLOW = { 1.0, 1.0, 0.0 }
local COL_GREEN = { 0.0, 0.8, 0.1 }
local COL_WHITE = { 1.0, 1.0, 1.0 }

local function buildGeometry(baseX, baseY, groundZ, fwd, left, d)
  local out = {}
  local camPos, f, up2 = camS.pos, camS.dir, camS.up
  local r = f:cross(up2)
  if r:length() < 1e-5 then r = vec3(1, 0, 0) end
  r = r:normalized()
  local u = r:cross(f):normalized()

  local aspect = (view and view.h and view.h > 0) and (view.w / view.h) or 1.4
  local halfV = math.tan(HALF_V)
  local halfH = halfV * aspect

  local back = vec3(-fwd.x, -fwd.y, 0)          -- 车尾方向（水平）
  if back:length() < 1e-5 then back = vec3(0, 1, 0) end
  back = back:normalized()
  local lat = vec3(left.x, left.y, 0)           -- 车左侧（水平）
  if lat:length() < 1e-5 then lat = vec3(1, 0, 0) end
  lat = lat:normalized()

  local z = groundZ + 0.02
  local halfW = d.width
  local w = PL.line_width
  local dashSegs = {}           -- 中间那条白色虚线（屏幕空间线段）

  local function P(long, side, width_offset)
    -- long: 距离车尾点往后；side: +1 左 / -1 右；width_offset: 再往外侧的宽度
    local latOff = halfW + (width_offset or 0)
    return vec3(
      baseX + back.x * long + lat.x * latOff * side,
      baseY + back.y * long + lat.y * latOff * side,
      z)
  end

  -- 主体三条色带（每条宽度 w，外侧对齐）
  local r0 = PL.offset_long
  local segs = {
    { r0, r0 + PL.red_len, COL_RED },
    { r0 + PL.red_len, r0 + PL.red_len + PL.yellow_len, COL_YELLOW },
    { r0 + PL.red_len + PL.yellow_len, r0 + PL.red_len + PL.yellow_len + PL.green_len, COL_GREEN },
  }
  for _, side in ipairs({ 1, -1 }) do
    for _, seg in ipairs(segs) do
      local a, b, col = seg[1], seg[2], seg[3]
      addQuad(out, camPos, f, r, u, halfH, halfV,
        P(a, side, 0), P(a, side, w), P(b, side, w), P(b, side, 0), col)
    end
    -- 每段末端的向内小横杠（宽 0.05、长 0.2）
    local ends = {
      { r0 + PL.red_len, COL_RED },
      { r0 + PL.red_len + PL.yellow_len, COL_YELLOW },
      { r0 + PL.red_len + PL.yellow_len + PL.green_len, COL_GREEN },
    }
    for _, e in ipairs(ends) do
      local long = e[1]
      local col = e[2]
      -- 从线内侧边缘向内延伸 perp_line_length
      local x1 = baseX + back.x * (long - w) + lat.x * (halfW) * side
      local y1 = baseY + back.y * (long - w) + lat.y * (halfW) * side
      local x2 = baseX + back.x * long + lat.x * (halfW) * side
      local y2 = baseY + back.y * long + lat.y * (halfW) * side
      local inward = -side * PL.perp_line_length
      addQuad(out, camPos, f, r, u, halfH, halfV,
        vec3(x1, y1, z),
        vec3(x2, y2, z),
        vec3(x2 + lat.x * inward, y2 + lat.y * inward, z),
        vec3(x1 + lat.x * inward, y1 + lat.y * inward, z), col)
    end
  end

  -- 白色轨迹线：车尾保险杠「左右两端」的真实扫掠弧（真转向几何），中间再加一条虚线。
  --   R = 轴距 / tan(前轮转角)，轴距由车辆轮轴节点实测；
  --   转向中心 C = 后轴中心 + 侧向 × R；
  --   每端点的轨迹就是以 C 为圆心、以该点到 C 的距离为半径的圆弧。
  --   弧长沿用红线+黄线+绿线的总长（1.8 m），分 NUM_SEGS 段。
  local sAbs = math.abs(steer)
  if sAbs > 0.01 then
    local totalLen = PL.red_len + PL.yellow_len + PL.green_len
    local dLen = totalLen / NUM_SEGS

    local wb = (d.wheelbase and d.wheelbase > 0.6) and d.wheelbase or (1.22 * d.halfLen)
    local delta = sAbs * math.rad(MAX_STEER_DEG)
    if delta > 1.45 then delta = 1.45 end
    local R = wb / math.tan(delta)
    local axleAhead = d.halfLen - wb * 0.5        -- 后轴在车尾点前方多少米
    if axleAhead < 0.15 then axleAhead = 0.15 end

    local turn = (steer > 0) and -1 or 1          -- 沿用原来的左右约定
    local ccx = baseX + fwd.x * axleAhead + lat.x * (turn * R)
    local ccy = baseY + fwd.y * axleAhead + lat.y * (turn * R)

    -- 从某个点出发，绕 C 扫出 arcLen 的圆弧；返回屏幕空间线段/四边形
    local function sweepFrom(px0, py0, makeBand, makeDash)
      local dx0, dy0 = px0 - ccx, py0 - ccy
      local rr = math.sqrt(dx0 * dx0 + dy0 * dy0)
      if rr < 0.25 then return end
      -- 旋转方向：让初始切向与「倒车方向」(-fwd) 同向
      local r90x, r90y = -dy0, dx0
      local sgn = (r90x * fwd.x + r90y * fwd.y) > 0 and -1 or 1

      local prevW, prevS = nil, nil
      for i = 0, NUM_SEGS do
        local th = sgn * (i * dLen) / rr
        local c, sn = math.cos(th), math.sin(th)
        local wx = ccx + dx0 * c - dy0 * sn
        local wy = ccy + dx0 * sn + dy0 * c
        local sx, sy = project(camPos, f, r, u, halfH, halfV, wx, wy, z)
        if sx then
          if prevW then
            if makeBand then
              addQuad(out, camPos, f, r, u, halfH, halfV,
                vec3(prevW[1] + lat.x * (w * 0.5), prevW[2] + lat.y * (w * 0.5), z),
                vec3(prevW[1] - lat.x * (w * 0.5), prevW[2] - lat.y * (w * 0.5), z),
                vec3(wx - lat.x * (w * 0.5), wy - lat.y * (w * 0.5), z),
                vec3(wx + lat.x * (w * 0.5), wy + lat.y * (w * 0.5), z), COL_WHITE)
            end
            if makeDash and (i % 2 == 0) then
              dashSegs[#dashSegs + 1] = { x1 = prevS[1], y1 = prevS[2], x2 = sx, y2 = sy }
            end
          end
          prevW = { wx, wy }
          prevS = { sx, sy }
        end
      end
    end

    for _, side in ipairs({ 1, -1 }) do
      sweepFrom(baseX + lat.x * halfW * side, baseY + lat.y * halfW * side, true, false)
    end
    -- 中间一条白色虚线（车尾保险杠中点）
    sweepFrom(baseX, baseY, false, true)
  end

  return out, dashSegs
end

-- ------------------------------------------------------------------ camera
-- 车尾后方障碍物距离：静态射线（树、墙等都算）+ 其它车辆
local RAY_MAX = 1.5          -- 只探测车尾 1.5 m 内
local rcBeepDist = nil
local rayStamp = 0

local function staticRay(ox, oy, oz, dx, dy)
  local d = nil
  pcall(function()
    d = castRayStatic(vec3(ox, oy, oz), vec3(dx, dy, 0), RAY_MAX)
  end)
  if type(d) ~= 'number' then
    pcall(function()
      local hit = castRay(vec3(ox, oy, oz), vec3(ox + dx * RAY_MAX, oy + dy * RAY_MAX, oz), true, true)
      if type(hit) == 'number' then d = hit
      elseif type(hit) == 'table' and hit.dist then d = hit.dist end
    end)
  end
  return d
end

local function vehicleDistance(veh, back, left)
  local best = nil
  local vehPos = veh:getPosition()
  local n = 0
  pcall(function() n = be:getObjectCount() end)
  for i = 0, n - 1 do
    local o = nil
    pcall(function() o = be:getObject(i) end)
    if o and o ~= veh then
      local op = nil
      pcall(function() op = o:getPosition() end)
      if op and op.x then
        local dx, dy = op.x - vehPos.x, op.y - vehPos.y
        local along = dx * back.x + dy * back.y
        local lat = math.abs(dx * left.x + dy * left.y)
        -- 其它车的 along 是到它中心的距离，减掉约半个车长才是到车尾的距离
        local gap = along - 2.2
        if gap > 0.2 and gap < RAY_MAX and lat < 2.8 then
          if not best or gap < best then best = gap end
        end
      end
    end
  end
  return best
end

local function updateBeep(dt, veh, fwd, back, left, baseX, baseY, groundZ)
  -- 静态障碍物射线（车辆 Lua 里才有 castRayStatic）
  local now = os.clock()
  if now - rayStamp > 0.05 then
    rayStamp = now
    rcBeepDist = staticRay(baseX - fwd.x * 0.05, baseY - fwd.y * 0.05, groundZ + 0.6,
      -fwd.x, -fwd.y)
  end

  local dist = vehicleDistance(veh, back, left)
  -- 射线没命中时会返回 RAY_MAX，这种要当作“没有障碍物”
  if rcBeepDist and rcBeepDist < RAY_MAX - 0.05 then
    if not dist or rcBeepDist < dist then dist = rcBeepDist end
  elseif (rcBeepDist == nil or rcBeepDist <= 0.02) then
    -- 贴住/穿模时射线可能返回 nil 或负数：若刚才已经很近，就按 0 m 处理（继续急响）
    if lastBeepDist and lastBeepDist < 0.5 then dist = 0.0 end
  end
  lastBeepDist = dist

  if not dist then beepTimer = 0 return end
  if dist > RAY_MAX then beepTimer = 0 return end
  -- 6 m: 约 1 秒一声（很慢） -> 1 m: 0.06 秒一声（最急）
  local interval = 0.06 + (dist - 0.1) * 0.671
  if interval > 1.0 then interval = 1.0 end
  if interval < 0.06 then interval = 0.06 end
  beepTimer = beepTimer + dt
  if beepTimer >= interval then
    beepTimer = 0
    local wave = behavior.alertWave(extra_utils.alertChoice('reversecam'), BEEP_SOUND)
    local okp, errp = true, nil
    if wave and behavior.ignitionOn() then
      okp, errp = pcall(function() Engine.Audio.playOnce('AudioGui', wave) end)
    end
    if not okp then logE('beep play failed: ' .. tostring(errp)) end
  end
end

local function updateCamera(dt)
  if not active or not view then return end
  local veh = playerVehicle()
  if not veh then return end
  local pos, fwd, up, left = basisOf(veh)
  if not pos then return end
  local d = measureVehicle(veh)

  -- 车尾点（和参考 mod 一样用 OBB 的后点）
  local rearPt = nil
  pcall(function() rearPt = vec3(veh:getSpawnWorldOOBBRearPoint()) end)
  local baseX, baseY
  if rearPt then
    baseX, baseY = rearPt.x, rearPt.y
  else
    baseX = pos.x - fwd.x * d.halfLen
    baseY = pos.y - fwd.y * d.halfLen
  end

  -- 相机：车尾点后 0.2 m、离地 CAM_HEIGHT。
  -- 高度只来自「相机正下方、车底附近」的地面，不会再被抬到天花板里。
  local camX = baseX - fwd.x * 0.2
  local camY = baseY - fwd.y * 0.2
  local groundZ = smoothGround(dt, groundHeight(camX, camY, pos, d))
  local camZ = groundZ + CAM_HEIGHT
  -- 保险丝：任何情况下相机都不会高过车体中心 2 m（进不了吊顶）
  local zCap = pos.z + 2.0
  if camZ > zCap then camZ = zCap end
  local camPos = vec3(camX, camY, camZ)
  local rawDir = aimDown(-fwd, up, CAM_DOWN_DEG)
  local sPos, sDir, sUp = smoothCamera(dt, camPos, rawDir, vec3(0, 0, 1))
  if MATERIAL_MODE and veh then
    pcall(function()
      local q = quatFromDir(sDir, sUp)
      if debugDrawer and debugDrawer.setDrawingEnabled then
        pcall(function() debugDrawer:setDrawingEnabled(false) end)
      end
      veh:renderCameraToMaterial(TEX_NAME, sPos,
        QuatF(q.x, q.y, q.z, q.w), Point2I(rect.w, rect.h), CAM_FOV, Point2F(0.1, 250))
      if debugDrawer and debugDrawer.setDrawingEnabled then
        pcall(function() debugDrawer:setDrawingEnabled(true) end)
      end
    end)
  else
    place(view, sPos, sDir, sUp, CAM_FOV, 0.1, 250)
  end

  local backV = vec3(-fwd.x, -fwd.y, 0)
  if backV:length() > 1e-5 then backV = backV:normalized() else backV = vec3(0, 1, 0) end
  -- ADAS+ integration: picture always renders while the app is placed;
  -- collision beeps and guide lines only in reverse gear.
  if gearIsReverse() then
    local okb, errb = pcall(updateBeep, dt or 0.016, veh, fwd, backV, left, baseX, baseY, groundZ)
    if not okb then logE('beep: ' .. tostring(errb)) end
  end

  local now = os.clock()
  if now - stamp > 0.05 then
    stamp = now
    if gearIsReverse() then
      local ok, err = pcall(function()
        local q, ds = buildGeometry(baseX, baseY, groundZ, fwd, left, d)
        quads, dashSegs = q, ds
      end)
      if not ok then logE('geometry: ' .. tostring(err)); quads = nil; dashSegs = nil end
    else
      quads, dashSegs = nil, nil
    end
  end
end

-- ------------------------------------------------------------------ drawing
local function colU32(r, g, b, a)
  -- ImGui: 0xAABBGGRR
  local R = math.floor((r or 1) * 255)
  local G = math.floor((g or 1) * 255)
  local B = math.floor((b or 1) * 255)
  local A = math.floor((a or 1) * 255)
  return A * 16777216 + B * 65536 + G * 256 + R
end

local function onPreRender(dtReal)
  if not active or not im then return end
  local ok, dl = pcall(function()
    if im.GetBackgroundDrawList1 then return im.GetBackgroundDrawList1() end
    if im.GetBackgroundDrawList then return im.GetBackgroundDrawList() end
  end)
  if not ok or not dl then return end

  local r = rect
  if MATERIAL_MODE then
    matFrames = (matFrames or 0) + 1
    if not matTex or matFrames < TEX_FRAMES then
      local okt, h = pcall(function() return im.ImTextureHandler('#' .. TEX_NAME) end)
      if okt and h then matTex = h end
    end
    if matTex then
      local okId, texId = pcall(function() return matTex:getID() end)
      if okId and texId then
        pcall(function()
          dl:AddImage(texId, im.ImVec2(r.x, r.y), im.ImVec2(r.x + r.w, r.y + r.h),
            im.ImVec2(1, 0), im.ImVec2(0, 1), 0xFFFFFFFF)
        end)
      end
    end
  else
    local v = view
    if v then
      v.frames = v.frames + 1
      if not v.tex or v.frames < TEX_FRAMES then
        local okt, h = pcall(function() return im.ImTextureHandler('#' .. v.name) end)
        if okt and h then v.tex = h end
      end
      if v.tex then
        local okId, texId = pcall(function() return v.tex:getID() end)
        if okId and texId then
          pcall(function()
            dl:AddImage(texId, im.ImVec2(r.x, r.y), im.ImVec2(r.x + r.w, r.y + r.h),
              im.ImVec2(1, 0), im.ImVec2(0, 1), 0xFFFFFFFF)
          end)
        end
      end
    end
  end

  pcall(function()
    if dl.PushClipRect then
      dl:PushClipRect(im.ImVec2(r.x, r.y), im.ImVec2(r.x + r.w, r.y + r.h), true)
    end
  end)
  if quads then
    for _, q in ipairs(quads) do
      local col = colU32(q.r, q.g, q.b, q.a)
      pcall(function()
        dl:AddQuadFilled(
          im.ImVec2(r.x + (1 - q.x1) * r.w, r.y + q.y1 * r.h),
          im.ImVec2(r.x + (1 - q.x2) * r.w, r.y + q.y2 * r.h),
          im.ImVec2(r.x + (1 - q.x3) * r.w, r.y + q.y3 * r.h),
          im.ImVec2(r.x + (1 - q.x4) * r.w, r.y + q.y4 * r.h),
          col)
      end)
    end
  end
  -- 中间那条白色虚线
  if dashSegs then
    for _, sg in ipairs(dashSegs) do
      pcall(function()
        dl:AddLine(
          im.ImVec2(r.x + (1 - sg.x1) * r.w, r.y + sg.y1 * r.h),
          im.ImVec2(r.x + (1 - sg.x2) * r.w, r.y + sg.y2 * r.h),
          colU32(1, 1, 1, 0.9), 2.0)
      end)
    end
  end
  pcall(function() if dl.PopClipRect then dl:PopClipRect() end end)
end

-- ------------------------------------------------------------------ public
function M.show(x, y, w, h)
  if x and y and w and h then
    rect = { x = math.floor(tonumber(x) or rect.x), y = math.floor(tonumber(y) or rect.y),
             w = math.max(64, math.floor(tonumber(w) or rect.w)), h = math.max(48, math.floor(tonumber(h) or rect.h)) }
  end
  if not MATERIAL_MODE then
    if not view then view = makeView(rect) end
    if not view then return false end
    sizeView(view, rect)
  end
  matTex, matFrames = nil, 0
  active = true
  camS.init = false
  groundS = nil
  updateCamera(1 / 60)
  pcall(function()
    local tc = extensions and extensions.adasTopCam
    if tc and tc.setExternalActive then tc.setExternalActive(true) end
  end)
  logI(string.format('shown %d,%d %dx%d', rect.x, rect.y, rect.w, rect.h))
  return true
end

function M.hide()
  active = false
  dropView()
  matTex, matFrames = nil, 0
  camS.init = false
  groundS = nil
  quads = nil
  dashSegs = nil
  beepTimer = 0
  lastBeepDist = nil
  pcall(function()
    local tc = extensions and extensions.adasTopCam
    if tc and tc.setExternalActive then tc.setExternalActive(false) end
  end)
  logI('hidden (view destroyed)')
  return true
end

function M.status()
  return { active = active, hasView = view ~= nil, quads = quads and #quads or 0 }
end

-- Main viewport size "w,h" so the UI app can convert CEF CSS pixels to
-- framebuffer pixels (UI scaling differs from raw rects on some setups).
function M.getMainSize()
  local w, h = nil, nil
  pcall(function()
    local v = RenderViewManagerInstance:getView('main')
    if v and v.resolution then w, h = v.resolution.x, v.resolution.y end
  end)
  if not w then return '' end
  return tostring(math.floor(w)) .. ',' .. tostring(math.floor(h))
end

function M.onUpdate(dtReal, dtSim)
  if active then updateCamera(dtSim or dtReal or 0.016) end
end

M.onPreRender = onPreRender

function M.onExtensionLoaded()
  logI('loaded v' .. VERSION)
end

return M
