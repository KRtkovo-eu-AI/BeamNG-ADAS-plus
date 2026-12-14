-- Integrated into ADAS+ (KRtekTM) from the Surround View Camera by kangkang (https://www.beamng.com/resources/authors/kangkang.844165/, BeamNG resource 40325), used with attribution. Original logic preserved; renamed to adasTopCam so it does not clash with the standalone mod.
-- Top-down reverse/forward camera panel
-- One RenderView (own camera), picture + path drawn with ImGui.
--
-- v1.1.0 相机策略（功能、界面、轨迹样式保持不变）：
--   1) 车长永远不超过 app 视图高度的 1/3（可以更小，绝不超过）：
--      任何时刻都满足  tan(fov/2) = 3 * halfLen / (H - 车顶高度)
--      即用「车顶平面」——影子里离相机最近那一面——做标定，所以画面里看到的车身
--      （含透视放大）恒 ≤ 1/3；相机高度一变，fov 立刻按上式反算，比例不漂。
--   2) 防遮挡（天花板 / 灯具 / 管道）：
--      从车顶向正上方打一组探测射线，取到每个采样点上方障碍物的下沿高度。
--      只要某个障碍物会落进当前视锥，就把相机压到它下面；
--      开阔处（探测不到东西）机位仍是 H0，与 v1.0 的机位高度一致。
--
-- v1.1.2 轨迹：
--   * 弧长从 max(6, 3.2×半车长) 提到 max(9, 4.5×半车长)，视觉上明显变长；
--   * 转弯半径改用真实车身：R = 轴距 / tan(前轮转角)，
--     轴距和后轴位置由车辆自己的轮轴节点（getWheelAxisNodes）实测，
--     前轮最大转角 MAX_STEER_DEG ≈ 34°，不再用「半车长 × 1.5」这种估值；
--   * 宽度、起点、颜色、白边、分层遮罩全部不变。
--
-- v1.2.0 新增：对侧车轴真实轮迹（红色条）
--   前进时画后轮、倒退时画前轮的「真实圆」——车体绕转向中心 C 刚性旋转，
--   所以每个轮子的轨迹就是以 C 为圆心、以「该轮到 C 的距离」为半径的圆，
--   左右轮半径不同、前后轴半径不同，内外轮差直接看得见。原有蓝带一切不变。
--   ｜v1.2.2：getNodePosition 在 GE 里返回的是车辆本地坐标（X=右/Y=前/Z=上），
--   ｜        v1.2.0 减了世界坐标 → 轴位置算到几百米外 → 红条乱飞。已修正。
--   ｜        红条改成和蓝带一样的形式（填充 + 白边），并画在蓝带下面。
--   ｜v1.9.0：修好后视镜被本视图重渲染覆盖的问题（settingsOverrideEnabled）；红线遮罩改用车身轮廓。
--   ｜v1.8.0：取消 1/3 限制 —— fov 固定、只改机位高度，车和轨迹一起等比缩放；蓝带宽度改回地面比例尺。
--   ｜v1.7.1：缩放上限改 4×；蓝带宽度改为按车身比例换算，缩放时和车一起保持同宽。
--   ｜v1.7.0：面板右侧新增缩放条，手动控制相机高度（倍数 0.5×~2.0×，仍受天花板限制）。
--   ｜v1.6.3：前进沿用转向同侧角，倒挡恢复 v1.6.1 的「取更远角」。
--   ｜v1.6.2：红外线改取「转向同侧」的保险杠角（左转取左角、右转取右角）。
--   ｜v1.6.1：红色只画一根：按挡位取该看的那条保险杠的最外角，线宽 1.5 px。
--   ｜v1.6.0：红色改回一条细线，只画最外侧的两个保险杠角（数据同 v1.4.0）。
--   ｜v1.5.4：红色区域改用「地面高度」的车身遮罩（原来的车顶遮罩大一整圈，削掉了红片）。
--   ｜v1.5.3：红色区域直接由「选中那条保险杠」转过 θmax 的扫掠四边形拼成（数据同 v1.4.0）。
--   ｜v1.5.2：红色区域只取「行驶方向对侧那一条保险杠」——前进看车尾、倒退看车头。
--   ｜v1.5.1：红色区域仍按 v1.4.0 那四条保险杠角轨迹定边界，只是填成一整片。
--   ｜v1.5.0：红带改成「车身扫掠区域」一整片低透明度红色，画在蓝带与车身之下。
--   ｜v1.4.0：红带改为「前后保险杠四个角」的真实扫掠轨迹（防止刮蹭）。
--   ｜v1.3.1：红带按「左右轮间距的一半」居中定位（原来会被车体本地原点带偏），
--   ｜        并且方向盘回正时自动隐藏红带。
--   ｜v1.3.0：轨迹改为每个物理帧重建（去掉 40 ms 节流），方向盘响应不再滞后。
local M = {}

local LOG = 'adasTopCam'
local VERSION = '1.10.9'
local VIEW_NAME = 'adas_topcam_view'

local FOV_BASE = 110                 -- 只用来推「开阔场景的理想机位高度」H0，不再是画面 fov
local FOV_MAX = 160                  -- 顶棚很低时允许展开到的最大垂直 fov（决定相机最低能压多低）
local FOV_MIN = 30                   -- 下限保护：缩放到 4× 时 fov 会降到 ~41°，留足余量
local HALF_BASE = math.rad(FOV_BASE) * 0.5
local TAN_BASE = math.tan(HALF_BASE)

local TEX_FRAMES = 10

-- 真实行驶轨迹参数
local MAX_STEER_DEG = 27             -- 满舵前轮转角的初值（deg）；之后靠实车自校准修正
local PATH_LEN_MIN = 9.0             -- 轨迹最短长度 (m)
local PATH_LEN_MULT = 4.5            -- 轨迹长度 = max(PATH_LEN_MIN, PATH_LEN_MULT × 半车长)
local RED_HALF_WIDTH = 0.25          -- 对侧轮迹（红色）的半宽 (m)

-- 手动缩放：右侧滑块控制相机离地高度
--   0%   = 低机位（理想机位 H0 再降一半）
--   50%  = 离地 4.2 m
--   100% = 离地 5.2 m（默认停在这里，也是硬上限）
local ZOOM_GROUND_MID = 4.2
local ZOOM_GROUND_MAX = 5.2
local ZOOM_MIN = 0.5          -- 仅用于 push 给 UI 的 mult 参考值
local ZOOM_MAX = 1.8

-- 遮挡规避调参
local CLEAR_MARGIN = 0.16            -- 相机与障碍物下沿之间至少留的空隙 (m)
local ROOF_MARGIN = 0.30             -- 相机至少高于车顶这么多 (m)
local ROOF_TOP_PAD = 0.10            -- 标定用的「车顶平面」再抬这么一点，保证不超过 1/3
local SENSE_INTERVAL = 0.10          -- 探测射线的刷新间隔 (s)
local SMOOTH_DOWN = 0.10             -- 相机被压低时的时间常数（要快，防糊屏）
local SMOOTH_UP = 0.30               -- 相机回升时的时间常数（防抖，同时让缩放条跟手）

local im = ui_imgui
local active = false
local rect = { x = 120, y = 120, w = 260, h = 460 }
local view = nil
local steer = 0
local zoomZ = 0.8                    -- 缩放滑块 0..1（默认 0.8 = 80% = 离地 4.8 m）
local gear = 'N'
local gearIdx = 0
local pathEnabled = true
local prevMirrors = nil
local stamp = 0
local ribbon = nil                   -- { segs = {...}, edges = {...}, poly = {...} }
local pathStampH = nil               -- 上次重建轨迹时的相机高度
local lastPathLog = 0
local lastZoomPushT, lastZoomPushH = 0, -1
local steerCal = math.rad(MAX_STEER_DEG)   -- 自校准后的「满舵前轮转角」(rad)
local calVehId, calFwd, lastCalT = nil, nil, nil
local calDist, calYaw, calPos, calStSum = 0, 0, nil, 0

-- 相机状态：place() 与 buildRibbon() 必须共用同一份，否则轨迹会和地面错位
local camState = {
  init = false,
  H = 0,                             -- 相机相对车体中心的高度 (m)
  z = 0, x = 0, y = 0,               -- 相机世界坐标
  fov = FOV_BASE,                    -- 垂直 fov (deg)
  tanV = TAN_BASE,                   -- tan(fov/2)
  up = nil, fwd = nil,               -- 车辆姿态，供相机与轨迹共用
}

local function logI(m) log('I', LOG, m) end
local function logE(m) log('E', LOG, m) end

local function playerVehicle()
  if not be or not be.getPlayerVehicle then return nil end
  return be:getPlayerVehicle(0)
end

-- 方向盘输入：优先直接读车辆电系（core_vehicleBridge，稳），UI 通道只是兜底。
-- 之前只用 UI 推过来的 steering_input，一旦那条通道没数据，轨迹就永远是直线，
-- 红色轮迹也会因为 steer≈0 而不画 —— 这就是「只看到蓝色」的原因。
local bridgeVehId, bridgeOk = nil, false

local function currentSteer(veh)
  local v = nil
  pcall(function()
    if not core_vehicleBridge or not core_vehicleBridge.getCachedVehicleData then return end
    local id = nil
    pcall(function() id = veh:getId() end)
    if not id then pcall(function() id = veh:getID() end) end
    if not id then return end
    if bridgeVehId ~= id then
      bridgeVehId = id
      pcall(function() core_vehicleBridge.registerValueChangeNotification(veh, 'steering_input') end)
    end
    v = core_vehicleBridge.getCachedVehicleData(id, 'steering_input')
  end)
  if type(v) == 'number' then
    bridgeOk = true
    return v
  end
  return steer
end

-- ------------------------------------------------------------------ 遮挡探测
-- 采样点用归一化坐标 (ku, kv)：ku 沿车身前进方向、kv 沿车身左侧，取值都在 [-1, 1]，
-- 对应世界偏移 u = ku*3*halfLen、v = kv*3*halfLen*aspect（即相机画面在地面上的覆盖范围）。
-- 判据推导（相机垂直向下，画面高 6*halfLen，故 tanV = 3*halfLen/H）：
--   某点在画幅内  <=>  |u| < d*tanV 且 |v| < d*tanV*aspect      （d = H - a）
--   代入 tanV 后两个条件都化成   H*(1 - k) < a,  k = max(|ku|, |kv|)
-- 其中 a 是障碍物下沿高出车体中心的高度。所以「看不见它」的上界是
--   H <= a / (1 - k)
-- 取所有采样点的最小值，就是这一帧允许的最大相机高度（无遮挡时就是理想高度）。
local PROBES = { { ku = 0, kv = 0 } }
local PROBE_K = { 0 }
do
  local rings = { 0.34, 0.68, 0.94 }
  local perRing = 8
  for _, r in ipairs(rings) do
    for i = 0, perRing - 1 do
      local ang = (i / perRing) * math.pi * 2
      local ku, kv = r * math.cos(ang), r * math.sin(ang)
      PROBES[#PROBES + 1] = { ku = ku, kv = kv }
      PROBE_K[#PROBE_K + 1] = math.max(math.abs(ku), math.abs(kv))
    end
  end
end

local probeZ = {}                    -- [i] = 障碍物下沿的世界 z（nil = 该方向没有遮挡）

local function probeObstructions(baseX, baseY, fwd, left, halfLen, aspect, roofZ)
  if type(castRayStatic) ~= 'function' then return false end
  local halfU = 3.0 * halfLen
  local halfV = halfU * aspect
  local maxDist = (3.0 * halfLen * 2.0) + 6.0    -- 探测高度上限：远高于正常机位
  local up = vec3(0, 0, 1)
  local z0 = roofZ + 0.10

  local ok = pcall(function()
    for i = 1, #PROBES do
      local p = PROBES[i]
      local u = p.ku * halfU
      local v = p.kv * halfV
      local origin = vec3(baseX + fwd.x * u + left.x * v,
                          baseY + fwd.y * u + left.y * v,
                          z0)
      local d = castRayStatic(origin, up, maxDist)
      if type(d) == 'number' and d >= 0 and d < maxDist - 1e-3 then
        probeZ[i] = z0 + d
      else
        probeZ[i] = nil
      end
    end
  end)
  return ok
end

local function idealHeight(halfLen)
  return 3.0 * halfLen / TAN_BASE
end

-- 缩放滑块 → 相机高度倍数（分段指数，保证滑块 50 永远是 1.0×）
--   0 .. 0.5 : 0.5× → 1.0×
--   0.5 .. 1 : 1.0× → 4.0×
local function zoomMul()
  if zoomZ <= 0.5 then
    return ZOOM_MIN * (1.0 / ZOOM_MIN) ^ (zoomZ / 0.5)
  end
  return (ZOOM_MAX) ^ ((zoomZ - 0.5) / 0.5)
end

-- 「不做防遮挡」的地图名单：这些图里相机固定在用户设定的高度，不自动下压。
-- 名字按子串匹配（level 名字见 core_levels.getLevelName(getMissionFilename())）。
-- 想给别的图也关掉，把名字加进来即可，例如 { 'kamuropark', 'utah' }。
local NO_DUCK_LEVELS = { 'kamuropark' }
local duckOn = true

local function refreshDuckMode()
  local name = ''
  pcall(function()
    if core_levels and core_levels.getLevelName and getMissionFilename then
      name = tostring(core_levels.getLevelName(getMissionFilename()) or '')
    end
  end)
  name = name:lower()
  local off = false
  for _, key in ipairs(NO_DUCK_LEVELS) do
    if name:find(key, 1, true) then off = true break end
  end
  duckOn = not off
  return duckOn
end

-- 目标相机高度（相对车体中心）：
--   默认 = idealHeight；拖动滑块按倍数缩放，仍被「天花板/遮挡」和「车顶」夹住。
-- 注意：fov 现在是固定的，所以「某个障碍物会不会进画面」的判据变成
--   深度 d = H − a 要小于「该点到画面边缘的等效深度」need 才看不见，
--   need = 3×半车长×k / tanV（k 是该采样点在画面里的归一化位置）。
local function allowedHeight(pos, halfLen, halfH, tanV)
  local h0 = idealHeight(halfLen)
  local roofTop = halfH + ROOF_TOP_PAD
  local floorH = roofTop + ROOF_MARGIN

  -- 滑块 → 离地高度（分段线性，口径与标题栏读数一致）：
  --   0%   = 理想机位 H0 再降一半（保持低机位的放大效果）
  --   50%  = 离地 4.2 m
  --   100% = 离地 5.2 m（上限）
  local gLow = 0.5 * h0 + halfH
  if gLow > ZOOM_GROUND_MID - 0.2 then gLow = ZOOM_GROUND_MID - 0.2 end   -- 长车保护
  local gHeight
  if zoomZ <= 0.5 then
    gHeight = gLow + (ZOOM_GROUND_MID - gLow) * (zoomZ / 0.5)
  else
    gHeight = ZOOM_GROUND_MID + (ZOOM_GROUND_MAX - ZOOM_GROUND_MID) * ((zoomZ - 0.5) / 0.5)
  end
  local want = gHeight - halfH
  if want > ZOOM_GROUND_MAX - halfH then want = ZOOM_GROUND_MAX - halfH end
  if want < floorH then want = floorH end

  -- 关闭防遮挡的地图：只按滑块高度，不理会天花板
  if not duckOn then return want end

  local lim = ZOOM_GROUND_MAX - halfH   -- 硬上限：任何情况下都不超过这个高度
  local kScale = 3.0 * halfLen / math.max(0.2, tanV)
  for i = 1, #PROBES do
    local zAbs = probeZ[i]
    if zAbs then
      local k = PROBE_K[i]
      if k < 0.96 then
        local a = zAbs - pos.z
        local h = a + kScale * k - CLEAR_MARGIN
        if h < lim then lim = h end
      end
    end
  end
  if want > lim then want = lim end
  if want < floorH then want = floorH end
  return want
end

-- ------------------------------------------------------------------ view
local function makeView(r)
  local ok, rv = pcall(function() return RenderViewManagerInstance:getOrCreateView(VIEW_NAME) end)
  if not ok or not rv then logE('getOrCreateView failed: ' .. tostring(rv)); return nil end
  pcall(function()
    rv.luaOwned = true
    rv.renderCubemap = false
    rv.renderEditorIcons = false
    rv.renderShadows = false
    rv.usePostEffects = true
    rv.namedTexTargetColor = VIEW_NAME
    -- 这个视图不要去渲染车辆后视镜：每个视图都会各自渲染一遍镜像，
    -- 会把主视角用的镜像纹理覆盖掉（表现为后视镜里出现莫名其妙的画面）。
    -- 注意：只用下面这个属性关镜像；不要写 settingsOverride + settingsOverrideEnabled，
    -- 那样会连主视角的镜像一起关掉（三个镜子全黑），实测有害。
    pcall(function() rv.vehicleMirrorsEnabled = false end)
    pcall(function() rv.settingsOverride = { vehicleMirrorsEnabled = false } end)
    rv.resolution = Point2I(r.w, r.h)
    rv.viewPort = RectI(0, 0, r.w, r.h)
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

local function place(v, pos, dir, upHint)
  if not v then return end
  pcall(function()
    local q = quatFromDir(dir, upHint)
    local mat = QuatF(q.x, q.y, q.z, q.w):getMatrix()
    mat:setPosition(pos)
    v.rv.cameraMatrix = mat
    v.rv.frustum = Frustum.construct(false, math.rad(camState.fov), v.w / v.h, 0.1, 2000)
    v.rv.fov = camState.fov
  end)
end

-- ------------------------------------------------------------------ vehicle
local function measure(veh)
  local halfLen, halfH, width = 2.3, 0.7, 0.95
  pcall(function()
    local he = veh:getSpawnWorldOOBB():getHalfExtents()
    if he then
      halfLen = math.max(1.0, tonumber(he.y) or 2.3)
      width   = math.max(0.4, tonumber(he.x) or 0.95)
      halfH   = math.max(0.3, tonumber(he.z) or 0.7)
    end
  end)
  return halfLen, halfH, width
end

-- ------------------------------------------------------------------ 真实轴距
-- 用车辆自己的轮轴节点量轴距 / 后轴位置，比「半车长 × 1.5」精确得多，
-- 转弯半径 R = 轴距 / tan(前轮转角) 才对得起真实车身。
local wheelGeo = { id = nil, wheelbase = nil, rearAxle = nil, frontAxle = nil, wheels = {}, stamp = 0 }

local function wheelGeometry(veh, pos, fwd, left, halfLen)
  local id = nil
  pcall(function() id = veh:getID() end)
  local now = os.clock()
  if wheelGeo.id == id and wheelGeo.wheelbase and (now - (wheelGeo.stamp or 0)) < 3.0 then
    return wheelGeo
  end
  wheelGeo.wheels = {}
  pcall(function()
    local n = veh:getWheelCount()
    if not n or n <= 0 then return end
    local aMin, aMax = nil, nil
    for i = 0, n - 1 do
      local nodes = veh:getWheelAxisNodes(i)
      if nodes and nodes[1] then
        local wp = vec3(veh:getNodePosition(nodes[1]))
        -- GE 里 getNodePosition 返回的是「车辆本地坐标」(X=右, Y=前, Z=上)，
        -- 不能再减世界坐标 —— v1.2.0 就是这里减错了，轴位置飞到几百米外，红条才会乱飞。
        local a, b = wp.y, -wp.x               -- 前向 / 左侧
        if math.abs(a) > halfLen * 2.0 or math.abs(b) > halfLen * 2.0 then
          -- 万一某个版本返回的是世界坐标：退回用世界差算
          local dx, dy = wp.x - pos.x, wp.y - pos.y
          a = dx * fwd.x + dy * fwd.y
          b = dx * left.x + dy * left.y
        end
        wheelGeo.wheels[#wheelGeo.wheels + 1] = { a = a, b = b }
        if not aMin or a < aMin then aMin = a end
        if not aMax or a > aMax then aMax = a end
      end
    end
    if aMin and aMax and (aMax - aMin) > 0.6 then
      wheelGeo.wheelbase = aMax - aMin
      wheelGeo.rearAxle = aMin          -- 后轴相对车心的前向坐标（一般是负值）
      wheelGeo.frontAxle = aMax
    end
  end)
  if not (wheelGeo.wheelbase and wheelGeo.wheelbase > 0.6) then
    -- 拿不到轮轴节点时的兜底：按普通轿车比例估
    wheelGeo.wheelbase = 1.22 * halfLen
    wheelGeo.rearAxle = -0.60 * halfLen
    wheelGeo.frontAxle = 0.62 * halfLen
    wheelGeo.wheels = {}
  end
  wheelGeo.id, wheelGeo.stamp = id, now
  return wheelGeo
end

local function basis(veh)
  local ok, pos, fwd, upRaw = pcall(function()
    return veh:getPosition(),
           vec3(veh:getDirectionVector()):normalized(),
           vec3(veh:getDirectionVectorUp()):normalized()
  end)
  if not ok or not pos or not fwd then return nil end
  local up = upRaw
  if not up or up:length() < 1e-5 then up = vec3(0, 0, 1) end
  up = up:normalized()
  local left = up:cross(fwd)
  if left:length() < 1e-5 then left = vec3(1, 0, 0) end
  left = left:normalized()
  up = fwd:cross(left):normalized()
  return pos, fwd, up, left
end

-- ------------------------------------------------------------------ path
local function gearIsReverse(g, idx)
  if type(g) == 'string' then
    local s = g:upper()
    if s == 'R' or s == 'REV' then return true end
  end
  return (idx or 0) < 0
end

local function gearIsNeutral(g, idx)
  if type(g) == 'string' then
    local s = g:upper()
    if s == 'R' or s == 'REV' or s == 'D' or s == 'M' or s == 'S' then return false end
    if s == 'N' or s == 'P' then return true end
    if s ~= '' then return false end          -- 例如 "1".."6"
  end
  return (idx or 0) == 0
end

local function buildRibbon(veh, pos, fwd, left, halfLen, halfH, width, baseX, baseY)
  if not pathEnabled or gearIsNeutral(gear, gearIdx) then ribbon = nil return end
  local backwards = gearIsReverse(gear, gearIdx)
  local dirSign = backwards and -1 or 1          -- 前进 +1 / 倒退 -1
  local st = currentSteer(veh)                   -- 优先车辆电系，UI 通道兜底
  local turnSign = (st > 0) and -1 or 1          -- 方向修正：左打 -1 / 右打 +1

  -- 相机参数：与 place() 用的是同一份 camState，保证轨迹贴合地面
  local camPos = vec3(camState.x, camState.y, camState.z)

  local aspect = (view and view.h and view.h > 0) and (view.w / view.h) or 0.6
  local halfV = camState.tanV
  local halfHf = halfV * aspect

  local f = camState.up and -camState.up or vec3(0, 0, -1)
  local upH = camState.fwd or vec3(fwd.x, fwd.y, 0)
  if upH:length() < 1e-5 then upH = vec3(0, 1, 0) end
  upH = upH:normalized()
  local r = f:cross(upH)
  if r:length() < 1e-5 then r = vec3(1, 0, 0) end
  r = r:normalized()
  local u = r:cross(f):normalized()

  local function project(x, y, z)
    local vx, vy, vz = x - camPos.x, y - camPos.y, z - camPos.z
    local depth = vx * f.x + vy * f.y + vz * f.z
    if depth < 0.1 then return nil end
    local sx = (vx * r.x + vy * r.y + vz * r.z) / (depth * halfHf)
    local sy = (vx * u.x + vy * u.y + vz * u.z) / (depth * halfV)
    return (sx * 0.5 + 0.5), (0.5 - sy * 0.5)
  end

  -- 以「保险杠中点」为起点、沿车辆朝向为切线画圆弧：
  --   x 轴 = 行驶方向（前进 +车头 / 倒退 -车头），y 轴 = 车身左侧
  --   P(s) = (R sin(s/R), turnSign * R (1 - cos(s/R)))
  -- 半径按真实车身算：R = 轴距 / tan(前轮转角)，
  -- 轴距取自车辆自己的轮轴节点（不是「半车长 × 1.5」这种估值）。
  local geo = wheelGeometry(veh, pos, fwd, left, halfLen)
  local wheelbase = geo.wheelbase

  -- ---- 自校准：用实测「走过的弧长 / 转过的角度」反推真实转弯半径 ----
  -- 每台车满舵角不一样（30°~40°），输入也换不成轮角；
  -- 用一段时间的积分（弧长 Σv·dt / 转角 Σ|Δyaw|）算出真实的 R，
  -- 再折回 δ = atan(轴距/R) 与满舵角。积分窗口抗噪，低速倒车也能学。
  -- 注意：倒挡和前进的半径在运动学上是同一个（后轮不转向，转向中心永远在后轴线上），
  -- 所以这里不区分挡位，学到的就是这台车真正能做到的半径。
  do
    local id = nil
    pcall(function() id = veh:getID() end)
    if calVehId ~= id then
      steerCal = math.rad(MAX_STEER_DEG)
      calFwd, calDist, calYaw, calPos, calStSum = nil, 0, 0, nil, 0
      calVehId = id
    end

    local nowT = os.clock()
    local dtc = nowT - (lastCalT or nowT)
    lastCalT = nowT
    if not calFwd then calFwd = { x = fwd.x, y = fwd.y } end
    if not calPos then calPos = { x = pos.x, y = pos.y } end
    -- 用「车体位置的实际位移」当弧长，不依赖 getVelocity（那个调用一旦失败就永远学不到东西）
    local dxp = pos.x - calPos.x
    local dyp = pos.y - calPos.y
    calPos.x, calPos.y = pos.x, pos.y
    local ds = math.sqrt(dxp * dxp + dyp * dyp)
    if dtc > 1e-3 and dtc < 0.5 and ds < 2.0 then
      local crs = calFwd.x * fwd.y - calFwd.y * fwd.x
      local dtt = calFwd.x * fwd.x + calFwd.y * fwd.y
      local dYaw = math.atan2(crs, dtt)
      local vv = ds / dtc
      if math.abs(st) > 0.2 and vv > 0.2 and vv < 30 then
        calDist = calDist + ds
        calYaw = calYaw + math.abs(dYaw)
        calStSum = calStSum + math.abs(st) * ds     -- 按弧长加权的转向值
        if calYaw > 0.10 and calDist > 0.4 then
          local Rm = calDist / calYaw
          -- 质心走的圆比后轴大：R_后轴 = √(R_质心² − a²)
          local aCoM = math.abs(geo.rearAxle or 1.4)
          local Raxle = math.sqrt(math.max(1.0, Rm * Rm - aCoM * aCoM))
          if Raxle > 1.2 and Raxle < 200 then
            -- 用窗口内「按弧长加权平均」的转向值，而不是窗口末尾那一帧的瞬时值：
            -- 打方向的过程里 |st| 一直在变，用瞬时值会系统性地把满舵角估偏。
            local stAvg = calStSum / math.max(0.01, calDist)
            if stAvg < 0.2 then stAvg = 0.2 end
            local target = math.atan(wheelbase / Raxle) / stAvg
            if target > math.rad(10) and target < math.rad(50) then
              -- 注意：这里每个「窗口」才执行一次，所以更新率必须是固定比例，
              -- 不能再用 1-exp(-dt/tau)——dt 是单帧时间(0.016s)，算出来只有 2.6%，
              -- 等于永远学不到（这就是前几版一直差那么多的真正原因）。
              steerCal = steerCal + (target - steerCal) * 0.35
              if steerCal < math.rad(10) then steerCal = math.rad(10) end
              if steerCal > math.rad(50) then steerCal = math.rad(50) end
            end
          end
          calDist, calYaw, calStSum = 0, 0, 0
        end
      else
        calDist, calYaw, calStSum = 0, 0, 0
      end
    end
    calFwd.x, calFwd.y = fwd.x, fwd.y
  end

  local delta = math.abs(st) * steerCal
  local Rturn = nil
  if delta > 0.02 then Rturn = wheelbase / math.tan(delta) end

  local startOff = halfLen + 0.35
  local sxWorld = baseX + fwd.x * (startOff * dirSign)
  local syWorld = baseY + fwd.y * (startOff * dirSign)

  local groundZ = pos.z - halfH + 0.05
  local N = 48
  local halfW = math.max(0.45, width)          -- 与车身同宽

  -- ---- 严格真实的车辆轨迹 ----
  -- 车体绕转向中心 C 做刚性旋转，所以「保险杠中点」这个车身点走的就是
  -- 以 C 为圆心、|S−C| 为半径的圆；D 为转向角位移，弧长 s = rS · D。
  -- 起点切线由真实运动方向决定（前进沿 +车头、倒退沿 −车头），
  -- 不再强行与车身轴线相切 —— 大角度时这正是车头/车尾甩出去的方向。
  local cxT, cyT, rS, rotSgn = nil, nil, nil, 1
  if Rturn and Rturn <= 2000 then
    cxT = baseX + fwd.x * geo.rearAxle + left.x * (turnSign * Rturn)
    cyT = baseY + fwd.y * geo.rearAxle + left.y * (turnSign * Rturn)
    local dx0, dy0 = sxWorld - cxT, syWorld - cyT
    rS = math.sqrt(dx0 * dx0 + dy0 * dy0)
    if rS > 0.2 then
      -- 让起点速度方向与行驶方向一致：v ∝ sgn · R90(S−C)
      local r90x, r90y = -dy0, dx0
      rotSgn = ((r90x * fwd.x + r90y * fwd.y) * dirSign) > 0 and 1 or -1
    else
      rS = nil
    end
  end

  local LEN = math.max(PATH_LEN_MIN, halfLen * PATH_LEN_MULT)
  -- 方向盘打满时曲率很大，再往下画就会绕回车身，这里把转角封在 100°
  if rS and (LEN / rS) > 1.75 then LEN = rS * 1.75 end

  local pts = {}
  if not rS then
    -- 直行（或没有轮轴数据）：沿车身轴线
    for i = 0, N do
      local sLen = LEN * i / N
      local wx = sxWorld + fwd.x * sLen * dirSign
      local wy = syWorld + fwd.y * sLen * dirSign
      local px, py = project(wx, wy, groundZ)
      if px then pts[#pts + 1] = { x = px * rect.w, y = py * rect.h } end
    end
  else
    local dx0, dy0 = sxWorld - cxT, syWorld - cyT
    for i = 0, N do
      local th = rotSgn * ((LEN * i / N) / rS)
      local c, s = math.cos(th), math.sin(th)
      local wx = cxT + dx0 * c - dy0 * s
      local wy = cyT + dx0 * s + dy0 * c
      local px, py = project(wx, wy, groundZ)
      if px then pts[#pts + 1] = { x = px * rect.w, y = py * rect.h } end
    end
  end

  if #pts < 2 then ribbon = nil return end

  -- 像素换算：按「地面」在该处的真实比例尺（轨迹本来就画在地面上）。
  -- fov 固定、机位可变，所以这个比例尺会随缩放自然变大变小 ——
  -- 于是蓝带宽度＝车身宽度（世界尺寸）在任意缩放下都成立，拉近时也不会变粗。
  local groundDepth = camPos.z - groundZ
  if groundDepth < 0.2 then groundDepth = 0.2 end
  local pxPerM = (rect.h * 0.5) / (groundDepth * halfV)
  local wpx = halfW * pxPerM

  -- ---- 最外侧那一条轮迹线（红色细线） ----
  -- 只画一根：先按挡位选保险杠（前进=车尾，倒挡=车头），再在这条保险杠上取一个角：
  --   前进 -> 转向同侧的角（左转左后 / 右转右后）
  --   倒挡 -> 离转向中心更远的那个角（和 v1.6.1 一致）
  -- 沿它转过 θmax 的圆弧画一条细红线；方向盘回正时不画。
  local redLines = {}
  if math.abs(st) > 0.03 and Rturn and Rturn < 2000 then
    local cx0 = baseX + fwd.x * geo.rearAxle + left.x * (turnSign * Rturn)
    local cy0 = baseY + fwd.y * geo.rearAxle + left.y * (turnSign * Rturn)
    -- 与蓝带同一个转向角位移（蓝带按 rS 转，红线也按 rS 转，两段弯才对得上）
    local thetaMax = (rS and (LEN / rS)) or (LEN / Rturn)
    local sgn = turnSign * dirSign
    local bw = width * 0.98                       -- 保险杠半宽
    local aEnd = (dirSign > 0) and -halfLen or halfLen   -- 前进看车尾，倒挡看车头
    -- 取哪个角：
    --   前进（dirSign>0）：转向同侧的角（左转左后、右转右后）—— v1.6.2 验证过是对的
    --   倒挡（dirSign<0）：沿用 v1.6.1 的算法，取车头两个角里离转向中心更远的那个
    local bSide
    if dirSign > 0 then
      bSide = turnSign * bw
    else
      local bestR2, bestB = -1, bw
      for _, b in ipairs({ bw, -bw }) do
        local bx = (baseX + fwd.x * aEnd + left.x * b) - cx0
        local by = (baseY + fwd.y * aEnd + left.y * b) - cy0
        local r2 = bx * bx + by * by
        if r2 > bestR2 then bestR2, bestB = r2, b end
      end
      bSide = bestB
    end
    local dx0 = (baseX + fwd.x * aEnd + left.x * bSide) - cx0
    local dy0 = (baseY + fwd.y * aEnd + left.y * bSide) - cy0

    -- 投影高度：
    --   前进 -> 车顶平面（贴着车身可见的角，验证过不会跑偏）
    --   倒挡 -> 保险杠高度（比车顶低，投影会往里收一点，正好贴着车头保险杠）
    -- 平面形状（以转向中心为圆心的圆弧）两种挡位完全一致，只是投影平面不同。
    local zRed
    if dirSign > 0 then
      zRed = pos.z + halfH
    else
      zRed = pos.z - halfH + 0.45
      if zRed < groundZ + 0.06 then zRed = groundZ + 0.06 end
    end

    local px, py
    for i = 0, N do
      local th = sgn * thetaMax * (i / N)
      local c, s = math.cos(th), math.sin(th)
      local wx = cx0 + dx0 * c - dy0 * s
      local wy = cy0 + dx0 * s + dy0 * c
      local sx, sy = project(wx, wy, zRed)
      if sx then
        local x1, y1 = sx * rect.w, sy * rect.h
        if px then redLines[#redLines + 1] = { x1 = px, y1 = py, x2 = x1, y2 = y1 } end
        px, py = x1, y1
      end
    end
  end

  local segs, edges = {}, {}
  for i = 2, #pts do
    local a, b = pts[i - 1], pts[i]
    local dx, dy = b.x - a.x, b.y - a.y
    local len = math.sqrt(dx * dx + dy * dy)
    if len > 1e-3 then
      local nx, ny = -dy / len, dx / len
      segs[#segs + 1] = {
        ax = a.x + nx * wpx, ay = a.y + ny * wpx,
        bx = b.x + nx * wpx, by = b.y + ny * wpx,
        cx = b.x - nx * wpx, cy = b.y - ny * wpx,
        dx2 = a.x - nx * wpx, dy2 = a.y - ny * wpx,
      }
      edges[#edges + 1] = { ax = a.x + nx * wpx, ay = a.y + ny * wpx, bx = b.x + nx * wpx, by = b.y + ny * wpx }
      edges[#edges + 1] = { ax = a.x - nx * wpx, ay = a.y - ny * wpx, bx = b.x - nx * wpx, by = b.y - ny * wpx }
    end
  end
  -- 车身在屏幕上的多边形（用于把轨迹画到车底下）
  local carPoly = nil
  do
    local dxU, dyU = fwd.x, fwd.y
    local halfWr = width
    local corners = {
      { baseX + dxU * halfLen + left.x * halfWr, baseY + dyU * halfLen + left.y * halfWr },
      { baseX + dxU * halfLen - left.x * halfWr, baseY + dyU * halfLen - left.y * halfWr },
      { baseX - dxU * halfLen - left.x * halfWr, baseY - dyU * halfLen - left.y * halfWr },
      { baseX - dxU * halfLen + left.x * halfWr, baseY - dyU * halfLen + left.y * halfWr },
    }
    local poly = {}
    -- 用「车顶高度」投影，得到比地面更大的车身占位（更贴合俯视图里的车身）
    local zPoly = pos.z + halfH
    for _, c in ipairs(corners) do
      local px, py = project(c[1], c[2], zPoly)
      if px then poly[#poly + 1] = { x = px * rect.w, y = py * rect.h } end
    end
    if #poly == 4 then
      -- 再向外放大 12%，把保险杠/后视镜等凸出部分也盖住
      local cx0, cy0 = 0, 0
      for _, q in ipairs(poly) do cx0 = cx0 + q.x; cy0 = cy0 + q.y end
      cx0, cy0 = cx0 / 4, cy0 / 4
      for _, q in ipairs(poly) do
        q.x = cx0 + (q.x - cx0) * 1.12
        q.y = cy0 + (q.y - cy0) * 1.12
      end
      carPoly = poly
    end
  end

  -- 注：红色细线现在直接用车身轮廓（carPoly）做遮罩，和蓝带一致 ——
  -- 线从车身轮廓边缘"冒出来"，视觉上和车贴合；之前给色块用的地面遮罩已不需要。
  ribbon = { segs = segs, edges = edges, poly = carPoly, redLines = redLines }

  -- 诊断日志：每 5 秒最多一条，能看出方向盘值、半径、红条数量、轮子节点数量
  do
    local t = os.clock()
    if t - lastPathLog > 2.0 then
      lastPathLog = t
      logI(string.format('path steer=%.3f src=%s cal=%.1fdeg R=%s red=%d wheels=%d rear=%.2f front=%.2f',
        st, bridgeOk and 'bridge' or 'ui', math.deg(steerCal),
        (Rturn and string.format('%.1f', Rturn)) or 'inf',
        #redLines, #geo.wheels, geo.rearAxle or -99, geo.frontAxle or -99))
    end
  end
end

-- ------------------------------------------------------------------ update
local senseTimer = 0
local lastLogT, lastLogH = 0, -1

local function updateCamera(dt, doSense)
  if not active or not view then return end
  local veh = playerVehicle()
  if not veh then return end
  local pos, fwd, up, left = basis(veh)
  if not pos then return end
  local halfLen, halfH, width = measure(veh)

  local baseX, baseY = pos.x, pos.y
  pcall(function()
    local c = veh:getSpawnWorldOOBB():getCenter()
    if c then baseX, baseY = c.x, c.y end
  end)

  local aspect = (view.h and view.h > 0) and (view.w / view.h) or 0.6

  -- 定期重新探测头顶空间（障碍物是静态的，没必要每帧都打射线）
  -- 关掉防遮挡的地图连射线都不打，省性能
  if doSense and duckOn then
    senseTimer = senseTimer - (dt or 0)
    if senseTimer <= 0 then
      senseTimer = SENSE_INTERVAL
      pcall(function()
        probeObstructions(baseX, baseY, fwd, left, halfLen, aspect, pos.z + halfH)
      end)
    end
  end

  -- 固定 fov：取「默认机位（H0）下让车长占视图 1/3」的那个角度。
  -- 缩放只改相机高度 H、fov 不变 —— 于是车、地面、轨迹一起等比放大/缩小。
  local dTop0 = idealHeight(halfLen) - (halfH + ROOF_TOP_PAD)
  if dTop0 < 0.3 then dTop0 = 0.3 end
  local tanV = 3.0 * halfLen / dTop0
  local fov = math.deg(2.0 * math.atan(tanV))
  if fov > 150 then fov = 150 end
  if fov < 50 then fov = 50 end
  tanV = math.tan(math.rad(fov) * 0.5)

  local target = allowedHeight(pos, halfLen, halfH, tanV)
  if not camState.init then
    camState.H = target
    camState.init = true
  else
    local tau = (target < camState.H) and SMOOTH_DOWN or SMOOTH_UP
    local step = math.max(0, dt or 0) / tau
    local a = 1 - math.exp(-step)
    if a > 1 then a = 1 end
    camState.H = camState.H + (target - camState.H) * a
  end

  local H = camState.H
  if not (H and H > 0.1) then H = idealHeight(halfLen); camState.H = H end

  camState.fov = fov
  camState.tanV = tanV
  camState.up = up
  camState.fwd = fwd
  local camCenter = vec3(baseX, baseY, pos.z)
  local camPos = camCenter + up * H
  camState.x, camState.y, camState.z = camPos.x, camPos.y, camPos.z

  -- 把「当前相机离地高度」推给 UI（拖动缩放条时显示数值用），限流约 15 Hz
  do
    local nowZ = os.clock()
    local hAbove = H + halfH
    if math.abs(hAbove - lastZoomPushH) > 0.02 and nowZ - lastZoomPushT > 0.06 then
      lastZoomPushT, lastZoomPushH = nowZ, hAbove
      pcall(function() guihooks.trigger('adasTopCamZoom', { h = hAbove, mult = zoomMul() }) end)
    end
  end

  -- 只在中英文日志里留一条可追溯记录（限流 2 秒），排查「镜头怎么突然躲了/没躲」
  do
    local now2 = os.clock()
    if now2 - lastLogT > 2.0 and math.abs(H - lastLogH) > 0.4 then
      lastLogT, lastLogH = now2, H
      logI(string.format('cam h=%.2fm fov=%.1fdeg (ideal %.2fm) halfLen=%.2f',
        H, fov, idealHeight(halfLen), halfLen))
    end
  end

  place(view, camPos, -up, fwd)

  -- 每帧重建轨迹（每个物理帧一次）：方向盘、车姿、相机都在变，
  -- 原来 40 ms 的节流会造成肉眼可见的滞后，这里不再节流。
  if doSense then
    local ok, err = pcall(function() buildRibbon(veh, pos, fwd, left, halfLen, halfH, width, baseX, baseY) end)
    if not ok then logE('path: ' .. tostring(err)); ribbon = nil end
  end
end

-- ------------------------------------------------------------------ draw
local function col(r, g, b, a)
  local R = math.floor(r * 255)
  local G = math.floor(g * 255)
  local B = math.floor(b * 255)
  local A = math.floor(a * 255)
  return A * 16777216 + B * 65536 + G * 256 + R
end

local function pointInPoly(px, py, poly)
  if not poly or #poly < 3 then return false end
  local inside = false
  local j = #poly
  for i = 1, #poly do
    local xi, yi = poly[i].x, poly[i].y
    local xj, yj = poly[j].x, poly[j].y
    local intersect = ((yi > py) ~= (yj > py))
      and (px < (xj - xi) * (py - yi) / ((yj - yi) == 0 and 1e-9 or (yj - yi)) + xi)
    if intersect then inside = not inside end
    j = i
  end
  return inside
end

local function onPreRender(dtReal)
  if not active or not im then return end
  -- 在渲染前才摆相机：避免我们的视图成为「最后一次设置相机」，
  -- 从而被车辆后视镜的 renderCameraToMaterial 复用（会把镜像画成我们的俯视图）。
  pcall(function() updateCamera(0, false) end)
  local ok, dl = pcall(function()
    if im.GetBackgroundDrawList1 then return im.GetBackgroundDrawList1() end
    if im.GetBackgroundDrawList then return im.GetBackgroundDrawList() end
  end)
  if not ok or not dl then return end

  local r = rect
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
            im.ImVec2(0, 0), im.ImVec2(1, 1), 0xFFFFFFFF)
        end)
      end
    end
  end

  pcall(function()
    if dl.PushClipRect then
      dl:PushClipRect(im.ImVec2(r.x, r.y), im.ImVec2(r.x + r.w, r.y + r.h), true)
    end
  end)

  if ribbon then
    local poly = ribbon.poly
    -- ---- 最外侧那条红色轨迹线 ----
    -- 画在车身高度、不做车身遮罩：整条完整可见，且起点始终贴着保险杠角。
    if ribbon.redLines then
      for _, l in ipairs(ribbon.redLines) do
        pcall(function()
          dl:AddLine(
            im.ImVec2(r.x + l.x1, r.y + l.y1),
            im.ImVec2(r.x + l.x2, r.y + l.y2),
            col(0.95, 0.12, 0.12, 0.95), 1.5)
        end)
      end
    end
    -- 蓝色半透明填充
    for _, s in ipairs(ribbon.segs) do
      local cx = (s.ax + s.bx + s.cx + s.dx2) * 0.25
      local cy = (s.ay + s.by + s.cy + s.dy2) * 0.25
      if not pointInPoly(cx, cy, poly) then
      pcall(function()
        dl:AddQuadFilled(
          im.ImVec2(r.x + s.ax, r.y + s.ay),
          im.ImVec2(r.x + s.bx, r.y + s.by),
          im.ImVec2(r.x + s.cx, r.y + s.cy),
          im.ImVec2(r.x + s.dx2, r.y + s.dy2),
          col(0.16, 0.52, 1.0, 0.38))
      end)
      end
    end
    -- 白色半透明描边
    for _, e in ipairs(ribbon.edges) do
      local ex = (e.ax + e.bx) * 0.5
      local ey = (e.ay + e.by) * 0.5
      if not pointInPoly(ex, ey, poly) then
      pcall(function()
        dl:AddLine(
          im.ImVec2(r.x + e.ax, r.y + e.ay),
          im.ImVec2(r.x + e.bx, r.y + e.by),
          col(1, 1, 1, 0.62), 2.0)
      end)
      end
    end
  end

  pcall(function() if dl.PopClipRect then dl:PopClipRect() end end)
end

-- ------------------------------------------------------------------ api
local extActive = false     -- 由倒车影像触发
local uiSeen = false        -- ADAS+ integration: surround app has reported a rect (avoid drawing at the default rect when the app is not placed in the UI)
local userActive = false    -- 默认关闭：主界面/日常驾驶完全不显示，只有 R 挡或快捷键才出来
-- 注意：不要在这里再声明 local active，否则会屏蔽文件顶部的 active，
-- 导致 onPreRender 里永远读到 false（画面空白）。

local function pushState()
  pcall(function() guihooks.trigger('adasTopCamState', { active = active }) end)
end

local function startView()
  if not view then view = makeView(rect) end
  if not view then logE('startView: no view'); return false end
  sizeView(view, rect)
  active = true
  camState.init = false
  senseTimer = 0
  probeZ = {}
  -- 每次打开面板时确认一次：当前地图是否在「不做防遮挡」名单里
  refreshDuckMode()
  logI('duck=' .. (duckOn and 'on' or 'off'))
  updateCamera(1 / 60, true)
  return true
end

local function stopView()
  active = false
  dropView()
  ribbon = nil
end

local function refresh()
  local want = extActive or userActive -- original flow: external activation first, UI rect follows via pushState
  if want == active then
    pushState()
    return
  end
  if want then
    if startView() then
      logI('activated (ext=' .. tostring(extActive) .. ' user=' .. tostring(userActive) .. ')')
    end
  else
    stopView()
    logI('deactivated')
  end
  pushState()
end

function M.setExternalActive(b)
  local want = (b == true or b == 'true')
  -- 只动「外部触发」这一位，不碰 userActive：
  --   * 没手动开过面板时：R 挡亮 → extActive=true 亮；出 R 挡 → extActive=false 关；
  --   * 已经用快捷键开过面板（userActive=true）：进 R 挡不会改变它，
  --     出 R 挡后 extActive 归 false，但 userActive 还在 → 面板继续保持打开。
  extActive = want
  refresh()
  return active
end

function M.setUserActive(b)
  userActive = (b == true or b == 'true')
  if userActive then extActive = false end
  refresh()
  return active
end

function M.toggle()
  if extActive or userActive then
    extActive, userActive = false, false
  else
    userActive = true
  end
  refresh()
  logI('toggle -> ' .. tostring(active))
  return active
end

function M.setSteer(v)
  steer = tonumber(v) or 0
  if steer > 1 then steer = 1 elseif steer < -1 then steer = -1 end
end

-- 右侧缩放条：0..1 → 相机高度倍数 0.5..2.0（0.5 = 1.0×，即默认高度）
function M.setZoom(v)
  local z = tonumber(v)
  if not z then return zoomZ end
  if z < 0 then z = 0 elseif z > 1 then z = 1 end
  zoomZ = z
  return zoomZ
end

function M.setPathEnabled(b)
  pathEnabled = (b == true or b == 'true')
  if not pathEnabled then ribbon = nil end
end

function M.setGear(g, idx)
  gear = tostring(g or '')
  gearIdx = tonumber(idx) or 0
end

-- kept for the UI: report the panel rectangle
function M.show(x, y, w, h)
  uiSeen = true
  if x and y and w and h then
    rect = { x = math.floor(tonumber(x) or rect.x), y = math.floor(tonumber(y) or rect.y),
             w = math.max(64, math.floor(tonumber(w) or rect.w)),
             h = math.max(64, math.floor(tonumber(h) or rect.h)) }
    if view then sizeView(view, rect) end
    if active then updateCamera(1 / 60, true) end
  end
  if (extActive or userActive) and not active then
    startView()
    pushState()
  end
  return active
end

function M.hide()
  stopView()
  extActive, userActive = false, false
  uiSeen = false
  pushState()
  logI('hidden (view destroyed)')
  return true
end

function M.isActive()
  return active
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
  if active then updateCamera(dtReal or 0.016, true) end
end

M.onPreRender = onPreRender

function M.onExtensionLoaded()
  logI('loaded v' .. VERSION .. ' camera=adaptive(fov ' .. FOV_BASE .. '..' .. FOV_MAX .. ')')
  refreshDuckMode()
  logI('duck=' .. (duckOn and 'on' or 'off'))
  pcall(function() refresh() end)
end

return M
