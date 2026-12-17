'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const root = path.resolve(__dirname, '..');
const rendererFiles = [
  'ui/modules/apps/autopilot_vision/app.js',
  'ui/modules/apps/autopilot_vision/app.next.js'
];

function renderFixture(relativePath, status, renderOptions) {
  const options = renderOptions || {};
  const initialWidth = options.width == null ? 800 : options.width;
  const initialHeight = options.height == null ? 450 : options.height;
  const calls = {
    texts: [], strokes: [], fills: [], fillPaths: [], wheels: [], masks: [], drawImages: [],
    tintOperations: [], transforms: [], engineLua: [], trafficFrames: [],
    trafficRendererOptions: null, trafficDisposed: false
  };
  let currentPath = [];
  const stateStack = [];
  let frameCallback = null;
  let resizeObserverCallback = null;
  let directive = null;
  const gradient = { addColorStop() {} };
  function makeContext(surface) {
    const object = {surface, globalCompositeOperation: 'source-over', globalAlpha: 1};
    return new Proxy(object, {
      get(target, key) {
        if (Object.prototype.hasOwnProperty.call(target, key)) return target[key];
        if (key === 'createLinearGradient' || key === 'createRadialGradient') return () => gradient;
        if (key === 'beginPath') return () => { currentPath = []; };
        if (key === 'moveTo' || key === 'lineTo') return (x, y) => currentPath.push({x, y});
        if (key === 'ellipse') return (x, y, rx, ry) => {
          if (target.fillStyle === 'rgba(10,12,14,0.86)') calls.wheels.push({x, y, rx, ry});
        };
        if (key === 'drawImage') return (source, ...args) => calls.drawImages.push({
          surface: target.surface,
          source: source && (source._adasVehicleLayer || source.src || source._label),
          operation: target.globalCompositeOperation,
          alpha: target.globalAlpha,
          rect: args.slice(-4)
        });
        if (key === 'setTransform' || key === 'translate' || key === 'scale') return (...args) => {
          calls.transforms.push({surface: target.surface, method: key, args});
        };
        if (key === 'fillRect') return () => {
          if (target.surface === 'offscreen') calls.tintOperations.push({
            operation: target.globalCompositeOperation,
            color: target.fillStyle,
            alpha: target.globalAlpha
          });
        };
        if (key === 'fill') return () => {
          if (target.globalCompositeOperation === 'destination-out') calls.masks.push(currentPath.slice());
          else {
            calls.fills.push(target.fillStyle);
            calls.fillPaths.push({surface: target.surface, style: target.fillStyle,
              path: currentPath.slice()});
          }
        };
        if (key === 'stroke') return () => calls.strokes.push({
          style: target.strokeStyle,
          path: currentPath.slice()
        });
        if (key === 'save') return () => stateStack.push({
          fillStyle: target.fillStyle,
          strokeStyle: target.strokeStyle,
          lineWidth: target.lineWidth,
          lineJoin: target.lineJoin,
          globalCompositeOperation: target.globalCompositeOperation,
          globalAlpha: target.globalAlpha
        });
        if (key === 'restore') return () => Object.assign(target, stateStack.pop() || {});
        if (key === 'fillText') return (text, x, y) => calls.texts.push({text: String(text), x, y});
        return () => {};
      },
      set(target, key, value) {
        target[key] = value;
        return true;
      }
    });
  }
  const context = makeContext('main');
  function makeCanvas(surface) {
    return {
      width: surface === 'main' ? 800 : 0,
      height: surface === 'main' ? 450 : 0,
      clientWidth: surface === 'main' ? 800 : 0,
      clientHeight: surface === 'main' ? 450 : 0,
      _adasVehicleLayer: surface === 'offscreen' ? 'tinted-body' : undefined,
      getContext: () => surface === 'main' ? context : makeContext('offscreen')
    };
  }
  const canvas = {
    clientWidth: initialWidth,
    clientHeight: initialHeight,
    width: initialWidth,
    height: initialHeight,
    getContext: () => context,
    getBoundingClientRect() {
      return {
        left: options.left || 0,
        top: options.top || 0,
        width: this.clientWidth,
        height: this.clientHeight
      };
    }
  };
  const listeners = {};
  const timeouts = [];
  const windowObject = {
    devicePixelRatio: options.dpr == null ? 1 : options.dpr,
    performance: {now: () => 500},
    ResizeObserver: function (callback) {
      resizeObserverCallback = callback;
      this.observe = () => {};
      this.disconnect = () => {};
    },
    requestAnimationFrame(callback) { frameCallback = callback; return 1; },
    cancelAnimationFrame() {},
    addEventListener(name, callback) { listeners[name] = callback; },
    removeEventListener(name, callback) {
      if (listeners[name] === callback) delete listeners[name];
    }
  };
  if (relativePath.endsWith('/app.js')) {
    windowObject.ADASTrafficRendererFactory = rendererOptions => {
      calls.trafficRendererOptions = rendererOptions;
      const trafficCanvas = {_adasVehicleLayer: 'three-traffic-models'};
      return {
        canvas: trafficCanvas,
        render(vehicles, dpr) {
          calls.trafficFrames.push({
            vehicles: vehicles.map(vehicle => Object.assign({}, vehicle)),
            dpr
          });
          return vehicles.length > 0;
        },
        dispose() { calls.trafficDisposed = true; }
      };
    };
  }
  let timerId = 0;
  const sandbox = {
    angular: {
      module() {
        return {directive(_name, definition) { directive = definition[0](); }};
      }
    },
    window: windowObject,
    document: {createElement: () => makeCanvas('offscreen')},
    Image: function TestImage() {
      this.complete = false;
      this.naturalWidth = 0;
      this.naturalHeight = 0;
      this.width = 0;
      this.height = 0;
    },
    bngApi: {engineLua(source, callback) {
      calls.engineLua.push(source);
      if (typeof callback !== 'function') return;
      if (source.includes('getADASStatus ~= nil')) callback(true);
      else if (source.includes('getADASVisionRoadData()') && options.roads) {
        callback({roads: options.roads, count: options.roads.length,
          total: options.roads.length});
      }
    }},
    performance: windowObject.performance,
    setTimeout(callback, delay) {
      timeouts.push({callback, delay: delay || 0});
      return ++timerId;
    },
    clearTimeout() {},
    setInterval() { return ++timerId; },
    clearInterval() {},
    Date,
    console
  };
  Object.defineProperty(sandbox.Image.prototype, 'src', {
    get() { return this._src; },
    set(value) {
      this._src = value;
      this.complete = true;
      this.naturalWidth = 800;
      this.naturalHeight = 650;
      this.width = this.naturalWidth;
      this.height = this.naturalHeight;
    }
  });

  const source = fs.readFileSync(path.join(root, relativePath), 'utf8');
  vm.runInNewContext(source, sandbox, {filename: relativePath});
  const scope = {
    $on(name, callback) { listeners[name] = callback; return () => {}; }
  };
  directive.controller[directive.controller.length - 1](scope, {find: () => [canvas]});
  if (options.roads) {
    // Run the initial probe timer so the fixture roads reach the app exactly
    // like the bounded engine poll does in game.
    for (let drain = 0; drain < 10; drain++) {
      const idx = timeouts.findIndex(t => t.delay <= 250);
      if (idx < 0) break;
      timeouts.splice(idx, 1)[0].callback();
    }
  }
  assert.equal(typeof listeners.messageFromEngine, 'function', 'renderer registers engine status listener');
  listeners.messageFromEngine({}, status);
  assert.equal(typeof frameCallback, 'function', 'renderer schedules canvas frame');
  function drawNextFrame(now) {
    const callback = frameCallback;
    frameCallback = null;
    if (callback) callback(now);
  }
  drawNextFrame(1000);
  if (options.resizeTo) {
    canvas.clientWidth = options.resizeTo.width;
    canvas.clientHeight = options.resizeTo.height;
    if (options.resizeTo.dpr != null) windowObject.devicePixelRatio = options.resizeTo.dpr;
    if (resizeObserverCallback) resizeObserverCallback();
    else if (listeners.resize) listeners.resize();
    drawNextFrame(1040);
  }
  calls.canvas = canvas;
  return calls;
}

const pose = {x: 0, y: 0, z: 0, gz: 0, fx: 0, fy: 1};
const lane = [{x: 0, y: 5, z: 0}, {x: 0, y: 15, z: 0}, {x: 0, y: 35, z: 0}];
function assertWhiteTrafficPaint(calls, label) {
  const paints = calls.fills.map(String).filter(style => /^rgb\(/.test(style));
  assert.ok(paints.length > 0, `${label} draws traffic body paint`);
  assert.ok(paints.every(style => {
    const channels = style.match(/\d+/g).map(Number);
    return channels.length === 3 && channels[0] === channels[1] && channels[1] === channels[2];
  }), `${label} uses neutral white/gray shading instead of vehicle paint colors`);
  assert.ok(paints.some(style => Number(style.match(/\d+/g)[0]) >= 240),
    `${label} includes a bright white body surface`);
}
for (const file of rendererFiles) {
  const currentApp = file.endsWith('/app.js');
  const calls = renderFixture(file, {
    vision_pose: pose,
    vision_lane_world: lane,
    lane_width: 3.5,
    // Deliberately non-zero legacy offsets: lane guides must stay on the
    // selected world path rather than mixing in the road-centred frame.
    vision_lane_base_offset: 4.125,
    lane_offsets: [-1.75, 1.75, 5.25],
    road_left_edge: -3.5,
    road_right_edge: 7,
    vision_traffic_lights_world: [
      {x: 8, y: 30, z: 0, r: 1, g: 0, b: 0, state: 'red'}
    ],
    autopilot_signal_world: {x: 0, y: 45, z: 0},
    autopilot_signal_rel: {x: 0, y: 45, z: 0},
    autopilot_signal_state: 'redTrafficLight',
    autopilot_signal_kind: 'stop',
    autopilot_signal_stopdist: 42,
    speed_limit: '50',
    speed_limit_source: 'map',
    autopilot_active: true,
    ego_len: 4.5,
    ego_wid: 1.9,
    ego_hei: 1.5
  });

  const texts = calls.texts.map(call => call.text);
  assert.ok(texts.includes('RED'), `${file} labels detected red signals with their state`);
  assert.ok(texts.includes('42 m'), `${file} shows the signal distance`);
  assert.ok(texts.some(text => text.includes('RED') && text.includes('42 m')),
    `${file} keeps the current signal state and distance visible in the HUD`);
  assert.ok(texts.includes('50'), `${file} restores the speed-limit sign`);
  assert.ok(texts.includes('LIMIT'), `${file} labels the speed-limit sign`);
  assert.ok(texts.includes('MAP'), `${file} shows the speed-limit source`);
  if (currentApp) {
    assert.equal(calls.wheels.length, 0, `${file} does not paint geometric wheels over the ego sprite`);
  } else {
    assert.equal(calls.wheels.length, 4, `${file} draws four restrained tires on the legacy renderer`);
    assert.ok(calls.wheels.every(wheel => wheel.rx <= wheel.ry * 0.4),
      `${file} keeps legacy rear-view tire ellipses narrow instead of letting them glitch out past the body`);
  }

  const guides = calls.strokes.filter(call => call.style === 'rgba(114,160,205,0.38)' && call.path.length >= 2);
  assert.ok(guides.length > 0, `${file} draws guides only from the selected lane world path`);
  const expectedLeftEdge = 400 - (3.5 / 2) * (1150 / (34 + 5));
  assert.ok(Math.abs(guides[0].path[0].x - expectedLeftEdge) < 1,
    `${file} ignores road-centred offsets when projecting the selected lane guides`);
  assert.equal(calls.strokes.some(call => /211,178,76|222,224,225|198,200,202/.test(call.style || '')), false,
    `${file} does not fabricate yellow/white painted markings from lane-count guesses`);

  const stopCalls = renderFixture(file, {
    vision_pose: pose,
    autopilot_signal_world: {x: 0, y: 25, z: 0},
    autopilot_signal_state: 'basicStop',
    autopilot_signal_kind: 'briefStop',
    autopilot_signal_stopdist: 20,
    speed_limit: null
  });
  assert.ok(stopCalls.texts.some(call => call.text === 'STOP'),
    `${file} restores the detected stop-sign fixture`);

  const egoLowBeam = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights_on: true, ego_lights: 1, ego_lowbeam: 1, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 0
  });
  if (currentApp) {
    assert.ok(egoLowBeam.drawImages.some(call => call.surface === 'main'
      && String(call.source).includes('fsd_svetla_rozsvicena.png')),
    `${file} overlays the supplied rear-light PNG when running lights are on`);
    assert.ok(egoLowBeam.drawImages.some(call => call.surface === 'main'
      && String(call.source).includes('fsd_svetla_rozsvicena_predni.png')),
    `${file} overlays the supplied front-light PNG when running lights are on`);
  } else {
    assert.ok(egoLowBeam.strokes.some(call => call.style === '#b62a25'),
      `${file} lights the ego rear lamps from the low-beam electrics state`);
    assert.ok(egoLowBeam.fills.includes('#e3e4d7'),
      `${file} lights the ego front lamps from the low-beam electrics state`);
  }

  const egoLightsOff = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights_on: false, ego_lights: 0, ego_lowbeam: 0, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 0
  });
  if (currentApp) {
    assert.equal(egoLightsOff.drawImages.some(call => call.surface === 'main'
      && String(call.source).includes('fsd_svetla_rozsvicena')), false,
    `${file} omits the rear-light PNG when the electrics say the lights are off`);
  } else {
    assert.equal(egoLightsOff.strokes.some(call => call.style === '#b62a25' || call.style === '#ff4337'), false,
      `${file} leaves ego rear lights unlit when the electrics say they are off`);
    assert.equal(egoLightsOff.fills.some(style => style === '#e3e4d7' || style === '#fff2c2'), false,
      `${file} leaves ego headlamps unlit when the electrics say they are off`);
  }

  const egoHighBeam = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights_on: true, ego_lights: 2, ego_lowbeam: 0, ego_highbeam: 1,
    ego_brake: 0, ego_brakelights: 0
  });
  if (currentApp) {
    assert.ok(egoHighBeam.drawImages.some(call => call.surface === 'main'
      && String(call.source).includes('fsd_svetla_rozsvicena')),
    `${file} shows the supplied front and rear lamps while the vehicle lighting is active`);
  } else {
    assert.ok(egoHighBeam.fills.includes('#fff2c2'),
      `${file} distinguishes high beams from low beams`);
  }

  const egoBrake = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights_on: false, ego_lights: 0, ego_lowbeam: 0, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 1
  });
  if (currentApp) {
    assert.equal(egoBrake.drawImages.some(call => call.surface === 'main'
      && String(call.source).includes('fsd_svetla_rozsvicena')), false,
    `${file} keeps the layer off when lights_state is off, even if brake-light fields disagree`);
  } else {
    assert.ok(egoBrake.strokes.some(call => call.style === '#ff4337'),
      `${file} uses the actual brake-light electrics value even when the pedal field is zero`);
  }

  const oncoming = renderFixture(file, {
    vision_pose: pose,
    ego_color: {r: 255, g: 255, b: 255},
    vision_vehicle_layer_active: false,
    nearby_vehicles: [{id: 'oncoming', x: 0, y: 24, z: 0,
      heading: -1, hl: 0, len: 4.5, wid: 1.9, hei: 1.5,
      color: {r: 170, g: 175, b: 180}, lights: true, brake: false}]
  });
  if (currentApp) {
    assert.equal(oncoming.wheels.length, 0,
      `${file} no longer paints 2D geometric cars`);
    const trafficFrame = oncoming.trafficFrames[oncoming.trafficFrames.length - 1];
    assert.equal(trafficFrame.vehicles.length, 1,
      `${file} sends detected traffic to the 3D model renderer`);
    assert.equal(trafficFrame.vehicles[0].id, 'oncoming',
      `${file} keeps the live vehicle id on the 3D model instance`);
    assert.ok(Math.abs(trafficFrame.vehicles[0].angle - Math.PI) < 1e-9,
      `${file} rotates the 3D model to face oncoming traffic`);
    assert.equal(trafficFrame.vehicles[0].x, 0,
      `${file} positions the 3D model at the vehicle's lateral offset`);
    assert.equal(trafficFrame.vehicles[0].y, 24,
      `${file} positions the 3D model at the vehicle's forward distance`);
    assert.equal(trafficFrame.vehicles[0].len, 4.5,
      `${file} scales the 3D model from live vehicle dimensions`);
    assert.equal(trafficFrame.vehicles[0].kind, 'car',
      `${file} keeps the passenger-car mesh when a vehicle has no BeamNG category`);
    assert.equal(Object.prototype.hasOwnProperty.call(trafficFrame.vehicles[0], 'color'), false,
      `${file} does not pass the game's paint color into 3D traffic rendering`);
    const categorized = renderFixture(file, {
      vision_pose: pose,
      nearby_vehicles: [{id: 'citybus', x: 2, y: 30, z: 1.6,
        heading: 1, hl: 0, len: 12, wid: 2.5, hei: 3.2, kind: 'bus'}]
    });
    const busFrame = categorized.trafficFrames[categorized.trafficFrames.length - 1];
    assert.equal(busFrame.vehicles[0].kind, 'bus',
      `${file} forwards the BeamNG vehicle category to the mesh renderer`);
    assert.equal(busFrame.vehicles[0].len, 12,
      `${file} keeps a bus-length vehicle at its real size`);
  } else {
    assert.ok(oncoming.fills.includes('#e3e4d7'),
      `${file} keeps front lights on for oncoming traffic vehicles`);
    assertWhiteTrafficPaint(oncoming, file);
  }

  const sameLevelTraffic = {
    vision_pose: {x: 0, y: 0, z: 8.8, gz: 8, fx: 1, fy: 0},
    ego_color: {r: 255, g: 255, b: 255},
    vision_lane_world: [{x: 0, y: 0, z: 8}, {x: 100, y: 0, z: 8}],
    nearby_vehicles: [{id: 'crossing-on-bridge', x: 0, y: 20, z: 8.75,
      heading: 0, hl: 1, len: 4.5, wid: 1.9, hei: 1.5}]
  };
  const sameLevelOnly = renderFixture(file, sameLevelTraffic);
  const bridgeAndUnderpass = renderFixture(file, {
    ...sameLevelTraffic,
    nearby_vehicles: sameLevelTraffic.nearby_vehicles.concat([
      {id: 'under-bridge', x: 0, y: 20, z: 0.75,
        heading: 0, hl: 1, len: 4.5, wid: 1.9, hei: 1.5}
    ])
  });
  if (currentApp) {
    const sameLevelFrame = sameLevelOnly.trafficFrames[sameLevelOnly.trafficFrames.length - 1];
    const filteredFrame = bridgeAndUnderpass.trafficFrames[bridgeAndUnderpass.trafficFrames.length - 1];
    assert.equal(sameLevelFrame.vehicles.length, 1,
      `${file} keeps same-level crossing traffic visible in 3D`);
    assert.ok(Math.abs(sameLevelFrame.vehicles[0].angle - Math.PI / 2) < 1e-9,
      `${file} rotates a crossing vehicle to its live perpendicular heading`);
    assert.equal(filteredFrame.vehicles.length, sameLevelFrame.vehicles.length,
      `${file} omits an underpass model even when it shares the bridge's x/y position`);
  } else {
    assert.equal(bridgeAndUnderpass.wheels.length, sameLevelOnly.wheels.length,
      `${file} omits an underpass vehicle even when it shares the bridge's x/y position`);
  }
}

function mainVehicleLayers(calls) {
  return calls.drawImages.filter(call => call.surface === 'main').map(call => {
    const source = String(call.source || '');
    if (source === 'three-traffic-models') return null;
    if (source.includes('fsd_white_sedan_transparent.png')) return 'base';
    if (source.includes('fsd_svetla_rozsvicena_predni.png')) return 'frontLights';
    if (source.includes('fsd_svetla_rozsvicena.png')) return 'rearLights';
    if (source === 'tinted-body') return 'body';
    return source;
  }).filter(Boolean);
}

function lastTransform(calls, method) {
  const matches = calls.transforms.filter(call => call.surface === 'main' && call.method === method);
  return matches[matches.length - 1];
}

function assertContainedScene(calls, width, height, label) {
  const transform = lastTransform(calls, 'scale');
  assert.ok(transform, `${label} applies a scene scale`);
  const scale = Math.min(width / 800, height / 450);
  assert.ok(Math.abs(transform.args[0] - scale) < 1e-9,
    `${label} uses a stable contain scale for the full 16:9 scene`);
  assert.ok((width - 800 * scale) / 2 >= -1e-9,
    `${label} does not crop the scene horizontally`);
  assert.ok((height - 450 * scale) / 2 >= -1e-9,
    `${label} does not crop the scene vertically`);
}

const egoUnlitSprite = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  ego_len: 4.5, ego_wid: 1.9,
  ego_color: {r: 34, g: 128, b: 210},
  ego_lights_on: false, ego_lights: 0, ego_lowbeam: 0, ego_highbeam: 0,
  ego_brake: 1, ego_brakelights: 0
});
assert.deepEqual(mainVehicleLayers(egoUnlitSprite), ['base', 'body'],
  'ego is drawn from the white base and paint-tinted body only; a brake pedal alone does not fake tail lights');
const multiplyOverlay = egoUnlitSprite.tintOperations.find(call => call.operation === 'multiply');
assert.ok(multiplyOverlay, 'the body paint uses Canvas Multiply compositing');
assert.equal(multiplyOverlay.color, 'rgb(34,128,210)', 'the Multiply overlay uses the actual vehicle paint color');
assert.equal(multiplyOverlay.alpha, 1, 'the body Color Overlay uses 100% opacity');
const egoLitSprite = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  ego_len: 4.5, ego_wid: 1.9,
  ego_color: {r: 0.2, g: 0.4, b: 0.8},
  ego_lights_on: true, ego_lowbeam: 1, ego_lights: 0, ego_brakelights: 0
});
assert.deepEqual(mainVehicleLayers(egoLitSprite), ['frontLights', 'base', 'rearLights', 'body'],
  'the ego layers are stacked front beam, white base, rear lights, then the Multiply-tinted body');
assert.equal(egoLitSprite.wheels.length, 0, 'the ego renderer never falls back to geometric car parts');
const litLayerRects = egoLitSprite.drawImages
  .filter(call => call.surface === 'main' && mainVehicleLayers({drawImages: [call]}).length)
  .map(call => call.rect);
assert.equal(new Set(litLayerRects.map(rect => JSON.stringify(rect))).size, 1,
  'all 800x650 ego PNG layers use the same destination rectangle');
const egoSpriteRect = egoLitSprite.drawImages.find(call => call.surface === 'main'
  && String(call.source).includes('fsd_white_sedan_transparent.png')).rect;
assert.ok(egoSpriteRect[1] >= 0 && egoSpriteRect[1] + egoSpriteRect[3] <= 450 - 6,
  'the full ego sprite stays inside the virtual canvas with a bottom safety margin');

const egoBooleanLights = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  ego_len: 4.5, ego_wid: 1.9,
  ego_lights_on: true, ego_lights: false, ego_lowbeam: false, ego_highbeam: false,
  ego_brakelights: false
});
assert.deepEqual(mainVehicleLayers(egoBooleanLights), ['frontLights', 'base', 'rearLights', 'body'],
  'the rear-light overlay uses the explicit normalized live-electrics flag');

const egoOffWithStaleLightFlags = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  ego_len: 4.5, ego_wid: 1.9,
  ego_lights_on: false, ego_lights: 2, ego_lowbeam: 1, ego_highbeam: 1,
  ego_brakelights: 1
});
assert.deepEqual(mainVehicleLayers(egoOffWithStaleLightFlags), ['base', 'body'],
  'an explicit off lights_state suppresses stale beam and brake-light flags');

const nativeVehicleLayer = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  vision_vehicle_layer_active: true,
  ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
  nearby_vehicles: [{id: 'nearby', x: 0, y: 24, z: 0,
    heading: 1, hl: 0, len: 4.5, wid: 1.9, hei: 1.5}]
});
assert.equal(nativeVehicleLayer.masks.length, 0,
  'the app does not reveal colored native vehicle meshes underneath its white traffic layer');
assert.equal(nativeVehicleLayer.wheels.length, 0,
  'the app does not draw any geometric fallback when stale native-layer status says active');
assert.equal(nativeVehicleLayer.trafficFrames[0].vehicles.length, 1,
  'the 3D renderer receives traffic regardless of the legacy native-layer flag');
assert.deepEqual(mainVehicleLayers(nativeVehicleLayer), ['base', 'body'],
  'the ego PNG stays on top of the composited 3D traffic layer');
const trafficImageIndex = nativeVehicleLayer.drawImages.findIndex(call =>
  call.source === 'three-traffic-models');
const egoImageIndex = nativeVehicleLayer.drawImages.findIndex(call =>
  String(call.source).includes('fsd_white_sedan_transparent.png'));
assert.ok(trafficImageIndex >= 0 && egoImageIndex > trafficImageIndex,
  '3D traffic is composited before the unchanged ego vehicle layers');

const levelFilteredSignals = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: {x: 0, y: 0, z: 8, gz: 8, fx: 1, fy: 0},
  vision_lane_world: [{x: 0, y: 0, z: 8}, {x: 120, y: 0, z: 8}],
  vision_traffic_lights_world: [
    {x: 30, y: 8, z: 8, dirx: 1, diry: 0, state: 'redTrafficLight'},
    {x: 40, y: 8, z: 0, dirx: 1, diry: 0, state: 'redTrafficLight'},
    {x: 50, y: 8, z: 8, dirx: -1, diry: 0, state: 'redTrafficLight'}
  ]
});
assert.equal(levelFilteredSignals.texts.filter(call => call.text === 'RED').length, 1,
  'the vision layer keeps only same-level signals facing the selected road direction');

const responsiveStatus = {
  vision_pose: pose,
  ego_len: 4.5, ego_wid: 1.9,
  ego_color: {r: 34, g: 128, b: 210}
};
for (const size of [
  {width: 540, height: 360, dpr: 1}, // narrow, previously cropped by cover scaling
  {width: 810, height: 450, dpr: 1}, // just below the former 1.9 aspect-ratio switch
  {width: 900, height: 450, dpr: 1}, // just above that switch
  {width: 360, height: 600, dpr: 1.5} // portrait
]) {
  const responsive = renderFixture('ui/modules/apps/autopilot_vision/app.js', responsiveStatus, size);
  assertContainedScene(responsive, size.width, size.height,
    `${size.width}x${size.height} responsive viewport`);
  const baseImage = responsive.drawImages.find(call => call.surface === 'main'
    && String(call.source).includes('fsd_white_sedan_transparent.png'));
  assert.ok(baseImage.rect[1] + baseImage.rect[3] <= 450 - 6,
    `${size.width}x${size.height} keeps the ego sprite clear of the canvas edge`);
}

const resizedRenderer = renderFixture('ui/modules/apps/autopilot_vision/app.js', responsiveStatus, {
  width: 800,
  height: 450,
  dpr: 1,
  resizeTo: {width: 540, height: 360, dpr: 2}
});
assertContainedScene(resizedRenderer, 540, 360, 'live resized viewport');
assert.equal(resizedRenderer.canvas.width, 1080,
  'a ResizeObserver update resizes the high-DPI canvas backing width');
assert.equal(resizedRenderer.canvas.height, 720,
  'a ResizeObserver update resizes the high-DPI canvas backing height');
assert.equal(resizedRenderer.trafficFrames[resizedRenderer.trafficFrames.length - 1].dpr, 2,
  'the 3D traffic renderer follows the resized high-DPI canvas');
assert.ok(resizedRenderer.engineLua.includes(
  'extensions.driver_assistance_angelo234.setAutopilotVisionViewRect(0,56,1080,608)'),
'a live resize immediately keeps the native vehicle layer fitted to the same 16:9 viewport');

const trafficRendererSource = fs.readFileSync(
  path.join(root, 'ui/modules/apps/autopilot_vision/traffic3d.js'), 'utf8');
const activeRendererSource = fs.readFileSync(
  path.join(root, 'ui/modules/apps/autopilot_vision/app.js'), 'utf8');
assert.doesNotMatch(activeRendererSource, /drawTrafficVehicleFallback/,
  'the active renderer has no polygon-car fallback');
assert.match(activeRendererSource, /trafficRenderer\.render\(vehicles, view\.dpr\)/,
  'the active renderer sends filtered vehicle poses into the software model renderer');
assert.match(trafficRendererSource, /assets\/ferrari\.glb/,
  'the Canvas2D renderer loads the repository Ferrari model locally');
assert.match(trafficRendererSource, /buildCategoryModels/,
  'trucks, buses and the other BeamNG categories have their own meshes');
assert.match(trafficRendererSource, /kind !== 'car' && categoryModels\[kind\]/,
  'only passenger cars keep the Ferrari mesh');
assert.match(activeRendererSource, /kind: v\.car\.kind \|\| 'car'/,
  'the app passes the detected vehicle category into the mesh renderer');
assert.match(trafficRendererSource, /DRACOLoader\.setDecoderPath/,
  'the 3D renderer configures the included local Draco decoder');
assert.match(trafficRendererSource, /if \(name === 'body'\) return ROLE\.BODY/,
  'the Ferrari body triangles receive neutral white shading');
assert.match(trafficRendererSource, /canvas\.getContext\('2d'\)/,
  'the 3D model is rendered through a WebGL-free Canvas2D context');
assert.doesNotMatch(trafficRendererSource, /WebGLRenderer|createTrafficContext/,
  'traffic rendering does not request a WebGL context that BeamNG CEF cannot create');
assert.doesNotMatch(activeRendererSource, /window\.WebGLRenderingContext|window\.WebGL2RenderingContext/,
  'the app loads traffic rendering even when CEF exposes no WebGL contexts');
assert.match(trafficRendererSource, /position\.getX\(sourceIndex\)/,
  'the renderer projects triangle geometry decoded from the Ferrari GLB');
assert.match(trafficRendererSource, /Math\.max\(size\.x, size\.y, size\.z\) \/ 48/,
  'the software renderer simplifies dense GLB meshes to a screen-appropriate level of detail');
assert.match(trafficRendererSource, /const cos = Math\.cos\(angle\), sin = Math\.sin\(angle\)/,
  'the 3D model projection follows each vehicle\'s live heading');
assert.match(trafficRendererSource, /settings\.horizon \+ \(settings\.cameraHeight - worldY0\) \* scale0/,
  'the software projection matches the existing Canvas camera centre');
const glbPath = path.join(root, 'ui/modules/apps/autopilot_vision/assets/ferrari.glb');
const glb = fs.readFileSync(glbPath);
assert.equal(glb.toString('ascii', 0, 4), 'glTF', 'the vendored vehicle asset is a valid GLB');
const jsonLength = glb.readUInt32LE(12);
const glbMetadata = JSON.parse(glb.toString('utf8', 20, 20 + jsonLength));
assert.ok(glbMetadata.extensionsRequired.includes('KHR_draco_mesh_compression'),
  'the local model retains its compressed mesh data and uses the vendored decoder');
for (const relativePath of [
  'ui/modules/apps/autopilot_vision/vendor/three.module.js',
  'ui/modules/apps/autopilot_vision/vendor/GLTFLoader.js',
  'ui/modules/apps/autopilot_vision/vendor/DRACOLoader.js',
  'ui/modules/apps/autopilot_vision/vendor/draco/draco_decoder.js',
  'ui/modules/apps/autopilot_vision/vendor/draco/draco_decoder.wasm',
  'ui/modules/apps/autopilot_vision/vendor/draco/draco_wasm_wrapper.js',
  'ui/modules/apps/autopilot_vision/assets/ferrari_ao.png'
]) {
  assert.ok(fs.existsSync(path.join(root, relativePath)),
    `the 3D renderer dependency exists locally: ${relativePath}`);
}

for (const file of rendererFiles) {
  const curvedCalls = renderFixture(file, {
    vision_pose: pose,
    vision_lane_world: lane,
    lane_width: 3.5,
    autopilot_active: true,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5
  }, {roads: [
    {id: 'n1|n2', n1: 'n1', n2: 'n2', x1: 0, y1: 20, z1: 0, x2: 0, y2: 40, z2: 0,
      r1: 3.5, r2: 3.5, d1: 1, d2: 2, drivability: 1},
    {id: 'n2|n3', n1: 'n2', n2: 'n3', x1: 0, y1: 40, z1: 0, x2: 5, y2: 60, z2: 0,
      r1: 3.5, r2: 3.5, d1: 2, d2: 2, drivability: 1},
    {id: 'n3|n4', n1: 'n3', n2: 'n4', x1: 5, y1: 60, z1: 0, x2: 15, y2: 80, z2: 0,
      r1: 3.5, r2: 3.5, d1: 2, d2: 1, drivability: 1},
  ]});
  const subdivided = curvedCalls.fillPaths.filter(fill => fill.path.length >= 10);
  assert.ok(subdivided.length > 0,
    `${file} renders chained road links as subdivided curved strips, not straight quads`);
  const source = fs.readFileSync(path.join(root, file), 'utf8');
  assert.match(source, /catmullRomPoint\(p0, a, b, p3/,
    `${file} subdivides road centrelines with Catmull-Rom interpolation`);
  assert.match(source, /smoothPathPoints\(pathLocal\(state\.vision_route_world, pose\), 2\)/,
    `${file} smooths the blue route band like the lane-centering centreline`);
}

function paintXs(calls, style) {
  const xs = [];
  for (const call of calls.strokes) {
    if (call.style !== style) continue;
    for (const point of call.path) xs.push(point.x);
  }
  return xs;
}
function mean(values) {
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}
for (const file of rendererFiles) {
  const MARK_WHITE = 'rgba(236,238,240,0.94)';
  const MARK_YELLOW = 'rgba(232,184,74,0.96)';
  const MARK_ARROW = 'rgba(246,248,250,0.97)';
  const twoWay = renderFixture(file, {vision_pose: pose}, {roads: [
    {id: 'a|b', n1: 'a', n2: 'b', x1: 0, y1: 8, z1: 0, x2: 0, y2: 48, z2: 0,
      r1: 3.6, r2: 3.6, d1: 1, d2: 1, drivability: 1, lanes: '-+', inFirst: true}
  ]});
  const yellow = paintXs(twoWay, MARK_YELLOW);
  const white = paintXs(twoWay, MARK_WHITE);
  assert.ok(yellow.length > 8, `${file} paints the opposing-lane divider`);
  assert.ok(Math.abs(mean(yellow) - 400) < 12,
    `${file} keeps the centre divider on the road centre`);
  assert.ok(white.some(x => x < 360) && white.some(x => x > 440),
    `${file} paints white edge lines on both sides of the lane`);
  assert.equal(twoWay.fills.includes(MARK_ARROW), false,
    `${file} does not invent junction arrows on a road with no junction`);

  function yellowCentre(inFirst) {
    const calls = renderFixture(file, {vision_pose: pose}, {roads: [
      {id: 'a|b', n1: 'a', n2: 'b', x1: 0, y1: 8, z1: 0, x2: 0, y2: 48, z2: 0,
        r1: 5.2, r2: 5.2, d1: 1, d2: 1, drivability: 1, lanes: '-++', inFirst}
    ]});
    const xs = paintXs(calls, MARK_YELLOW);
    assert.ok(xs.length > 8, `${file} paints the divider for inFirst=${inFirst}`);
    return mean(xs);
  }
  assert.ok(yellowCentre(true) < 392,
    `${file} puts oncoming traffic on the left of a right-hand lane string`);
  assert.ok(yellowCentre(false) > 408,
    `${file} flips the lane string when the segment is drawn against inNode`);

  const bare = renderFixture(file, {vision_pose: pose}, {roads: [
    {id: 'a|b', n1: 'a', n2: 'b', x1: 0, y1: 8, z1: 0, x2: 0, y2: 40, z2: 0,
      r1: 3.5, r2: 3.5, d1: 2, d2: 2, drivability: 1}
  ]});
  assert.equal(paintXs(bare, MARK_YELLOW).length, 0,
    `${file} does not invent lane paint when the link has no lane string`);

  const junction = renderFixture(file, {vision_pose: pose}, {roads: [
    {id: 'a|b', n1: 'a', n2: 'b', x1: 0, y1: -80, z1: 0, x2: 0, y2: 30, z2: 0,
      r1: 4, r2: 4, d1: 1, d2: 3, drivability: 1, lanes: '-+', inFirst: true},
    {id: 'b|l', n1: 'b', n2: 'l', x1: 0, y1: 30, z1: 0, x2: -28, y2: 30, z2: 0,
      r1: 4, r2: 4, d1: 3, d2: 1, drivability: 1, lanes: '+', inFirst: true},
    {id: 'b|r', n1: 'b', n2: 'r', x1: 0, y1: 30, z1: 0, x2: 28, y2: 30, z2: 0,
      r1: 4, r2: 4, d1: 3, d2: 1, drivability: 1, lanes: '+', inFirst: true}
  ]});
  const arrowHeads = junction.fillPaths.filter(fill => fill.style === MARK_ARROW && fill.path.length >= 3);
  assert.ok(arrowHeads.length >= 2,
    `${file} paints a left and a right arrow in the lane approaching the junction`);
  const arrowPoints = arrowHeads.flatMap(fill => fill.path);
  assert.ok(mean(arrowPoints.map(point => point.x)) > 420,
    `${file} places junction arrows in the forward lane, not on the centre line`);
  const arrowY = mean(arrowPoints.map(point => point.y));
  assert.ok(arrowY > 180 && arrowY < 340,
    `${file} places junction arrows on the approach, not at the clipped edge of the link`);
}

console.log('Autopilot Vision 3D traffic, ego-layer, elevation-filter, and legacy fixture checks passed');
