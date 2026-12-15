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

function renderFixture(relativePath, status) {
  const calls = { texts: [], strokes: [], fills: [], wheels: [], masks: [], drawImages: [], tintOperations: [] };
  let currentPath = [];
  const stateStack = [];
  let frameCallback = null;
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
        if (key === 'fillRect') return () => {
          if (target.surface === 'offscreen') calls.tintOperations.push({
            operation: target.globalCompositeOperation,
            color: target.fillStyle,
            alpha: target.globalAlpha
          });
        };
        if (key === 'fill') return () => {
          if (target.globalCompositeOperation === 'destination-out') calls.masks.push(currentPath.slice());
          else calls.fills.push(target.fillStyle);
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
    clientWidth: 800,
    clientHeight: 450,
    width: 800,
    height: 450,
    getContext: () => context
  };
  const listeners = {};
  const windowObject = {
    devicePixelRatio: 1,
    performance: {now: () => 500},
    requestAnimationFrame(callback) { frameCallback = callback; return 1; },
    cancelAnimationFrame() {},
    addEventListener() {},
    removeEventListener() {}
  };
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
    bngApi: {engineLua() {}},
    performance: windowObject.performance,
    setTimeout() { return ++timerId; },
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
  assert.equal(typeof listeners.messageFromEngine, 'function', 'renderer registers engine status listener');
  listeners.messageFromEngine({}, status);
  assert.equal(typeof frameCallback, 'function', 'renderer schedules canvas frame');
  frameCallback(1000);
  return calls;
}

const pose = {x: 0, y: 0, z: 0, gz: 0, fx: 0, fy: 1};
const lane = [{x: 0, y: 5, z: 0}, {x: 0, y: 15, z: 0}, {x: 0, y: 35, z: 0}];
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
    nearby_vehicles: [{id: 'oncoming', x: 0, y: 24, z: 0,
      heading: -1, hl: 0, len: 4.5, wid: 1.9, hei: 1.5,
      color: {r: 170, g: 175, b: 180}, lights: true, brake: false}]
  });
  if (currentApp) {
    assert.equal(oncoming.wheels.length, 0,
      `${file} does not synthesize geometric traffic cars when native meshes are unavailable`);
  } else {
    assert.ok(oncoming.fills.includes('#e3e4d7'),
      `${file} keeps front lights on for oncoming traffic vehicles`);
  }
}

function mainVehicleLayers(calls) {
  return calls.drawImages.filter(call => call.surface === 'main').map(call => {
    const source = String(call.source || '');
    if (source.includes('fsd_white_sedan_transparent.png')) return 'base';
    if (source.includes('fsd_svetla_rozsvicena_predni.png')) return 'frontLights';
    if (source.includes('fsd_svetla_rozsvicena.png')) return 'rearLights';
    if (source === 'tinted-body') return 'body';
    return source;
  });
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
assert.equal(nativeVehicleLayer.masks.length, 1,
  'the active native layer punches a hole for traffic meshes while the ego stays on its PNG sprite');
assert.equal(nativeVehicleLayer.wheels.length, 0,
  'the active native layer does not draw polygon tires over vehicle meshes');
assert.deepEqual(mainVehicleLayers(nativeVehicleLayer), ['base', 'body'],
  'the ego PNG stays on top even while native traffic meshes are active');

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

console.log('Autopilot Vision renderer checks passed for layered ego assets and legacy renderer fixtures');
