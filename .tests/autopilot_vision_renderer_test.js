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
  const calls = { texts: [], strokes: [], fills: [], wheels: [], masks: [] };
  let currentPath = [];
  const stateStack = [];
  let frameCallback = null;
  let directive = null;
  const target = {};
  const gradient = { addColorStop() {} };
  const context = new Proxy(target, {
    get(object, key) {
      if (Object.prototype.hasOwnProperty.call(object, key)) return object[key];
      if (key === 'createLinearGradient' || key === 'createRadialGradient') return () => gradient;
      if (key === 'beginPath') return () => { currentPath = []; };
      if (key === 'moveTo' || key === 'lineTo') return (x, y) => currentPath.push({x, y});
      if (key === 'ellipse') return (x, y, rx, ry) => {
        if (object.fillStyle === 'rgba(10,12,14,0.86)') calls.wheels.push({x, y, rx, ry});
      };
      if (key === 'fill') return () => {
        if (object.globalCompositeOperation === 'destination-out') calls.masks.push(currentPath.slice());
        else calls.fills.push(object.fillStyle);
      };
      if (key === 'stroke') return () => calls.strokes.push({
        style: object.strokeStyle,
        path: currentPath.slice()
      });
      if (key === 'save') return () => stateStack.push({
        fillStyle: object.fillStyle,
        strokeStyle: object.strokeStyle,
        lineWidth: object.lineWidth,
        lineJoin: object.lineJoin,
        globalCompositeOperation: object.globalCompositeOperation
      });
      if (key === 'restore') return () => Object.assign(object, stateStack.pop() || {});
      if (key === 'fillText') return (text, x, y) => calls.texts.push({text: String(text), x, y});
      return () => {};
    },
    set(object, key, value) {
      object[key] = value;
      return true;
    }
  });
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
    document: {createElement: () => canvas},
    bngApi: {engineLua() {}},
    performance: windowObject.performance,
    setTimeout() { return ++timerId; },
    clearTimeout() {},
    setInterval() { return ++timerId; },
    clearInterval() {},
    Date,
    console
  };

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
  assert.equal(calls.wheels.length, 4, `${file} draws four restrained tires on the ego model`);
  assert.ok(calls.wheels.every(wheel => wheel.rx <= wheel.ry * 0.4),
    `${file} keeps rear-view tire ellipses narrow instead of letting them glitch out past the body`);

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
    ego_lights: 1, ego_lowbeam: 1, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 0
  });
  assert.ok(egoLowBeam.strokes.some(call => call.style === '#b62a25'),
    `${file} lights the ego rear lamps from the low-beam electrics state`);
  assert.ok(egoLowBeam.fills.includes('#e3e4d7'),
    `${file} lights the ego front lamps from the low-beam electrics state`);

  const egoLightsOff = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights: 0, ego_lowbeam: 0, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 0
  });
  assert.equal(egoLightsOff.strokes.some(call => call.style === '#b62a25' || call.style === '#ff4337'), false,
    `${file} leaves ego rear lights unlit when the electrics say they are off`);
  assert.equal(egoLightsOff.fills.some(style => style === '#e3e4d7' || style === '#fff2c2'), false,
    `${file} leaves ego headlamps unlit when the electrics say they are off`);

  const egoHighBeam = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights: 2, ego_lowbeam: 0, ego_highbeam: 1,
    ego_brake: 0, ego_brakelights: 0
  });
  assert.ok(egoHighBeam.fills.includes('#fff2c2'),
    `${file} distinguishes high beams from low beams`);

  const egoBrake = renderFixture(file, {
    vision_pose: pose,
    ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
    ego_lights: 0, ego_lowbeam: 0, ego_highbeam: 0,
    ego_brake: 0, ego_brakelights: 1
  });
  assert.ok(egoBrake.strokes.some(call => call.style === '#ff4337'),
    `${file} uses the actual brake-light electrics value even when the pedal field is zero`);

  const oncoming = renderFixture(file, {
    vision_pose: pose,
    nearby_vehicles: [{id: 'oncoming', x: 0, y: 24, z: 0,
      heading: -1, hl: 0, len: 4.5, wid: 1.9, hei: 1.5,
      color: {r: 170, g: 175, b: 180}, lights: true, brake: false}]
  });
  assert.ok(oncoming.fills.includes('#e3e4d7'),
    `${file} keeps front lights on for oncoming traffic vehicles`);
}

const nativeVehicleLayer = renderFixture('ui/modules/apps/autopilot_vision/app.js', {
  vision_pose: pose,
  vision_vehicle_layer_active: true,
  ego_len: 4.5, ego_wid: 1.9, ego_hei: 1.5,
  nearby_vehicles: [{id: 'nearby', x: 0, y: 24, z: 0,
    heading: 1, hl: 0, len: 4.5, wid: 1.9, hei: 1.5}]
});
assert.ok(nativeVehicleLayer.masks.length >= 2,
  'the active native layer punches holes only at the ego and detected vehicle locations');
assert.equal(nativeVehicleLayer.wheels.length, 0,
  'the active native layer does not draw polygon tires over BeamNG vehicle meshes');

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

console.log('Autopilot Vision renderer checks passed for app.js and app.next.js');
