import * as THREE from './vendor/three.module.js';
import { GLTFLoader } from './vendor/GLTFLoader.js';
import { DRACOLoader } from './vendor/DRACOLoader.js';
import { buildCategoryModels } from './trafficShapes.js';

const APP_PATH = '/ui/modules/apps/autopilot_vision/';
const MODEL_URL = APP_PATH + 'assets/ferrari.glb';
const DRACO_PATH = APP_PATH + 'vendor/draco/';
const SHADE_LEVELS = 5;
const DEPTH_BINS_PER_METER = 2;
const MIN_PROJECTED_AREA = 0.0005;
const ROLE = {
  BODY: 0,
  GLASS: 1,
  HEADLIGHT: 2,
  TAILLIGHT: 3,
  TIRE: 4,
  SILVER: 5,
  TRIM: 6
};
const ROLE_COUNT = Object.keys(ROLE).length;
const ROLE_COLORS = [
  [247, 248, 250], // white body
  [39, 49, 59],    // glass
  [151, 153, 150], // unlit headlights
  [82, 20, 20],    // unlit taillights
  [24, 27, 30],    // tires
  [135, 141, 148], // metal / rims
  [61, 65, 70]     // dark trim
];
const LIGHT_DIRECTION = [-0.36, 0.78, -0.51];
let modelPromise = null;

function finite(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function meshRole(name) {
  name = String(name || '').toLowerCase();
  if (name === 'body') return ROLE.BODY;
  if (name === 'glass') return ROLE.GLASS;
  if (name === 'lights') return ROLE.HEADLIGHT;
  if (name === 'lights_red') return ROLE.TAILLIGHT;
  if (name === 'tire') return ROLE.TIRE;
  if (name === 'trim' || name === 'metal' || name === 'chrome'
    || name.indexOf('rim_') === 0 || name === 'blue'
    || name === 'yellow_trim' || name === 'centre') return ROLE.SILVER;
  if (name === 'plastic_gray' || name === 'grills' || name === 'wipers'
    || name === 'leds' || name === 'carbon_fibre_trim') return ROLE.TRIM;
  // Exclude cockpit and hidden mechanical detail from this small screen view.
  return -1;
}

function extractTrafficMesh(bounds, object, cellSize) {
  if (!object.isMesh || !object.geometry) return null;
  const role = meshRole(object.name);
  if (role < 0) return null;

  const geometry = object.geometry;
  const position = geometry.getAttribute('position');
  if (!position) return null;
  const index = geometry.index;
  const indexArray = index && index.array;
  const elementCount = index ? index.count : position.count;
  const triangleCount = Math.floor(elementCount / 3);
  const data = new Float32Array(triangleCount * 12);
  const matrix = object.matrixWorld.elements;
  const vertices = [];
  const vertexIds = new Map();
  const seenTriangles = new Set();
  let outputTriangle = 0;

  function getVertexId(sourceIndex) {
    const px = position.getX(sourceIndex);
    const py = position.getY(sourceIndex);
    const pz = position.getZ(sourceIndex);
    const x = matrix[0] * px + matrix[4] * py + matrix[8] * pz + matrix[12] - bounds.center.x;
    const y = matrix[1] * px + matrix[5] * py + matrix[9] * pz + matrix[13] - bounds.min.y;
    const z = matrix[2] * px + matrix[6] * py + matrix[10] * pz + matrix[14] - bounds.center.z;
    const key = Math.round(x / cellSize) + ',' + Math.round(y / cellSize)
      + ',' + Math.round(z / cellSize);
    let id = vertexIds.get(key);
    if (id === undefined) {
      id = vertices.length / 3;
      vertices.push(x, y, z);
      vertexIds.set(key, id);
    }
    return id;
  }

  for (let triangle = 0; triangle < triangleCount; triangle++) {
    const offset = triangle * 3;
    const i0 = indexArray ? indexArray[offset] : offset;
    const i1 = indexArray ? indexArray[offset + 1] : offset + 1;
    const i2 = indexArray ? indexArray[offset + 2] : offset + 2;
    const v0 = getVertexId(i0), v1 = getVertexId(i1), v2 = getVertexId(i2);
    if (v0 === v1 || v1 === v2 || v2 === v0) continue;
    const sorted0 = Math.min(v0, v1, v2);
    const sorted2 = Math.max(v0, v1, v2);
    const sorted1 = v0 + v1 + v2 - sorted0 - sorted2;
    const triangleKey = sorted0 + ',' + sorted1 + ',' + sorted2;
    if (seenTriangles.has(triangleKey)) continue;
    seenTriangles.add(triangleKey);

    const vertexOffset0 = v0 * 3, vertexOffset1 = v1 * 3, vertexOffset2 = v2 * 3;
    const x0 = vertices[vertexOffset0], y0 = vertices[vertexOffset0 + 1], z0 = vertices[vertexOffset0 + 2];
    const x1 = vertices[vertexOffset1], y1 = vertices[vertexOffset1 + 1], z1 = vertices[vertexOffset1 + 2];
    const x2 = vertices[vertexOffset2], y2 = vertices[vertexOffset2 + 1], z2 = vertices[vertexOffset2 + 2];

    const ux = x1 - x0, uy = y1 - y0, uz = z1 - z0;
    const vx = x2 - x0, vy = y2 - y0, vz = z2 - z0;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    const normalLength = Math.sqrt(nx * nx + ny * ny + nz * nz);
    if (normalLength < 1e-12) continue;
    nx /= normalLength;
    ny /= normalLength;
    nz /= normalLength;

    const target = outputTriangle * 12;
    data[target] = x0; data[target + 1] = y0; data[target + 2] = z0;
    data[target + 3] = x1; data[target + 4] = y1; data[target + 5] = z1;
    data[target + 6] = x2; data[target + 7] = y2; data[target + 8] = z2;
    data[target + 9] = nx; data[target + 10] = ny; data[target + 11] = nz;
    outputTriangle++;
  }

  if (!outputTriangle) return null;
  return {role, data: data.subarray(0, outputTriangle * 12), triangleCount: outputTriangle};
}

function loadCarModel() {
  if (modelPromise) return modelPromise;
  modelPromise = new Promise((resolve, reject) => {
    DRACOLoader.setDecoderPath(DRACO_PATH);
    const dracoLoader = new DRACOLoader();
    const loader = new GLTFLoader();
    loader.setDRACOLoader(dracoLoader);
    loader.load(MODEL_URL, gltf => {
      const model = gltf.scene.children[0] || gltf.scene;
      model.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(model);
      const size = box.getSize(new THREE.Vector3());
      const center = box.getCenter(new THREE.Vector3());
      if (!size.x || !size.y || !size.z || !model.getObjectByName('body')) {
        reject(new Error('The local Ferrari GLB did not contain its expected body mesh'));
        return;
      }

      const bounds = {min: box.min, center};
      const meshes = [];
      const cellSize = Math.max(size.x, size.y, size.z) / 48;
      let triangleCount = 0;
      model.traverse(object => {
        const mesh = extractTrafficMesh(bounds, object, cellSize);
        if (!mesh) return;
        meshes.push(mesh);
        triangleCount += mesh.triangleCount;
      });
      if (!triangleCount) {
        reject(new Error('The local Ferrari GLB had no renderable exterior triangles'));
        return;
      }

      const triangles = new Float32Array(triangleCount * 12);
      const roles = new Uint8Array(triangleCount);
      let cursor = 0;
      for (let i = 0; i < meshes.length; i++) {
        const mesh = meshes[i];
        triangles.set(mesh.data, cursor * 12);
        roles.fill(mesh.role, cursor, cursor + mesh.triangleCount);
        cursor += mesh.triangleCount;
      }
      resolve({triangles, roles, triangleCount, size});
    }, undefined, reject);
  });
  return modelPromise;
}

function isActive(value) {
  if (value === true) return true;
  if (typeof value === 'string') return /^(true|on|1)$/i.test(value.trim());
  return Number.isFinite(Number(value)) && Number(value) > 0;
}

function makePalette(vehicle) {
  const colors = ROLE_COLORS.map(color => color.slice());
  if (isActive(vehicle.lights)) {
    colors[ROLE.HEADLIGHT] = [255, 245, 207];
    colors[ROLE.TAILLIGHT] = [164, 43, 38];
  }
  if (isActive(vehicle.brake)) colors[ROLE.TAILLIGHT] = [255, 52, 42];

  const palette = new Array(ROLE_COUNT * SHADE_LEVELS);
  for (let role = 0; role < ROLE_COUNT; role++) {
    for (let shade = 0; shade < SHADE_LEVELS; shade++) {
      const factor = 0.66 + shade * 0.085;
      const base = colors[role];
      palette[role * SHADE_LEVELS + shade] = 'rgb('
        + Math.round(base[0] * factor) + ','
        + Math.round(base[1] * factor) + ','
        + Math.round(base[2] * factor) + ')';
    }
  }
  return palette;
}

function drawVehicle(context, vehicle, template, projected, settings) {
  const length = clamp(finite(vehicle.len, 4.5), 1.6, 30);
  const carWidth = clamp(finite(vehicle.wid, 1.9), 0.7, 16);
  const carHeight = clamp(finite(vehicle.hei, 1.5), 0.7, 6);
  const x = finite(vehicle.x, 0);
  const forward = finite(vehicle.y, 0);
  const groundZ = finite(vehicle.z, 0);
  const angle = finite(vehicle.angle, 0);
  const baseDepth = settings.back + forward;
  if (baseDepth < 0.5 || baseDepth > 300) return false;

  const scaleX = carWidth / template.size.x;
  const scaleY = carHeight / template.size.y;
  const scaleZ = length / template.size.z;
  const cos = Math.cos(angle), sin = Math.sin(angle);
  const bins = Object.create(null);
  const palette = makePalette(vehicle);
  const triangles = template.triangles;
  const roles = template.roles;
  let visibleTriangleCount = 0;

  for (let triangle = 0; triangle < template.triangleCount; triangle++) {
    const offset = triangle * 12;
    const x0s = triangles[offset] * scaleX;
    const y0s = triangles[offset + 1] * scaleY;
    const z0s = triangles[offset + 2] * scaleZ;
    const x1s = triangles[offset + 3] * scaleX;
    const y1s = triangles[offset + 4] * scaleY;
    const z1s = triangles[offset + 5] * scaleZ;
    const x2s = triangles[offset + 6] * scaleX;
    const y2s = triangles[offset + 7] * scaleY;
    const z2s = triangles[offset + 8] * scaleZ;
    const rx0 = cos * x0s - sin * z0s, rz0 = sin * x0s + cos * z0s;
    const rx1 = cos * x1s - sin * z1s, rz1 = sin * x1s + cos * z1s;
    const rx2 = cos * x2s - sin * z2s, rz2 = sin * x2s + cos * z2s;
    const worldX0 = x + rx0, worldX1 = x + rx1, worldX2 = x + rx2;
    const worldY0 = groundZ + y0s, worldY1 = groundZ + y1s, worldY2 = groundZ + y2s;
    const depth0 = baseDepth - rz0, depth1 = baseDepth - rz1, depth2 = baseDepth - rz2;
    if (depth0 <= 0.1 || depth1 <= 0.1 || depth2 <= 0.1) continue;

    const scale0 = settings.focalLength / depth0;
    const scale1 = settings.focalLength / depth1;
    const scale2 = settings.focalLength / depth2;
    const px0 = settings.width * 0.5 + worldX0 * scale0;
    const py0 = settings.horizon + (settings.cameraHeight - worldY0) * scale0;
    const px1 = settings.width * 0.5 + worldX1 * scale1;
    const py1 = settings.horizon + (settings.cameraHeight - worldY1) * scale1;
    const px2 = settings.width * 0.5 + worldX2 * scale2;
    const py2 = settings.horizon + (settings.cameraHeight - worldY2) * scale2;

    const minX = Math.min(px0, px1, px2), maxX = Math.max(px0, px1, px2);
    const minY = Math.min(py0, py1, py2), maxY = Math.max(py0, py1, py2);
    if (maxX < 0 || minX > settings.width || maxY < 0 || minY > settings.height) continue;
    const area = Math.abs((px1 - px0) * (py2 - py0) - (py1 - py0) * (px2 - px0)) * 0.5;
    if (area < MIN_PROJECTED_AREA) continue;

    let nx = triangles[offset + 9] / scaleX;
    let ny = triangles[offset + 10] / scaleY;
    let nz = triangles[offset + 11] / scaleZ;
    const worldNX = cos * nx - sin * nz;
    const worldNZ = sin * nx + cos * nz;
    const centerX = (worldX0 + worldX1 + worldX2) / 3;
    const centerY = (worldY0 + worldY1 + worldY2) / 3;
    const centerDepth = (depth0 + depth1 + depth2) / 3;
    const cameraDot = worldNX * -centerX
      + ny * (settings.cameraHeight - centerY)
      + worldNZ * centerDepth;
    if (cameraDot <= 0) continue;

    const normalLength = Math.sqrt(worldNX * worldNX + ny * ny + worldNZ * worldNZ) || 1;
    const diffuse = Math.max(0, (worldNX * LIGHT_DIRECTION[0]
      + ny * LIGHT_DIRECTION[1] + worldNZ * LIGHT_DIRECTION[2]) / normalLength);
    const shade = clamp(Math.round((0.66 + diffuse * 0.34 - 0.66) / 0.34 * (SHADE_LEVELS - 1)),
      0, SHADE_LEVELS - 1);
    const role = roles[triangle];
    const depthBin = Math.floor(centerDepth * DEPTH_BINS_PER_METER);
    let groups = bins[depthBin];
    if (!groups) groups = bins[depthBin] = new Array(ROLE_COUNT * SHADE_LEVELS);
    const groupIndex = role * SHADE_LEVELS + shade;
    let group = groups[groupIndex];
    if (!group) group = groups[groupIndex] = [];
    group.push(triangle);

    const screenOffset = triangle * 6;
    projected[screenOffset] = px0; projected[screenOffset + 1] = py0;
    projected[screenOffset + 2] = px1; projected[screenOffset + 3] = py1;
    projected[screenOffset + 4] = px2; projected[screenOffset + 5] = py2;
    visibleTriangleCount++;
  }

  if (!visibleTriangleCount) return false;

  const anchorX = settings.width * 0.5 + x * settings.focalLength / baseDepth;
  const anchorY = settings.horizon + (settings.cameraHeight - groundZ)
    * settings.focalLength / baseDepth;
  const perspectiveScale = settings.focalLength / baseDepth;
  context.save();
  context.fillStyle = 'rgba(0,0,0,0.18)';
  context.beginPath();
  context.ellipse(anchorX, anchorY, Math.max(0.7, carWidth * perspectiveScale * 0.44),
    Math.max(0.7, length * perspectiveScale * 0.12), 0, 0, Math.PI * 2);
  context.fill();
  context.restore();

  const depthKeys = Object.keys(bins).map(Number).sort((a, b) => b - a);
  for (let depthIndex = 0; depthIndex < depthKeys.length; depthIndex++) {
    const groups = bins[depthKeys[depthIndex]];
    for (let groupIndex = 0; groupIndex < groups.length; groupIndex++) {
      const group = groups[groupIndex];
      if (!group || !group.length) continue;
      context.beginPath();
      for (let i = 0; i < group.length; i++) {
        const screenOffset = group[i] * 6;
        context.moveTo(projected[screenOffset], projected[screenOffset + 1]);
        context.lineTo(projected[screenOffset + 2], projected[screenOffset + 3]);
        context.lineTo(projected[screenOffset + 4], projected[screenOffset + 5]);
        context.closePath();
      }
      context.fillStyle = palette[groupIndex];
      context.fill();
    }
  }
  return true;
}

function createTrafficRenderer(options) {
  const settings = {
    width: Math.max(1, finite(options.width, 800)),
    height: Math.max(1, finite(options.height, 450)),
    back: finite(options.back, 34),
    focalLength: finite(options.focalLength, 1150),
    cameraHeight: finite(options.cameraHeight, 11.4),
    horizon: finite(options.horizon, 38)
  };
  const canvas = document.createElement('canvas');
  canvas._adasVehicleLayer = 'three-traffic-models';
  canvas.width = settings.width;
  canvas.height = settings.height;
  const context = canvas.getContext('2d');
  if (!context) throw new Error('BeamNG CEF could not create the traffic Canvas2D context');

  const categoryModels = buildCategoryModels();
  let carTemplate = null;
  const projectedByKind = {};
  let disposed = false;
  let lastRenderAt = 0;
  let lastFrameVisible = false;
  function projectedFor(kind, model) {
    const needed = model.triangleCount * 6;
    const current = projectedByKind[kind];
    if (current && current.length >= needed) return current;
    const buffer = new Float32Array(needed);
    projectedByKind[kind] = buffer;
    return buffer;
  }
  function modelFor(vehicle) {
    const kind = vehicle && typeof vehicle.kind === 'string' ? vehicle.kind : 'car';
    if (kind !== 'car' && categoryModels[kind]) return {kind, template: categoryModels[kind]};
    if (carTemplate) return {kind: 'car', template: carTemplate};
    return null;
  }
  loadCarModel().then(value => {
    if (disposed) return;
    carTemplate = value;
    projectedFor('car', value);
    canvas._adasTriangleCount = value.triangleCount;
  }).catch(error => {
    if (window.console && window.console.error) {
      window.console.error('Autopilot Vision could not load the local Ferrari GLB', error);
    }
  });

  return {
    canvas,
    render(vehicles) {
      if (disposed) return false;
      if (!vehicles || !vehicles.length) {
        context.clearRect(0, 0, settings.width, settings.height);
        lastFrameVisible = false;
        return false;
      }
      const ready = vehicles.some(vehicle => modelFor(vehicle));
      if (!ready) return false;

      const now = typeof performance !== 'undefined' && performance.now
        ? performance.now() : Date.now();
      if (lastRenderAt && now - lastRenderAt < 50) return lastFrameVisible;
      lastRenderAt = now;
      context.clearRect(0, 0, settings.width, settings.height);

      const ordered = vehicles.slice().sort((a, b) => finite(b.y, 0) - finite(a.y, 0));
      lastFrameVisible = false;
      for (let i = 0; i < ordered.length; i++) {
        const model = modelFor(ordered[i]);
        if (!model) continue;
        if (drawVehicle(context, ordered[i], model.template,
          projectedFor(model.kind, model.template), settings)) {
          lastFrameVisible = true;
        }
      }
      return lastFrameVisible;
    },
    dispose() {
      if (disposed) return;
      disposed = true;
      carTemplate = null;
      context.clearRect(0, 0, settings.width, settings.height);
    }
  };
}

window.ADASTrafficRendererFactory = createTrafficRenderer;
