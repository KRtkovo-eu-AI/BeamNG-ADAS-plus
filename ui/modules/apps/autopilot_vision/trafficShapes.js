// Procedural traffic meshes for every BeamNG vehicle category except
// passenger cars, which keep the Ferrari GLB. Coordinates match the
// software renderer: x is right, y is up from the ground, and -z is the
// nose (the rear sits toward the camera when the vehicle faces away).
const ROLE = {
  BODY: 0,
  GLASS: 1,
  HEADLIGHT: 2,
  TAILLIGHT: 3,
  TIRE: 4,
  SILVER: 5,
  TRIM: 6
};

function Builder() {
  this.pos = [];
  this.role = [];
  this.min = [Infinity, Infinity, Infinity];
  this.max = [-Infinity, -Infinity, -Infinity];
}

Builder.prototype.span = function(x, y, z) {
  if (x < this.min[0]) this.min[0] = x;
  if (y < this.min[1]) this.min[1] = y;
  if (z < this.min[2]) this.min[2] = z;
  if (x > this.max[0]) this.max[0] = x;
  if (y > this.max[1]) this.max[1] = y;
  if (z > this.max[2]) this.max[2] = z;
};

Builder.prototype.tri = function(a, b, c, n, role) {
  this.span(a[0], a[1], a[2]);
  this.span(b[0], b[1], b[2]);
  this.span(c[0], c[1], c[2]);
  this.pos.push(
    a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], n[0], n[1], n[2]);
  this.role.push(role);
};

Builder.prototype.quad = function(a, b, c, d, n, role) {
  this.tri(a, b, c, n, role);
  this.tri(a, c, d, n, role);
};

Builder.prototype.box = function(x0, x1, y0, y1, z0, z1, role) {
  this.quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [1, 0, 0], role);
  this.quad([x0, y0, z1], [x0, y1, z1], [x0, y1, z0], [x0, y0, z0], [-1, 0, 0], role);
  this.quad([x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1], [0, 1, 0], role);
  this.quad([x0, y0, z1], [x1, y0, z1], [x1, y0, z0], [x0, y0, z0], [0, -1, 0], role);
  this.quad([x0, y0, z1], [x0, y1, z1], [x1, y1, z1], [x1, y0, z1], [0, 0, 1], role);
  this.quad([x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z0], [0, 0, -1], role);
};

Builder.prototype.wheel = function(x, z, radius, halfWidth) {
  this.box(x - halfWidth, x + halfWidth, 0, radius * 2, z - radius * 0.72, z + radius * 0.72, ROLE.TIRE);
  const hub = radius * 0.38;
  this.box(x - halfWidth - 0.025, x + halfWidth + 0.025,
    radius - hub, radius + hub, z - hub * 0.55, z + hub * 0.55, ROLE.SILVER);
};

Builder.prototype.axle = function(z, radius, track, halfWidth) {
  this.wheel(-track, z, radius, halfWidth);
  this.wheel(track, z, radius, halfWidth);
};

Builder.prototype.lights = function(x0, x1, y0, y1, z, depth, role) {
  const z0 = z < 0 ? z - depth : z;
  const z1 = z < 0 ? z : z + depth;
  this.box(-x1, -x0, y0, y1, z0, z1, role);
  this.box(x0, x1, y0, y1, z0, z1, role);
};

Builder.prototype.finish = function() {
  const cx = (this.min[0] + this.max[0]) * 0.5;
  const cz = (this.min[2] + this.max[2]) * 0.5;
  const y0 = this.min[1];
  const count = this.role.length;
  const data = new Float32Array(count * 12);
  for (let i = 0; i < count; i++) {
    const src = i * 12;
    const dst = src;
    data[dst] = this.pos[src] - cx;
    data[dst + 1] = this.pos[src + 1] - y0;
    data[dst + 2] = this.pos[src + 2] - cz;
    data[dst + 3] = this.pos[src + 3] - cx;
    data[dst + 4] = this.pos[src + 4] - y0;
    data[dst + 5] = this.pos[src + 5] - cz;
    data[dst + 6] = this.pos[src + 6] - cx;
    data[dst + 7] = this.pos[src + 7] - y0;
    data[dst + 8] = this.pos[src + 8] - cz;
    data[dst + 9] = this.pos[src + 9];
    data[dst + 10] = this.pos[src + 10];
    data[dst + 11] = this.pos[src + 11];
  }
  return {
    triangles: data,
    roles: new Uint8Array(this.role),
    triangleCount: count,
    size: {
      x: this.max[0] - this.min[0],
      y: this.max[1] - this.min[1],
      z: this.max[2] - this.min[2]
    }
  };
};

function truck() {
  const b = new Builder();
  b.box(-1.15, 1.15, 0.55, 2.55, -4.15, -1.25, ROLE.BODY);
  b.box(-1.05, 1.05, 0.5, 1.2, -4.7, -2.7, ROLE.BODY);
  b.box(-1.22, 1.22, 1.15, 3.55, -1.45, 4.35, ROLE.SILVER);
  b.box(-1.02, 1.02, 1.35, 2.4, -4.22, -4.02, ROLE.GLASS);
  b.box(-1.18, 1.18, 0.42, 0.62, -4.85, -4.55, ROLE.TRIM);
  b.lights(0.55, 1.0, 0.72, 1.02, -4.85, 0.08, ROLE.HEADLIGHT);
  b.lights(0.7, 1.15, 1.25, 1.7, 4.35, 0.06, ROLE.TAILLIGHT);
  b.axle(-3.35, 0.48, 1.05, 0.16);
  b.axle(1.85, 0.48, 1.05, 0.18);
  b.axle(3.05, 0.48, 1.05, 0.18);
  return b.finish();
}

function bus() {
  const b = new Builder();
  b.box(-1.28, 1.28, 0.42, 3.25, -6.1, 6.1, ROLE.BODY);
  b.box(-1.22, 1.22, 3.2, 3.4, -5.7, 5.7, ROLE.TRIM);
  b.box(-1.32, -1.24, 1.45, 2.65, -5.3, 4.6, ROLE.GLASS);
  b.box(1.24, 1.32, 1.45, 2.65, -5.3, 4.6, ROLE.GLASS);
  b.box(-1.15, 1.15, 1.15, 2.7, -6.18, -6.02, ROLE.GLASS);
  b.box(-1.2, 1.2, 0.32, 0.5, -6.2, -5.9, ROLE.TRIM);
  b.lights(0.7, 1.15, 0.55, 0.9, -6.2, 0.07, ROLE.HEADLIGHT);
  b.lights(0.75, 1.2, 0.7, 1.35, 6.1, 0.06, ROLE.TAILLIGHT);
  b.axle(-3.7, 0.46, 1.12, 0.16);
  b.axle(3.5, 0.46, 1.12, 0.16);
  return b.finish();
}

function trailer() {
  const b = new Builder();
  b.box(-1.25, 1.25, 1.25, 3.9, -5.4, 5.6, ROLE.SILVER);
  b.box(-0.18, 0.18, 0.55, 0.85, -6.5, -5.2, ROLE.TRIM);
  b.box(-1.15, 1.15, 0.7, 1.15, -5.5, -4.6, ROLE.TRIM);
  b.lights(0.85, 1.2, 1.35, 1.85, 5.6, 0.06, ROLE.TAILLIGHT);
  b.axle(3.15, 0.46, 1.08, 0.16);
  b.axle(4.25, 0.46, 1.08, 0.16);
  return b.finish();
}

function heavy() {
  const b = new Builder();
  b.box(-1.15, 1.15, 1.35, 3.15, -1.2, 1.55, ROLE.BODY);
  b.box(-1.05, 1.05, 1.7, 2.85, -1.28, -1.05, ROLE.GLASS);
  b.box(-1.25, 1.25, 1.45, 2.7, 1.2, 3.15, ROLE.TRIM);
  b.box(-1.35, 1.35, 0.85, 1.35, -2.55, -1.15, ROLE.SILVER);
  b.lights(0.75, 1.2, 0.95, 1.25, -2.55, 0.06, ROLE.HEADLIGHT);
  b.lights(0.7, 1.1, 1.55, 1.95, 3.15, 0.06, ROLE.TAILLIGHT);
  b.axle(-1.55, 0.78, 1.15, 0.28);
  b.axle(1.7, 0.78, 1.15, 0.28);
  return b.finish();
}

function aircraft() {
  const b = new Builder();
  b.box(-0.45, 0.45, 0.7, 1.7, -4.3, 3.6, ROLE.BODY);
  b.box(-5.4, 5.4, 1.05, 1.28, -0.35, 1.35, ROLE.SILVER);
  b.box(-0.08, 0.08, 1.55, 2.7, 2.3, 3.55, ROLE.BODY);
  b.box(-1.7, 1.7, 1.45, 1.62, 2.55, 3.5, ROLE.SILVER);
  b.box(-0.38, 0.38, 1.15, 1.6, -4.45, -3.7, ROLE.GLASS);
  b.box(-0.12, 0.12, 0.95, 1.15, -4.7, -4.25, ROLE.HEADLIGHT);
  b.lights(0.15, 0.4, 0.85, 1.05, 3.6, 0.05, ROLE.TAILLIGHT);
  b.axle(-1.3, 0.28, 0.7, 0.08);
  return b.finish();
}

function boat() {
  const b = new Builder();
  b.box(-1.35, 1.35, 0.15, 0.95, -1.4, 3.3, ROLE.BODY);
  const tipB = [0, 0.15, -3.5], tipT = [0, 0.95, -3.5];
  const rB = [1.35, 0.15, -1.4], rT = [1.35, 0.95, -1.4];
  const lB = [-1.35, 0.15, -1.4], lT = [-1.35, 0.95, -1.4];
  b.quad(tipB, tipT, rT, rB, [1, 0, -0.35], ROLE.BODY);
  b.quad(tipB, lB, lT, tipT, [-1, 0, -0.35], ROLE.BODY);
  b.tri(tipT, lT, rT, [0, 1, 0], ROLE.BODY);
  b.tri(tipB, rB, lB, [0, -1, 0], ROLE.BODY);
  b.box(-0.85, 0.85, 0.95, 2.15, 0.2, 2.5, ROLE.TRIM);
  b.box(-0.75, 0.75, 1.15, 1.9, 0.05, 0.28, ROLE.GLASS);
  b.lights(0.75, 1.15, 0.35, 0.7, -1.5, 0.06, ROLE.HEADLIGHT);
  return b.finish();
}

function prop() {
  const b = new Builder();
  b.box(-0.28, 0.28, 0, 0.95, -1.15, 1.15, ROLE.TRIM);
  b.box(-0.22, 0.22, 0.55, 0.9, -0.95, 0.95, ROLE.SILVER);
  b.box(-0.18, 0.18, 0.15, 0.4, 1.15, 1.24, ROLE.TAILLIGHT);
  return b.finish();
}

function utility() {
  const b = new Builder();
  b.box(-1.05, 1.05, 0.48, 2.35, -1.55, 2.55, ROLE.BODY);
  b.box(-1.0, 1.0, 0.48, 1.15, -2.55, -1.4, ROLE.BODY);
  b.box(-0.95, 0.95, 1.25, 2.05, -1.62, -1.45, ROLE.GLASS);
  b.box(-1.1, -1.02, 1.2, 1.9, -0.9, 1.8, ROLE.GLASS);
  b.box(1.02, 1.1, 1.2, 1.9, -0.9, 1.8, ROLE.GLASS);
  b.box(-1.05, 1.05, 0.4, 0.58, -2.7, -2.4, ROLE.TRIM);
  b.lights(0.5, 0.9, 0.62, 0.92, -2.7, 0.07, ROLE.HEADLIGHT);
  b.lights(0.55, 0.95, 0.7, 1.15, 2.55, 0.06, ROLE.TAILLIGHT);
  b.axle(-1.7, 0.4, 0.95, 0.14);
  b.axle(1.7, 0.4, 0.95, 0.14);
  return b.finish();
}

export function buildCategoryModels() {
  return {
    truck: truck(),
    bus: bus(),
    trailer: trailer(),
    heavy: heavy(),
    aircraft: aircraft(),
    boat: boat(),
    prop: prop(),
    utility: utility()
  };
}
