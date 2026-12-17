import assert from 'node:assert/strict';
import { buildCategoryModels } from '../ui/modules/apps/autopilot_vision/trafficShapes.js';

const ROLE = { BODY: 0, GLASS: 1, HEADLIGHT: 2, TAILLIGHT: 3, TIRE: 4, SILVER: 5, TRIM: 6 };
const models = buildCategoryModels();
const kinds = ['truck', 'bus', 'trailer', 'heavy', 'aircraft', 'boat', 'prop', 'utility'];

function roleStats(model, role) {
  let count = 0;
  let z = 0;
  let facesForward = false;
  let facesBack = false;
  for (let i = 0; i < model.triangleCount; i++) {
    if (model.roles[i] !== role) continue;
    const offset = i * 12;
    z += (model.triangles[offset + 2] + model.triangles[offset + 5] + model.triangles[offset + 8]) / 3;
    const normalZ = model.triangles[offset + 11];
    if (normalZ < -0.5) facesForward = true;
    if (normalZ > 0.5) facesBack = true;
    count++;
  }
  assert.ok(count > 0, 'role ' + role + ' is present');
  return { z: z / count, facesForward, facesBack };
}

for (const kind of kinds) {
  const model = models[kind];
  assert.ok(model && model.triangleCount > 12, kind + ' has a mesh');
  assert.ok(model.size.x > 0.4 && model.size.y > 0.4 && model.size.z > 0.4, kind + ' has a volume');
  assert.equal(model.triangles.length, model.triangleCount * 12, kind + ' triangle buffer matches the count');
  for (let i = 0; i < model.triangles.length; i++) {
    assert.ok(Number.isFinite(model.triangles[i]), kind + ' has finite vertices');
  }
}

const truckNose = roleStats(models.truck, ROLE.HEADLIGHT);
const truckTail = roleStats(models.truck, ROLE.TAILLIGHT);
assert.ok(truckNose.z < truckTail.z && truckNose.facesForward,
  'truck headlights sit on the nose and face forward');
assert.ok(truckTail.facesBack, 'truck taillights face the rear');

const busNose = roleStats(models.bus, ROLE.HEADLIGHT);
const busTail = roleStats(models.bus, ROLE.TAILLIGHT);
assert.ok(busNose.z < 0 && busTail.z > busNose.z, 'a bus is long, with lamps at both ends');
assert.ok(models.bus.size.z / models.bus.size.y > 2.5, 'a bus is much longer than it is tall');

assert.equal(roleStats(models.trailer, ROLE.TAILLIGHT).z > 0, true, 'a trailer shows rear lamps');
assert.ok(!Array.from(models.trailer.roles).includes(ROLE.HEADLIGHT), 'a trailer is not given headlights');

assert.ok(models.heavy.size.y / models.heavy.size.z > models.truck.size.y / models.truck.size.z,
  'heavy machinery is taller for its length than a highway truck');
assert.ok(models.aircraft.size.x > models.aircraft.size.z, 'an aircraft is wider than it is long');
assert.ok(models.boat.size.y < models.boat.size.z * 0.45 && models.boat.size.x > models.boat.size.y,
  'a boat is a low wide hull');
assert.ok(models.prop.size.y < 1.2 && models.prop.size.y < models.prop.size.z,
  'a prop stays a low barrier instead of a vehicle body');
assert.ok(models.utility.size.z < models.bus.size.z && models.utility.size.y > 1.5,
  'a utility van is shorter than a bus and taller than a low car');

console.log('traffic category meshes passed');
