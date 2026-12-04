// Full per-iteration trace of the frame where the stack explodes.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
const g = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
});
w.add(g);
const size = 0.5;
const boxes = [];
for (let i = 0; i < 8; i++) {
  const b = new Body({
    shape: 'box', position: new Vec3(0, size + i * size * 2.02, 0),
    halfExtents: new Vec3(size, size, size), mass: 1, friction: 0.7, restitution: 0,
  });
  w.add(b); boxes.push(b);
}

// Run to frame 3 cleanly, then trace frame 4 step by step.
for (let i = 0; i < 4; i++) w.update(1 / 120);

// Manually run one step with full tracing.
const dt = 1 / 120;
const bodies = w.bodies;

// gravity
for (const b of bodies) {
  if (b.isStatic || b.sleeping) continue;
  b.velocity.addScaled(w.gravity, dt);
}

// narrowphase
import { Manifold, collide, boundingOverlap } from '../src/collision.js';
const pairs = [];
for (let i = 0; i < bodies.length; i++) {
  for (let j = i + 1; j < bodies.length; j++) {
    const A = bodies[i], B = bodies[j];
    if (A.isStatic && B.isStatic) continue;
    if (A.sleeping && B.sleeping) continue;
    if (!boundingOverlap(A, B)) continue;
    pairs.push([A, B]);
  }
}
const manifolds = [];
for (const [A, B] of pairs) {
  const key = w._pairKey(A, B);
  let mf = w.contactCache.get(key);
  if (!mf) { mf = new Manifold(); w.contactCache.set(key, mf); }
  if (collide(A, B, mf)) manifolds.push(mf);
  else w.contactCache.delete(key);
}

console.log('manifolds:');
for (const mf of manifolds) {
  console.log(' ', mf.a.id, mf.b.id, 'n=', mf.normal.x.toFixed(2), mf.normal.y.toFixed(2), mf.normal.z.toFixed(2),
    'count=', mf.count);
  for (const p of mf.points) {
    console.log('    pt', p.position.x.toFixed(3), p.position.y.toFixed(3), p.position.z.toFixed(3),
      'sep=', p.separation.toFixed(4));
  }
}

// prepare
w.solver.prepare(manifolds, w.impulseStore, dt);
console.log('after prepare:');
for (const c of w.solver.contacts) {
  console.log('  contact', c.A.id, c.B.id, 'n=', c.normal.x.toFixed(2), c.normal.y.toFixed(2), c.normal.z.toFixed(2));
  for (const cp of c.points) {
    console.log('    cp nm=', cp.normalMass.toFixed(4), 'bias=', cp.bias.toFixed(4),
      'rest=', cp.restitutionBias.toFixed(4), 'Pn=', cp.Pn.toFixed(4),
      'rA=(', cp.rA.x.toFixed(2), cp.rA.y.toFixed(2), cp.rA.z.toFixed(2), ')',
      'rB=(', cp.rB.x.toFixed(2), cp.rB.y.toFixed(2), cp.rB.z.toFixed(2), ')');
  }
}

// warm start + trace each iteration
w.solver.warmStart();
console.log('after warmStart velocities:');
for (const b of bodies) {
  if (!b.isStatic) console.log(' ', b.id, 'v=', b.velocity.x.toFixed(3), b.velocity.y.toFixed(3), b.velocity.z.toFixed(3),
    'w=', b.angularVelocity.x.toFixed(3), b.angularVelocity.y.toFixed(3), b.angularVelocity.z.toFixed(3));
}

const orig = w.solver._solveContact.bind(w.solver);
for (let iter = 0; iter < 10; iter++) {
  for (const c of w.solver.contacts) orig(c);
  console.log(`iter ${iter}:`, w.solver.contacts.map(c =>
    `(${c.A.id}-${c.B.id}) Pn=[${c.points.map(p => p.Pn.toFixed(3)).join(',')}]`).join(' '));
}
w.solver.writeBack();

console.log('final velocities:');
for (const b of bodies) {
  if (!b.isStatic) console.log(' ', b.id, 'v=', b.velocity.x.toFixed(3), b.velocity.y.toFixed(3), b.velocity.z.toFixed(3),
    'w=', b.angularVelocity.x.toFixed(3), b.angularVelocity.y.toFixed(3), b.angularVelocity.z.toFixed(3));
}