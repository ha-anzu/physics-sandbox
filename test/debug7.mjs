// Isolate: two dynamic boxes stacked, one static ground. Trace everything.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';
import { Manifold, collide, boundingOverlap } from '../src/collision.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
const g = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
});
const b0 = new Body({
  shape: 'box', position: new Vec3(0, 0.5, 0),
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.7, restitution: 0,
});
const b1 = new Body({
  shape: 'box', position: new Vec3(0, 1.52, 0), // 0.02 above b0
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.7, restitution: 0,
});
w.add(g); w.add(b0); w.add(b1);

const dt = 1 / 120;

function step(trace) {
  const bodies = w.bodies;
  for (const b of bodies) {
    if (b.isStatic || b.sleeping) continue;
    b.velocity.addScaled(w.gravity, dt);
  }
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
  w.solver.prepare(manifolds, w.impulseStore, dt);
  if (trace) {
    console.log('  manifolds:', manifolds.map(mf => `${mf.a.id}-${mf.b.id}(${mf.count})`).join(' '));
    for (const c of w.solver.contacts) {
      console.log('  contact', c.A.id, c.B.id, 'n=', c.normal.y.toFixed(2),
        'Pn=', c.points.map(p => p.Pn.toFixed(3)).join(','),
        'nm=', c.points[0].normalMass.toFixed(4), 'bias=', c.points[0].bias.toFixed(4));
    }
  }
  w.solver.warmStart();
  if (trace) {
    console.log('  after warmStart: b0.vy=', b0.velocity.y.toFixed(4), 'b1.vy=', b1.velocity.y.toFixed(4));
    for (const c of w.solver.contacts) {
      console.log('  contact', c.A.id, c.B.id, 'n=', `(${c.normal.x.toFixed(2)},${c.normal.y.toFixed(2)},${c.normal.z.toFixed(2)})`);
      for (const cp of c.points) {
        console.log('    pt pos=(', cp.rA.x.toFixed(2), cp.rA.y.toFixed(2), cp.rA.z.toFixed(2),
          ') nm=', cp.normalMass.toFixed(4), 'bias=', cp.bias.toFixed(4), 'Pn=', cp.Pn.toFixed(4));
      }
    }
  }
  for (let it = 0; it < 10; it++) {
    for (const c of w.solver.contacts) w.solver._solveContact(c);
    if (trace && it < 3) {
      console.log(`  iter ${it}:`, w.solver.contacts.map(c =>
        `${c.A.id}-${c.B.id} Pn=[${c.points.map(p => p.Pn.toFixed(3)).join(',')}]`).join(' '));
      for (const c of w.solver.contacts) {
        console.log(`    it${it} vn=`, c.points.map(p => {
          const rv = { x: 0, y: 0, z: 0 };
          const vA = { x: c.A.velocity.x, y: c.A.velocity.y, z: c.A.velocity.z };
          const vB = { x: c.B.velocity.x, y: c.B.velocity.y, z: c.B.velocity.z };
          return (vB.y - vA.y).toFixed(3);
        }).join(','));
      }
    }
  }
  w.solver.writeBack();
  for (const b of bodies) {
    if (b.isStatic || b.sleeping) continue;
    b.position.addScaled(b.velocity, dt);
    b.quaternion.integrate(b.angularVelocity, dt);
    b.force.set(0, 0, 0);
    b.torque.set(0, 0, 0);
  }
}

for (let i = 0; i < 60; i++) {
  const trace = i >= 2 && i <= 6;
  if (trace) console.log(`frame ${i}: b0.y=${b0.position.y.toFixed(4)} b0.vy=${b0.velocity.y.toFixed(4)} b1.y=${b1.position.y.toFixed(4)} b1.vy=${b1.velocity.y.toFixed(4)}`);
  step(trace);
  if (Math.abs(b0.velocity.y) > 3 || Math.abs(b1.velocity.y) > 3) {
    console.log(`DIVERGED at frame ${i}`);
    break;
  }
}
console.log('final: b0.y=', b0.position.y.toFixed(4), 'b1.y=', b1.position.y.toFixed(4));