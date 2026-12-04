// Deep trace of the 8-box stack divergence.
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

const s = w.solver;
const origPrepare = s.prepare.bind(s);
s.prepare = function (manifolds, store, dt) {
  const r = origPrepare(manifolds, store, dt);
  console.log('prepare: contacts =', this.contacts.length);
  for (const c of this.contacts) {
    console.log('  contact', c.A.id, c.B.id,
      'n=', c.normal.x.toFixed(2), c.normal.y.toFixed(2), c.normal.z.toFixed(2),
      'pts=', c.points.length,
      'warmPn=', c.points.map(p => p.Pn.toFixed(3)).join(','));
  }
  return r;
};

for (let i = 0; i < 12; i++) {
  w.update(1 / 120);
  console.log(`frame ${i}:`);
  boxes.forEach((b, idx) => {
    console.log(`  box${idx}: y=${b.position.y.toFixed(4)} vy=${b.velocity.y.toFixed(4)}`,
      `w=(${b.angularVelocity.x.toFixed(3)},${b.angularVelocity.y.toFixed(3)},${b.angularVelocity.z.toFixed(3)})`,
      `quat=(${b.quaternion.x.toFixed(3)},${b.quaternion.y.toFixed(3)},${b.quaternion.z.toFixed(3)},${b.quaternion.w.toFixed(3)})`);
  });
}