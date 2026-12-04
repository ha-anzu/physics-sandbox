// Trace the solver on a box-ground contact.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
const g = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
});
const box = new Body({
  shape: 'box', position: new Vec3(0, 0.55, 0), // 0.45 penetrating
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.5, restitution: 0.1,
});
w.add(g); w.add(box);

// Stack test: 8 boxes, watch for divergence.
const w2 = new World({ gravity: new Vec3(0, -20, 0) });
const g2 = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
});
w2.add(g2);
const size = 0.5;
const boxes = [];
for (let i = 0; i < 8; i++) {
  const b = new Body({
    shape: 'box', position: new Vec3(0, size + i * size * 2.02, 0),
    halfExtents: new Vec3(size, size, size), mass: 1, friction: 0.7, restitution: 0,
  });
  w2.add(b); boxes.push(b);
}
const s2 = w2.solver;
const origSolve = s2._solveContact.bind(s2);
let frame = 0;
s2._solveContact = function (c) {
  const before = c.points.map(cp => cp.Pn);
  const r = origSolve(c);
  if (frame < 8) {
    console.log(`f${frame} contact ${c.A.id}-${c.B.id} n=(${c.normal.x.toFixed(2)},${c.normal.y.toFixed(2)},${c.normal.z.toFixed(2)})`,
      'Pn', before.map(p => p.toFixed(3)).join(','), '->', c.points.map(cp => cp.Pn.toFixed(3)).join(','));
  }
  return r;
};
for (let i = 0; i < 900; i++) {
  frame = i;
  w2.update(1 / 120);
  const maxV = Math.max(...boxes.map(b => b.velocity.length()));
  if (i < 8 || maxV > 5) {
    console.log(`frame ${i}: maxV=${maxV.toFixed(3)}`, boxes.map(b => `(${b.position.x.toFixed(2)},${b.position.y.toFixed(2)},${b.position.z.toFixed(2)})`).join(' '));
  }
  if (maxV > 5) break;
}