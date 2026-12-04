// Inspect the box-box manifold directly.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';
import { collide, Manifold } from '../src/collision.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
const g = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
});
const box = new Body({
  shape: 'box', position: new Vec3(0, 0.6, 0), // 0.4 penetrating ground (rest y=0.5)
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.5, restitution: 0.1,
});
w.add(g); w.add(box);

// Try both orders.
for (const [A, B] of [[box, g], [g, box]]) {
  const m = new Manifold();
  const ok = collide(A, B, m);
  console.log(`collide(${A === box ? 'box' : 'ground'}, ${B === box ? 'box' : 'ground'}) ->`, ok);
  console.log('  normal', m.normal.x.toFixed(3), m.normal.y.toFixed(3), m.normal.z.toFixed(3));
  for (const p of m.points) {
    console.log('  point', p.position.x.toFixed(3), p.position.y.toFixed(3), p.position.z.toFixed(3),
      'sep', p.separation.toFixed(4));
  }
}

// Step frames and print manifold info each frame.
for (let i = 0; i < 20; i++) {
  w.update(1 / 120);
  const mm = new Manifold();
  const ok = collide(box, g, mm);
  console.log(`frame ${i}: y=${box.position.y.toFixed(4)} vy=${box.velocity.y.toFixed(4)}`,
    `| manifold:`, ok,
    ok ? `n=(${mm.normal.x.toFixed(2)},${mm.normal.y.toFixed(2)},${mm.normal.z.toFixed(2)})` : '',
    ok ? mm.points.map(p => `sep=${p.separation.toFixed(4)}`).join(',') : '');
}