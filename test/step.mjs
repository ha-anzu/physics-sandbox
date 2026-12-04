import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
const ground = new Body({ shape: 'box', position: new Vec3(0, -0.5, 0), halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0 });
w.add(ground);
const box = new Body({ shape: 'box', position: new Vec3(0, 1.2, 0), halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.5, restitution: 0.1 });
w.add(box);

for (let step = 0; step < 200; step++) {
  w.update(1 / 120);
  if (step % 20 === 0 || step < 5) {
    const mf = w.manifolds[0];
    const n = mf ? `n=(${mf.normal.x.toFixed(2)},${mf.normal.y.toFixed(2)},${mf.normal.z.toFixed(2)}) cnt=${mf.count}` : 'no manifold';
    console.log(`step ${step}: box.y=${box.position.y.toFixed(3)} box.vy=${box.velocity.y.toFixed(3)} ${n}`);
  }
}