// 8-box stack: find when drift starts and which body moves first.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
w.add(new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0,
}));
const boxes = [];
for (let i = 0; i < 8; i++) {
  const b = new Body({
    shape: 'box', position: new Vec3(0, 0.5 + i * 1.0 + 0.01, 0),
    halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.7, restitution: 0,
  });
  boxes.push(b);
  w.add(b);
}

let maxSpeed = 0;
for (let frame = 0; frame < 600; frame++) {
  w._step(1 / 120);
  for (let i = 0; i < boxes.length; i++) {
    const b = boxes[i];
    const sp = b.velocity.length();
    if (sp > maxSpeed) maxSpeed = sp;
    if (sp > 0.5 && frame < 600) {
      console.log(`frame ${frame}: box${i} speed=${sp.toFixed(3)} pos=(${b.position.x.toFixed(3)},${b.position.y.toFixed(3)},${b.position.z.toFixed(3)}) sleeping=${b.sleeping}`);
      maxSpeed = 0;
      if (frame > 100) { frame = 10000; break; }
    }
  }
}
const top = boxes[7];
console.log('final top:', top.position.x.toFixed(3), top.position.y.toFixed(3), top.position.z.toFixed(3));
console.log('drift:', Math.hypot(top.position.x, top.position.z).toFixed(3));
for (let i = 0; i < boxes.length; i++)
  console.log(`box${i}: y=${boxes[i].position.y.toFixed(3)} xz=(${boxes[i].position.x.toFixed(3)},${boxes[i].position.z.toFixed(3)}) sleeping=${boxes[i].sleeping}`);