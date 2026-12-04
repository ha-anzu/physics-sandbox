// Hunt for the energy-injection jitter: spawn many small boxes + spheres,
// run long, report any body with speed > 5 after things should have settled.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
w.add(new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(24, 0.5, 24), mass: 0, friction: 0.6, restitution: 0.05,
}));

let seed = 42;
function rnd() { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }

for (let i = 0; i < 10; i++) {
  const hx = 0.4 + rnd() * 0.5, hy = 0.4 + rnd() * 0.5, hz = 0.4 + rnd() * 0.5;
  w.add(new Body({
    shape: 'box', position: new Vec3(-3 + rnd() * 6, 1 + rnd() * 3, -3 + rnd() * 6),
    halfExtents: new Vec3(hx, hy, hz), mass: hx * hy * hz * 40,
    restitution: 0.15, friction: 0.5,
    euler: new Vec3(rnd() * 0.4, rnd() * Math.PI, rnd() * 0.4),
  }));
}
for (let i = 0; i < 6; i++) {
  const r = 0.5 + rnd() * 0.5;
  w.add(new Body({
    shape: 'sphere', position: new Vec3(-3 + rnd() * 6, 1 + rnd() * 3, -3 + rnd() * 6),
    radius: r, mass: r * r * r * 20, restitution: 0.45, friction: 0.35,
  }));
}

const dyn = w.bodies.filter((b) => !b.isStatic);
// Wall-free floor means rolling spheres can leave the arena. Report the worst
// speed among bodies that are still over the floor.
let worst = null;
for (let i = 0; i < 2400; i++) {
  w._step(1 / 120);
  if (i > 1200) {
    for (const b of dyn) {
      if (Math.abs(b.position.x) > 23 || Math.abs(b.position.z) > 23) continue; // off the floor
      const v = b.velocity.length();
      if (v > 5 && (!worst || v > worst.v)) {
        worst = { v: +v.toFixed(2), id: b.id, shape: b.shape, i,
          pos: { x: +b.position.x.toFixed(2), y: +b.position.y.toFixed(2), z: +b.position.z.toFixed(2) },
          av: +b.angularVelocity.length().toFixed(2) };
      }
    }
  }
}
if (worst) console.log('STILL FAST:', JSON.stringify(worst));
else console.log('all calm');