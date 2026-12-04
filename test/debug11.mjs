// Bomb-impulse stress test: replicate the browser's initial scene + bomb,
// then verify no body tunnels through the floor and speeds stay bounded.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const w = new World({ gravity: new Vec3(0, -20, 0) });
// Floor + walls, same as main.js (ARENA=24).
w.add(new Body({ shape: 'box', position: new Vec3(0, -0.5, 0), halfExtents: new Vec3(24, 0.5, 24), mass: 0, friction: 0.6, restitution: 0.05 }));
const wallH = 6;
w.add(new Body({ shape: 'box', position: new Vec3(0, wallH, -23.5), halfExtents: new Vec3(24, wallH, 0.5), mass: 0, friction: 0.6, restitution: 0.05 }));
w.add(new Body({ shape: 'box', position: new Vec3(0, wallH, 23.5), halfExtents: new Vec3(24, wallH, 0.5), mass: 0, friction: 0.6, restitution: 0.05 }));
w.add(new Body({ shape: 'box', position: new Vec3(-23.5, wallH, 0), halfExtents: new Vec3(0.5, wallH, 24), mass: 0, friction: 0.6, restitution: 0.05 }));
w.add(new Body({ shape: 'box', position: new Vec3(23.5, wallH, 0), halfExtents: new Vec3(0.5, wallH, 24), mass: 0, friction: 0.6, restitution: 0.05 }));

let seed = 7;
function rnd() { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }
function rand(a, b) { return a + rnd() * (b - a); }

// Tower.
const size = 0.7;
for (let i = 0; i < 8; i++) {
  w.add(new Body({ shape: 'box', position: new Vec3(rand(-0.05, 0.05), 0.7 + i * size * 2.02, rand(-0.05, 0.05)),
    halfExtents: new Vec3(size, size, size), mass: size * size * size * 40, restitution: 0.05, friction: 0.7 }));
}
// Random boxes + spheres.
for (let i = 0; i < 6; i++) {
  const hx = rand(0.4, 0.9), hy = rand(0.4, 0.9), hz = rand(0.4, 0.9);
  w.add(new Body({ shape: 'box', position: new Vec3(rand(-8, 8), rand(10, 18), rand(-8, 8)),
    halfExtents: new Vec3(hx, hy, hz), mass: hx * hy * hz * 40, restitution: 0.15, friction: 0.5,
    euler: new Vec3(rand(0, 0.4), rand(0, Math.PI), rand(0, 0.4)) }));
}
for (let i = 0; i < 4; i++) {
  const r = rand(0.5, 1.0);
  w.add(new Body({ shape: 'sphere', position: new Vec3(rand(-8, 8), rand(10, 18), rand(-8, 8)),
    radius: r, mass: r * r * r * 20, restitution: 0.45, friction: 0.35 }));
}

// Let everything settle first (like a user watching the scene load).
for (let i = 0; i < 600; i++) w._step(1 / 120);

// BOMB: same as spawnImpulse().
for (const b of w.bodies) {
  if (b.isStatic) continue;
  const dir = Vec3.sub(b.position, new Vec3(0, 1, 0));
  dir.y = 0;
  if (dir.lengthSq() < 1e-4) dir.set(rand(-1, 1), 0, rand(-1, 1));
  dir.normalize();
  b.wake();
  b.applyImpulse(dir.scale(18 * b.mass));
  b.applyImpulse(new Vec3(0, 6 * b.mass, 0));
}

// Trace body 18 from the bomb onward; dump manifold detail once it re-enters
// the floor slab without a contact.
const dyn = w.bodies.filter((b) => !b.isStatic);
const b18 = w.bodies.find((b) => b.id === 18);
const floor = w.bodies[0];
console.log('b18 spawn pos:', JSON.stringify(b18.position), 'halfExtents:', JSON.stringify(b18.halfExtents));
for (let i = 0; i < 200; i++) {
  w._step(1 / 120);
  const p = b18.position;
  if (p.y < 0.5 && p.y > -2) {
    let mfs = [];
    for (const mf of w.manifolds) {
      if (mf.a === b18 || mf.b === b18) {
        const other = mf.a === b18 ? mf.b : mf.a;
        mfs.push(`${other.id}${other.isStatic ? 's' : ''}:n(${mf.normal.x.toFixed(1)},${mf.normal.y.toFixed(1)},${mf.normal.z.toFixed(1)})x${mf.count}`);
      }
    }
    console.log(`step ${i} pos=(${p.x.toFixed(2)},${p.y.toFixed(2)},${p.z.toFixed(2)}) v=(${b18.velocity.x.toFixed(1)},${b18.velocity.y.toFixed(1)},${b18.velocity.z.toFixed(1)}) [${mfs.join(' ')}]`);
  }
  if (b18.position.y < -2) { console.log('--- breached at step', i); break; }
}