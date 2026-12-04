// Reproduce the bomb explosion: tower + scattered boxes, radial impulse.
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

const ARENA = 24;
function staticBox(w, hx, hy, hz, x, y, z) {
  w.add(new Body({ shape: 'box', position: new Vec3(x, y, z), halfExtents: new Vec3(hx, hy, hz), mass: 0, friction: 0.6, restitution: 0.05 }));
}

const w = new World({ gravity: new Vec3(0, -20, 0) });
staticBox(w, ARENA, 0.5, ARENA, 0, -0.5, 0);
const wallH = 6;
staticBox(w, ARENA, wallH, 0.5, 0, wallH, -ARENA + 0.5);
staticBox(w, ARENA, wallH, 0.5, 0, wallH, ARENA - 0.5);
staticBox(w, 0.5, wallH, ARENA, -ARENA + 0.5, wallH, 0);
staticBox(w, 0.5, wallH, ARENA, ARENA - 0.5, wallH, 0);

const size = 0.7;
for (let i = 0; i < 8; i++) {
  w.add(new Body({
    shape: 'box', position: new Vec3(0, 0.7 + i * size * 2.02, 0),
    halfExtents: new Vec3(size, size, size), mass: size * size * size * 40,
    restitution: 0.05, friction: 0.7,
  }));
}
let seed = 1;
function rnd() { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }
for (let i = 0; i < 6; i++) {
  const hx = 0.4 + rnd() * 0.5, hy = 0.4 + rnd() * 0.5, hz = 0.4 + rnd() * 0.5;
  w.add(new Body({
    shape: 'box', position: new Vec3(-8 + rnd() * 16, 10 + rnd() * 8, -8 + rnd() * 16),
    halfExtents: new Vec3(hx, hy, hz), mass: hx * hy * hz * 40,
    restitution: 0.15, friction: 0.5,
    euler: new Vec3(rnd() * 0.4, rnd() * Math.PI, rnd() * 0.4),
  }));
}
for (let i = 0; i < 4; i++) {
  const r = 0.5 + rnd() * 0.5;
  w.add(new Body({
    shape: 'sphere', position: new Vec3(-8 + rnd() * 16, 10 + rnd() * 8, -8 + rnd() * 16),
    radius: r, mass: r * r * r * 20, restitution: 0.45, friction: 0.35,
  }));
}

for (let i = 0; i < 600; i++) w._step(1 / 120);

const dyn = w.bodies.filter((b) => !b.isStatic);
console.log('settled:', dyn.map((b) => b.sleeping).join(','));

// Bomb, same as main.js.
for (const b of dyn) {
  const dir = Vec3.sub(b.position, new Vec3(0, 1, 0));
  dir.y = 0;
  if (dir.lengthSq() < 1e-4) dir.set(rnd() - 0.5, 0, rnd() - 0.5);
  dir.normalize();
  b.wake();
  b.applyImpulse(dir.scale(18 * b.mass));
  b.applyImpulse(new Vec3(0, 6 * b.mass, 0));
}

for (let i = 0; i < 1200; i++) {
  w._step(1 / 120);
  // Track the first body that dips below the floor.
  if (globalThis._watch === undefined) {
    const cand = dyn.find((b) => b.position.y < 0.2 && b.velocity.y < -8 && Math.abs(b.position.z) > 20);
    if (cand) globalThis._watch = cand;
  }
  const watched = globalThis._watch;
  if (watched && watched.position.y < 0 && i >= 140 && i <= 150) {
    const floor = w.bodies[0];
    console.log(`  pre-collide check id18 vs floor:`, JSON.stringify({
      pos: watched.position, he: watched.halfExtents,
      floorDist: Math.hypot(watched.position.x - floor.position.x, watched.position.y - floor.position.y, watched.position.z - floor.position.z),
      radii: [watched.boundingRadius, floor.boundingRadius],
    }));
    console.log(`step ${i}: watch pos=(${watched.position.x.toFixed(2)},${watched.position.y.toFixed(2)},${watched.position.z.toFixed(2)}) v=(${watched.velocity.x.toFixed(1)},${watched.velocity.y.toFixed(1)},${watched.velocity.z.toFixed(1)}) shape=${watched.shape} id=${watched.id}`);
    for (const c of w.solver.contacts) {
      if (c.A === watched || c.B === watched) {
        console.log('   contact with', c.A === watched ? c.B.id + c.B.shape : c.A.id + c.A.shape, 'n=', c.normal.x.toFixed(2), c.normal.y.toFixed(2), c.normal.z.toFixed(2), 'pts=', c.points.map((p) => p.separation.toFixed(3)).join(','));
      }
    }
    if (watched.position.y < -8) break;
  }
  if (i % 60 === 0) {
    const maxV = Math.max(...dyn.map((b) => b.velocity.length()));
    const minY = Math.min(...dyn.map((b) => b.position.y));
    console.log(`t=${(i / 120).toFixed(1)}s maxV=${maxV.toFixed(1)} minY=${minY.toFixed(2)}`);
  }
  const bad = dyn.find((b) => b.position.y < -5 || b.velocity.length() > 60);
  if (bad) {
    console.log('BAD BODY at step', i, bad.shape, 'pos=', bad.position.x.toFixed(2), bad.position.y.toFixed(2), bad.position.z.toFixed(2), 'v=', bad.velocity.length().toFixed(1));
    break;
  }
}