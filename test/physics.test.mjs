// Headless sanity checks for the physics engine (no Three.js needed).
import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { World } from '../src/world.js';

let pass = 0, fail = 0;
function check(name, cond, extra = '') {
  if (cond) { pass++; console.log(`  ok  - ${name}`); }
  else { fail++; console.log(`  FAIL- ${name} ${extra}`); }
}

function makeGround(world) {
  const g = new Body({
    shape: 'box', position: new Vec3(0, -0.5, 0),
    halfExtents: new Vec3(50, 0.5, 50), mass: 0, friction: 0.6, restitution: 0.0,
  });
  world.add(g);
  return g;
}

// --- Test 1: a box dropped on the ground comes to rest on top of it --------
{
  const w = new World({ gravity: new Vec3(0, -20, 0) });
  makeGround(w);
  const box = new Body({
    shape: 'box', position: new Vec3(0, 8, 0),
    halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.5, restitution: 0.1,
  });
  w.add(box);
  for (let i = 0; i < 600; i++) w.update(1 / 120);
  // Ground top is at y=0, so the box center should rest near y=0.5.
  check('box rests on ground', Math.abs(box.position.y - 0.5) < 0.15,
    `y=${box.position.y.toFixed(3)}`);
  check('box is nearly at rest', box.velocity.length() < 0.2,
    `v=${box.velocity.length().toFixed(3)}`);
}

// --- Test 2: a tall stack of boxes stays standing --------------------------
{
  const w = new World({ gravity: new Vec3(0, -20, 0) });
  makeGround(w);
  const size = 0.5;
  const boxes = [];
  for (let i = 0; i < 8; i++) {
    const b = new Body({
      shape: 'box', position: new Vec3(0, size + i * size * 2.02, 0),
      halfExtents: new Vec3(size, size, size), mass: 1, friction: 0.7, restitution: 0.0,
    });
    w.add(b); boxes.push(b);
  }
  for (let i = 0; i < 900; i++) w.update(1 / 120);
  // Top box should still be roughly above the bottom, stack not collapsed.
  const top = boxes[boxes.length - 1];
  const drift = Math.hypot(top.position.x, top.position.z);
  check('stack stays upright', top.position.y > 4.0 && drift < 1.5,
    `topY=${top.position.y.toFixed(2)} drift=${drift.toFixed(2)}`);
}

// --- Test 3: sphere rolls/settles and box-box side collision works ---------
{
  const w = new World({ gravity: new Vec3(0, -20, 0) });
  makeGround(w);
  const sphere = new Body({
    shape: 'sphere', position: new Vec3(0, 6, 0), radius: 0.6,
    mass: 1, friction: 0.3, restitution: 0.5,
  });
  w.add(sphere);
  for (let i = 0; i < 400; i++) w.update(1 / 120);
  check('sphere rests at radius height', Math.abs(sphere.position.y - 0.6) < 0.2,
    `y=${sphere.position.y.toFixed(3)}`);
}

// --- Test 4: two boxes colliding horizontally transfer momentum ------------
{
  const w = new World({ gravity: new Vec3(0, 0, 0) }); // no gravity, pure impact
  const a = new Body({
    shape: 'box', position: new Vec3(-3, 1, 0),
    halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.2, restitution: 0.5,
  });
  a.velocity.set(8, 0, 0);
  const b = new Body({
    shape: 'box', position: new Vec3(0, 1, 0),
    halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1, friction: 0.2, restitution: 0.5,
  });
  w.add(a); w.add(b);
  for (let i = 0; i < 200; i++) w.update(1 / 120);
  check('momentum transferred to B', b.velocity.x > 1.0, `bv=${b.velocity.x.toFixed(2)}`);
  check('A slowed after impact', a.velocity.x < 8.0, `av=${a.velocity.x.toFixed(2)}`);
}

console.log(`\n${pass} passed, ${fail} failed`);
process.exit(fail === 0 ? 0 : 1);