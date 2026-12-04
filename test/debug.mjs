import { Vec3 } from '../src/math.js';
import { Body } from '../src/rigidbody.js';
import { Manifold, collide } from '../src/collision.js';

globalThis.__DBG = true;

// Box resting slightly into a ground box.
const ground = new Body({
  shape: 'box', position: new Vec3(0, -0.5, 0),
  halfExtents: new Vec3(50, 0.5, 50), mass: 0,
});
const box = new Body({
  shape: 'box', position: new Vec3(0, 0.4, 0), // overlapping ground top (y=0)
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1,
});

const m = new Manifold();
const hit = collide(ground, box, m);
console.log('collide result:', hit);
console.log('normal:', m.normal.x.toFixed(3), m.normal.y.toFixed(3), m.normal.z.toFixed(3));
console.log('count:', m.count);
console.log('points:', m.points.map(p => `sep=${p.separation.toFixed(3)} pos=(${p.position.x.toFixed(2)},${p.position.y.toFixed(2)},${p.position.z.toFixed(2)})`));

// Two boxes side by side overlapping.
const a = new Body({ shape: 'box', position: new Vec3(-0.9, 1, 0), halfExtents: new Vec3(0.5,0.5,0.5), mass:1 });
const b = new Body({ shape: 'box', position: new Vec3(0, 1, 0), halfExtents: new Vec3(0.5,0.5,0.5), mass:1 });
const m2 = new Manifold();
const hit2 = collide(a, b, m2);
console.log('\nside-by-side collide:', hit2, 'count:', m2.count);
console.log('normal:', m2.normal.x.toFixed(3), m2.normal.y.toFixed(3), m2.normal.z.toFixed(3));
console.log('points:', m2.points.map(p => `sep=${p.separation.toFixed(3)}`));