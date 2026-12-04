import { Vec3 } from './math.js';
import { Body } from './rigidbody.js';
import { Manifold, collide, boundingOverlap } from './collision.js';
import { Solver } from './solver.js';

// The World owns the bodies, runs the fixed-timestep simulation loop, and
// keeps a persistent contact cache so the solver can warm-start impulses.

export class World {
  constructor({ gravity = new Vec3(0, -20, 0) } = {}) {
    this.bodies = [];
    this.gravity = gravity;
    this.solver = new Solver();
    this.manifolds = [];
    this.contactCache = new Map();   // "idA:idB" -> Manifold
    this.impulseStore = new Map();   // "idA:idB" -> [{Pn,Pt1,Pt2}] for warm start

    this.fixedDt = 1 / 120;
    this.velocityIterations = 10;
    this.positionIterations = 4;
    this._accumulator = 0;
  }

  add(body) {
    this.bodies.push(body);
    return body;
  }

  remove(body) {
    const i = this.bodies.indexOf(body);
    if (i >= 0) this.bodies.splice(i, 1);
  }

  clearDynamic() {
    this.bodies = this.bodies.filter((b) => b.isStatic);
    this.contactCache.clear();
    this.impulseStore.clear();
  }

  // Advance the simulation by real elapsed time using a fixed-timestep loop.
  update(elapsed) {
    this._accumulator += Math.min(elapsed, 0.1); // clamp huge frame gaps
    while (this._accumulator >= this.fixedDt) {
      this._step(this.fixedDt);
      this._accumulator -= this.fixedDt;
    }
  }

  _pairKey(a, b) {
    return a.id < b.id ? `${a.id}:${b.id}` : `${b.id}:${a.id}`;
  }

  _step(dt) {
    const bodies = this.bodies;

    // 1. Apply gravity and pre-step forces to velocities.
    for (const b of bodies) {
      if (b.isStatic || b.sleeping) continue;
      b.velocity.addScaled(this.gravity, dt);
      b.velocity.addScaled(b.force, b.invMass * dt);
      b.angularVelocity.addScaled(b.torque, 1); // torque already in body units
    }

    // 2. Broadphase: bounding-sphere rejection over all dynamic pairs.
    const pairs = [];
    for (let i = 0; i < bodies.length; i++) {
      for (let j = i + 1; j < bodies.length; j++) {
        const A = bodies[i], B = bodies[j];
        if (A.isStatic && B.isStatic) continue;
        // Skip a pair if both are asleep.
        if (A.sleeping && B.sleeping) continue;
        if (!boundingOverlap(A, B)) continue;
        pairs.push([A, B]);
      }
    }

    // 3. Narrowphase into persistent manifolds (preserves warm-start impulses).
    this.manifolds.length = 0;
    for (const [A, B] of pairs) {
      const key = this._pairKey(A, B);
      let mf = this.contactCache.get(key);
      if (!mf) { mf = new Manifold(); this.contactCache.set(key, mf); }
      if (collide(A, B, mf)) this.manifolds.push(mf);
      else this.contactCache.delete(key);
    }

    // 4. Solve velocity constraints with warm starting.
    this.solver.prepare(this.manifolds, this.impulseStore, dt);
    this.solver.warmStart();
    this.solver.solve();
    this.solver.writeBack();

    // Prune warm-start slots for pairs that are no longer in contact.
    const live = new Set(this.manifolds.map((mf) => this._pairKey(mf.a, mf.b)));
    for (const key of [...this.impulseStore.keys()]) {
      if (!live.has(key)) this.impulseStore.delete(key);
    }

    // 5. Integrate velocities into positions and orientations.
    for (const b of bodies) {
      if (b.isStatic || b.sleeping) continue;
      b.position.addScaled(b.velocity, dt);
      b.quaternion.integrate(b.angularVelocity, dt);
      b.force.set(0, 0, 0);
      b.torque.set(0, 0, 0);
      this._updateSleep(b, dt);
    }
  }

  _updateSleep(b, dt) {
    const linSq = b.velocity.lengthSq();
    const angSq = b.angularVelocity.lengthSq();
    if (linSq < b.sleepLinearThreshold * b.sleepLinearThreshold &&
        angSq < b.sleepAngularThreshold * b.sleepAngularThreshold) {
      b.sleepTimer += dt;
      if (b.sleepTimer >= b.sleepTimeRequired) {
        b.sleeping = true;
        b.velocity.set(0, 0, 0);
        b.angularVelocity.set(0, 0, 0);
      }
    } else {
      b.sleepTimer = 0;
      b.sleeping = false;
    }
  }

  // Wake a body and any body touching it (used when something is grabbed).
  wakeBody(b) {
    b.wake();
  }
}