import { Vec3, Quat } from './math.js';

// Sequential-impulse solver. Each contact point carries an accumulated normal
// impulse (Pn) and two tangent (friction) impulses. Impulses are clamped and
// re-solved over several iterations, which is what makes tall stacks settle
// instead of jittering apart.

export const VELOCITY_ITERATIONS = 10;
const BAUMGARTE = 0.2;            // position-error correction factor (per second)
const PENETRATION_SLOP = 0.01;    // allowed overlap before we push back
const RESTITUTION_THRESHOLD = 1.0; // skip bounce below this closing speed
const MAX_CORRECTION_SPEED = 10;  // cap on Baumgarte push-out velocity

// Per-point cached data computed once per step, before iterations.
class ContactPoint {
  constructor() {
    this.rA = new Vec3();
    this.rB = new Vec3();
    this.normalMass = 0;
    this.tangentMass1 = 0;
    this.tangentMass2 = 0;
    this.restitutionTarget = 0; // desired separating speed (from pre-solve vn)
    this.bias = 0; // Baumgarte push-out velocity
    this.Pn = 0;
    this.Pt1 = 0;
    this.Pt2 = 0;
    this.lastBiasImpulse = 0; // bias impulse from the last iteration (for friction limit)
  }
}

// One colliding pair with its manifold and solved contact points.
export class Contact {
  constructor() {
    this.A = null;
    this.B = null;
    this.anchorA = false; // A was asleep when prepared: treated as infinite mass
    this.anchorB = false;
    this.normal = new Vec3();
    this.points = []; // ContactPoint[]
    this.friction = 0;
    this.restitution = 0;
  }
}

// Relative velocity at a contact: (vB + wB x rB) - (vA + wA x rA).
function relativeVelocity(A, B, rA, rB, out) {
  const vA = Vec3.add(A.velocity, Vec3.cross(A.angularVelocity, rA));
  const vB = Vec3.add(B.velocity, Vec3.cross(B.angularVelocity, rB));
  out.copy(vB).sub(vA);
  return out;
}

export class Solver {
  constructor() {
    this.contacts = [];
    this._v = new Vec3();
    this._vt = new Vec3();
  }

  // Build contact constraints from manifolds produced by the collision pass.
  // `store` is a Map<pairKey -> [{Pn,Pt1,Pt2}, ...]> used for warm starting.
  prepare(manifolds, store, dt = 1 / 120) {
    this._dt = dt;
    this.contacts.length = 0;
    for (const mf of manifolds) {
      if (mf.count === 0) continue;
      const A = mf.a, B = mf.b;
      // Skip pairs where both bodies are static.
      if (A.isStatic && B.isStatic) continue;

      const key = A.id < B.id ? `${A.id}:${B.id}` : `${B.id}:${A.id}`;
      let slots = store.get(key);
      if (!slots) { slots = []; store.set(key, slots); }

      const c = new Contact();
      c.A = A; c.B = B;
      c.normal.copy(mf.normal);
      c.friction = Math.sqrt(A.friction * B.friction);
      c.restitution = Math.min(A.restitution, B.restitution);
      c.slots = slots;
      slots.length = mf.points.length;

      for (let i = 0; i < mf.points.length; i++) {
        const pt = mf.points[i];
        const cp = new ContactPoint();
        cp.rA.copy(Vec3.sub(pt.position, A.position));
        cp.rB.copy(Vec3.sub(pt.position, B.position));

        const n = c.normal;
        // Sleeping bodies contribute no inverse mass, so they anchor contacts.
        cp.normalMass = 1 / this._denom(c, n, cp.rA, n, cp.rB);

        // Build a tangent basis (t1, t2) perpendicular to the normal.
        const t1 = tangent1(n, new Vec3());
        const t2 = Vec3.cross(n, t1);
        cp.tangentMass1 = 1 / this._denom(c, t1, cp.rA, t1, cp.rB);
        cp.tangentMass2 = 1 / this._denom(c, t2, cp.rA, t2, cp.rB);

        // Restitution: remember the closing speed so the solver can target a
        // separating speed of e * |vn| once, instead of re-adding a bias every
        // iteration (which makes the impulse grow without bound).
        const rv = relativeVelocity(A, B, cp.rA, cp.rB, this._v);
        const vn = Vec3.dot(rv, n);
        cp.restitutionTarget = vn < -RESTITUTION_THRESHOLD ? -c.restitution * vn : 0;

        // Baumgarte position correction, scaled by the timestep so the push-out
        // velocity is frame-rate independent. Capped so a large overlap cannot
        // launch bodies at extreme speeds.
        const pen = -pt.separation;
        cp.bias = Math.min((BAUMGARTE / dt) * Math.max(pen - PENETRATION_SLOP, 0), MAX_CORRECTION_SPEED);

        // Warm-start from last frame's impulses for this contact slot.
        const slot = slots[i] || (slots[i] = { Pn: 0, Pt1: 0, Pt2: 0 });
        cp.Pn = slot.Pn;
        cp.Pt1 = slot.Pt1;
        cp.Pt2 = slot.Pt2;

        c.points.push(cp);
      }
      this.contacts.push(c);
    }
  }

  // Persist solved impulses back into the store for next frame's warm start.
  writeBack() {
    for (const c of this.contacts) {
      for (let i = 0; i < c.points.length; i++) {
        const cp = c.points[i];
        const slot = c.slots[i];
        if (slot) { slot.Pn = cp.Pn; slot.Pt1 = cp.Pt1; slot.Pt2 = cp.Pt2; }
      }
    }
  }

  // Apply the accumulated (warm-start) impulses once before iterating.
  warmStart() {
    for (const c of this.contacts) {
      const A = c.A, B = c.B, n = c.normal;
      const t1 = tangent1(n, this._vt);
      const t2 = Vec3.cross(n, t1);
      for (const cp of c.points) {
        const P = new Vec3()
          .addScaled(n, cp.Pn)
          .addScaled(t1, cp.Pt1)
          .addScaled(t2, cp.Pt2);
        applyImpulse(A, B, cp.rA, cp.rB, P);
      }
    }
  }

  // Iterate the normal + friction constraints.
  solve() {
    for (let iter = 0; iter < VELOCITY_ITERATIONS; iter++) {
      for (const c of this.contacts) {
        this._solveContact(c);
      }
    }
  }

  // Effective inverse mass along a direction, treating anchor bodies as
  // static.
  _denom(c, nA, rA, nB, rB) {
    let d = 0;
    if (!c.A.isStatic && !c.anchorA) d += c.A.normalDenominator(nA, rA);
    if (!c.B.isStatic && !c.anchorB) d += c.B.normalDenominator(nB, rB);
    return d;
  }

  _solveContact(c) {
    const A = c.A, B = c.B, n = c.normal;
    const t1 = tangent1(n, this._vt);
    const t2 = Vec3.cross(n, t1);

    for (const cp of c.points) {
      // --- Normal constraint ---
      // Target: after solving, the contact should separate at restitutionTarget
      // (or at least not approach). The impulse is accumulated across points and
      // clamped >= 0; each iteration only removes the remaining violation.
      const rv = relativeVelocity(A, B, cp.rA, cp.rB, this._v);
      const vn = Vec3.dot(rv, n);
      // Desired post-solve normal velocity: max(restitutionTarget, 0) plus the
      // Baumgarte push-out. Never let the target exceed what is needed.
      const target = Math.max(cp.restitutionTarget, cp.bias);
      // Baumgarte push-out is not real load: it must never count toward the
      // friction limit, or a resting stack would freeze its own creep as
      // friction and drift. Solve the bias and the impact-removal parts as
      // separate impulses and sum them when applying.
      const biasTarget = Math.min(Math.max(cp.bias - vn, 0), cp.bias);
      const biasImpulse = biasTarget * cp.normalMass;
      let dPn = cp.normalMass * (Math.max(cp.restitutionTarget, 0) - vn);
      // Accumulate and clamp to non-negative (contacts only push).
      const oldPn = cp.Pn;
      cp.Pn = Math.max(oldPn + dPn, 0);
      dPn = cp.Pn - oldPn;
      cp.lastBiasImpulse = biasImpulse;
      applyImpulse(A, B, cp.rA, cp.rB, n.clone().scale(dPn + biasImpulse));

      // --- Friction constraints (Coulomb, clamped to mu * Pn) ---
      const rv2 = relativeVelocity(A, B, cp.rA, cp.rB, this._v);
      let dPt1 = cp.tangentMass1 * -Vec3.dot(rv2, t1);
      const maxPt = c.friction * (cp.Pn + cp.lastBiasImpulse);
      const oldPt1 = cp.Pt1;
      cp.Pt1 = clamp(cp.Pt1 + dPt1, -maxPt, maxPt);
      dPt1 = cp.Pt1 - oldPt1;
      applyImpulse(A, B, cp.rA, cp.rB, t1.clone().scale(dPt1));

      let dPt2 = cp.tangentMass2 * -Vec3.dot(rv2, t2);
      const oldPt2 = cp.Pt2;
      cp.Pt2 = clamp(cp.Pt2 + dPt2, -maxPt, maxPt);
      dPt2 = cp.Pt2 - oldPt2;
      applyImpulse(A, B, cp.rA, cp.rB, t2.clone().scale(dPt2));
    }
  }
}

// Distribute an impulse between the two bodies. P is the impulse applied to B;
// by Newton's third law A receives -P. Sleeping bodies act as anchors here:
// the caller decides when a sleeper wakes (see Solver.stabilizePositions).
function applyImpulse(A, B, rA, rB, P) {
  if (!A.isStatic && !A.sleeping) {
    A.velocity.addScaled(P, -A.invMass);
    A.angularVelocity.addScaled(A.worldInvInertiaApply(Vec3.cross(rA, P.clone().scale(-1))), 1);
  }
  if (!B.isStatic && !B.sleeping) {
    B.velocity.addScaled(P, B.invMass);
    B.angularVelocity.addScaled(B.worldInvInertiaApply(Vec3.cross(rB, P)), 1);
  }
}

// A unit vector perpendicular to n, chosen to avoid degeneracy when n is near
// a coordinate axis.
function tangent1(n, out) {
  if (Math.abs(n.x) > Math.abs(n.y)) out.set(-n.y, n.x, 0);
  else out.set(0, -n.z, n.y);
  // Project out the n component and normalize.
  out.addScaled(n, -Vec3.dot(out, n));
  if (out.lengthSq() > 1e-12) out.normalize();
  else out.set(1, 0, 0);
  return out;
}

function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }