import { Vec3, Quat } from './math.js';

// A rigid body carries linear + angular state and the shape it collides as.
// Shapes supported: 'box' (oriented box) and 'sphere'. Static bodies have
// invMass = invInertia = 0 so they never respond to impulses (ground, walls).

let NEXT_ID = 1;

export class Body {
  constructor({
    shape = 'box',
    position = new Vec3(),
    halfExtents = null, // for box: (x, y, z) half-sizes
    radius = 0.5,       // for sphere
    mass = 1,
    restitution = 0.2,
    friction = 0.4,
    color = 0x8899ff,
    euler = null,       // initial orientation (x, y, z)
  } = {}) {
    this.id = NEXT_ID++;
    this.shape = shape;
    this.position = position.clone();
    this.velocity = new Vec3();
    this.angularVelocity = new Vec3();
    this.force = new Vec3();
    this.torque = new Vec3();
    this.quaternion = euler
      ? Quat.fromAxisAngle(new Vec3(0, 1, 0), euler.y)
      : new Quat();
    if (euler) {
      // Apply all three euler angles in sequence for arbitrary initial rotation.
      this.quaternion = new Quat()
        .multiply(Quat.fromAxisAngle(new Vec3(1, 0, 0), euler.x),
          new Quat().multiply(Quat.fromAxisAngle(new Vec3(0, 1, 0), euler.y),
            Quat.fromAxisAngle(new Vec3(0, 0, 1), euler.z)));
      this.quaternion.normalize();
    }

    this.restitution = restitution;
    this.friction = friction;
    this.color = color;

    if (shape === 'box') {
      this.halfExtents = halfExtents.clone();
      this.radius = 0;
    } else {
      this.halfExtents = null;
      this.radius = radius;
    }

    this.setMass(mass);

    // Sleeping keeps stable stacks from jittering and saves work.
    this.sleepTimer = 0;
    this.sleeping = false;
    this.sleepLinearThreshold = 0.05;
    this.sleepAngularThreshold = 0.05;
    this.sleepTimeRequired = 0.5;

    // Bounding radius for cheap broadphase rejection.
    this.boundingRadius = shape === 'sphere'
      ? radius
      : halfExtents.length();
  }

  setMass(mass) {
    if (mass <= 0) {
      // Static / infinite mass.
      this.mass = Infinity;
      this.invMass = 0;
      this.inertia = new Vec3(Infinity, Infinity, Infinity);
      this.invInertia = new Vec3(0, 0, 0);
      this.isStatic = true;
      return;
    }
    this.isStatic = false;
    this.mass = mass;
    this.invMass = 1 / mass;

    // Diagonal inertia tensor in body space.
    if (this.shape === 'box') {
      const { x, y, z } = this.halfExtents;
      // Box: I = (1/12) m (h^2 + h^2) per axis with half-extents.
      const ix = (1 / 12) * mass * (4 * y * y + 4 * z * z);
      const iy = (1 / 12) * mass * (4 * x * x + 4 * z * z);
      const iz = (1 / 12) * mass * (4 * x * x + 4 * y * y);
      this.inertia = new Vec3(ix, iy, iz);
      this.invInertia = new Vec3(1 / ix, 1 / iy, 1 / iz);
    } else {
      // Solid sphere: I = (2/5) m r^2.
      const i = 0.4 * mass * this.radius * this.radius;
      this.inertia = new Vec3(i, i, i);
      this.invInertia = new Vec3(1 / i, 1 / i, 1 / i);
    }
  }

  applyForce(f) {
    this.force.add(f);
    if (this.isStatic) this.force.set(0, 0, 0);
  }

  applyImpulse(impulse, contactOffset = null) {
    if (this.isStatic) return;
    this.velocity.addScaled(impulse, this.invMass);
    if (contactOffset) {
      const torqueImpulse = Vec3.cross(contactOffset, impulse);
      this.angularVelocity.addScaled(this.worldInvInertiaApply(torqueImpulse), 1);
    }
    this.wake();
  }

  // World-space inverse inertia applied to a vector (uses diagonal body tensor).
  worldInvInertiaApply(worldVector) {
    // Rotate vector into body space, scale by inv inertia, rotate back out.
    const q = this.quaternion;
    const inv = new Quat(-q.x, -q.y, -q.z, q.w); // conjugate = inverse for unit quat
    const bodySpace = inv.rotateVec(worldVector);
    bodySpace.x *= this.invInertia.x;
    bodySpace.y *= this.invInertia.y;
    bodySpace.z *= this.invInertia.z;
    return q.rotateVec(bodySpace);
  }

  wake() {
    this.sleeping = false;
    this.sleepTimer = 0;
  }

  // Effective mass along an impulse direction for a contact at r (from CoM).
  // k = invMass + n . ( (I^-1 (r x n)) x r ). Larger k => stiffer along n.
  normalDenominator(n, r) {
    const rn = Vec3.cross(r, n);
    const invInertiaRn = this.worldInvInertiaApply(rn);
    const crossA = Vec3.cross(invInertiaRn, r);
    return this.invMass + Vec3.dot(n, crossA);
  }

  getKineticEnergy() {
    if (this.isStatic) return 0;
    const lin = 0.5 * this.mass * this.velocity.lengthSq();
    return lin; // angular term omitted for the sleep metric
  }
}