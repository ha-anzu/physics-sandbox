// Minimal linear algebra for a from-scratch rigid body engine.
// Vec3 and Quat are stored as plain number triples/quads and operated on
// with free functions so hot loops stay allocation-light.

export class Vec3 {
  constructor(x = 0, y = 0, z = 0) {
    this.x = x;
    this.y = y;
    this.z = z;
  }
  set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
  copy(v) { this.x = v.x; this.y = v.y; this.z = v.z; return this; }
  clone() { return new Vec3(this.x, this.y, this.z); }
  add(v) { this.x += v.x; this.y += v.y; this.z += v.z; return this; }
  sub(v) { this.x -= v.x; this.y -= v.y; this.z -= v.z; return this; }
  scale(s) { this.x *= s; this.y *= s; this.z *= s; return this; }
  addScaled(v, s) { this.x += v.x * s; this.y += v.y * s; this.z += v.z * s; return this; }
  dot(v) { return this.x * v.x + this.y * v.y + this.z * v.z; }
  lengthSq() { return this.x * this.x + this.y * this.y + this.z * this.z; }
  length() { return Math.sqrt(this.lengthSq()); }
  normalize() {
    const l = this.length();
    if (l > 1e-9) this.scale(1 / l);
    return this;
  }
  cross(v) {
    const x = this.y * v.z - this.z * v.y;
    const y = this.z * v.x - this.x * v.z;
    const z = this.x * v.y - this.y * v.x;
    this.x = x; this.y = y; this.z = z;
    return this;
  }
  equals(v) { return this.x === v.x && this.y === v.y && this.z === v.z; }
  near(v, eps = 1e-6) {
    return Math.abs(this.x - v.x) <= eps &&
           Math.abs(this.y - v.y) <= eps &&
           Math.abs(this.z - v.z) <= eps;
  }
  static add(a, b) { return new Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
  static sub(a, b) { return new Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
  static scale(v, s) { return new Vec3(v.x * s, v.y * s, v.z * s); }
  static dot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
  static cross(a, b) {
    return new Vec3(
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x
    );
  }
  static zero() { return new Vec3(0, 0, 0); }
}

// Quaternion (x, y, z, w). Used to orient bodies; rotateVec maps body-space
// vectors into world space.
export class Quat {
  constructor(x = 0, y = 0, z = 0, w = 1) {
    this.x = x; this.y = y; this.z = z; this.w = w;
  }
  set(x, y, z, w) { this.x = x; this.y = y; this.z = z; this.w = w; return this; }
  clone() { return new Quat(this.x, this.y, this.z, this.w); }
  copy(q) { this.x = q.x; this.y = q.y; this.z = q.z; this.w = q.w; return this; }

  // Hamilton product: this = a * b (apply b first, then a).
  multiply(a, b) {
    const ax = a.x, ay = a.y, az = a.z, aw = a.w;
    const bx = b.x, by = b.y, bz = b.z, bw = b.w;
    this.x = aw * bx + ax * bw + ay * bz - az * by;
    this.y = aw * by - ax * bz + ay * bw + az * bx;
    this.z = aw * bz + ax * by - ay * bx + az * bw;
    this.w = aw * bw - ax * bx - ay * by - az * bz;
    return this;
  }

  normalize() {
    let l = Math.sqrt(this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w);
    if (l < 1e-9) { this.set(0, 0, 0, 1); return this; }
    this.x /= l; this.y /= l; this.z /= l; this.w /= l;
    return this;
  }

  // Rotate vector v by this quaternion: v' = q * v * q^-1 (expanded form).
  rotateVec(v) {
    const { x, y, z, w } = this;
    // t = 2 * (q_vec x v)
    const tx = 2 * (y * v.z - z * v.y);
    const ty = 2 * (z * v.x - x * v.z);
    const tz = 2 * (x * v.y - y * v.x);
    // v' = v + w * t + q_vec x t
    return new Vec3(
      v.x + w * tx + (y * tz - z * ty),
      v.y + w * ty + (z * tx - x * tz),
      v.z + w * tz + (x * ty - y * tx)
    );
  }

  // Integrate orientation by angular velocity w over dt (small-angle exp map).
  integrate(w, dt) {
    const halfDt = dt * 0.5;
    const wx = w.x * halfDt, wy = w.y * halfDt, wz = w.z * halfDt;
    const qx = this.x, qy = this.y, qz = this.z, qw = this.w;
    // q' = q + 0.5 * omega_quat * q  where omega_quat = (wx, wy, wz, 0)
    const nx = qx + (wx * qw + wy * qz - wz * qy);
    const ny = qy + (wy * qw + wz * qx - wx * qz);
    const nz = qz + (wz * qw + wx * qy - wy * qx);
    const nw = qw + (-wx * qx - wy * qy - wz * qz);
    this.set(nx, ny, nz, nw).normalize();
    return this;
  }

  // Build from an axis-angle rotation.
  static fromAxisAngle(axis, angle) {
    const half = angle * 0.5;
    const s = Math.sin(half);
    return new Quat(axis.x * s, axis.y * s, axis.z * s, Math.cos(half)).normalize();
  }
}

export function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}