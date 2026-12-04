import { Vec3, Quat } from './math.js';

// Collision detection produces a Manifold: a world-space normal (pointing from
// body A toward body B), a penetration depth, and up to a few contact points.
// The solver consumes these manifolds each step.

export class Manifold {
  constructor() {
    this.a = null;
    this.b = null;
    this.normal = new Vec3(); // points from A to B
    this.points = [];         // [{ position: Vec3, separation: number }]
    this.count = 0;
  }
}

const EPSILON = 1e-5;

function dot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// Component of a Vec3 by axis index (0=x, 1=y, 2=z). Vec3 has no numeric
// indices, so half-extents must be read through this helper.
function comp(v, i) { return i === 0 ? v.x : i === 1 ? v.y : v.z; }

// World-space axis directions (columns) for an oriented box from its quaternion.
function boxAxes(quat) {
  const { x, y, z, w } = quat;
  const ax = new Vec3(1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y));
  const ay = new Vec3(2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x));
  const az = new Vec3(2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y));
  return [ax, ay, az];
}

// --- Sphere vs sphere -------------------------------------------------------
function sphereSphere(m, A, B) {
  const d = Vec3.sub(B.position, A.position);
  const dist = d.length();
  const r = A.radius + B.radius;
  if (dist >= r) return false;
  const n = dist < EPSILON ? new Vec3(0, 1, 0) : d.clone().scale(1 / dist);
  m.normal = n;
  const separation = dist - r;
  const contact = Vec3.add(A.position, n.clone().scale(A.radius + separation * 0.5));
  m.points = [{ position: contact, separation }];
  m.count = 1;
  return true;
}

// --- Sphere vs oriented box -------------------------------------------------
// The closest point on the box to the sphere center gives the normal + contact.
function sphereBox(m, sphere, box) {
  const axes = boxAxes(box.quaternion);
  const he = box.halfExtents;
  const d = Vec3.sub(sphere.position, box.position);

  // Sphere center in box-local space.
  const local = new Vec3(dot(d, axes[0]), dot(d, axes[1]), dot(d, axes[2]));
  // Clamp to the box to find the closest point (per local axis).
  const clamped = new Vec3(
    Math.max(-he.x, Math.min(he.x, local.x)),
    Math.max(-he.y, Math.min(he.y, local.y)),
    Math.max(-he.z, Math.min(he.z, local.z))
  );

  // Inside test: if the center is fully inside, push out along the nearest face.
  const inside =
    Math.abs(local.x) <= he.x && Math.abs(local.y) <= he.y && Math.abs(local.z) <= he.z;

  let localNormal;
  let separation;
  let closestLocal = clamped;

  if (inside) {
    // Distances to each pair of faces; pick the shallowest to escape.
    const dx = he.x - Math.abs(local.x);
    const dy = he.y - Math.abs(local.y);
    const dz = he.z - Math.abs(local.z);
    if (dx <= dy && dx <= dz) {
      localNormal = new Vec3(Math.sign(local.x) || 1, 0, 0);
      closestLocal = new Vec3(Math.sign(local.x) * he.x, local.y, local.z);
    } else if (dy <= dz) {
      localNormal = new Vec3(0, Math.sign(local.y) || 1, 0);
      closestLocal = new Vec3(local.x, Math.sign(local.y) * he.y, local.z);
    } else {
      localNormal = new Vec3(0, 0, Math.sign(local.z) || 1);
      closestLocal = new Vec3(local.x, local.y, Math.sign(local.z) * he.z);
    }
    separation = -sphere.radius - Math.min(dx, dy, dz);
  } else {
    // Normal points from the closest point toward the sphere center.
    const delta = Vec3.sub(local, clamped);
    const dist = delta.length();
    if (dist >= sphere.radius) return false;
    separation = dist - sphere.radius;
    localNormal = dist < EPSILON ? new Vec3(0, 1, 0) : delta.scale(1 / dist);
  }

  // Back to world space. Normal points from box toward sphere.
  const nWorld = new Vec3(
    axes[0].x * localNormal.x + axes[1].x * localNormal.y + axes[2].x * localNormal.z,
    axes[0].y * localNormal.x + axes[1].y * localNormal.y + axes[2].y * localNormal.z,
    axes[0].z * localNormal.x + axes[1].z * localNormal.y + axes[2].z * localNormal.z
  );
  const closestWorld = Vec3.add(
    box.position,
    new Vec3(
      axes[0].x * closestLocal.x + axes[1].x * closestLocal.y + axes[2].x * closestLocal.z,
      axes[0].y * closestLocal.x + axes[1].y * closestLocal.y + axes[2].y * closestLocal.z,
      axes[0].z * closestLocal.x + axes[1].z * closestLocal.y + axes[2].z * closestLocal.z
    )
  );

  // Manifold normal must point from A to B. Arrange so A = box, B = sphere.
  m.a = box;
  m.b = sphere;
  m.normal = nWorld;
  m.points = [{ position: closestWorld, separation }];
  m.count = 1;
  return true;
}

// --- Box vs oriented box (full 15-axis SAT) ---------------------------------
// Tests the 6 face normals plus 9 edge-edge cross products. The axis with the
// smallest penetration (largest separation) is the manifold normal. Contact
// points come from clipping the incident face against the reference face.
function boxBox(m, A, B) {
  const Ra = boxAxes(A.quaternion);
  const Rb = boxAxes(B.quaternion);
  const ha = A.halfExtents;
  const hb = B.halfExtents;
  const t = Vec3.sub(B.position, A.position);

  // Absolute rotation matrix elements |Ra_i . Rb_j|.
  const aR = [];
  for (let i = 0; i < 3; i++) {
    aR.push([Math.abs(dot(Ra[i], Rb[0])), Math.abs(dot(Ra[i], Rb[1])), Math.abs(dot(Ra[i], Rb[2]))]);
  }
  const at = [dot(t, Ra[0]), dot(t, Ra[1]), dot(t, Ra[2])]; // t in A's frame

  // Overlap extent along each candidate axis, in A's local frame conventions.
  // faceNormal = |aR| * hb + ha - |at|; positive => still overlapping.
  const R = [
    [aR[0][0], aR[0][1], aR[0][2]],
    [aR[1][0], aR[1][1], aR[1][2]],
    [aR[2][0], aR[2][1], aR[2][2]],
  ];

  // Face axes of A (local x, y, z) and B.
  let faceA = [
    Math.abs(at[0]) - (ha.x + (R[0][0] * hb.x + R[1][0] * hb.y + R[2][0] * hb.z)),
    Math.abs(at[1]) - (ha.y + (R[0][1] * hb.x + R[1][1] * hb.y + R[2][1] * hb.z)),
    Math.abs(at[2]) - (ha.z + (R[0][2] * hb.x + R[1][2] * hb.y + R[2][2] * hb.z)),
  ];

  // Face axes of B: express t in B's frame.
  const tb = [dot(t, Rb[0]), dot(t, Rb[1]), dot(t, Rb[2])];
  const bR = [];
  for (let i = 0; i < 3; i++) {
    bR.push([Math.abs(dot(Rb[i], Ra[0])), Math.abs(dot(Rb[i], Ra[1])), Math.abs(dot(Rb[i], Ra[2]))]);
  }
  let faceB = [
    Math.abs(tb[0]) - (hb.x + (bR[0][0] * ha.x + bR[1][0] * ha.y + bR[2][0] * ha.z)),
    Math.abs(tb[1]) - (hb.y + (bR[0][1] * ha.x + bR[1][1] * ha.y + bR[2][1] * ha.z)),
    Math.abs(tb[2]) - (hb.z + (bR[0][2] * ha.x + bR[1][2] * ha.y + bR[2][2] * ha.z)),
  ];

  // Find the separating axis with the maximum separation. If any is positive,
  // the boxes are apart and there is no contact.
  let bestSep = -Infinity;
  let bestAxis = 0; // encoded: 0..2 = A faces, 3..5 = B faces, 6..14 = edges
  let bestType = 'A';
  let bestIndex = 0;

  for (let i = 0; i < 3; i++) {
    if (faceA[i] > 0) return false;
    if (faceA[i] > bestSep) { bestSep = faceA[i]; bestType = 'A'; bestIndex = i; }
    if (faceB[i] > 0) return false;
    if (faceB[i] > bestSep) { bestSep = faceB[i]; bestType = 'B'; bestIndex = i; }
  }

  // Edge-edge axes: cross products of each A edge with each B edge.
  // Only test when the two corresponding face overlaps are both negative.
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      // Skip if either adjacent face pair already separates on this edge test.
      const fi = (i + 1) % 3, fj = (j + 1) % 3;
      if (faceA[fi] > 0 && faceB[fj] > 0) continue;
      if (faceA[fj] > 0 && faceB[fi] > 0) continue;

      const c = Vec3.cross(Ra[i], Rb[j]);
      const len = c.length();
      if (len < 1e-6) continue; // parallel edges, skip
      const nn = c.scale(1 / len);

      // Project the center offset and both radii onto the edge axis.
      const proj = dot(t, nn);
      const ra = ha.x * Math.abs(dot(Ra[0], nn)) + ha.y * Math.abs(dot(Ra[1], nn)) + ha.z * Math.abs(dot(Ra[2], nn));
      const rb = hb.x * Math.abs(dot(Rb[0], nn)) + hb.y * Math.abs(dot(Rb[1], nn)) + hb.z * Math.abs(dot(Rb[2], nn));
      const sep = Math.abs(proj) - (ra + rb);
      if (sep > 0) return false;
      if (sep > bestSep) { bestSep = sep; bestType = 'E'; bestIndex = i * 3 + j; bestAxis = 6 + i * 3 + j; }
    }
  }

  return buildBoxManifold(m, A, B, Ra, Rb, ha, hb, bestType, bestIndex, t);
}

// Eight world-space corners of an oriented box.
function boxCorners(body) {
  const ax = boxAxes(body.quaternion);
  const h = body.halfExtents;
  const signs = [
    [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1],
  ];
  return signs.map(([sx, sy, sz]) => Vec3.add(body.position,
    new Vec3(
      ax[0].x * sx * h.x + ax[1].x * sy * h.y + ax[2].x * sz * h.z,
      ax[0].y * sx * h.x + ax[1].y * sy * h.y + ax[2].y * sz * h.z,
      ax[0].z * sx * h.x + ax[1].z * sy * h.y + ax[2].z * sz * h.z
    )));
}

// Reference-face selection: among a box's 3 face axes, the one whose outward
// normal is most aligned with `dir`. Returns { index, sign } so the outward
// normal is sign * axis[index].
function mostAlignedFace(axes, dir) {
  let bi = 0, bScore = -1, bSign = 1;
  for (let i = 0; i < 3; i++) {
    const d = dot(axes[i], dir);
    if (Math.abs(d) > bScore) { bScore = Math.abs(d); bi = i; bSign = Math.sign(d) || 1; }
  }
  return { index: bi, sign: bSign };
}

// The four sign-triple corners of a box's face perpendicular to local axis
// `i` on the `sign` side (+1 or -1), ordered so consecutive pairs share an
// edge (needed for polygon clipping).
function faceCornerIndices(i, sign) {
  // Four (other0, other1) combinations spanning the face's two free axes.
  const combos = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
  const out = [];
  for (const [a, b] of combos) {
    const t = [0, 0, 0];
    const others = [0, 1, 2].filter((k) => k !== i);
    t[others[0]] = a;
    t[others[1]] = b;
    t[i] = sign;
    out.push(t);
  }
  return out;
}

function cornerWorldPos(body, ax, h, sx, sy, sz) {
  return Vec3.add(body.position, new Vec3(
    ax[0].x * sx * h.x + ax[1].x * sy * h.y + ax[2].x * sz * h.z,
    ax[0].y * sx * h.x + ax[1].y * sy * h.y + ax[2].y * sz * h.z,
    ax[0].z * sx * h.x + ax[1].z * sy * h.y + ax[2].z * sz * h.z
  ));
}

function buildBoxManifold(m, A, B, Ra, Rb, ha, hb, bestType, bestIndex, t) {
  // World normal A -> B.
  let nWorld;
  if (bestType === 'A') nWorld = Ra[bestIndex].clone();
  else if (bestType === 'B') nWorld = Rb[bestIndex].clone().scale(-1);
  else {
    const i = Math.floor(bestIndex / 3), j = bestIndex % 3;
    const c = Vec3.cross(Ra[i], Rb[j]);
    nWorld = dot(c, t) < 0 ? c.scale(-1) : c;
  }
  if (dot(nWorld, t) < 0) nWorld.scale(-1);
  nWorld.normalize();
  m.a = A; m.b = B; m.normal = nWorld;

  // Reference box owns the face the normal exits; incident is the other.
  const refIsA = bestType !== 'B';
  const refBox = refIsA ? A : B;
  const incBox = refIsA ? B : A;
  const refAx = refIsA ? Ra : Rb;
  const refHe = refIsA ? ha : hb;
  const incAx = refIsA ? Rb : Ra;
  const incHe = refIsA ? hb : ha;

  // Outward normal of the reference face points along +n if ref is A, else -n.
  const refOutward = refIsA ? nWorld.clone() : nWorld.clone().scale(-1);
  const rf = mostAlignedFace(refAx, refOutward);
  const refFaceN = refAx[rf.index].clone().scale(rf.sign);
  const refFaceCenter = Vec3.add(refBox.position, refFaceN.clone().scale(comp(refHe, rf.index)));

  // Incident face: the face of incBox whose outward normal most opposes refFaceN.
  const inf = mostAlignedFace(incAx, refFaceN.clone().scale(-1));
  const incIdx = faceCornerIndices(inf.index, inf.sign);
  let poly = incIdx.map(([sx, sy, sz]) => cornerWorldPos(incBox, incAx, incHe, sx, sy, sz));

  // Clip the incident polygon to the reference face's rectangular extent using
  // four side planes (two along each in-face axis).
  const sideU = refAx[(rf.index + 1) % 3].clone();
  const sideV = refAx[(rf.index + 2) % 3].clone();
  const lu = comp(refHe, (rf.index + 1) % 3);
  const lv = comp(refHe, (rf.index + 2) % 3);
  const planes = [
    [Vec3.add(refFaceCenter, sideU.clone().scale(lu)), sideU],
    [Vec3.add(refFaceCenter, sideU.clone().scale(-lu)), sideU.clone().scale(-1)],
    [Vec3.add(refFaceCenter, sideV.clone().scale(lv)), sideV],
    [Vec3.add(refFaceCenter, sideV.clone().scale(-lv)), sideV.clone().scale(-1)],
  ];
  for (const [pp, nn] of planes) {
    poly = clipPolygonHalfSpace(poly, pp, nn);
    if (poly.length === 0) break;
  }

  // Keep points that penetrate the reference face plane (separation <= 0).
  for (const p of poly) {
    const sep = dot(Vec3.sub(p, refFaceCenter), refFaceN);
    if (sep <= 0.01) m.points.push({ position: p, separation: sep });
  }

  // Fallback: if clipping left nothing, use the deepest incident corner.
  if (m.points.length === 0) {
    let best = null, bestSep = Infinity;
    for (const p of poly) {
      const sep = dot(Vec3.sub(p, refFaceCenter), refFaceN);
      if (sep < bestSep) { bestSep = sep; best = p; }
    }
    if (best) m.points.push({ position: best, separation: Math.min(bestSep, 0) });
  }
  m.count = m.points.length;
  return m.count > 0;
}

// Sutherland-Hodgman clip of a convex polygon against one plane. Keeps the
// part where dot(p - planePoint, normal) <= 0 (the "inside" half-space).
function clipPolygonHalfSpace(poly, planePoint, normal) {
  if (poly.length === 0) return poly;
  const out = [];
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const cur = poly[i];
    const nxt = poly[(i + 1) % n];
    const dc = dot(Vec3.sub(cur, planePoint), normal);
    const dn = dot(Vec3.sub(nxt, planePoint), normal);
    if (dc <= 0) out.push(cur);
    if ((dc < 0 && dn > 0) || (dc > 0 && dn < 0)) {
      const u = dc / (dc - dn);
      out.push(Vec3.add(cur, Vec3.sub(nxt, cur).scale(u)));
    }
  }
  return out;
}

// Public entry point: detect a collision between two bodies into manifold m.
// Returns true when they overlap. The normal always points from A to B.
export function collide(A, B, m) {
  m.points.length = 0;
  m.count = 0;
  m.a = A;
  m.b = B;

  const aSphere = A.shape === 'sphere';
  const bSphere = B.shape === 'sphere';

  if (aSphere && bSphere) return sphereSphere(m, A, B);

  // sphereBox always sets m.a = box, m.b = sphere, with the normal pointing
  // from the box toward the sphere. Call it with (sphere, box) and then fix up
  // the body roles and normal direction so the manifold reads A -> B.
  if (aSphere) {
    // A = sphere, B = box.
    const ok = sphereBox(m, A, B);
    if (ok) { m.a = A; m.b = B; m.normal.scale(-1); }
    return ok;
  }
  if (bSphere) {
    // A = box, B = sphere.
    const ok = sphereBox(m, B, A);
    if (ok) { m.a = A; m.b = B; } // already A(box) -> B(sphere)
    return ok;
  }
  return boxBox(m, A, B);
}

// Cheap bounding-sphere overlap test used before the narrowphase.
export function boundingOverlap(A, B) {
  const dx = B.position.x - A.position.x;
  const dy = B.position.y - A.position.y;
  const dz = B.position.z - A.position.z;
  const r = A.boundingRadius + B.boundingRadius;
  return dx * dx + dy * dy + dz * dz <= r * r;
}