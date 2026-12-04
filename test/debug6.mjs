// Verify worldInvInertiaApply and normalDenominator numerically.
import { Vec3, Quat } from '../src/math.js';
import { Body } from '../src/rigidbody.js';

const b = new Body({
  shape: 'box', position: new Vec3(0, 0, 0),
  halfExtents: new Vec3(0.5, 0.5, 0.5), mass: 1,
});
console.log('invInertia', b.invInertia.x, b.invInertia.y, b.invInertia.z);

// Identity rotation: world = body.
const v = new Vec3(1, 2, 3);
const out = b.worldInvInertiaApply(v);
console.log('identity rotate:', out.x, out.y, out.z, 'expect', v.x * 6, v.y * 6, v.z * 6);

// 90 deg rotation about y: q = (0, sin45, 0, cos45).
const q = Quat.fromAxisAngle(new Vec3(0, 1, 0), Math.PI / 2);
b.quaternion = q;
const v2 = new Vec3(1, 0, 0); // body x-axis
const out2 = b.worldInvInertiaApply(v2);
console.log('quat', q.x.toFixed(3), q.y.toFixed(3), q.z.toFixed(3), q.w.toFixed(3));
console.log('rotate body-x by +90 about y:', out2.x.toFixed(3), out2.y.toFixed(3), out2.z.toFixed(3),
  'expect (0, 0, -1) for right-handed +90... or (0,0,1)?');

// Check rotateVec directly: q * (1,0,0) * q^-1 should be (0,0,-1) for +90 about y
// (right-hand rule: x rotates toward -z? No: +90 about y takes +x to -z... let's see)
const rv = q.rotateVec(new Vec3(1, 0, 0));
console.log('q.rotateVec(x):', rv.x.toFixed(3), rv.y.toFixed(3), rv.z.toFixed(3));

// Cross-check: angular velocity integration. w = (0, 1, 0), dt small.
// q should rotate +x toward... dq = 0.5 * w x q... For w=+y, a point at +x moves toward +z? No.
// Right-hand rule about +y: +x -> -z -> -x -> +z. Wait: curl fingers from +z to +x...
// Standard: rotation about +y by angle theta takes +x to (cos theta, 0, -sin theta).
// So +90 about y: +x -> (0, 0, -1). Let's verify what the code gives.

// Also verify normalDenominator with a known case:
// Body at origin, contact at r = (0.5, 0.5, 0) (top corner), n = (0, 1, 0).
// k = invMass + n . ((I^-1 (r x n)) x r)
// r x n = (0.5,0.5,0) x (0,1,0) = (0.5*0 - 0*1, 0*0 - 0.5*0, 0.5*1 - 0.5*0) = (0, 0, 0.5)
// I^-1 (0,0,0.5) = (0, 0, 3)
// (0,0,3) x (0.5,0.5,0) = (0*0 - 3*0.5, 3*0.5 - 0*0, 0*0.5 - 0*0.5) = (-1.5, 1.5, 0)
// n . (-1.5, 1.5, 0) = 1.5
// k = 1 + 1.5 = 2.5
const r = new Vec3(0.5, 0.5, 0);
const n = new Vec3(0, 1, 0);
b.quaternion = new Quat();
const k = b.normalDenominator(n, r);
console.log('normalDenominator:', k.toFixed(4), 'expect 2.5');