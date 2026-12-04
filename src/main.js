import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Vec3 } from './math.js';
import { Body } from './rigidbody.js';
import { World } from './world.js';

// ---- Renderer / scene / camera --------------------------------------------
const container = document.getElementById('app');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
container.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b0e14);
scene.fog = new THREE.Fog(0x0b0e14, 40, 90);

const camera = new THREE.PerspectiveCamera(55, window.innerWidth / window.innerHeight, 0.1, 500);
camera.position.set(16, 14, 20);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 2, 0);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.49;
controls.minDistance = 6;
controls.maxDistance = 70;

// ---- Lighting --------------------------------------------------------------
scene.add(new THREE.HemisphereLight(0x8899bb, 0x202028, 0.55));
const dir = new THREE.DirectionalLight(0xffffff, 1.5);
dir.position.set(18, 28, 12);
dir.castShadow = true;
dir.shadow.mapSize.set(2048, 2048);
dir.shadow.camera.near = 1;
dir.shadow.camera.far = 90;
const s = 30;
dir.shadow.camera.left = -s;
dir.shadow.camera.right = s;
dir.shadow.camera.top = s;
dir.shadow.camera.bottom = -s;
dir.shadow.bias = -0.0004;
scene.add(dir);

const ARENA = 24; // half-width of the walled floor

// ---- Physics world ---------------------------------------------------------
const world = new World({ gravity: new Vec3(0, -20, 0) });

// ---- Static arena: floor + four walls -------------------------------------
function addStaticBox(hx, hy, hz, x, y, z, color) {
  const body = new Body({
    shape: 'box',
    position: new Vec3(x, y, z),
    halfExtents: new Vec3(hx, hy, hz),
    mass: 0, // static
    friction: 0.6,
    restitution: 0.05,
    color,
  });
  world.add(body);
  return body;
}

// Floor (top surface at y = 0).
addStaticBox(ARENA, 0.5, ARENA, 0, -0.5, 0, 0x2a3340);
// Walls just outside the floor edges.
const wallH = 6;
addStaticBox(ARENA, wallH, 0.5, 0, wallH, -ARENA + 0.5, 0x222a36);
addStaticBox(ARENA, wallH, 0.5, 0, wallH, ARENA - 0.5, 0x222a36);
addStaticBox(0.5, wallH, ARENA, -ARENA + 0.5, wallH, 0, 0x222a36);
addStaticBox(0.5, wallH, ARENA, ARENA - 0.5, wallH, 0, 0x222a36);

// ---- Ground + grid visuals -------------------------------------------------
const floorGeo = new THREE.BoxGeometry(ARENA * 2, 1, ARENA * 2);
const floorMat = new THREE.MeshStandardMaterial({ color: 0x2a3340, roughness: 0.95, metalness: 0.0 });
const floorMesh = new THREE.Mesh(floorGeo, floorMat);
floorMesh.position.y = -0.5;
floorMesh.receiveShadow = true;
scene.add(floorMesh);

const grid = new THREE.GridHelper(ARENA * 2, ARENA, 0x3a4658, 0x2a3340);
grid.position.y = 0.01;
scene.add(grid);

// ---- Mesh <-> body sync ----------------------------------------------------
const bodyMeshes = new Map(); // body.id -> THREE.Mesh

const boxGeoCache = new Map();
function boxGeometry(hx, hy, hz) {
  const key = `${hx},${hy},${hz}`;
  if (!boxGeoCache.has(key)) boxGeoCache.set(key, new THREE.BoxGeometry(hx * 2, hy * 2, hz * 2));
  return boxGeoCache.get(key);
}

const PALETTE = [0x4f9dff, 0xff6b6b, 0xffd93d, 0x6bcB77, 0xc084fc, 0x2dd4bf, 0xff9f1c];
let paletteIndex = 0;
function nextColor() { return PALETTE[paletteIndex++ % PALETTE.length]; }

function createMeshForBody(body) {
  let mesh;
  if (body.shape === 'sphere') {
    const geo = new THREE.SphereGeometry(body.radius, 24, 16);
    const mat = new THREE.MeshStandardMaterial({ color: body.color, roughness: 0.5, metalness: 0.1 });
    mesh = new THREE.Mesh(geo, mat);
  } else {
    const h = body.halfExtents;
    const mat = new THREE.MeshStandardMaterial({ color: body.color, roughness: 0.6, metalness: 0.05 });
    mesh = new THREE.Mesh(boxGeometry(h.x, h.y, h.z), mat);
  }
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  mesh.userData.body = body;
  scene.add(mesh);
  bodyMeshes.set(body.id, mesh);
  return mesh;
}

function spawnBody(opts) {
  const body = new Body(opts);
  world.add(body);
  createMeshForBody(body);
  return body;
}

function rand(a, b) { return a + Math.random() * (b - a); }

function spawnBox(x = rand(-4, 4), y = 12, z = rand(-4, 4)) {
  const hx = rand(0.4, 0.9), hy = rand(0.4, 0.9), hz = rand(0.4, 0.9);
  return spawnBody({
    shape: 'box',
    position: new Vec3(x, y, z),
    halfExtents: new Vec3(hx, hy, hz),
    mass: hx * hy * hz * 40,
    restitution: 0.15,
    friction: 0.5,
    color: nextColor(),
    euler: new Vec3(rand(0, 0.4), rand(0, Math.PI), rand(0, 0.4)),
  });
}

function spawnSphere(x = rand(-4, 4), y = 12, z = rand(-4, 4)) {
  const r = rand(0.5, 1.0);
  return spawnBody({
    shape: 'sphere',
    position: new Vec3(x, y, z),
    radius: r,
    mass: r * r * r * 20,
    restitution: 0.45,
    friction: 0.35,
    color: nextColor(),
  });
}

// A stack of boxes to exercise stable resting contacts.
function spawnTower() {
  const size = 0.7;
  const levels = 8;
  for (let i = 0; i < levels; i++) {
    spawnBody({
      shape: 'box',
      position: new Vec3(rand(-0.05, 0.05), 0.7 + i * size * 2.02, rand(-0.05, 0.05)),
      halfExtents: new Vec3(size, size, size),
      mass: size * size * size * 40,
      restitution: 0.05,
      friction: 0.7,
      color: PALETTE[i % PALETTE.length],
    });
  }
}

// Radial impulse from the arena center to knock everything over.
function spawnImpulse() {
  for (const b of world.bodies) {
    if (b.isStatic) continue;
    const dir = Vec3.sub(b.position, new Vec3(0, 1, 0));
    dir.y = 0;
    if (dir.lengthSq() < 1e-4) dir.set(rand(-1, 1), 0, rand(-1, 1));
    dir.normalize();
    b.wake();
    b.applyImpulse(dir.scale(18 * b.mass));
    b.applyImpulse(new Vec3(0, 6 * b.mass, 0));
  }
}

// ---- Grab & throw interaction ---------------------------------------------
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
const dragPlane = new THREE.Plane();
const dragPoint = new THREE.Vector3();
let grabbed = null;        // body being dragged
let grabOffset = new THREE.Vector3();
let dragTarget = new THREE.Vector3(); // where the pointer wants the body

function setPointer(e) {
  pointer.x = (e.clientX / window.innerWidth) * 2 - 1;
  pointer.y = -(e.clientY / window.innerHeight) * 2 + 1;
}

function onPointerDown(e) {
  if (e.button !== 0) return;
  setPointer(e);
  raycaster.setFromCamera(pointer, camera);
  const meshes = [...bodyMeshes.values()];
  const hits = raycaster.intersectObjects(meshes, false);
  if (hits.length === 0) return; // empty space -> let OrbitControls handle it

  const body = hits[0].object.userData.body;
  if (!body || body.isStatic) return;

  grabbed = body;
  body.wake();
  body.velocity.set(0, 0, 0);
  body.angularVelocity.set(0, 0, 0);
  controls.enabled = false;
  // Drag on a plane through the hit point, facing the camera.
  const camDir = new THREE.Vector3();
  camera.getWorldDirection(camDir);
  dragPlane.setFromNormalAndCoplanarPoint(camDir, hits[0].point);
  grabOffset.set(
    body.position.x - hits[0].point.x,
    body.position.y - hits[0].point.y,
    body.position.z - hits[0].point.z
  );
  dragTarget.set(body.position.x, body.position.y, body.position.z);
  renderer.domElement.style.cursor = 'grabbing';
}

function onPointerMove(e) {
  if (!grabbed) return;
  setPointer(e);
  raycaster.setFromCamera(pointer, camera);
  if (raycaster.ray.intersectPlane(dragPlane, dragPoint)) {
    dragTarget.set(
      dragPoint.x + grabOffset.x,
      dragPoint.y + grabOffset.y,
      dragPoint.z + grabOffset.z
    );
  }
}

// Called once per rendered frame while a body is held: steer it toward the
// pointer target and record the velocity so release produces a throw.
function updateGrab(dt) {
  if (!grabbed) return;
  const b = grabbed;
  const dx = dragTarget.x - b.position.x;
  const dy = dragTarget.y - b.position.y;
  const dz = dragTarget.z - b.position.z;
  // Move a fraction of the way each frame; velocity reflects real motion.
  const follow = 0.35;
  b.velocity.set(dx / dt * follow, dy / dt * follow, dz / dt * follow);
  b.angularVelocity.scale(0.8);
  b.position.addScaled(b.velocity, dt);
  b.wake();
}

function onPointerUp() {
  if (grabbed) {
    // Velocity was set during the drag; leaving it produces the throw.
    grabbed = null;
    controls.enabled = true;
    renderer.domElement.style.cursor = 'default';
  }
}

renderer.domElement.addEventListener('pointerdown', onPointerDown);
window.addEventListener('pointermove', onPointerMove);
window.addEventListener('pointerup', onPointerUp);

// ---- UI wiring -------------------------------------------------------------
let paused = false;
const $ = (id) => document.getElementById(id);

$('spawnBox').addEventListener('click', () => spawnBox());
$('spawnSphere').addEventListener('click', () => spawnSphere());
$('spawnTower').addEventListener('click', () => spawnTower());
$('spawnBomb').addEventListener('click', () => spawnImpulse());
$('reset').addEventListener('click', () => {
  world.clearDynamic();
  bodyMeshes.forEach((m) => scene.remove(m));
  bodyMeshes.clear();
  paletteIndex = 0;
  spawnTower();
});
$('pause').addEventListener('click', (e) => {
  paused = !paused;
  e.target.textContent = paused ? 'Resume' : 'Pause';
});
$('gravity').addEventListener('input', (e) => {
  const g = parseFloat(e.target.value);
  world.gravity.set(0, g, 0);
  $('gravVal').textContent = g.toFixed(0);
  for (const b of world.bodies) b.wake();
});

// ---- Mesh sync + render loop ----------------------------------------------
function syncMeshes() {
  for (const mesh of bodyMeshes.values()) {
    const body = mesh.userData.body;
    if (!body) continue;
    mesh.position.set(body.position.x, body.position.y, body.position.z);
    mesh.quaternion.set(body.quaternion.x, body.quaternion.y, body.quaternion.z, body.quaternion.w);
    // Tint sleeping bodies slightly dimmer for feedback.
    mesh.material.emissive.setHex(body.sleeping ? 0x000000 : 0x05070a);
  }
  $('bodyCount').textContent = world.bodies.filter((b) => !b.isStatic).length;
  $('contactCount').textContent = world.solver.contacts.length;
}

const clock = new THREE.Clock();
let fpsAccum = 0, fpsFrames = 0, fpsTimer = 0;

function animate() {
  requestAnimationFrame(animate);
  let dt = clock.getDelta();
  if (dt > 0.1) dt = 0.1;

  if (!paused) {
    updateGrab(dt);
    world.update(dt);
  }
  syncMeshes();
  controls.update();
  renderer.render(scene, camera);

  // FPS meter.
  fpsFrames++;
  fpsTimer += dt;
  if (fpsTimer >= 0.5) {
    $('fps').textContent = Math.round(fpsFrames / fpsTimer);
    fpsFrames = 0; fpsTimer = 0;
  }
}

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// Debug handle for headless verification.
window.sandbox = { world, spawnBox, spawnSphere, spawnTower, spawnImpulse, bodyMeshes };

// ---- Initial scene ---------------------------------------------------------
spawnTower();
for (let i = 0; i < 6; i++) spawnBox(rand(-8, 8), rand(10, 18), rand(-8, 8));
for (let i = 0; i < 4; i++) spawnSphere(rand(-8, 8), rand(10, 18), rand(-8, 8));

animate();