# Physics Sandbox

A rigid-body physics engine written from scratch in JavaScript, with a Three.js
sandbox front-end for experimenting with stacks, spheres, and impulse bombs.

> **Local model test:** this entire project was built as a test of **Qwen 4 36B
> running locally on a single RTX 3090** — engine, solver, front-end, and tests
> included.

## Engine (no dependencies)

- `src/math.js` — Vec3 and quaternion math (quaternion integration, world-space
  inverse inertia application).
- `src/rigidbody.js` — dynamic and static bodies, bounding radii, sleep state.
- `src/collision.js` — collision detection:
  - sphere vs sphere,
  - sphere vs oriented box (closest-point with inside/outside handling),
  - box vs oriented box via full 15-axis SAT (6 face normals + 9 edge-edge
    cross products), contact manifolds built by reference/incident face
    selection and Sutherland-Hodgman clipping.
- `src/solver.js` — sequential-impulse solver: accumulated normal impulses with
  warm starting from a persistent impulse store, Coulomb friction (two tangent
  impulses clamped to the friction cone), Baumgarte position correction solved
  as a separate impulse so push-out never counts as real load, restitution
  computed once per step.
- `src/world.js` — fixed-timestep loop (1/120 s) with accumulator, bounding
  sphere broadphase, persistent manifolds for warm starting, body sleeping.

## Front-end

- `index.html` + `src/main.js` — Three.js scene with shadows, orbit camera,
  grab-and-throw interaction (raycast drag on a camera-facing plane), spawn
  buttons for boxes/spheres/towers, an impulse bomb, pause, and a gravity
  slider. Sleeping bodies are tinted for feedback.

## Tests

```
npm test
```

Runs `test/physics.test.mjs`: resting contacts, stack stability, sphere rest
height, and momentum transfer on impact. The `test/debug*.mjs` scripts are
headless reproducers used while hunting solver and collision bugs.

## Known issue (in progress)

Under the bomb impulse, fast-moving boxes can tunnel through the floor: the
box-box narrowphase intermittently reports no contact while a box is deeply
penetrating the static floor, so the body free-falls. Reproduced headlessly in
`test/debug11.mjs`. Suspected area: SAT face-axis early-out or the
reference-face/clipping path for steeply rotated boxes near large static
slabs.