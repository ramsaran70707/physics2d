# physics2d

A 2D **rigid-body physics engine** written from scratch in JavaScript (no dependencies), with an interactive browser demo. It handles circles and convex polygons with rotation, friction and restitution, and is stable enough to hold a 78-box pyramid together.

![Demo: a pyramid of boxes with contact points shown](docs/screenshot.png)

## Features

- **Shapes**: circles and arbitrary convex polygons. Mass and moment of inertia are computed from the geometry, and polygons are automatically re-centred on their centroid and wound counter-clockwise.
- **Narrow phase**: the **Separating Axis Theorem** for polygons, with **Sutherland–Hodgman clipping** of the incident edge to produce up to two contact points. Circles use dedicated circle–circle and polygon–circle tests with Voronoi-region handling for corners.
- **Broad phase**: a **spatial hash grid**, with a fallback for huge static bodies (floors and walls). It is tested to return exactly the same pairs as brute force.
- **Solver**: **sequential impulses** with **accumulated-impulse clamping** and **warm starting** (contact impulses carried between frames). There's Coulomb friction, restitution that applies only to real impacts so resting contacts don't jitter, and Baumgarte-style positional correction with slop.
- **Fixed timestep** with an accumulator, so the simulation behaves the same at 30 fps and 240 fps
- **Demo**: four scenes (pyramid, shape rain, dominoes, bouncing balls), click to spawn shapes, drag bodies with a damped spring, a contact-point overlay, and live stats

## Live demo on GitHub Pages

The CI workflow tests the engine and then deploys the demo to GitHub Pages on every push to `main`. Turn it on once under **Settings → Pages → Source: GitHub Actions**.

## Run the demo

ES modules need to be served over HTTP:

```bash
npm start                    # or: python -m http.server 5173
# open http://localhost:5173
```

## Use the engine

```js
import { World, Body, Circle, Polygon } from './src/index.js';

const world = new World({ gravity: { x: 0, y: 980 } });            // pixels/s², y down
world.add(new Body({ shape: Polygon.box(800, 40), position: { x: 400, y: 580 }, isStatic: true }));
const ball = world.add(new Body({ shape: new Circle(20), position: { x: 400, y: 0 }, restitution: 0.6 }));

function frame(dt) {
  world.update(dt);           // fixed 1/120 s internal steps
  draw(world.bodies);
}
```

## How a step works

```
1. integrate forces        v += (F/m + g)·dt,  ω += τ/I·dt
2. broad phase             spatial hash → candidate pairs whose AABBs overlap
3. narrow phase            SAT / circle tests → manifolds {normal, depth, contacts}
4. warm start              re-apply last frame's impulses at matching contacts
5. solve (N iterations)    for each contact:
                             normal impulse   Pn = max(Pn + Δ, 0)
                             friction impulse |Pt| ≤ μ·Pn  (Coulomb cone)
6. integrate velocities    x += v·dt,  θ += ω·dt
7. positional correction   push apart along the normal by 40% of (depth − slop)
```

Two details matter most for stability:
- **Two contact points per flat contact.** With only one, a box resting on another rocks back and forth forever. Clipping the incident edge against the reference face gives both corners.
- **Accumulated clamping plus warm starting.** Clamping each iteration's impulse to be non-negative throws information away. Clamping the *running total* lets later iterations correct earlier ones, and starting from the previous frame's totals means the solver converges in a few iterations. In the tests, a 12-box stack drifts less than 0.3 px over 10 simulated seconds.

## Tests

```bash
npm test
```

The engine runs headless in Node, so it is tested directly:

- Mass and inertia against closed-form formulas, and polygon re-centring
- Collision detection: depth, normal direction (always from A to B, including reversed argument order), face, corner and inside cases, and two contact points for flat contacts versus one for a tilted corner
- **Spatial hash equals brute force** on 400 random shapes
- **Physics invariants**: elastic collisions conserve momentum and energy and match the 1D textbook result; inelastic collisions lose energy but conserve momentum
- Behaviour: successive bounces get lower and the ball comes to rest on the floor surface; an 8-box stack stays upright for 6 s; a box stops on a rough floor but keeps sliding on ice
- **Frame-rate independence**: 30 fps and 240 fps produce the same trajectory
- Mouse picking on rotated polygons and circles

## Ideas for extension

Joints (revolute, distance), sleeping bodies, continuous collision detection for fast bullets, and a WebGL renderer.

## License

MIT
