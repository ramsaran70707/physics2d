import test from 'node:test';
import assert from 'node:assert/strict';

import {
  Body, Circle, Polygon, World, SpatialHash, bruteForcePairs, collide, vec,
} from '../src/index.js';

const near = (a, b, eps = 1e-6) => Math.abs(a - b) <= eps;

function rng(seed) {
  return () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 2 ** 32;
  };
}

test('vector helpers', () => {
  assert.equal(vec.cross({ x: 1, y: 0 }, { x: 0, y: 1 }), 1);
  const r = vec.rotate({ x: 1, y: 0 }, Math.PI / 2);
  assert.ok(near(r.x, 0) && near(r.y, 1));
  assert.deepEqual(vec.crossSV(2, { x: 1, y: 0 }), { x: -0, y: 2 });
});

test('mass properties match closed-form formulas', () => {
  const box = new Body({ shape: Polygon.box(4, 2), density: 2 });
  assert.ok(near(box.mass, 16));
  assert.ok(near(box.inertia, (16 * (4 ** 2 + 2 ** 2)) / 12)); // m(w²+h²)/12
  const disc = new Body({ shape: new Circle(3), density: 1 });
  assert.ok(near(disc.mass, Math.PI * 9));
  assert.ok(near(disc.inertia, 0.5 * disc.mass * 9));
  // Polygons are re-centred on their centroid regardless of input placement/winding.
  const tri = new Polygon([{ x: 10, y: 10 }, { x: 10, y: 13 }, { x: 13, y: 10 }]);
  const c = tri.vertices.reduce((s, p) => vec.add(s, p), { x: 0, y: 0 });
  assert.ok(near(c.x, 0) && near(c.y, 0));
  assert.ok(tri.normals.every((n) => near(vec.len(n), 1)));
});

test('circle-circle collision', () => {
  const a = new Body({ shape: new Circle(1), position: { x: 0, y: 0 } });
  const b = new Body({ shape: new Circle(1), position: { x: 1.5, y: 0 } });
  const m = collide(a, b);
  assert.ok(m && near(m.depth, 0.5) && near(m.normal.x, 1));
  b.position = { x: 2.5, y: 0 };
  assert.equal(collide(a, b), null);
});

test('polygon-circle collision (face, corner, inside) with normal from A to B', () => {
  const box = new Body({ shape: Polygon.box(2, 2), position: { x: 0, y: 0 } });
  const face = new Body({ shape: new Circle(0.5), position: { x: 1.3, y: 0 } });
  let m = collide(box, face);
  assert.ok(m && near(m.depth, 0.2) && near(m.normal.x, 1) && near(m.normal.y, 0));
  m = collide(face, box); // reversed order flips the normal
  assert.ok(near(m.normal.x, -1));
  const corner = new Body({ shape: new Circle(0.5), position: { x: 1.3, y: 1.3 } });
  m = collide(box, corner);
  assert.ok(m && near(m.normal.x, Math.SQRT1_2) && near(m.normal.y, Math.SQRT1_2));
  corner.position = { x: 1.4, y: 1.4 }; // 0.566 from the corner: no contact
  assert.equal(collide(box, corner), null);
  const inside = new Body({ shape: new Circle(0.2), position: { x: 0.5, y: 0 } });
  assert.ok(collide(box, inside).depth > 0.2);
});

test('polygon-polygon SAT gives depth, normal and two contact points for resting boxes', () => {
  const ground = new Body({ shape: Polygon.box(10, 2), position: { x: 0, y: 0 }, isStatic: true });
  const box = new Body({ shape: Polygon.box(2, 2), position: { x: 0, y: -1.9 } }); // y down: box above, 0.1 overlap
  const m = collide(ground, box);
  assert.ok(m, 'should collide');
  assert.ok(near(m.depth, 0.1, 1e-9));
  assert.ok(near(m.normal.x, 0) && near(m.normal.y, -1));
  assert.equal(m.contacts.length, 2, 'flat contact needs two points for stable stacking');
  box.position = { x: 0, y: -2.1 };
  assert.equal(collide(ground, box), null);
  // Rotated box touching with one corner gives a single contact.
  const tilted = new Body({ shape: Polygon.box(2, 2), position: { x: 0, y: -2.3 }, angle: Math.PI / 4 });
  const mt = collide(ground, tilted);
  assert.ok(mt && mt.contacts.length === 1);
});

test('spatial hash finds exactly the same pairs as brute force', () => {
  const r = rng(7);
  const bodies = [new Body({ shape: Polygon.box(5000, 40), position: { x: 0, y: 1000 }, isStatic: true })];
  for (let i = 0; i < 400; i++) {
    const shape = r() < 0.5 ? new Circle(5 + r() * 20) : Polygon.regular(3 + Math.floor(r() * 5), 5 + r() * 25);
    bodies.push(new Body({ shape, position: { x: r() * 2000, y: r() * 1000 }, angle: r() * 6 }));
  }
  const key = ([a, b]) => `${a.id}-${b.id}`;
  const fast = new SpatialHash(64).pairs(bodies).map(key).sort();
  const slow = bruteForcePairs(bodies).map(key).sort();
  assert.deepEqual(fast, slow);
  assert.ok(slow.length > 50, 'test should exercise many overlaps');
});

test('elastic collision conserves momentum and energy', () => {
  const world = new World({ gravity: { x: 0, y: 0 } });
  const a = world.add(new Body({ shape: new Circle(10), position: { x: 0, y: 0 }, velocity: { x: 200, y: 0 }, restitution: 1 }));
  const b = world.add(new Body({ shape: new Circle(10), position: { x: 50, y: 0 }, restitution: 1, density: 2 }));
  const p0 = world.momentum();
  const e0 = world.kineticEnergy();
  for (let i = 0; i < 120; i++) world.step(1 / 240);
  const p1 = world.momentum();
  assert.ok(near(p0.x, p1.x, 1e-6 * Math.abs(p0.x)) && near(p1.y, 0, 1e-6));
  assert.ok(Math.abs(world.kineticEnergy() - e0) / e0 < 0.02, 'energy within 2%');
  // 1D elastic result: heavier target moves forward, lighter projectile bounces back.
  assert.ok(a.velocity.x < 0 && b.velocity.x > 0);
  assert.ok(near(b.velocity.x, (2 * a.mass * 200) / (a.mass + b.mass), 5));
});

test('inelastic collision loses energy but still conserves momentum', () => {
  const world = new World({ gravity: { x: 0, y: 0 } });
  world.add(new Body({ shape: Polygon.box(20, 20), position: { x: 0, y: 0 }, velocity: { x: 150, y: 0 }, restitution: 0 }));
  world.add(new Body({ shape: Polygon.box(20, 20), position: { x: 40, y: 0 }, restitution: 0 }));
  const p0 = world.momentum();
  const e0 = world.kineticEnergy();
  for (let i = 0; i < 120; i++) world.step(1 / 240);
  assert.ok(Math.abs(world.momentum().x - p0.x) / p0.x < 1e-6);
  assert.ok(world.kineticEnergy() < 0.6 * e0);
});

test('a ball dropped on the floor bounces lower each time and comes to rest', () => {
  const world = new World();
  world.add(new Body({ shape: Polygon.box(800, 40), position: { x: 0, y: 500 }, isStatic: true }));
  const ball = world.add(new Body({ shape: new Circle(20), position: { x: 0, y: 0 }, restitution: 0.6 }));
  const peaks = [];
  let rising = false;
  let lastY = ball.position.y;
  for (let i = 0; i < 120 * 8; i++) {
    world.step(1 / 120);
    const y = ball.position.y;
    if (rising && y > lastY) peaks.push(lastY); // was going up, now falling: apex
    rising = y < lastY;
    lastY = y;
  }
  assert.ok(peaks.length >= 2, `expected bounces, got ${peaks.length}`);
  for (let k = 1; k < peaks.length; k++) assert.ok(peaks[k] > peaks[k - 1], 'each apex is lower (larger y)');
  assert.ok(Math.abs(ball.velocity.y) < 20, 'ball settles');
  assert.ok(Math.abs(ball.position.y - (480 - 20)) < 1.5, 'resting on the floor surface');
});

test('a stack of boxes stays stable (no drift, no explosion)', () => {
  const world = new World({ iterations: 20 });
  world.add(new Body({ shape: Polygon.box(1000, 40), position: { x: 0, y: 520 }, isStatic: true }));
  const boxes = [];
  for (let i = 0; i < 8; i++) {
    boxes.push(world.add(new Body({ shape: Polygon.box(40, 40), position: { x: 0, y: 480 - i * 40 }, friction: 0.6 })));
  }
  for (let i = 0; i < 120 * 6; i++) world.step(1 / 120); // 6 simulated seconds
  boxes.forEach((b, i) => {
    assert.ok(Math.abs(b.position.x) < 3, `box ${i} drifted sideways to x=${b.position.x.toFixed(2)}`);
    assert.ok(Math.abs(b.position.y - (480 - i * 40)) < 4, `box ${i} at y=${b.position.y.toFixed(2)}`);
    assert.ok(Math.abs(b.angle) < 0.05, `box ${i} rotated ${b.angle}`);
  });
  assert.ok(world.kineticEnergy() < 50, 'stack is at rest');
});

test('friction: a box slides to a stop on a rough floor, keeps sliding on ice', () => {
  const run = (friction) => {
    const world = new World();
    world.add(new Body({ shape: Polygon.box(4000, 40), position: { x: 0, y: 520 }, isStatic: true, friction }));
    const box = world.add(new Body({ shape: Polygon.box(40, 40), position: { x: 0, y: 480 }, velocity: { x: 300, y: 0 }, friction }));
    for (let i = 0; i < 120 * 2; i++) world.step(1 / 120);
    return box;
  };
  const rough = run(0.8);
  const ice = run(0);
  assert.ok(Math.abs(rough.velocity.x) < 5, `rough floor: vx=${rough.velocity.x}`);
  assert.ok(ice.velocity.x > 290, `ice: vx=${ice.velocity.x}`);
  assert.ok(ice.position.x > rough.position.x * 3);
});

test('fixed timestep makes results independent of frame rate', () => {
  const sim = (frameTime) => {
    const world = new World();
    world.add(new Body({ shape: Polygon.box(800, 40), position: { x: 0, y: 500 }, isStatic: true }));
    const b = world.add(new Body({ shape: new Circle(15), position: { x: 0, y: 0 }, restitution: 0.5 }));
    for (let t = 0; t < 2; t += frameTime) world.update(frameTime);
    return b.position.y;
  };
  // 30 fps and 240 fps rendering must produce (nearly) the same trajectory.
  assert.ok(Math.abs(sim(1 / 30) - sim(1 / 240)) < 2);
});

test('picking finds the body under a point', () => {
  const world = new World();
  const box = world.add(new Body({ shape: Polygon.box(20, 20), position: { x: 100, y: 100 }, angle: 0.3 }));
  const ball = world.add(new Body({ shape: new Circle(10), position: { x: 200, y: 100 } }));
  assert.equal(world.bodyAt({ x: 102, y: 98 }), box);
  assert.equal(world.bodyAt({ x: 205, y: 100 }), ball);
  assert.equal(world.bodyAt({ x: 150, y: 100 }), null);
});
