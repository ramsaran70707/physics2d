import { add, cross, dot, len, perp, scale, sub } from './vec.js';
import { collide } from './collide.js';
import { SpatialHash } from './broadphase.js';

/**
 * Physics world with a sequential-impulse contact solver:
 *   1. integrate forces -> velocities
 *   2. broad phase (spatial hash) -> narrow phase (SAT / circle tests)
 *   3. iteratively apply normal + friction impulses at each contact point
 *   4. integrate velocities -> positions
 *   5. positional correction (Baumgarte-style) to remove residual overlap
 */
export class World {
  constructor({ gravity = { x: 0, y: 980 }, iterations = 10, cellSize = 80 } = {}) {
    this.gravity = gravity; // pixels/s² (y points down, like canvas)
    this.iterations = iterations;
    this.bodies = [];
    this.broadphase = new SpatialHash(cellSize);
    this.manifolds = [];
    this.time = 0;
    this._accumulator = 0;
    this._contactCache = new Map(); // pair key -> last step's contacts (for warm starting)
  }

  add(body) {
    this.bodies.push(body);
    return body;
  }

  remove(body) {
    this.bodies = this.bodies.filter((b) => b !== body);
  }

  /** Advance by real elapsed time using a fixed timestep (frame-rate independent). */
  update(elapsed, dt = 1 / 120, maxSteps = 8) {
    this._accumulator = Math.min(this._accumulator + elapsed, dt * maxSteps);
    while (this._accumulator >= dt) {
      this.step(dt);
      this._accumulator -= dt;
    }
  }

  step(dt) {
    const bodies = this.bodies;
    // 1. forces -> velocities
    for (const b of bodies) {
      if (b.isStatic) continue;
      b.velocity = add(b.velocity, scale(add(scale(b.force, b.invMass), this.gravity), dt));
      b.angularVelocity += b.torque * b.invInertia * dt;
    }

    // 2. collision detection
    const manifolds = [];
    for (const [a, b] of this.broadphase.pairs(bodies)) {
      const m = collide(a, b);
      if (m) manifolds.push(this._prepare(a, b, m, dt));
    }
    this.manifolds = manifolds;

    // Warm start: re-apply last step's impulses so the solver starts close to
    // the answer. This is what makes tall stacks stable.
    const cache = new Map();
    for (const m of manifolds) {
      const t = perp(m.normal);
      for (const c of m.contacts) {
        const p = add(scale(m.normal, c.pn), scale(t, c.pt));
        m.a.applyImpulse(scale(p, -1), c.ra);
        m.b.applyImpulse(p, c.rb);
      }
      cache.set(m.key, m.contacts);
    }
    this._contactCache = cache;

    // 3. sequential impulses
    for (let it = 0; it < this.iterations; it++) {
      for (const m of manifolds) this._solve(m);
    }

    // 4. velocities -> positions
    for (const b of bodies) {
      if (b.isStatic) continue;
      b.position = add(b.position, scale(b.velocity, dt));
      b.angle += b.angularVelocity * dt;
      b.force = { x: 0, y: 0 };
      b.torque = 0;
    }

    // 5. positional correction
    for (const m of manifolds) this._correct(m);
    this.time += dt;
  }

  _prepare(a, b, m, dt) {
    const e = Math.min(a.restitution, b.restitution);
    const mu = Math.sqrt(a.friction * b.friction);
    const key = a.id * 1_000_003 + b.id;
    const previous = this._contactCache.get(key) || [];
    const contacts = m.contacts.map((p) => {
      const ra = sub(p, a.position);
      const rb = sub(p, b.position);
      const rv = sub(b.velocityAt(rb), a.velocityAt(ra));
      // Restitution only for real impacts, not resting contact (avoids jitter).
      const vn = dot(rv, m.normal);
      const restingThreshold = len(this.gravity) * dt * 2;
      // Match a contact from the previous step (same pair, nearly same point).
      const old = previous.find((c) => Math.abs(c.point.x - p.x) < 2 && Math.abs(c.point.y - p.y) < 2);
      const bounce = vn < -restingThreshold ? -e * vn : 0;
      return { ra, rb, point: p, bias: bounce, pn: old && !bounce ? old.pn : 0, pt: old && !bounce ? old.pt : 0 };
    });
    return { a, b, key, normal: m.normal, depth: m.depth, contacts, mu };
  }

  _solve(m) {
    const { a, b, normal } = m;
    const tangentDir = perp(normal);
    for (const c of m.contacts) {
      const { ra, rb } = c;
      const raN = cross(ra, normal);
      const rbN = cross(rb, normal);
      const kNormal = a.invMass + b.invMass + raN * raN * a.invInertia + rbN * rbN * b.invInertia;
      if (kNormal === 0) continue;

      // Normal impulse. We clamp the *accumulated* impulse rather than each
      // increment (as in Box2D), so later iterations can correct earlier ones.
      let rv = sub(b.velocityAt(rb), a.velocityAt(ra));
      const vn = dot(rv, normal);
      const dPn = (-vn + c.bias) / kNormal;
      const pn0 = c.pn;
      c.pn = Math.max(pn0 + dPn, 0);
      const jn = c.pn - pn0;
      const impulse = scale(normal, jn);
      a.applyImpulse(scale(impulse, -1), ra);
      b.applyImpulse(impulse, rb);

      // Friction impulse, clamped to the Coulomb cone |pt| <= mu * pn.
      rv = sub(b.velocityAt(rb), a.velocityAt(ra));
      const vt = dot(rv, tangentDir);
      const raT = cross(ra, tangentDir);
      const rbT = cross(rb, tangentDir);
      const kTangent = a.invMass + b.invMass + raT * raT * a.invInertia + rbT * rbT * b.invInertia;
      const maxF = m.mu * c.pn;
      const pt0 = c.pt;
      c.pt = Math.max(-maxF, Math.min(maxF, pt0 - vt / kTangent));
      const fImpulse = scale(tangentDir, c.pt - pt0);
      a.applyImpulse(scale(fImpulse, -1), ra);
      b.applyImpulse(fImpulse, rb);
    }
  }

  _correct(m) {
    const { a, b, normal, depth } = m;
    const slop = 0.05; // allowed overlap, prevents jitter
    const percent = 0.4;
    const invSum = a.invMass + b.invMass;
    if (invSum === 0) return;
    const amount = (Math.max(depth - slop, 0) / invSum) * percent;
    const correction = scale(normal, amount);
    if (!a.isStatic) a.position = sub(a.position, scale(correction, a.invMass));
    if (!b.isStatic) b.position = add(b.position, scale(correction, b.invMass));
  }

  /** Total linear momentum of dynamic bodies. */
  momentum() {
    return this.bodies.reduce((p, b) => add(p, scale(b.velocity, b.mass)), { x: 0, y: 0 });
  }

  kineticEnergy() {
    return this.bodies.reduce((e, b) => e + (b.isStatic ? 0 : b.kineticEnergy()), 0);
  }

  /** Topmost dynamic body containing point p (for mouse picking). */
  bodyAt(p) {
    for (let i = this.bodies.length - 1; i >= 0; i--) {
      const b = this.bodies[i];
      if (b.isStatic) continue;
      if (b.shape.type === 'circle') {
        if (len(sub(p, b.position)) <= b.shape.radius) return b;
      } else {
        const verts = b.worldVertices();
        const normals = b.worldNormals();
        if (verts.every((v0, k) => dot(normals[k], sub(p, v0)) <= 0)) return b;
      }
    }
    return null;
  }
}
