import { add, cross, crossSV, rotate, scale, v } from './vec.js';

let nextId = 1;

/**
 * A rigid body: either a circle or a convex polygon (vertices in local space,
 * counter-clockwise, centred on the centre of mass).
 */
export class Body {
  constructor({
    shape, position = v(), angle = 0, density = 1, restitution = 0.2, friction = 0.5,
    isStatic = false, velocity = v(), angularVelocity = 0, color = null,
  }) {
    this.id = nextId++;
    this.shape = shape;
    this.position = { ...position };
    this.angle = angle;
    this.velocity = { ...velocity };
    this.angularVelocity = angularVelocity;
    this.force = v();
    this.torque = 0;
    this.restitution = restitution;
    this.friction = friction;
    this.isStatic = isStatic;
    this.color = color;

    if (isStatic) {
      this.mass = this.invMass = this.inertia = this.invInertia = 0;
    } else {
      const { mass, inertia } = shape.massData(density);
      this.mass = mass;
      this.invMass = 1 / mass;
      this.inertia = inertia;
      this.invInertia = 1 / inertia;
    }
    this._worldVerts = null;
    this._vertsAngle = NaN;
    this._vertsPos = null;
  }

  /** Polygon vertices in world space (cached until the body moves). */
  worldVertices() {
    const p = this.position;
    if (this._vertsAngle === this.angle && this._vertsPos && this._vertsPos.x === p.x && this._vertsPos.y === p.y) {
      return this._worldVerts;
    }
    this._worldVerts = this.shape.vertices.map((vert) => add(rotate(vert, this.angle), p));
    this._worldNormals = this.shape.normals.map((n) => rotate(n, this.angle));
    this._vertsAngle = this.angle;
    this._vertsPos = { ...p };
    return this._worldVerts;
  }

  worldNormals() {
    this.worldVertices();
    return this._worldNormals;
  }

  /** Axis-aligned bounding box {minX, minY, maxX, maxY}. */
  aabb() {
    if (this.shape.type === 'circle') {
      const r = this.shape.radius;
      return { minX: this.position.x - r, minY: this.position.y - r, maxX: this.position.x + r, maxY: this.position.y + r };
    }
    let minX = Infinity; let minY = Infinity; let maxX = -Infinity; let maxY = -Infinity;
    for (const p of this.worldVertices()) {
      if (p.x < minX) minX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.x > maxX) maxX = p.x;
      if (p.y > maxY) maxY = p.y;
    }
    return { minX, minY, maxX, maxY };
  }

  applyImpulse(impulse, contactVector) {
    this.velocity = add(this.velocity, scale(impulse, this.invMass));
    this.angularVelocity += this.invInertia * cross(contactVector, impulse);
  }

  /** Velocity of the material point at world offset r from the centre. */
  velocityAt(r) {
    return add(this.velocity, crossSV(this.angularVelocity, r));
  }

  kineticEnergy() {
    const vv = this.velocity.x ** 2 + this.velocity.y ** 2;
    return 0.5 * this.mass * vv + 0.5 * this.inertia * this.angularVelocity ** 2;
  }
}

export class Circle {
  constructor(radius) {
    this.type = 'circle';
    this.radius = radius;
  }

  massData(density) {
    const mass = Math.PI * this.radius ** 2 * density;
    return { mass, inertia: 0.5 * mass * this.radius ** 2 };
  }
}

export class Polygon {
  /** @param {Array<{x,y}>} vertices convex, any winding; re-centred on the centroid */
  constructor(vertices) {
    this.type = 'polygon';
    // Ensure counter-clockwise winding (positive signed area).
    let area2 = 0;
    for (let i = 0; i < vertices.length; i++) area2 += cross(vertices[i], vertices[(i + 1) % vertices.length]);
    const verts = area2 < 0 ? [...vertices].reverse() : [...vertices];
    // Centroid
    let cx = 0; let cy = 0; let a = 0;
    for (let i = 0; i < verts.length; i++) {
      const p = verts[i];
      const q = verts[(i + 1) % verts.length];
      const c = cross(p, q);
      a += c;
      cx += (p.x + q.x) * c;
      cy += (p.y + q.y) * c;
    }
    a *= 0.5;
    this.area = Math.abs(a);
    const centroid = { x: cx / (6 * a), y: cy / (6 * a) };
    this.vertices = verts.map((p) => ({ x: p.x - centroid.x, y: p.y - centroid.y }));
    this.normals = this.vertices.map((p, i) => {
      const q = this.vertices[(i + 1) % this.vertices.length];
      const e = { x: q.x - p.x, y: q.y - p.y };
      const l = Math.hypot(e.x, e.y);
      return { x: e.y / l, y: -e.x / l }; // outward for CCW winding
    });
  }

  static box(width, height) {
    const w = width / 2;
    const h = height / 2;
    return new Polygon([{ x: -w, y: -h }, { x: w, y: -h }, { x: w, y: h }, { x: -w, y: h }]);
  }

  static regular(sides, radius) {
    const pts = [];
    for (let i = 0; i < sides; i++) {
      const t = (i / sides) * Math.PI * 2;
      pts.push({ x: Math.cos(t) * radius, y: Math.sin(t) * radius });
    }
    return new Polygon(pts);
  }

  massData(density) {
    // Sum the triangles (origin, p, q): mass and second moment about the centroid.
    let inertia = 0;
    for (let i = 0; i < this.vertices.length; i++) {
      const p = this.vertices[i];
      const q = this.vertices[(i + 1) % this.vertices.length];
      const c = Math.abs(cross(p, q));
      inertia += c * (p.x * p.x + p.x * q.x + q.x * q.x + p.y * p.y + p.y * q.y + q.y * q.y);
    }
    const mass = density * this.area;
    return { mass, inertia: (density * inertia) / 12 };
  }
}
