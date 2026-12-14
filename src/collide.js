/**
 * Narrow-phase collision detection. Each function returns a manifold
 * { normal, depth, contacts } with the normal pointing from body A to body B,
 * or null when the shapes don't overlap.
 *
 * Polygon-polygon uses the Separating Axis Theorem to find the axis of least
 * penetration, then Sutherland-Hodgman clipping of the incident edge against
 * the reference face to produce up to two contact points (needed for stable
 * stacking: one contact point makes boxes rock).
 */
import { add, dot, lenSq, neg, scale, sub } from './vec.js';

export function circleCircle(a, b) {
  const d = sub(b.position, a.position);
  const r = a.shape.radius + b.shape.radius;
  const distSq = lenSq(d);
  if (distSq >= r * r) return null;
  const dist = Math.sqrt(distSq);
  const normal = dist > 1e-9 ? scale(d, 1 / dist) : { x: 0, y: 1 };
  return { normal, depth: r - dist, contacts: [add(a.position, scale(normal, a.shape.radius))] };
}

export function polygonCircle(poly, circle) {
  const verts = poly.worldVertices();
  const normals = poly.worldNormals();
  const c = circle.position;
  const r = circle.shape.radius;
  // Face of maximum separation
  let best = -Infinity;
  let face = 0;
  for (let i = 0; i < verts.length; i++) {
    const s = dot(normals[i], sub(c, verts[i]));
    if (s > r) return null;
    if (s > best) {
      best = s;
      face = i;
    }
  }
  const v1 = verts[face];
  const v2 = verts[(face + 1) % verts.length];
  if (best < 1e-9) { // circle centre inside the polygon
    const n = normals[face];
    return { normal: n, depth: r - best, contacts: [sub(c, scale(n, r))] };
  }
  // Voronoi regions of the face's two vertices
  const e = sub(v2, v1);
  const u1 = dot(sub(c, v1), e);
  const u2 = dot(sub(c, v2), neg(e));
  let normal;
  let contact;
  if (u1 <= 0) {
    if (lenSq(sub(c, v1)) > r * r) return null;
    normal = sub(c, v1);
    contact = v1;
  } else if (u2 <= 0) {
    if (lenSq(sub(c, v2)) > r * r) return null;
    normal = sub(c, v2);
    contact = v2;
  } else {
    normal = normals[face];
    if (dot(sub(c, v1), normal) > r) return null;
    contact = sub(c, scale(normal, best));
    return { normal, depth: r - best, contacts: [contact] };
  }
  const l = Math.hypot(normal.x, normal.y);
  normal = scale(normal, 1 / l);
  return { normal, depth: r - l, contacts: [contact] };
}

/** Largest separation of `b` from any face of `a` (SAT). */
function findAxisLeastPenetration(a, b) {
  const va = a.worldVertices();
  const na = a.worldNormals();
  const vb = b.worldVertices();
  let bestDist = -Infinity;
  let bestIndex = 0;
  for (let i = 0; i < va.length; i++) {
    const n = na[i];
    // Support point of b in direction -n
    let minProj = Infinity;
    for (const p of vb) {
      const proj = dot(n, sub(p, va[i]));
      if (proj < minProj) minProj = proj;
    }
    if (minProj > bestDist) {
      bestDist = minProj;
      bestIndex = i;
    }
  }
  return { dist: bestDist, index: bestIndex };
}

function clip(n, c, face) {
  // Keep the part of segment `face` where dot(n, p) <= c
  const out = [];
  const d1 = dot(n, face[0]) - c;
  const d2 = dot(n, face[1]) - c;
  if (d1 <= 0) out.push(face[0]);
  if (d2 <= 0) out.push(face[1]);
  if (d1 * d2 < 0) {
    const t = d1 / (d1 - d2);
    out.push(add(face[0], scale(sub(face[1], face[0]), t)));
  }
  return out;
}

export function polygonPolygon(a, b) {
  const pa = findAxisLeastPenetration(a, b);
  if (pa.dist >= 0) return null;
  const pb = findAxisLeastPenetration(b, a);
  if (pb.dist >= 0) return null;

  // Prefer A's face unless B's is clearly better (the bias stops the reference
  // face flip-flopping between frames, which would make stacks jitter).
  let ref; let inc; let refIndex; let flip;
  if (!(pb.dist > 0.95 * pa.dist + 0.1)) {
    ref = a; inc = b; refIndex = pa.index; flip = false;
  } else {
    ref = b; inc = a; refIndex = pb.index; flip = true;
  }
  const rv = ref.worldVertices();
  const rn = ref.worldNormals();
  const refNormal = rn[refIndex];
  const v1 = rv[refIndex];
  const v2 = rv[(refIndex + 1) % rv.length];

  // Incident face: the face of `inc` most anti-parallel to the reference normal.
  const iv = inc.worldVertices();
  const inn = inc.worldNormals();
  let minDot = Infinity;
  let incIndex = 0;
  for (let i = 0; i < inn.length; i++) {
    const d = dot(refNormal, inn[i]);
    if (d < minDot) {
      minDot = d;
      incIndex = i;
    }
  }
  let incidentFace = [iv[incIndex], iv[(incIndex + 1) % iv.length]];

  // Clip the incident face against the reference face's side planes.
  const sideNormal = sub(v2, v1);
  const sl = Math.hypot(sideNormal.x, sideNormal.y);
  const tangent = scale(sideNormal, 1 / sl);
  incidentFace = clip(neg(tangent), -dot(tangent, v1), incidentFace);
  if (incidentFace.length < 2) return null;
  incidentFace = clip(tangent, dot(tangent, v2), incidentFace);
  if (incidentFace.length < 2) return null;

  // Keep points behind the reference face.
  const refC = dot(refNormal, v1);
  const contacts = [];
  let depth = 0;
  for (const p of incidentFace) {
    const sep = dot(refNormal, p) - refC;
    if (sep <= 0) {
      contacts.push(p);
      depth = Math.max(depth, -sep);
    }
  }
  if (contacts.length === 0) return null;
  return { normal: flip ? neg(refNormal) : refNormal, depth, contacts };
}

/** Dispatch on shape types; result normal always points from a to b. */
export function collide(a, b) {
  const ta = a.shape.type;
  const tb = b.shape.type;
  if (ta === 'circle' && tb === 'circle') return circleCircle(a, b);
  if (ta === 'polygon' && tb === 'polygon') return polygonPolygon(a, b);
  if (ta === 'polygon' && tb === 'circle') return polygonCircle(a, b);
  const m = polygonCircle(b, a);
  if (m) m.normal = neg(m.normal);
  return m;
}
