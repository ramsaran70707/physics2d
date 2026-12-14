/** Immutable-style 2D vector helpers on plain {x, y} objects (fast in V8). */

export const v = (x = 0, y = 0) => ({ x, y });
export const add = (a, b) => ({ x: a.x + b.x, y: a.y + b.y });
export const sub = (a, b) => ({ x: a.x - b.x, y: a.y - b.y });
export const scale = (a, s) => ({ x: a.x * s, y: a.y * s });
export const dot = (a, b) => a.x * b.x + a.y * b.y;
/** 2D cross product (z component of the 3D cross product). */
export const cross = (a, b) => a.x * b.y - a.y * b.x;
/** Cross of a scalar angular velocity with a vector: w × r = (-w*r.y, w*r.x). */
export const crossSV = (s, a) => ({ x: -s * a.y, y: s * a.x });
export const len = (a) => Math.hypot(a.x, a.y);
export const lenSq = (a) => a.x * a.x + a.y * a.y;
export const neg = (a) => ({ x: -a.x, y: -a.y });
export const perp = (a) => ({ x: -a.y, y: a.x });
export const normalize = (a) => {
  const l = len(a);
  return l > 1e-12 ? { x: a.x / l, y: a.y / l } : { x: 0, y: 0 };
};
export const rotate = (a, angle) => {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return { x: a.x * c - a.y * s, y: a.x * s + a.y * c };
};
export const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
