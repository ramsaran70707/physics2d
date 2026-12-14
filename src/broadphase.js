/**
 * Uniform spatial hash broad phase: each body's AABB is inserted into every
 * grid cell it overlaps; only bodies sharing a cell become candidate pairs.
 * This cuts the O(n²) pair test down to roughly O(n) for evenly spread scenes.
 */
export class SpatialHash {
  constructor(cellSize = 64) {
    this.cellSize = cellSize;
  }

  pairs(bodies) {
    const cells = new Map();
    const boxes = new Map();
    const s = this.cellSize;
    for (const b of bodies) {
      const box = b.aabb();
      boxes.set(b, box);
      const x0 = Math.floor(box.minX / s);
      const x1 = Math.floor(box.maxX / s);
      const y0 = Math.floor(box.minY / s);
      const y1 = Math.floor(box.maxY / s);
      // Huge static bodies (floors) would fill many cells: test them against everyone instead.
      if ((x1 - x0 + 1) * (y1 - y0 + 1) > 256) {
        if (!cells.has('big')) cells.set('big', []);
        cells.get('big').push(b);
        continue;
      }
      for (let x = x0; x <= x1; x++) {
        for (let y = y0; y <= y1; y++) {
          const key = `${x},${y}`;
          let list = cells.get(key);
          if (!list) cells.set(key, (list = []));
          list.push(b);
        }
      }
    }
    const seen = new Set();
    const out = [];
    const consider = (a, b) => {
      if (a.isStatic && b.isStatic) return;
      const [p, q] = a.id < b.id ? [a, b] : [b, a];
      const key = p.id * 1_000_003 + q.id;
      if (seen.has(key)) return;
      const ba = boxes.get(p);
      const bb = boxes.get(q);
      if (ba.maxX < bb.minX || bb.maxX < ba.minX || ba.maxY < bb.minY || bb.maxY < ba.minY) return;
      seen.add(key);
      out.push([p, q]);
    };
    const big = cells.get('big') || [];
    for (const [key, list] of cells) {
      if (key === 'big') continue;
      for (let i = 0; i < list.length; i++) {
        for (let j = i + 1; j < list.length; j++) consider(list[i], list[j]);
      }
    }
    for (const g of big) for (const b of bodies) if (b !== g) consider(g, b);
    return out;
  }
}

/** Reference O(n²) broad phase (used by tests to validate the hash). */
export function bruteForcePairs(bodies) {
  const out = [];
  for (let i = 0; i < bodies.length; i++) {
    for (let j = i + 1; j < bodies.length; j++) {
      const a = bodies[i];
      const b = bodies[j];
      if (a.isStatic && b.isStatic) continue;
      const ba = a.aabb();
      const bb = b.aabb();
      if (ba.maxX < bb.minX || bb.maxX < ba.minX || ba.maxY < bb.minY || bb.maxY < ba.minY) continue;
      out.push(a.id < b.id ? [a, b] : [b, a]);
    }
  }
  return out;
}
