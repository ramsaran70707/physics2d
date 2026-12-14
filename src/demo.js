import { Body, Circle, Polygon, World } from './index.js';
import { add, len, scale, sub } from './vec.js';

const canvas = document.getElementById('c');
const ctx = canvas.getContext('2d');
const $ = (id) => document.getElementById(id);
const PALETTE = ['#58a6ff', '#3fb950', '#d29922', '#f778ba', '#a371f7', '#ff7b72', '#39c5cf'];

let world;
let W = 0;
let H = 0;
let paused = false;
let showContacts = false;
let drag = null; // { body, local, target }
let stepMs = 0;

function resize() {
  const dpr = window.devicePixelRatio || 1;
  W = window.innerWidth;
  H = window.innerHeight;
  canvas.width = W * dpr;
  canvas.height = H * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

const color = () => PALETTE[Math.floor(Math.random() * PALETTE.length)];

function walls() {
  const floor = new Body({ shape: Polygon.box(W * 2, 60), position: { x: W / 2, y: H + 10 }, isStatic: true, friction: 0.7 });
  const left = new Body({ shape: Polygon.box(60, H * 3), position: { x: -30, y: H / 2 }, isStatic: true });
  const right = new Body({ shape: Polygon.box(60, H * 3), position: { x: W + 30, y: H / 2 }, isStatic: true });
  [floor, left, right].forEach((b) => world.add(b));
}

const SCENES = {
  pyramid() {
    const size = Math.max(24, Math.min(40, W / 40));
    const rows = 12;
    for (let row = 0; row < rows; row++) {
      for (let i = 0; i < rows - row; i++) {
        const x = W / 2 + (i - (rows - row - 1) / 2) * (size + 1);
        const y = H - 20 - size / 2 - row * size;
        world.add(new Body({ shape: Polygon.box(size, size), position: { x, y }, friction: 0.6, color: color() }));
      }
    }
  },
  rain() {
    for (let i = 0; i < 90; i++) spawn(randomKind(), { x: 60 + Math.random() * (W - 120), y: -Math.random() * 1500 });
  },
  dominoes() {
    const n = Math.min(26, Math.floor((W - 200) / 40));
    for (let i = 0; i < n; i++) {
      world.add(new Body({ shape: Polygon.box(12, 80), position: { x: 140 + i * 40, y: H - 20 - 40 }, friction: 0.5, color: PALETTE[i % PALETTE.length] }));
    }
    world.add(new Body({ shape: new Circle(18), position: { x: 60, y: H - 260 }, velocity: { x: 260, y: 0 }, color: '#ff7b72' }));
    world.add(new Body({ shape: Polygon.box(120, 14), position: { x: 70, y: H - 220 }, angle: 0.35, isStatic: true }));
  },
  bounce() {
    for (let i = 0; i < 40; i++) {
      world.add(new Body({
        shape: new Circle(10 + Math.random() * 22), position: { x: 80 + Math.random() * (W - 160), y: 80 + Math.random() * (H / 2) },
        velocity: { x: (Math.random() - 0.5) * 600, y: 0 }, restitution: 0.85, friction: 0.2, color: color(),
      }));
    }
  },
};

function randomKind() {
  return ['box', 'circle', 'poly'][Math.floor(Math.random() * 3)];
}

function spawn(kind, pos) {
  const s = 16 + Math.random() * 22;
  const shape = kind === 'circle' ? new Circle(s * 0.6)
    : kind === 'box' ? Polygon.box(s * (0.8 + Math.random()), s * (0.8 + Math.random()))
      : Polygon.regular(3 + Math.floor(Math.random() * 5), s * 0.75);
  return world.add(new Body({ shape, position: pos, angle: Math.random() * Math.PI, friction: 0.5, restitution: 0.25, color: color() }));
}

function load(name) {
  world = new World({ iterations: 16 });
  walls();
  SCENES[name]();
}

// ---- input ------------------------------------------------------------------
const mouse = (e) => ({ x: e.clientX, y: e.clientY });

canvas.addEventListener('pointerdown', (e) => {
  const p = mouse(e);
  const body = world.bodyAt(p);
  if (body) {
    // Remember the grab point in the body's local frame.
    const d = sub(p, body.position);
    const c = Math.cos(-body.angle);
    const s = Math.sin(-body.angle);
    drag = { body, local: { x: d.x * c - d.y * s, y: d.x * s + d.y * c }, target: p };
    canvas.setPointerCapture(e.pointerId);
  } else {
    spawn($('spawn').value, p);
  }
});
canvas.addEventListener('pointermove', (e) => { if (drag) drag.target = mouse(e); });
canvas.addEventListener('pointerup', () => { drag = null; });

function applyDrag(dt) {
  if (!drag) return;
  const { body, local, target } = drag;
  const c = Math.cos(body.angle);
  const s = Math.sin(body.angle);
  const r = { x: local.x * c - local.y * s, y: local.x * s + local.y * c };
  const anchor = add(body.position, r);
  // Damped spring pulling the grab point toward the cursor.
  const stretch = sub(target, anchor);
  const vel = body.velocityAt(r);
  const k = 60 * body.mass;
  const damping = 10 * body.mass;
  const force = sub(scale(stretch, k), scale(vel, damping));
  body.applyImpulse(scale(force, dt), r);
}

$('scene').addEventListener('change', (e) => load(e.target.value));
$('reset').addEventListener('click', () => load($('scene').value));
$('pause').addEventListener('click', (e) => {
  paused = !paused;
  e.target.classList.toggle('on', paused);
  e.target.textContent = paused ? 'Resume' : 'Pause';
});
$('contacts').addEventListener('click', (e) => {
  showContacts = !showContacts;
  e.target.classList.toggle('on', showContacts);
});
window.addEventListener('resize', () => { resize(); load($('scene').value); });

// ---- rendering -----------------------------------------------------------------
function draw() {
  ctx.fillStyle = '#0e1116';
  ctx.fillRect(0, 0, W, H);
  // subtle grid
  ctx.strokeStyle = '#161b22';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = 0; x < W; x += 40) { ctx.moveTo(x, 0); ctx.lineTo(x, H); }
  for (let y = 0; y < H; y += 40) { ctx.moveTo(0, y); ctx.lineTo(W, y); }
  ctx.stroke();

  for (const b of world.bodies) {
    ctx.beginPath();
    if (b.shape.type === 'circle') {
      ctx.arc(b.position.x, b.position.y, b.shape.radius, 0, Math.PI * 2);
    } else {
      const v = b.worldVertices();
      ctx.moveTo(v[0].x, v[0].y);
      for (let i = 1; i < v.length; i++) ctx.lineTo(v[i].x, v[i].y);
      ctx.closePath();
    }
    if (b.isStatic) {
      ctx.fillStyle = '#21262d';
      ctx.fill();
      continue;
    }
    ctx.fillStyle = `${b.color || '#58a6ff'}33`;
    ctx.fill();
    ctx.strokeStyle = b.color || '#58a6ff';
    ctx.lineWidth = 2;
    ctx.stroke();
    if (b.shape.type === 'circle') { // radius line shows rotation
      ctx.beginPath();
      ctx.moveTo(b.position.x, b.position.y);
      ctx.lineTo(b.position.x + Math.cos(b.angle) * b.shape.radius, b.position.y + Math.sin(b.angle) * b.shape.radius);
      ctx.stroke();
    }
  }

  if (showContacts) {
    ctx.fillStyle = '#ff7b72';
    ctx.strokeStyle = '#ffa657';
    ctx.lineWidth = 1.5;
    for (const m of world.manifolds) {
      for (const c of m.contacts) {
        const p = c.point;
        ctx.fillRect(p.x - 2.5, p.y - 2.5, 5, 5);
        ctx.beginPath();
        ctx.moveTo(p.x, p.y);
        ctx.lineTo(p.x + m.normal.x * 14, p.y + m.normal.y * 14);
        ctx.stroke();
      }
    }
  }

  if (drag) {
    const { body, local, target } = drag;
    const c = Math.cos(body.angle);
    const s = Math.sin(body.angle);
    const anchor = add(body.position, { x: local.x * c - local.y * s, y: local.x * s + local.y * c });
    ctx.strokeStyle = '#e6edf3';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(anchor.x, anchor.y);
    ctx.lineTo(target.x, target.y);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  const contacts = world.manifolds.reduce((n, m) => n + m.contacts.length, 0);
  $('stats').textContent = `${world.bodies.length} bodies · ${contacts} contacts · ${stepMs.toFixed(2)} ms/step`;
}

// ---- main loop (fixed timestep inside World.update) -------------------------------
let last = performance.now();
function frame(now) {
  const elapsed = Math.min((now - last) / 1000, 0.1);
  last = now;
  if (!paused) {
    const t0 = performance.now();
    const steps = Math.max(1, Math.round(elapsed * 120));
    for (let i = 0; i < steps; i++) {
      applyDrag(1 / 120);
      world.step(1 / 120);
    }
    stepMs = stepMs * 0.9 + ((performance.now() - t0) / steps) * 0.1;
    // Remove bodies that fell out of the world.
    world.bodies = world.bodies.filter((b) => b.position.y < H + 500);
  }
  draw();
  requestAnimationFrame(frame);
}

resize();
load('pyramid');
requestAnimationFrame(frame);

// Expose for debugging in the console.
window.world = () => world;
