import { ARM, TAU, isFree, joints, jointDistance, poses, turn, wrap } from "./arm.js";
import { aStar, gradientIK, rrtStar } from "./planners.js";
import { randomScene, seeded } from "./scene.js";

const $ = id => document.getElementById(id);
const world = $("world"), map = $("map"), W = world.width, SCALE = W / 4;
const colour = name => getComputedStyle(document.documentElement).getPropertyValue("--" + name).trim();
const NAMES = { astar: "A*", rrt: "RRT*", ik: "Gradient IK" };

let scene = { start: [0.25, 0.9], target: [-1.05, 0.75], obstacles: [
  { x: 0.55, y: 1.15, r: 0.2 }, { x: -0.35, y: 1.25, r: 0.16 }, { x: -1.2, y: -0.35, r: 0.22 }, { x: 0.75, y: -0.9, r: 0.18 }] };
let results = {}, chosen = "astar", pose = scene.start, playing = 0, drag = null, blocked = null;

const toScreen = ([x, y]) => [W / 2 + x * SCALE, W / 2 - y * SCALE];
const toWorld = e => {
  const b = world.getBoundingClientRect();
  return [((e.clientX - b.left) * W / b.width - W / 2) / SCALE, -((e.clientY - b.top) * W / b.height - W / 2) / SCALE];
};

function plan(quick = false) {
  const { start, target, obstacles } = scene;
  const time = f => { const t = performance.now(), r = f(); return { ...r, ms: performance.now() - t }; };
  results = {
    astar: time(() => aStar(start, target, obstacles)),
    rrt: time(() => rrtStar(start, target, obstacles, { samples: quick ? 300 : 1200, random: seeded(5) })),
    ik: time(() => gradientIK(start, target, obstacles)),
  };
  if (!isFree(start, obstacles)) for (const r of Object.values(results)) { r.path = null; r.reason = "the arm starts inside an obstacle"; }
}

function shadeMap() {
  const n = 140, img = new OffscreenCanvas(n, n), c = img.getContext("2d");
  c.fillStyle = colour("free"); c.fillRect(0, 0, n, n); c.fillStyle = colour("hit");
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++)
    if (!isFree([(i + 0.5) / n * TAU, (j + 0.5) / n * TAU], scene.obstacles)) c.fillRect(i, n - 1 - j, 1, 1);
  blocked = img;
}

function line(c, pts, style, width) {
  c.strokeStyle = style; c.lineWidth = width; c.lineJoin = c.lineCap = "round";
  c.beginPath(); pts.forEach((p, i) => i ? c.lineTo(...p) : c.moveTo(...p)); c.stroke();
}
const dot = (c, [x, y], r, style) => { c.fillStyle = style; c.beginPath(); c.arc(x, y, r, 0, TAU); c.fill(); };

function drawArm(c, q, style, alpha = 1) {
  const { elbow, tip } = joints(q);
  c.globalAlpha = alpha;
  line(c, [[0, 0], elbow, tip].map(toScreen), style, 2 * ARM.half * SCALE);
  c.globalAlpha = 1;
}

// Resample a joint path so that the tip trace is a smooth curve.
function dense(path, step = 0.04) {
  const out = [path[0]];
  for (let i = 1; i < path.length; i++) {
    const [p, q] = [path[i - 1], path[i]], k = Math.ceil(jointDistance(p, q) / step);
    for (let j = 1; j <= k; j++) out.push([wrap(p[0] + turn(p[0], q[0]) * j / k), wrap(p[1] + turn(p[1], q[1]) * j / k)]);
  }
  return out;
}

function draw() {
  const c = world.getContext("2d"), r = results[chosen], route = r.path || r.tried;
  c.clearRect(0, 0, W, W);
  c.strokeStyle = colour("line"); c.lineWidth = 1.5; c.setLineDash([4, 6]);
  c.beginPath(); c.arc(W / 2, W / 2, (ARM.l1 + ARM.l2) * SCALE, 0, TAU); c.stroke(); c.setLineDash([]);
  for (const o of scene.obstacles) dot(c, toScreen([o.x, o.y]), o.r * SCALE, colour("rock"));
  if (route) {
    const d = dense(route), tips = d.map(q => toScreen(joints(q).tip));
    if (r.path) for (let i = 1; i < 6; i++) drawArm(c, d[Math.floor(i * (d.length - 1) / 6)], colour("trace"), 0.35);
    if (!r.path) c.setLineDash([3, 8]);
    line(c, tips, colour("route"), 3); c.setLineDash([]);
  }
  const t = toScreen(scene.target);
  c.strokeStyle = colour("target"); c.lineWidth = 4; c.beginPath(); c.arc(...t, 13, 0, TAU); c.stroke(); dot(c, t, 4, colour("target"));
  drawArm(c, pose, colour("arm"));
  dot(c, toScreen([0, 0]), 13, colour("arm")); dot(c, toScreen(joints(pose).elbow), 5, colour("panel")); dot(c, toScreen(joints(pose).tip), 6, colour("route"));

  const m = map.getContext("2d"), at = q => [wrap(q[0]) / TAU * W, W - wrap(q[1]) / TAU * W];
  m.imageSmoothingEnabled = false; m.drawImage(blocked, 0, 0, W, W);
  const edge = (p, q, style, width) => {                         // draw across the wrap-around edges
    const a = at(p), b = [a[0] + turn(p[0], q[0]) / TAU * W, a[1] - turn(p[1], q[1]) / TAU * W];
    for (const dx of [-W, 0, W]) for (const dy of [-W, 0, W]) line(m, [[a[0] + dx, a[1] + dy], [b[0] + dx, b[1] + dy]], style, width);
  };
  if (chosen === "astar" && r.closed) {
    m.fillStyle = colour("target"); m.globalAlpha = 0.22; const s = W / r.n;
    for (let i = 0; i < r.n * r.n; i++) if (r.closed[i]) m.fillRect(Math.floor(i / r.n) * s - s / 2, W - (i % r.n) * s - s / 2, s, s);
    m.globalAlpha = 1;
  }
  if (chosen === "rrt" && r.tree) r.tree.q.forEach((q, i) => { const p = r.tree.parent[i]; if (p >= 0) edge(r.tree.q[p], q, colour("trace"), 1); });
  if (route) for (let i = 1; i < route.length; i++) edge(route[i - 1], route[i], colour("route"), 4);
  for (const g of poses(scene.target)) if (isFree(g, scene.obstacles)) dot(m, at(g), 8, colour("target"));
  dot(m, at(pose), 8, colour("ink"));

  $("results").innerHTML = Object.entries(results).map(([k, v]) => `<tr class="${k === chosen ? "on" : ""}"><td>${NAMES[k]}</td><td>${v.path ? "reached the target" : "failed: " + v.reason}</td><td>${v.path ? (v.length * 360 / TAU).toFixed(0) + "°" : "–"}</td><td>${v.ms < 1 ? "under 1" : v.ms.toFixed(0)} ms</td></tr>`).join("");
  $("play").disabled = !route || route.length < 2;
}

function refresh(quick) { cancelAnimationFrame(playing); pose = scene.start; plan(quick); shadeMap(); draw(); }

function play() {
  cancelAnimationFrame(playing);
  const r = results[chosen], d = dense(r.path || r.tried, 0.02), begin = performance.now();
  const speed = matchMedia("(prefers-reduced-motion: reduce)").matches ? Infinity : 75;      // poses per second
  const frame = now => {
    const i = Math.min(d.length - 1, speed === Infinity ? d.length - 1 : Math.floor((now - begin) / 1000 * speed));
    pose = d[i]; draw();
    if (i < d.length - 1) playing = requestAnimationFrame(frame);
  };
  playing = requestAnimationFrame(frame);
}

world.addEventListener("pointerdown", e => {
  const p = toWorld(e), far = (x, y) => Math.hypot(p[0] - x, p[1] - y), { tip } = joints(scene.start);
  const o = scene.obstacles.find(o => far(o.x, o.y) < o.r);
  if (far(...scene.target) < 0.14) drag = { move: q => { scene.target = q; } };
  else if (far(...tip) < 0.16) drag = { move: q => {
    const near = poses(q).sort((a, b) => jointDistance(a, scene.start) - jointDistance(b, scene.start))[0];
    if (near) scene.start = near;
  } };
  else if (o) { const dx = o.x - p[0], dy = o.y - p[1]; drag = { move: q => { o.x = q[0] + dx; o.y = q[1] + dy; } }; }
  if (drag) world.setPointerCapture(e.pointerId);
});
world.addEventListener("pointermove", e => { if (drag) { drag.move(toWorld(e)); refresh(true); } });
for (const end of ["pointerup", "pointercancel"]) world.addEventListener(end, () => { if (drag) { drag = null; refresh(); } });
document.querySelectorAll("[name=planner]").forEach(r => r.addEventListener("change", () => { chosen = r.value; cancelAnimationFrame(playing); pose = scene.start; draw(); }));
$("play").addEventListener("click", play);
$("shuffle").addEventListener("click", () => { scene = randomScene(Math.random); refresh(); });
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => refresh());
refresh();
