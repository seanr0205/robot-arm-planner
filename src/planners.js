import { ARM, TAU, wrap, turn, jointDistance, joints, isFree, moveIsFree, poses, pathLength } from "./arm.js";

// Each planner takes (start pose, target point, obstacles) and returns
// { path, length, work, reason }. path is null when it fails.
const done = (path, work, extra = {}) => ({ path, length: path ? pathLength(path) : null, work, ...extra });

class Heap {
  constructor() { this.a = []; }
  get size() { return this.a.length; }
  push(key, val) {
    const a = this.a; let i = a.push([key, val]) - 1;
    while (i > 0) { const p = (i - 1) >> 1; if (a[p][0] <= a[i][0]) break; [a[p], a[i]] = [a[i], a[p]]; i = p; }
  }
  pop() {
    const a = this.a, top = a[0], last = a.pop();
    if (a.length) {
      a[0] = last;
      for (let i = 0; ;) {
        let m = i; const l = 2 * i + 1;
        if (l < a.length && a[l][0] < a[m][0]) m = l;
        if (l + 1 < a.length && a[l + 1][0] < a[m][0]) m = l + 1;
        if (m === i) break;
        [a[m], a[i]] = [a[i], a[m]]; i = m;
      }
    }
    return top;
  }
}

// ---- A* on a grid of joint angles --------------------------------------------
export function aStar(start, target, obstacles, n = 120) {
  const step = TAU / n, pose = c => [Math.floor(c / n) * step, (c % n) * step];
  const near = q => (Math.round(wrap(q[0]) / step) % n) * n + (Math.round(wrap(q[1]) / step) % n);
  const goals = poses(target).filter(q => isFree(q, obstacles));
  if (!goals.length) return done(null, 0, { reason: "no free pose reaches the target" });

  // The real goal poses rarely sit on the grid, so link each to the free cells around it.
  const around = q => {
    const out = [], c = near(q);
    for (let i = -1; i <= 1; i++) for (let j = -1; j <= 1; j++) {
      const k = ((Math.floor(c / n) + i + n) % n) * n + ((c % n) + j + n) % n;
      if (moveIsFree(q, pose(k), obstacles)) out.push(k);
    }
    return out;
  };
  const exits = new Map();                                     // cell -> [cost to goal, goal]
  for (const g of goals) for (const c of around(g)) {
    const d = jointDistance(pose(c), g);
    if (!exits.has(c) || exits.get(c)[0] > d) exits.set(c, [d, g]);
  }
  const guess = q => Math.min(...goals.map(g => jointDistance(q, g)));   // straight line: never too high

  const cost = new Float64Array(n * n).fill(Infinity), from = new Int32Array(n * n).fill(-1);
  const closed = new Uint8Array(n * n), open = new Heap();
  let best = Infinity, bestCell = -1, bestGoal = null, expanded = 0;
  for (const g of goals) if (moveIsFree(start, g, obstacles) && jointDistance(start, g) < best) { best = jointDistance(start, g); bestGoal = g; }
  for (const c of around(start)) { cost[c] = jointDistance(start, pose(c)); open.push(cost[c] + guess(pose(c)), c); }

  while (open.size) {
    const [f, c] = open.pop();
    if (f >= best) break;                                      // nothing left can beat what we have
    if (closed[c]) continue;
    closed[c] = 1; expanded++;
    const p = pose(c), exit = exits.get(c);
    if (exit && cost[c] + exit[0] < best) { best = cost[c] + exit[0]; bestCell = c; bestGoal = exit[1]; }
    const i = Math.floor(c / n), j = c % n;
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
      if (!di && !dj) continue;
      const k = ((i + di + n) % n) * n + (j + dj + n) % n;
      const g = cost[c] + step * Math.hypot(di, dj);
      if (closed[k] || g >= cost[k] || !moveIsFree(p, pose(k), obstacles)) continue;
      cost[k] = g; from[k] = c; open.push(g + guess(pose(k)), k);
    }
  }
  if (!bestGoal) return done(null, expanded, { reason: "no route on this grid", closed, n });
  const path = [bestGoal];
  for (let c = bestCell; c >= 0; c = from[c]) path.push(pose(c));
  path.push(start);
  return done(path.reverse(), expanded, { closed, n });
}

// ---- RRT*: a random tree that keeps shortening itself --------------------------
export function rrtStar(start, target, obstacles, { samples = 2500, reach = 0.35, radius = 0.55, random = Math.random } = {}) {
  const goals = poses(target).filter(q => isFree(q, obstacles));
  if (!goals.length) return done(null, 0, { reason: "no free pose reaches the target" });
  const q = [start], parent = [-1], cost = [0], kids = [[]];
  let best = null;
  const bestNow = () => {
    best = null;
    for (const [i, g] of ends) { const c = cost[i] + jointDistance(q[i], g); if (!best || c < best.c) best = { c, i, g }; }
  };
  const ends = [];
  const tryGoal = i => { for (const g of goals) if (jointDistance(q[i], g) < reach && moveIsFree(q[i], g, obstacles)) ends.push([i, g]); };
  tryGoal(0);

  for (let s = 0; s < samples; s++) {
    const r = random() < 0.08 ? goals[Math.floor(random() * goals.length)] : [random() * TAU, random() * TAU];
    let near = 0, d = Infinity;
    for (let i = 0; i < q.length; i++) { const e = jointDistance(q[i], r); if (e < d) { d = e; near = i; } }
    if (d < 1e-6) continue;
    const t = Math.min(1, reach / d);
    const x = [wrap(q[near][0] + turn(q[near][0], r[0]) * t), wrap(q[near][1] + turn(q[near][1], r[1]) * t)];
    if (!moveIsFree(q[near], x, obstacles)) continue;

    const close = [];
    for (let i = 0; i < q.length; i++) { const e = jointDistance(q[i], x); if (e < radius) close.push([i, e]); }
    let p = near, c = cost[near] + jointDistance(q[near], x);
    for (const [i, e] of close) if (cost[i] + e < c && moveIsFree(q[i], x, obstacles)) { p = i; c = cost[i] + e; }
    const me = q.push(x) - 1;
    parent.push(p); cost.push(c); kids.push([]); kids[p].push(me);

    for (const [i, e] of close) {                              // reroute neighbours that are cheaper through x
      if (i === p || c + e >= cost[i] - 1e-9 || !moveIsFree(x, q[i], obstacles)) continue;
      kids[parent[i]].splice(kids[parent[i]].indexOf(i), 1);
      parent[i] = me; kids[me].push(i);
      const drop = cost[i] - (c + e), stack = [i];
      while (stack.length) { const k = stack.pop(); cost[k] -= drop; stack.push(...kids[k]); }
    }
    tryGoal(me);
  }
  bestNow();
  const tree = { q, parent };
  if (!best) return done(null, q.length, { reason: "ran out of samples", tree });
  const path = [best.g];
  for (let i = best.i; i >= 0; i = parent[i]) path.push(q[i]);
  return done(path.reverse(), q.length, { tree });
}

// ---- Gradient inverse kinematics: just pull the tip towards the target ---------
export function gradientIK(start, target, obstacles, { steps = 2000, rate = 0.03 } = {}) {
  let q = [...start]; const path = [start];
  for (let i = 0; i < steps; i++) {
    const { tip, elbow } = joints(q), ex = target[0] - tip[0], ey = target[1] - tip[1];
    if (Math.hypot(ex, ey) < 1e-3) return done(path, i);
    // Transpose of the Jacobian times the error, with the step size capped.
    let ga = -tip[1] * ex + tip[0] * ey;
    let gb = -(tip[1] - elbow[1]) * ex + (tip[0] - elbow[0]) * ey;
    const size = Math.hypot(ga, gb);
    if (size < 1e-6) return done(null, i, { reason: "stuck where the pull cancels out", tried: path });
    const k = Math.min(rate / size, 0.25);
    const next = [wrap(q[0] + ga * k), wrap(q[1] + gb * k)];
    if (!moveIsFree(q, next, obstacles)) return done(null, i, { reason: "ran into an obstacle", tried: path });
    path.push(q = next);
  }
  return done(null, steps, { reason: "did not settle", tried: path });
}
