// A two-joint arm in the plane, circular obstacles, and the geometry between them.
// Joint angles wrap around, so the space of poses is a torus.
export const TAU = 2 * Math.PI;
export const ARM = { l1: 1.0, l2: 0.8, half: 0.045 };   // link lengths and half-width

export const wrap = a => ((a % TAU) + TAU) % TAU;
export const turn = (from, to) => { const d = wrap(to - from); return d > Math.PI ? d - TAU : d; };
export const jointDistance = (p, q) => Math.hypot(turn(p[0], q[0]), turn(p[1], q[1]));

export function joints([a, b]) {
  const elbow = [ARM.l1 * Math.cos(a), ARM.l1 * Math.sin(a)];
  return { elbow, tip: [elbow[0] + ARM.l2 * Math.cos(a + b), elbow[1] + ARM.l2 * Math.sin(a + b)] };
}

function pointToSegment(px, py, ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)));
  return Math.hypot(px - ax - t * dx, py - ay - t * dy);
}

// Gap between the arm and the nearest obstacle. Negative means they overlap.
export function clearance(q, obstacles) {
  const { elbow, tip } = joints(q);
  let gap = Infinity;
  for (const o of obstacles) {
    const d = Math.min(pointToSegment(o.x, o.y, 0, 0, elbow[0], elbow[1]),
                       pointToSegment(o.x, o.y, elbow[0], elbow[1], tip[0], tip[1]));
    gap = Math.min(gap, d - o.r - ARM.half);
  }
  return gap;
}

export const isFree = (q, obstacles) => clearance(q, obstacles) > 0;

// Is the straight joint-space move from p to q free? No point on the arm moves further
// than (l1 + l2)|da| + l2|db|, so a pose with a big enough gap clears its neighbours too.
export function moveIsFree(p, q, obstacles) {
  const da = turn(p[0], q[0]), db = turn(p[1], q[1]);
  const reach = (ARM.l1 + ARM.l2) * Math.abs(da) + ARM.l2 * Math.abs(db);
  const check = (t0, t1) => {
    const t = (t0 + t1) / 2;
    const gap = clearance([p[0] + da * t, p[1] + db * t], obstacles);
    if (gap <= 0) return false;
    if (gap >= reach * (t1 - t0) / 2) return true;
    if ((t1 - t0) * reach < 1e-3) return false;          // too close to call: treat as blocked
    return check(t0, t) && check(t, t1);
  };
  return isFree(p, obstacles) && isFree(q, obstacles) && check(0, 1);
}

// Every pose that puts the tip on a point: elbow one way, elbow the other, or none.
export function poses([x, y]) {
  const c = (x * x + y * y - ARM.l1 ** 2 - ARM.l2 ** 2) / (2 * ARM.l1 * ARM.l2);
  if (Math.abs(c) > 1) return [];
  return [Math.acos(c), -Math.acos(c)].map(b =>
    [wrap(Math.atan2(y, x) - Math.atan2(ARM.l2 * Math.sin(b), ARM.l1 + ARM.l2 * Math.cos(b))), wrap(b)]);
}

export const pathLength = path => path.slice(1).reduce((s, q, i) => s + jointDistance(path[i], q), 0);
