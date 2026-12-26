import test from "node:test";
import assert from "node:assert/strict";
import { TAU, clearance, isFree, joints, jointDistance, moveIsFree, poses, turn, wrap } from "../src/arm.js";
import { aStar, gradientIK, rrtStar } from "../src/planners.js";
import { randomScene, seeded } from "../src/scene.js";

const close = (a, b, e = 1e-9) => assert.ok(Math.abs(a - b) < e, `${a} vs ${b}`);

test("angles take the short way round", () => {
  close(turn(0.1, TAU - 0.1), -0.2);
  close(jointDistance([0.1, 0], [TAU - 0.1, 0]), 0.2);
});

test("poses really reach the target, and out of reach gives none", () => {
  const rnd = seeded(1);
  for (let i = 0; i < 200; i++) {
    const a = rnd() * TAU, d = 0.25 + rnd() * 1.5, p = [d * Math.cos(a), d * Math.sin(a)];
    const all = poses(p);
    assert.equal(all.length, 2);
    for (const q of all) { const { tip } = joints(q); close(tip[0], p[0], 1e-9); close(tip[1], p[1], 1e-9); }
  }
  assert.deepEqual(poses([3, 0]), []);
});

test("a move is only called free if fine sampling agrees", () => {
  const rnd = seeded(2);
  let free = 0;
  for (let i = 0; i < 400; i++) {
    const { obstacles } = randomScene(rnd), p = [rnd() * TAU, rnd() * TAU], q = [rnd() * TAU, rnd() * TAU];
    if (!moveIsFree(p, q, obstacles)) continue;
    free++;
    for (let k = 0; k <= 500; k++) assert.ok(isFree([p[0] + turn(p[0], q[0]) * k / 500, p[1] + turn(p[1], q[1]) * k / 500], obstacles));
  }
  assert.ok(free > 20);
});

test("every returned path starts right, ends on target and never collides", () => {
  const rnd = seeded(3);
  for (let i = 0; i < 40; i++) {
    const s = randomScene(rnd);
    for (const plan of [aStar, (a, b, c) => rrtStar(a, b, c, { samples: 800, random: rnd }), gradientIK]) {
      const { path } = plan(s.start, s.target, s.obstacles);
      if (!path) continue;
      close(jointDistance(path[0], s.start), 0);
      const { tip } = joints(path.at(-1));
      assert.ok(Math.hypot(tip[0] - s.target[0], tip[1] - s.target[1]) < 2e-3);
      for (let k = 1; k < path.length; k++) assert.ok(moveIsFree(path[k - 1], path[k], s.obstacles));
    }
  }
});

test("A* finds a way round where pulling straight at the target fails", () => {
  const s = { start: [0, 0.4], target: [0, 1.5], obstacles: [{ x: 1.05, y: 1.05, r: 0.2 }] };
  assert.equal(gradientIK(s.start, s.target, s.obstacles).path, null);
  assert.ok(aStar(s.start, s.target, s.obstacles).path);
});

test("wrap stays in range and clearance is infinite with no obstacles", () => {
  assert.ok(wrap(-0.1) > 0 && wrap(7) < TAU);
  assert.equal(clearance([0, 0], []), Infinity);
});
