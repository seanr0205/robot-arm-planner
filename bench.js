// node bench.js [scenes]   Same random scenes for every planner.
import { aStar, gradientIK, rrtStar } from "./src/planners.js";
import { randomScene, seeded } from "./src/scene.js";

const count = Number(process.argv[2] || 500);
const median = a => a.length ? [...a].sort((x, y) => x - y)[a.length >> 1] : NaN;
const plans = {
  "A*, 3 degree grid": s => aStar(s.start, s.target, s.obstacles),
  "RRT*, 500 samples": s => rrtStar(s.start, s.target, s.obstacles, { samples: 500, random: seeded(1) }),
  "RRT*, 2500 samples": s => rrtStar(s.start, s.target, s.obstacles, { samples: 2500, random: seeded(1) }),
  "Gradient IK": s => gradientIK(s.start, s.target, s.obstacles),
};
const rnd = seeded(2026), scenes = Array.from({ length: count }, () => randomScene(rnd));
for (const s of scenes.slice(0, 20)) Object.values(plans).forEach(f => f(s));      // warm up
const runs = Object.fromEntries(Object.entries(plans).map(([k, f]) => [k, scenes.map(s => {
  const t = performance.now(), r = f(s); return { ms: performance.now() - t, length: r.length };
})]));
const solvable = scenes.map((_, i) => Object.values(runs).some(r => r[i].length !== null));
const total = solvable.filter(Boolean).length;
console.log(`${count} scenes, ${total} solved by at least one planner\n`);
console.log("| Planner | Solved | Median time | Path length vs A* |\n|---|---|---|---|");
for (const [k, r] of Object.entries(runs)) {
  const base = runs["A*, 3 degree grid"], both = r.map((x, i) => x.length !== null && base[i].length ? x.length / base[i].length : null).filter(Boolean);
  console.log(`| ${k} | ${(100 * r.filter(x => x.length !== null).length / total).toFixed(1)}% | ${median(r.map(x => x.ms)).toFixed(1)} ms | ${median(both).toFixed(2)}x |`);
}
