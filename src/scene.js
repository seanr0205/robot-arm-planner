import { ARM, TAU, isFree, poses } from "./arm.js";

// Small seeded generator, so scenes and benchmarks can be repeated.
export function seeded(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function randomScene(random, count = 4) {
  for (;;) {
    const obstacles = Array.from({ length: count }, () => {
      const a = random() * TAU, d = 0.55 + random() * 1.2;
      return { x: d * Math.cos(a), y: d * Math.sin(a), r: 0.1 + random() * 0.16 };
    });
    const start = [random() * TAU, random() * TAU];
    const a = random() * TAU, d = 0.35 + random() * 1.35;
    const target = [d * Math.cos(a), d * Math.sin(a)];
    if (isFree(start, obstacles) && poses(target).some(q => isFree(q, obstacles))) return { start, target, obstacles };
  }
}
