// UTF-8. Standalone benchmark for compiled `@monster-world/zero-gc-ecs-bvh` dist artifact.
import { performance } from 'node:perf_hooks';
import { Ray, SphereGeometry, Vector3 } from 'three';
import { FlatBVH, World, closestSegmentPoints, defineComponent } from './dist/index.js';

// 1. SAH FlatBVH build & raycast benchmark (~9,600 triangles)
const sphere = new SphereGeometry(1.5, 80, 62);
const tBuild0 = performance.now();
const bvh = FlatBVH.fromGeometry(sphere);
const buildMs = performance.now() - tBuild0;

const RAYS = 1000;
const rays = Array.from({ length: RAYS }, (_, i) => {
  const a = (i / RAYS) * Math.PI * 2;
  const z = ((i % 25) / 24 - 0.5) * 2.2;
  const origin = new Vector3(Math.cos(a) * 4, Math.sin(a) * 4, z);
  const dir = new Vector3(-Math.cos(a), -Math.sin(a), -z * 0.25).normalize();
  return new Ray(origin, dir);
});

let hits = 0;
const tRay0 = performance.now();
for (const ray of rays) {
  if (bvh.intersectRay(ray)) hits++;
}
const bvhUsPerRay = ((performance.now() - tRay0) * 1000) / RAYS;

// 2. Sparse-Set ECS 10,000-entity 2-component join benchmark
const world = new World();
const Pos = defineComponent('Pos');
const Vel = defineComponent('Vel');
for (let i = 0; i < 10_000; i++) {
  const e = world.spawn();
  world.addComponent(e, Pos, { x: i * 0.01, y: 0 });
  world.addComponent(e, Vel, { vx: 0.5, vy: -0.2 });
}
const FRAMES = 60;
const tEcs0 = performance.now();
for (let f = 0; f < FRAMES; f++) {
  world.forEach2(Pos, Vel, (_e, p, v) => {
    p.x += v.vx * 0.016;
    p.y += v.vy * 0.016;
  });
}
const ecsMsPerFrame = (performance.now() - tEcs0) / FRAMES;

// 3. Segment-Segment CCD closest point micro-bench (50,000 queries)
const p = new Vector3(0, 0, 0), q = new Vector3(1, 0.5, 0.2);
const a = new Vector3(0.3, -0.4, 0.5), b = new Vector3(0.6, 0.8, -0.3);
const eOut = new Vector3(), sOut = new Vector3();
const tCcd0 = performance.now();
for (let k = 0; k < 50_000; k++) closestSegmentPoints(p, q, a, b, eOut, sOut);
const ccdNs = ((performance.now() - tCcd0) * 1e6) / 50_000;

console.log(JSON.stringify({
  package: '@monster-world/zero-gc-ecs-bvh',
  triCount: bvh.triCount,
  bvhBuildMs: Number(buildMs.toFixed(2)),
  bvhUsPerRay: Number(bvhUsPerRay.toFixed(2)),
  bvhHits: hits,
  ecs10kJoinMsPerFrame: Number(ecsMsPerFrame.toFixed(3)),
  ccdSegmentClosestNs: Number(ccdNs.toFixed(1)),
}, null, 2));
