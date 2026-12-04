import {
  THREE as T,
  stage,
  state,
  range,
  select,
  button,
  metrics,
  caption,
  ready,
  replaceMesh,
} from './stage.js';
import {
  FlatBVH,
  traceMovingCapsules,
  World,
  defineComponent,
  deterministicFloats,
  bits32,
} from '@monster-world/zero-gc-ecs-bvh';
import { exhaustiveDistance, replay } from './reference.js';
const { scene } = stage({ camera: [3.6, 2.9, 4.3], target: [0, -0.1, 0] });
const terrain = new T.PlaneGeometry(3.5, 3.1, 48, 44);
terrain.rotateX(-Math.PI / 2);
const pos = terrain.attributes.position,
  colors = [];
for (let i = 0; i < pos.count; i++) {
  const x = pos.getX(i),
    z = pos.getZ(i),
    y = 0.38 * Math.sin(x * 2.4 + 0.5) * Math.cos(z * 2.2) - 0.27 + 0.35 * Math.exp(-x * x - 2 * z * z);
  pos.setY(i, y);
  const c = new T.Color('#395f69').lerp(new T.Color('#adc4a7'), (y + 0.7) / 1.2);
  colors.push(c.r, c.g, c.b);
}
terrain.computeVertexNormals();
terrain.setAttribute('color', new T.Float32BufferAttribute(colors, 3));
const landscape = new T.Group(),
  sweep = new T.Group();
scene.add(landscape, sweep);
sweep.visible = false;
landscape.add(
  new T.Mesh(
    terrain,
    new T.MeshStandardMaterial({ vertexColors: true, side: T.DoubleSide, roughness: 0.72 }),
  ),
);
const wire = new T.LineSegments(
  new T.WireframeGeometry(terrain),
  new T.LineBasicMaterial({ color: '#31464a', transparent: true, opacity: 0.2 }),
);
landscape.add(wire);
const raysMesh = new T.LineSegments(
  new T.BufferGeometry(),
  new T.LineBasicMaterial({ color: '#e5bb75', transparent: true, opacity: 0.42 }),
);
const points = new T.Points(new T.BufferGeometry(), new T.PointsMaterial({ color: '#ffe6a4', size: 0.047 }));
landscape.add(raysMesh, points);
const tree = FlatBVH.fromGeometry(terrain),
  out = { point: new T.Vector3(), normal: new T.Vector3(), distance: 0, triangleIndex: 0, u: 0, v: 0 };
const world = new World(),
  Probe = defineComponent('probe'),
  handles = [];
let count = 96,
  mode = 'rays',
  bench,
  offset = 0;
const { f32 } = deterministicFloats(),
  fingerprint = replay(f32, bits32);
function rayFor(i) {
  const u = (i * 0.61803398875 + 0.12345) % 1,
    v = (i * 0.41421356237 + 0.23456) % 1;
  return new T.Ray(
    new T.Vector3((u - 0.5) * 3.65, 1.23, (v - 0.5) * 3.3),
    new T.Vector3(0.05, -1, 0.06).normalize(),
  );
}
function compare() {
  for (const h of handles) world.destroy(h);
  handles.length = 0;
  const rays = [];
  for (let i = 0; i < count; i++) {
    const ray = rayFor(i),
      id = world.spawn();
    world.addComponent(id, Probe, ray);
    handles.push(id);
    rays.push(ray);
  }
  function fast(ray) {
    const o = ray.origin,
      d = ray.direction;
    return tree.raycastFirstInto(out, o.x, o.y, o.z, d.x, d.y, d.z) ? out.distance : Infinity;
  }
  for (const r of rays.slice(0, 12)) {
    fast(r);
    exhaustiveDistance(terrain, r);
  }
  const lines = [],
    hits = [];
  let differences = 0,
    maxError = 0;
  world.forEach1(Probe, (_, ray) => {
    const f = fast(ray),
      b = exhaustiveDistance(terrain, ray);
    if (Number.isFinite(f) !== Number.isFinite(b)) differences++;
    if (Number.isFinite(b) && Number.isFinite(f)) {
      const err = Math.abs(f - b);
      maxError = Math.max(maxError, err);
      if (err > 1e-6) differences++;
      lines.push(...ray.origin.toArray(), ...out.point.toArray());
      hits.push(...out.point.toArray());
    }
  });
  const timing = (fn, repeats) => {
    let sum = 0;
    const start = performance.now();
    for (let j = 0; j < repeats; j++)
      for (const r of rays) {
        const d = fn(r);
        if (Number.isFinite(d)) sum += d;
      }
    return { ms: (performance.now() - start) / repeats, sum: sum / repeats };
  };
  const slow = [],
    quick = [];
  for (let k = 0; k < 3; k++) {
    if (k % 2) {
      quick.push(timing(fast, 36));
      slow.push(timing((r) => exhaustiveDistance(terrain, r), 1));
    } else {
      slow.push(timing((r) => exhaustiveDistance(terrain, r), 1));
      quick.push(timing(fast, 36));
    }
  }
  const median = (t) => t.map((x) => x.ms).sort((a, b) => a - b)[1];
  bench = {
    mode: 'rays',
    rays: count,
    hits: hits.length / 3,
    triangles: tree.triCount,
    nodes: tree.nodeCount,
    entities: world.entityCount,
    differences,
    maxError,
    bruteMs: median(slow),
    bvhMs: median(quick),
    fingerprint,
  };
  for (const [obj, coords] of [
    [raysMesh, lines],
    [points, hits],
  ]) {
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(coords, 3));
    replaceMesh(obj, g);
  }
  display();
}
const capsule = (color, opacity = 1) =>
  new T.Mesh(
    new T.CapsuleGeometry(0.23, 0.86, 8, 24),
    new T.MeshStandardMaterial({ color, transparent: opacity !== 1, opacity, depthWrite: opacity === 1 }),
  );
const body = capsule('#bf926a'),
  obstacle = capsule('#6da5b2'),
  start = capsule('#bf926a', 0.13),
  finish = capsule('#bf926a', 0.13);
sweep.add(body, obstacle, start, finish);
start.position.x = -1.65;
finish.position.x = 1.65;
obstacle.rotation.z = Math.PI / 2;
const track = new T.Line(
  new T.BufferGeometry().setFromPoints([new T.Vector3(-1.65, -0.75, 0), new T.Vector3(1.65, -0.75, 0)]),
  new T.LineBasicMaterial({ color: '#c7b78c' }),
);
sweep.add(track);
let contact = null,
  elapsed = 0;
function ccd() {
  const vertical = (x) => ({ ax: x, ay: -0.43, az: offset, bx: x, by: 0.43, bz: offset, radius: 0.23 });
  const target = { ax: -0.43, ay: 0, az: 0, bx: 0.43, by: 0, bz: 0, radius: 0.23 };
  contact = traceMovingCapsules(vertical(-1.65), vertical(1.65), target, target);
  start.position.z = finish.position.z = body.position.z = offset;
  elapsed = 0;
  display();
}
function display() {
  if (mode === 'rays' && bench) {
    state.values = bench;
    metrics({
      地形三角形: tree.triCount.toLocaleString(),
      射线命中: bench.hits + ' / ' + count,
      不一致的最近命中: bench.differences,
      'BVH 中位耗时': bench.bvhMs.toFixed(3) + ' ms',
      逐面中位耗时: bench.bruteMs.toFixed(2) + ' ms',
      本次加速比: (bench.bruteMs / bench.bvhMs).toFixed(1) + '×',
      'ECS 实体': world.entityCount,
    });
  }
  if (mode === 'sweep') {
    state.values = { mode, offset, toi: contact?.t ?? null, fingerprint, entities: world.entityCount };
    metrics({
      '首次接触 t': contact ? contact.t.toFixed(6) : '无接触',
      横向偏移: offset.toFixed(2),
      扫掠长度: '3.30',
      'f32 重放 · 600 步': fingerprint,
    });
  }
  caption(
    mode === 'rays'
      ? '金点是最近命中；同一批射线同时经过 BVH 与逐面求交'
      : '半透明轮廓是起点和终点；实心胶囊在首次接触时停留',
  );
}
select(
  'mode',
  '实验',
  [
    ['rays', 'BVH 射线与 ECS'],
    ['sweep', '胶囊连续碰撞'],
  ],
  mode,
  (v) => {
    mode = v;
    landscape.visible = v === 'rays';
    sweep.visible = !landscape.visible;
    ccd();
  },
);
range('rays', '射线数量', 24, 168, 24, count, (v) => {
  count = v;
  compare();
});
range('offset', '胶囊侧向偏移', 0, 0.9, 0.05, offset, (v) => {
  offset = v;
  ccd();
});
button('run', '重新测量', () => (mode === 'rays' ? compare() : ccd()));
state.frame = (dt) => {
  if (mode === 'sweep') {
    elapsed = (elapsed + dt) % 3;
    body.position.x = -1.65 + 3.3 * Math.min(elapsed / 1.5, contact?.t ?? 1);
  }
};
compare();
ccd();
ready();
