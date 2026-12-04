import test from 'node:test';
import assert from 'node:assert/strict';
import { SphereGeometry, Vector3, Ray, Triangle } from 'three';
import {
  FlatBVH,
  traceMovingCapsules,
  World,
  defineComponent,
  deterministicFloats,
  bits32,
  fromBits32,
  bits64,
  fromBits64,
} from '../dist/index.js';
import { exhaustiveDistance, replay } from '../examples/reference.js';
test('caller-owned BVH ray and closest-point queries match exhaustive triangle tests and preserve output identity', () => {
  const g = new SphereGeometry(1.25, 27, 18),
    tree = FlatBVH.fromGeometry(g),
    out = { point: new Vector3(), normal: new Vector3(), distance: 0, triangleIndex: 0, u: 0, v: 0 },
    closest = { point: new Vector3(), normal: new Vector3(), distanceSq: Infinity, triangleIndex: 0 };
  const vec = out.point,
    normal = closest.normal,
    a = g.attributes.position,
    idx = g.index,
    tmp = new Vector3(),
    tri = new Triangle();
  for (let i = 0; i < 75; i++) {
    const origin = new Vector3(Math.sin(i * 1.3) * 1.8, 3, Math.cos(i * 0.7) * 1.7),
      ray = new Ray(origin, new Vector3(0, -1, 0));
    const hit = tree.raycastFirstInto(out, origin.x, 3, origin.z, 0, -1, 0),
      distance = exhaustiveDistance(g, ray);
    assert.equal(hit, Number.isFinite(distance));
    if (hit) assert.ok(Math.abs(out.distance - distance) < 1e-7);
    assert.ok(tree.closestPointInto(closest, origin.x, 3, origin.z));
    let best = Infinity;
    for (let j = 0; j < idx.count; j += 3) {
      tri.a.fromBufferAttribute(a, idx.getX(j));
      tri.b.fromBufferAttribute(a, idx.getX(j + 1));
      tri.c.fromBufferAttribute(a, idx.getX(j + 2));
      best = Math.min(best, origin.distanceToSquared(tri.closestPointToPoint(origin, tmp)));
    }
    assert.ok(Math.abs(closest.distanceSq - best) < 1e-7);
  }
  assert.equal(vec, out.point);
  assert.equal(normal, closest.normal);
});
test('CCD finds high-speed thin contacts, moving targets, initial overlaps and misses', () => {
  const cap = (x, z = 0) => ({ ax: x, ay: -0.1, az: z, bx: x, by: 0.1, bz: z, radius: 0.015 });
  const hit = traceMovingCapsules(cap(-100), cap(100), cap(10), cap(-10));
  assert.ok(Math.abs(hit.t - (110 - 0.03) / 220) < 1e-6);
  const grazing = traceMovingCapsules(cap(-6, 0.03), cap(6, 0.03), cap(0), cap(0));
  assert.ok(grazing && Math.abs(grazing.t - 0.5) < 0.001);
  assert.equal(traceMovingCapsules(cap(-10), cap(10), cap(-9), cap(11)), null);
  assert.equal(traceMovingCapsules(cap(0), cap(1), cap(0), cap(0)).t, 0);
  assert.equal(traceMovingCapsules(cap(-10, 1), cap(10, 1), cap(0), cap(0)), null);
});
test('generations survive clear, reuse and 12-bit exhaustion; component joins see live entities only', () => {
  const w = new World(),
    P = defineComponent('P'),
    V = defineComponent('V'),
    dead = w.spawn();
  w.addComponent(dead, P, 1);
  w.clear();
  let e = w.spawn();
  assert.equal(w.isAlive(dead), false);
  for (let i = 0; i < 4100; i++) {
    w.destroy(e);
    e = w.spawn();
    assert.equal(w.isAlive(dead), false);
  }
  w.addComponent(e, P, 3);
  w.addComponent(e, V, 4);
  let sum = 0;
  w.forEach2(P, V, (_, p, v) => (sum += p * v));
  assert.equal(sum, 12);
  assert.equal(w.entityCount, 1);
});
test('binary32 and binary64 round-to-nearest arithmetic preserves signed zero, subnormals and canonical NaNs', () => {
  const { f32, f64 } = deterministicFloats();
  assert.equal(bits32(f32.add(1, 2 ** -24)), 0x3f800000);
  assert.equal(bits32(f32.div(-1, Infinity)), 0x80000000);
  assert.equal(bits32(f32.div(0, 0)), 0x7fc00000);
  assert.equal(bits32(f32.mul(fromBits32(1), 2)), 2);
  assert.equal(bits64(f64.sqrt(-1)), 0x7ff8000000000000n);
  assert.equal(bits64(f64.mul(fromBits64(1n), 2)), 2n);
  assert.equal(bits64(f64.sub(-0, 0)), 0x8000000000000000n);
  let x = 14931;
  const rand = () => {
    x = (Math.imul(x, 1664525) + 1013904223) >>> 0;
    return x;
  };
  for (let i = 0; i < 500; i++) {
    const a = fromBits32(rand()),
      b = fromBits32(rand());
    assert.equal(bits32(f32.mul(a, b)), bits32(a * b));
    assert.equal(bits32(f32.div(a, b)), bits32(a / b));
    assert.equal(bits32(f32.sqrt(a)), bits32(Math.sqrt(a)));
  }
  assert.equal(replay(f32, bits32), '3ed05ba8·3f321cbe');
});
