import { Vector3 } from 'three';
const a = new Vector3(),
  b = new Vector3(),
  c = new Vector3(),
  hit = new Vector3();
/** Exhaustive double-sided triangle intersection. Uses the same vertices, ray origins and directions as the BVH. */
export function exhaustiveDistance(geometry, ray) {
  const pos = geometry.attributes.position,
    idx = geometry.index;
  let best = Infinity;
  for (let i = 0; i < idx.count; i += 3) {
    a.fromBufferAttribute(pos, idx.getX(i));
    b.fromBufferAttribute(pos, idx.getX(i + 1));
    c.fromBufferAttribute(pos, idx.getX(i + 2));
    if (ray.intersectTriangle(a, b, c, false, hit)) best = Math.min(best, ray.origin.distanceTo(hit));
  }
  return best;
}
export function replay(f32, bits32, steps = 600) {
  let x = 0,
    v = 0.875;
  const dt = 1 / 60;
  for (let i = 0; i < steps; i++) {
    v = f32.sub(v, f32.mul(f32.mul(x, 1.75), dt));
    x = f32.add(x, f32.mul(v, dt));
  }
  return bits32(x).toString(16).padStart(8, '0') + '·' + bits32(v).toString(16).padStart(8, '0');
}
