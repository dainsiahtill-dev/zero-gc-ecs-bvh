import { Vector3 } from 'three';
import type { BodyCapsule, BodyPoint } from './BodyContacts.js';

/** Closed vertical cylinder in metres, measured upward from its base. */
export interface BodyCylinder { radius: number; height: number }
export interface BodyCylinderClosest {
  distance: number;
  axisPoint: BodyPoint;
  cylinderPoint: BodyPoint;
  normal: BodyPoint;
}

const clamp01 = (x: number) => Math.max(0, Math.min(1, x));

function unsignedAxisDistance(a: BodyPoint, b: BodyPoint, base: BodyPoint, c: BodyCylinder, axis: Vector3, surface: Vector3): number {
  const x = a.x - base.x, y = a.y - base.y, z = a.z - base.z;
  const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z, planar = dx * dx + dz * dz;
  let t = 0;
  if (planar === 0) {
    const target = Math.max(0, Math.min(c.height, y + dy * 0.5));
    if (dy) t = clamp01((target - y) / dy);
  } else {
    t = clamp01(-(x * dx + z * dz) / planar);
    const atY = y + t * dy;
    if (dy !== 0 && (atY < 0 || atY > c.height)) {
      // Squared point-to-solid distance is convex and differentiable along the segment.
      const slope = (u: number) => {
        const px = x + u * dx, py = y + u * dy, pz = z + u * dz;
        const r = Math.hypot(px, pz);
        const radial = r > c.radius ? (1 - c.radius / r) * (px * dx + pz * dz) : 0;
        return radial + dy * (py - Math.max(0, Math.min(c.height, py)));
      };
      if (slope(0) >= 0) t = 0;
      else if (slope(1) <= 0) t = 1;
      else {
        let lo = 0, hi = 1;
        for (let i = 0; i < 49; i++) {
          t = (lo + hi) * 0.5;
          const s = slope(t);
          if (s === 0) break;
          if (s < 0) lo = t; else hi = t;
        }
      }
    }
  }
  axis.set(a.x + t * dx, a.y + t * dy, a.z + t * dz);
  const px = axis.x - base.x, pz = axis.z - base.z, r = Math.hypot(px, pz);
  const scale = r > c.radius ? c.radius / r : 1;
  surface.set(base.x + px * scale, Math.max(base.y, Math.min(base.y + c.height, axis.y)), base.z + pz * scale);
  return axis.distanceTo(surface);
}

/** Signed separation of an intersecting segment from its nearest supporting cylinder plane. */
function insideAxisDistance(a: BodyPoint, b: BodyPoint, base: BodyPoint, c: BodyCylinder, normal: Vector3): number {
  const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z, planar = Math.hypot(dx, dz);
  const sx = a.x - base.x, sz = a.z - base.z;
  const t = planar ? clamp01(-(sx * dx + sz * dz) / (planar * planar)) : 0;
  const x = sx + t * dx, z = sz + t * dz, r = Math.hypot(x, z);
  if (r > 1e-12) normal.set(x / r, 0, z / r);
  else if (planar) normal.set(-dz / planar, 0, dx / planar);
  else normal.set(1, 0, 0);
  let best = r - c.radius;
  const top = Math.min(a.y, b.y) - base.y - c.height, bottom = base.y - Math.max(a.y, b.y);
  if (top > best) { best = top; normal.set(0, 1, 0); }
  if (bottom > best) { best = bottom; normal.set(0, -1, 0); }
  if (!planar || !dy) return best;

  // Other extremal planes contain the segment direction and touch a circular rim. In its
  // perpendicular plane, u is the component along the steepest tilt, v = sqrt(1-u²).
  const length = Math.hypot(planar, dy), tilt = planar / length, flat = dy / length;
  const ex = dx / planar, ez = dz / planar, mx = sx + 0.5 * dx, mz = sz + 0.5 * dz;
  const my = a.y - base.y + 0.5 * dy - 0.5 * c.height;
  const along = flat * (mx * ex + mz * ez) - tilt * my, across = -mx * ez + mz * ex;
  const A = Math.abs(along) - 0.5 * c.height * tilt, B = Math.abs(across);
  const consider = (u: number) => {
    const v = Math.sqrt(Math.max(0, 1 - u * u));
    const gap = A * u + B * v - c.radius * Math.hypot(v, flat * u);
    if (gap <= best) return;
    best = gap;
    const h = (along < 0 ? -u : u), k = (across < 0 ? -v : v);
    normal.set(h * flat * ex - k * ez, -h * tilt, h * flat * ez + k * ex);
  };
  consider(1);
  if (B === 0) return best;
  const rr = c.radius * tilt * tilt;
  // The derivative has at most one maximum. Its descending zero is the only interior maximum of gap.
  const ratio = rr ? Math.pow(B / rr, 2 / 3) : 1;
  let lo = ratio < 1 ? Math.sqrt((1 - ratio) / (1 - ratio * tilt * tilt)) : 0, hi = 1;
  const derivative = (u: number) => {
    const v = Math.sqrt(1 - u * u);
    return A + u * (rr / Math.hypot(v, flat * u) - B / v);
  };
  if (derivative(lo) > 0) {
    for (let i = 0; i < 44; i++) {
      const mid = (lo + hi) * 0.5;
      if (derivative(mid) > 0) lo = mid; else hi = mid;
    }
    consider((lo + hi) * 0.5);
  }
  return best;
}

/** Writes the witnesses and cylinder-to-axis normal. The signed distance excludes capsule radius. */
export function measureCylinderAxis(a: BodyPoint, b: BodyPoint, base: BodyPoint, c: BodyCylinder, axis: Vector3, surface: Vector3, normal: Vector3): number {
  const distance = unsignedAxisDistance(a, b, base, c, axis, surface);
  if (distance > 1e-12) {
    normal.subVectors(axis, surface).multiplyScalar(1 / distance);
    return distance;
  }
  const signed = insideAxisDistance(a, b, base, c, normal);
  // Move the cylinder's supporting plane to the segment, obtain the witnesses, then undo the shift.
  if (signed < 0) {
    const shifted = { x: base.x + normal.x * signed, y: base.y + normal.y * signed, z: base.z + normal.z * signed };
    unsignedAxisDistance(a, b, shifted, c, axis, surface);
    surface.addScaledVector(normal, -signed);
  }
  return signed;
}

const witness = new Vector3(), surface = new Vector3(), normal = new Vector3();
const point = (p: BodyPoint): BodyPoint => ({ x: p.x, y: p.y, z: p.z });

export function closestBodyCylinder(capsule: BodyCapsule, base: BodyPoint, cylinder: BodyCylinder): BodyCylinderClosest {
  const distance = measureCylinderAxis(capsule.a, capsule.b, base, cylinder, witness, surface, normal) - capsule.radius;
  return { distance, axisPoint: point(witness), cylinderPoint: point(surface), normal: point(normal) };
}

export function bodyCylinderDistance(capsule: BodyCapsule, base: BodyPoint, cylinder: BodyCylinder): number {
  return measureCylinderAxis(capsule.a, capsule.b, base, cylinder, witness, surface, normal) - capsule.radius;
}
