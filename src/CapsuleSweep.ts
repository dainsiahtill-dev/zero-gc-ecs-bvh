import { Vector3 } from 'three';
import type { BodyPoint } from './BodyContacts.js';
import type { EndpointCapsule } from './CapsuleMotionPath.js';
import { closestBodyCylinder, type BodyCylinder } from './BodyCylinder.js';

export type SweepCapsule = EndpointCapsule | (BodyPoint & { radius: number; height: number });
export interface SweepContact extends BodyPoint {
  t: number;
  nx: number;
  ny: number;
  nz: number;
  dx: number;
  dy: number;
  dz: number;
}
export interface CapsuleSweepStats {
  substeps: number;
  distanceTests?: number;
}
const clamp01 = (x: number) => Math.max(0, Math.min(1, x));
const CONTACT_TOLERANCE = 0.0001;
export function capsuleAxis(shape: SweepCapsule, a: Vector3, b: Vector3): void {
  if ('ax' in shape) {
    a.set(shape.ax, shape.ay, shape.az);
    b.set(shape.bx, shape.by, shape.bz);
    return;
  }
  const cap = Math.min(shape.height * 0.5, shape.radius);
  a.set(shape.x, shape.y + cap, shape.z);
  b.set(shape.x, shape.y + shape.height - cap, shape.z);
}

const axisA = new Vector3(),
  axisB = new Vector3(),
  separation = new Vector3();
const bladePoint = new Vector3(),
  surfaceAxisPoint = new Vector3();

/** Closest points on two finite segments, including a zero-length capsule axis. Returns the edge parameter. */
export function closestSegmentPoints(
  p: Vector3,
  q: Vector3,
  a: Vector3,
  b: Vector3,
  edge: Vector3,
  surface: Vector3,
): number {
  axisA.subVectors(q, p);
  axisB.subVectors(b, a);
  separation.subVectors(p, a);
  const aa = axisA.lengthSq(),
    bb = axisB.lengthSq(),
    ab = axisA.dot(axisB);
  const ap = axisA.dot(separation),
    bp = axisB.dot(separation);
  const denominator = aa * bb - ab * ab;
  let s = denominator > 16 * Number.EPSILON * aa * bb ? clamp01((ab * bp - bb * ap) / denominator) : 0;
  let t = bb > 0 ? (ab * s + bp) / bb : 0;
  if (bb === 0 || t < 0) {
    t = 0;
    s = aa > 0 ? clamp01(-ap / aa) : 0;
  } else if (t > 1) {
    t = 1;
    s = aa > 0 ? clamp01((ab - ap) / aa) : 0;
  }
  edge.copy(p).addScaledVector(axisA, s);
  surface.copy(a).addScaledVector(axisB, t);
  return s;
}

const startA = new Vector3(),
  startB = new Vector3(),
  endA = new Vector3(),
  endB = new Vector3();
const capA = new Vector3(),
  capB = new Vector3(),
  hiltVelocity = new Vector3(),
  tipVelocity = new Vector3();
const hilt = new Vector3(),
  tip = new Vector3(),
  normal = new Vector3(),
  tangent = new Vector3();
const targetVelocityA=new Vector3(), targetVelocityB=new Vector3();
const fromHilt = new Vector3(),
  fromTip = new Vector3(),
  toHilt = new Vector3(),
  toTip = new Vector3();

/** Two finite moving capsule axes. Used for creature limbs, mouths, weapons and moving recipients. */
export function traceMovingCapsules(
  from: SweepCapsule,
  to: SweepCapsule,
  target: SweepCapsule,
  targetEnd: SweepCapsule,
): SweepContact | null {
  capsuleAxis(from, fromHilt, fromTip);
  capsuleAxis(to, toHilt, toTip);
  capsuleAxis(target, startA, startB);
  capsuleAxis(targetEnd, endA, endB);
  hiltVelocity.subVectors(toHilt, fromHilt);
  tipVelocity.subVectors(toTip, fromTip);
  targetVelocityA.subVectors(endA,startA);
  targetVelocityB.subVectors(endB,startB);
  const radiusGrowth=to.radius-from.radius+targetEnd.radius-target.radius;
  let t = 0;
  while (t <= 1) {
    hilt.lerpVectors(fromHilt, toHilt, t);
    tip.lerpVectors(fromTip, toTip, t);
    capA.lerpVectors(startA, endA, t);
    capB.lerpVectors(startB, endB, t);
    const u = closestSegmentPoints(hilt, tip, capA, capB, bladePoint, surfaceAxisPoint);
    const r = target.radius + (targetEnd.radius - target.radius) * t;
    normal.subVectors(bladePoint, surfaceAxisPoint);
    const gap = normal.length() - r - from.radius - (to.radius - from.radius) * t;
    // The closest axis points give a separating plane. Projecting all four
    // endpoint velocities bounds how soon either swept support can reach it.
    const distance=normal.length();
    if (distance>0) normal.divideScalar(distance);
    const closing=Math.max(normal.dot(targetVelocityA),normal.dot(targetVelocityB))
      - Math.min(normal.dot(hiltVelocity),normal.dot(tipVelocity))+radiusGrowth;
    if (gap <= CONTACT_TOLERANCE || (closing>0 && t+gap/closing===t)) {
      tangent.lerpVectors(hiltVelocity, tipVelocity, u).normalize();
      if (tangent.lengthSq() < 0.5) tangent.subVectors(toTip, toHilt).normalize();
      if (tangent.lengthSq() < 0.5) tangent.set(0, 0, 1);
      if (normal.lengthSq() < 1e-12) normal.copy(tangent).negate();
      normal.normalize();
      const p = surfaceAxisPoint.addScaledVector(normal, r);
      return {
        t,
        x: p.x,
        y: p.y,
        z: p.z,
        nx: normal.x,
        ny: normal.y,
        nz: normal.z,
        dx: tangent.x,
        dy: tangent.y,
        dz: tangent.z,
      };
    }
    if(t>=1 || closing<=0 || gap>closing*(1-t)+CONTACT_TOLERANCE) break;
    t=Math.min(1,t+gap/closing);
  }
  return null;
}

export function traceCapsuleCylinder(
  from: SweepCapsule,
  to: SweepCapsule,
  wall: BodyPoint & BodyCylinder,
  stats?: CapsuleSweepStats,
): SweepContact | null {
  capsuleAxis(from, fromHilt, fromTip);
  capsuleAxis(to, toHilt, toTip);
  hiltVelocity.subVectors(toHilt, fromHilt);
  tipVelocity.subVectors(toTip, fromTip);
  const speed = Math.max(hiltVelocity.length(), tipVelocity.length()) + Math.abs(to.radius - from.radius);
  if (stats) stats.substeps++;
  let t = 0;
  for (let i = 0; i < 80; i++) {
    hilt.lerpVectors(fromHilt, toHilt, t);
    tip.lerpVectors(fromTip, toTip, t);
    const c = closestBodyCylinder(
      { a: hilt, b: tip, radius: from.radius + (to.radius - from.radius) * t },
      wall,
      wall,
    );
    if (stats?.distanceTests !== undefined) stats.distanceTests++;
    if (c.distance <= CONTACT_TOLERANCE) {
      axisA.subVectors(tip, hilt);
      const den = axisA.lengthSq();
      const u = den ? clamp01(separation.copy(c.axisPoint).sub(hilt).dot(axisA) / den) : 0;
      tangent.lerpVectors(hiltVelocity, tipVelocity, u).normalize();
      if (tangent.lengthSq() < 0.5) tangent.copy(c.normal).negate();
      return {
        ...c.cylinderPoint,
        t,
        nx: c.normal.x,
        ny: c.normal.y,
        nz: c.normal.z,
        dx: tangent.x,
        dy: tangent.y,
        dz: tangent.z,
      };
    }
    if (t >= 1 || c.distance > speed * (1 - t) + CONTACT_TOLERANCE || speed < 1e-12) break;
    t = Math.min(1, t + c.distance / speed);
  }
  return null;
}
