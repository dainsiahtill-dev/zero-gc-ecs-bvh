import { Box3, Vector3 } from 'three';
import { measureCylinderAxis, type BodyCylinder } from './BodyCylinder.js';

export { bodyCylinderDistance, closestBodyCylinder, type BodyCylinder, type BodyCylinderClosest } from './BodyCylinder.js';
export const BODY_CONTACT_SKIN = 0.012;

export interface BodyPoint { x: number; y: number; z: number }
export interface BodyPose extends BodyPoint { yaw?: number }
export interface BodyPoseWithYaw extends BodyPoint { yaw: number }
export interface BodyPathPoint extends BodyPoseWithYaw { time: number }
/** Local finite axis, in metres. Positive yaw rotates +Z toward +X. */
export interface BodyCapsule { a: BodyPoint; b: BodyPoint; radius: number }
export interface ContactBody {
  id: string;
  start: BodyPose;
  end: BodyPose;
  capsules: readonly BodyCapsule[];
  /** Optional static capped cylinder whose base is at the body root. Its contact index is -1. */
  cylinder?: BodyCylinder;
  /** Relative share of a contact correction. Zero retains a prescribed trajectory. */
  mobility?: number;
  /** Comparable positive mass. At 8:1 the larger actor keeps its requested trajectory against the smaller one. */
  mass?: number;
  ignore?: readonly string[];
  /** True preserves the prescribed terrain height. With no flag, vertical intents can yield in 3D. */
  grounded?: boolean;
}
export interface BodyContactOptions {
  skin?: number;
  /** Maximum contact events per body before its unverified remainder is discarded. */
  maxIterations?: number;
}
export interface BodyContact {
  a: string;
  b: string;
  capsuleA: number;
  capsuleB: number;
  time: number;
  /** Unit normal pointing from b into a. Point is on the uninflated surface of b. */
  normal: BodyPoint;
  point: BodyPoint;
  penetration: number;
  kind: 'sweep' | 'overlap';
}
export interface BodyContactMotion {
  id: string;
  start: BodyPoseWithYaw;
  desired: BodyPoseWithYaw;
  actual: BodyPoseWithYaw;
  correction: BodyPoint;
  path: BodyPathPoint[];
}
export interface BodyContactResult {
  bodies: Record<string, BodyContactMotion>;
  contacts: BodyContact[];
  diagnostics: {
    pairs: number; candidates: number; sweeps: number; iterations: number;
    recoveries: number; truncated: boolean; maxPenetration: number;
  };
}

const DIST_EPS = 1e-7;
const SPEED_EPS = 1e-9;
const TIME_EPS = 1e-12;
const zero = new Vector3();
const clamp01 = (x: number) => Math.max(0, Math.min(1, x));
const point = (p: BodyPoint): BodyPoint => ({ x: p.x, y: p.y, z: p.z });
const pose = (p: BodyPose, defaultYaw = 0): BodyPoseWithYaw => ({ ...point(p), yaw: p.yaw ?? defaultYaw });

function transform(p: BodyPoint, root: BodyPoint, cos: number, sin: number, out: Vector3): Vector3 {
  return out.set(root.x + cos * p.x + sin * p.z, root.y + p.y, root.z - sin * p.x + cos * p.z);
}

export function worldBodyCapsule(capsule: BodyCapsule, root: BodyPose): BodyCapsule {
  const cos = Math.cos(root.yaw ?? 0), sin = Math.sin(root.yaw ?? 0);
  const out = new Vector3();
  return { a: point(transform(capsule.a, root, cos, sin, out)), b: point(transform(capsule.b, root, cos, sin, out)), radius: capsule.radius };
}

/** Solver paths carry unwrapped yaw and the recovered spawn pose at t=0. */
export function sampleBodyPath(path: readonly BodyPathPoint[], time: number): BodyPoseWithYaw {
  if (!path.length) throw new RangeError('An empty body path has no pose');
  let i = 0;
  while (i + 1 < path.length && path[i + 1]!.time <= time) i++;
  const a = path[i]!, b = path[i + 1];
  if (!b || time <= a.time) return pose(a);
  const f = (time - a.time) / (b.time - a.time);
  return { x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, z: a.z + (b.z - a.z) * f, yaw: a.yaw + (b.yaw - a.yaw) * f };
}

interface Trajectory { current: BodyPoseWithYaw; v: Vector3; spin: number }
interface State extends Trajectory {
  body: ContactBody;
  start: BodyPoseWithYaw;
  desired: BodyPoseWithYaw;
  weight: number;
  drivingMass: number;
  hasIntent: boolean;
  vertical: boolean;
  events: number;
  path: BodyPathPoint[];
  bounds: Box3;
}
interface Pair { a: State; b: State; ia: number; ib: number }
type Shape = BodyCapsule | BodyCylinder;

function shape(s: State, index: number): Shape { return index < 0 ? s.body.cylinder! : s.body.capsules[index]!; }
function margin(c: Shape): number { return 'a' in c ? c.radius : 0; }
function pairMargin(p: Pair): number { return margin(shape(p.a, p.ia)) + margin(shape(p.b, p.ib)); }

function yieldWeight(s: State, other: State): number {
  const mass = s.body.mass, otherMass = other.body.mass;
  if (!s.weight || !(mass && mass > 0) || !(otherMass && otherMass > 0)) return s.weight;
  if (other.weight === 0 && s.hasIntent) return s.weight; // A frozen small animal is still a barrier to an active walker.
  const driving = other.drivingMass || otherMass;
  const ratio = mass / Math.min(otherMass, driving);
  if (ratio >= 8) return 0;
  const fade = clamp01((ratio - 2) / 6);
  return s.weight * Math.min(1, 1 / ratio) * (1 - fade * fade * (3 - 2 * fade));
}

/** A passive intermediary transmits the authority of the actor that actually initiated its motion. */
function transferDrive(a: State, b: State, wa: number, wb: number): void {
  const ma = a.drivingMass, mb = b.drivingMass;
  if (wa && !a.hasIntent && a.body.mass) a.drivingMass = Math.max(ma, Math.min(a.body.mass, mb));
  if (wb && !b.hasIntent && b.body.mass) b.drivingMass = Math.max(mb, Math.min(b.body.mass, ma));
}

function rootAt(m: Trajectory, dt: number, out: Vector3): Vector3 {
  return out.copy(m.current).addScaledVector(m.v, dt);
}

/** Reused by one solve. Closest points on two *finite* segments, including parallel axes and spheres. */
class CapsuleGeometry {
  readonly a0 = new Vector3(); readonly a1 = new Vector3();
  readonly b0 = new Vector3(); readonly b1 = new Vector3();
  readonly pa = new Vector3(); readonly pb = new Vector3();
  readonly normal = new Vector3();
  readonly ra = new Vector3(); readonly rb = new Vector3();
  readonly u = new Vector3(); readonly v = new Vector3();
  readonly w = new Vector3(); readonly cross = new Vector3();
  distance = 0;

  closest(a: Vector3, b: Vector3, c: Vector3, d: Vector3): number {
    const u = this.u.subVectors(b, a), v = this.v.subVectors(d, c), w = this.w.subVectors(a, c);
    const uu = u.lengthSq(), vv = v.lengthSq(), uv = u.dot(v), uw = u.dot(w), vw = v.dot(w);
    const determinant = this.cross.crossVectors(u, v).lengthSq();
    // The cross form avoids subtracting nearly equal dot products for long, almost parallel axes.
    let s = determinant > 0 ? clamp01(w.crossVectors(v, w).dot(this.cross) / determinant) : 0;
    let t = vv > 0 ? (uv * s + vw) / vv : 0;
    if (vv === 0 || t < 0) {
      t = 0; s = uu > 0 ? clamp01(-uw / uu) : 0;
    } else if (t > 1) {
      t = 1; s = uu > 0 ? clamp01((uv - uw) / uu) : 0;
    }
    this.pa.copy(a).addScaledVector(u, s);
    this.pb.copy(c).addScaledVector(v, t);
    return this.pa.distanceTo(this.pb);
  }

  sample(a: Trajectory, ca: Shape, b: Trajectory, cb: Shape, dt: number): void {
    rootAt(a, dt, this.ra); rootAt(b, dt, this.rb);
    const ya = a.current.yaw + a.spin * dt, yb = b.current.yaw + b.spin * dt;
    if ('a' in ca) {
      const ac = Math.cos(ya), as = Math.sin(ya);
      transform(ca.a, this.ra, ac, as, this.a0); transform(ca.b, this.ra, ac, as, this.a1);
    }
    if ('a' in cb) {
      const bc = Math.cos(yb), bs = Math.sin(yb);
      transform(cb.a, this.rb, bc, bs, this.b0); transform(cb.b, this.rb, bc, bs, this.b1);
    }
    // A supporting point represents the cylinder exactly on the current separating plane.
    if (!('a' in ca)) {
      this.distance = measureCylinderAxis(this.b0, this.b1, this.ra, ca, this.pb, this.pa, this.normal);
      this.normal.negate(); this.a0.copy(this.pa); this.a1.copy(this.pa); return;
    }
    if (!('a' in cb)) {
      this.distance = measureCylinderAxis(this.a0, this.a1, this.rb, cb, this.pa, this.pb, this.normal);
      this.b0.copy(this.pb); this.b1.copy(this.pb); return;
    }
    this.distance = this.closest(this.a0, this.a1, this.b0, this.b1);
    if (this.distance > 1e-12) this.normal.subVectors(this.pa, this.pb).multiplyScalar(1 / this.distance);
    else this.horizontalEscape(this.normal);
  }

  /** Projection axes for a degenerate or vertically stacked spawn, tested in stable pair order. */
  horizontalEscape(out: Vector3): void {
    let best = -Infinity;
    const consider = (x: number, z: number) => {
      const length = Math.hypot(x, z);
      if (length < 1e-12) return;
      x /= length; z /= length;
      const a0 = this.a0.x * x + this.a0.z * z, a1 = this.a1.x * x + this.a1.z * z;
      const b0 = this.b0.x * x + this.b0.z * z, b1 = this.b1.x * x + this.b1.z * z;
      const forward = Math.min(a0, a1) - Math.max(b0, b1);
      const back = Math.min(b0, b1) - Math.max(a0, a1);
      if (forward > best) { best = forward; out.set(x, 0, z); }
      if (back > best) { best = back; out.set(-x, 0, -z); }
    };
    consider(this.a1.z - this.a0.z, this.a0.x - this.a1.x);
    consider(this.b1.z - this.b0.z, this.b0.x - this.b1.x);
    consider(this.ra.x - this.rb.x, this.ra.z - this.rb.z);
    consider(1, 0); consider(0, 1);
  }
}

/** Signed surface clearance for two world-space capsules. */
export function bodyCapsuleDistance(a: BodyCapsule, b: BodyCapsule): number {
  const q = distanceQuery;
  return q.closest(q.a0.copy(a.a), q.a1.copy(a.b), q.b0.copy(b.a), q.b1.copy(b.b)) - a.radius - b.radius;
}
const distanceQuery = new CapsuleGeometry();

function sweptBounds(s: State, duration: number, skin: number, q: CapsuleGeometry): void {
  const bounds = s.bounds.makeEmpty();
  const yaw = s.current.yaw, turn = s.spin * duration;
  const ac = Math.cos(yaw), as = Math.sin(yaw), bc = Math.cos(yaw + turn), bs = Math.sin(yaw + turn);
  const end = rootAt(s, duration, q.rb);
  const cyl = s.body.cylinder;
  if (cyl) {
    const pad = 0.5 * skin + DIST_EPS, r = cyl.radius + pad;
    bounds.min.set(Math.min(s.current.x, end.x) - r, Math.min(s.current.y, end.y) - pad, Math.min(s.current.z, end.z) - r);
    bounds.max.set(Math.max(s.current.x, end.x) + r, Math.max(s.current.y, end.y) + cyl.height + pad, Math.max(s.current.z, end.z) + r);
  }
  for (const c of s.body.capsules) {
    transform(c.a, s.current, ac, as, q.a0); transform(c.b, s.current, ac, as, q.a1);
    transform(c.a, end, bc, bs, q.b0); transform(c.b, end, bc, bs, q.b1);
    const reach = turn ? Math.max(Math.hypot(c.a.x, c.a.z), Math.hypot(c.b.x, c.b.z)) : 0;
    // Linear interpolation error ≤ max |p''| / 8. Translation is linear, yaw only affects XZ.
    const r = c.radius + skin * 0.5 + DIST_EPS, xz = r + reach * turn * turn / 8;
    q.pa.set(Math.min(q.a0.x, q.a1.x, q.b0.x, q.b1.x) - xz, Math.min(q.a0.y, q.a1.y, q.b0.y, q.b1.y) - r,
      Math.min(q.a0.z, q.a1.z, q.b0.z, q.b1.z) - xz);
    q.pb.set(Math.max(q.a0.x, q.a1.x, q.b0.x, q.b1.x) + xz, Math.max(q.a0.y, q.a1.y, q.b0.y, q.b1.y) + r,
      Math.max(q.a0.z, q.a1.z, q.b0.z, q.b1.z) + xz);
    bounds.expandByPoint(q.pa).expandByPoint(q.pb);
  }
}

function ignored(a: State, b: State): boolean {
  return !!(a.body.ignore?.includes(b.body.id) || b.body.ignore?.includes(a.body.id));
}

function candidates(states: State[], duration: number, skin: number, visited: Set<number>, q: CapsuleGeometry): Pair[] {
  for (const s of states) sweptBounds(s, duration, skin, q);
  const result: Pair[] = [];
  for (let i = 0; i < states.length; i++) {
    const a = states[i]!;
    for (let j = i + 1; j < states.length; j++) {
      const b = states[j]!;
      if (!a.body.mass && !b.body.mass && a.body.mobility === 0 && b.body.mobility === 0 && !moving(a) && !moving(b)) continue;
      if (!a.bounds.intersectsBox(b.bounds) || ignored(a, b)) continue;
      visited.add(i * states.length + j);
      for (let ia = a.body.cylinder ? -1 : 0; ia < a.body.capsules.length; ia++) {
        for (let ib = b.body.cylinder ? -1 : 0; ib < b.body.capsules.length; ib++) {
          if (ia >= 0 || ib >= 0) result.push({ a, b, ia, ib });
        }
      }
    }
  }
  return result;
}

function relativeSpeed(a: Trajectory, b: Trajectory, n: BodyPoint): number {
  return (a.v.x - b.v.x) * n.x + (a.v.y - b.v.y) * n.y + (a.v.z - b.v.z) * n.z;
}

/**
 * Along a separating axis every endpoint pair must stay at least R apart in projection.
 * For an endpoint at horizontal radius r, |p''| ≤ r ω². The quadratic lower bound
 * certifies a safe time interval even when both closest features change during a turn.
 * In response mode it gives a separating speed along the same plane for the remaining interval.
 */
function planeBound(q: CapsuleGeometry, a: Trajectory, b: Trajectory, radius: number, duration: number, response: boolean): number {
  const n = q.normal, linear = relativeSpeed(a, b, n);
  if (a.spin === 0 && b.spin === 0) {
    if (response) return linear;
    return linear < -SPEED_EPS ? Math.max(0, q.distance - radius) / -linear : Infinity;
  }
  let bound = Infinity;
  const horizontal = Math.hypot(n.x, n.z);
  for (let i = 0; i < 2; i++) {
    const ap = i === 0 ? q.a0 : q.a1, ax = ap.x - q.ra.x, az = ap.z - q.ra.z;
    for (let j = 0; j < 2; j++) {
      const bp = j === 0 ? q.b0 : q.b1, bx = bp.x - q.rb.x, bz = bp.z - q.rb.z;
      const gap = Math.max(0, (ap.x - bp.x) * n.x + (ap.y - bp.y) * n.y + (ap.z - bp.z) * n.z - radius);
      const speed = linear + a.spin * (az * n.x - ax * n.z) - b.spin * (bz * n.x - bx * n.z);
      const aa = a.spin * a.spin, bb = b.spin * b.spin;
      const maxA = aa * Math.hypot(ax, az) * horizontal, maxB = bb * Math.hypot(bx, bz) * horizontal;
      // The jerk bound tightens the curvature sign near tangential, separating rotations.
      const lowerA = Math.max(-maxA, -aa * (ax * n.x + az * n.z) - maxA * Math.abs(a.spin) * duration);
      const lowerB = Math.max(-maxB, bb * (bx * n.x + bz * n.z) - maxB * Math.abs(b.spin) * duration);
      const accel = Math.max(0, -lowerA - lowerB);
      if (response) {
        bound = Math.min(bound, speed + gap / duration - 0.5 * accel * duration);
      } else if (accel === 0) {
        if (speed < -SPEED_EPS) bound = Math.min(bound, gap / -speed);
      } else {
        const root = Math.sqrt(speed * speed + 2 * accel * gap);
        const limit = speed >= 0 ? (speed + root) / accel : 2 * gap / (root - speed);
        bound = Math.min(bound, limit);
      }
    }
  }
  return bound;
}

interface Sweep { time: number; limited: boolean }

function sweep(a: Trajectory, ca: Shape, b: Trajectory, cb: Shape, skin: number, duration: number, q: CapsuleGeometry): Sweep | null {
  if (a.spin === 0 && b.spin === 0 && a.v.equals(b.v)) return null;
  const radius = margin(ca) + margin(cb) + skin;
  let t = 0;
  for (let i = 0; i < 64; i++) {
    q.sample(a, ca, b, cb, t);
    const remaining = duration - t;
    const safe = planeBound(q, a, b, radius, remaining, false);
    if (q.distance <= radius + DIST_EPS && safe <= TIME_EPS) return { time: t, limited: false };
    if (safe > remaining) {
      if (remaining > 0 && safe - remaining <= TIME_EPS) { t = duration; continue; }
      return null;
    }
    if (remaining <= TIME_EPS || t + safe === t) return { time: t, limited: q.distance > radius + DIST_EPS };
    t += safe;
  }
  return { time: t, limited: true };
}

function waypoint(s: State, time: number): void {
  if (s.path.at(-1)?.time === time) return;
  s.path.push({ ...s.current, time });
}

function record(out: BodyContactResult, p: Pair, q: CapsuleGeometry, time: number, kind: BodyContact['kind']): void {
  for (let i = out.contacts.length - 1; i >= 0; i--) {
    const c = out.contacts[i]!;
    if (c.time !== time) break;
    if (c.a === p.a.body.id && c.b === p.b.body.id && c.capsuleA === p.ia && c.capsuleB === p.ib && c.kind === kind) return;
  }
  const rb = margin(shape(p.b, p.ib));
  out.contacts.push({ a: p.a.body.id, b: p.b.body.id, capsuleA: p.ia, capsuleB: p.ib, time, kind, normal: point(q.normal),
    point: { x: q.pb.x + rb * q.normal.x, y: q.pb.y + rb * q.normal.y, z: q.pb.z + rb * q.normal.z },
    penetration: Math.max(0, pairMargin(p) - q.distance) });
}

function samplePair(p: Pair, q: CapsuleGeometry): number {
  const ca = shape(p.a, p.ia), cb = shape(p.b, p.ib);
  q.sample(p.a, ca, p.b, cb, 0);
  return q.distance - margin(ca) - margin(cb);
}

function motion(p: BodyPoint): boolean { return p.x !== 0 || p.y !== 0 || p.z !== 0; }

/** A spawn correction must not teleport through a third body's thin wall. */
function recoveryFraction(s: State, mate: State, delta: Vector3, states: State[], skin: number, q: CapsuleGeometry): number {
  if (!motion(delta)) return 0;
  const moving: Trajectory = { current: s.current, v: delta, spin: 0 };
  let fraction = 1;
  for (const obstacle of states) {
    if (obstacle === s || obstacle === mate || ignored(s, obstacle)) continue;
    const fixed: Trajectory = { current: obstacle.current, v: zero, spin: 0 };
    for (const c of s.body.capsules) {
      for (let i = obstacle.body.cylinder ? -1 : 0; i < obstacle.body.capsules.length; i++) {
        const o = shape(obstacle, i);
        q.sample(moving, c, fixed, o, 0);
        // Keep at least the current clearance to every third shape, even when already inside its skin.
        const allowed = Math.min(skin, q.distance - c.radius - margin(o));
        const hit = sweep(moving, c, fixed, o, allowed, fraction, q);
        if (hit) fraction = Math.min(fraction, hit.time);
      }
    }
  }
  return fraction;
}

function recover(p: Pair, states: State[], skin: number, q: CapsuleGeometry): boolean {
  const { a, b } = p, wa = yieldWeight(a, b), wb = yieldWeight(b, a), total = wa + wb;
  if (total === 0) return false;
  const ca = shape(a, p.ia), cb = shape(b, p.ib), radius = margin(ca) + margin(cb) + skin;
  const verticalWeight = (a.vertical ? wa : 0) + (b.vertical ? wb : 0);
  const dir = q.normal.clone();
  let distance = radius - q.distance;
  if ((!verticalWeight && Math.abs(dir.y) > 1e-8) || (p.ia >= 0 && p.ib >= 0 && q.distance <= 1e-12)) {
    dir.y = 0;
    if (dir.lengthSq() < 1e-6 && (p.ia < 0 || p.ib < 0)) {
      const a0 = p.ia < 0 ? q.b0 : q.a0, a1 = p.ia < 0 ? q.b1 : q.a1, base = p.ia < 0 ? q.ra : q.rb;
      const dx = a1.x - a0.x, dz = a1.z - a0.z, square = dx * dx + dz * dz;
      const f = square ? clamp01(((base.x - a0.x) * dx + (base.z - a0.z) * dz) / square) : 0;
      dir.set(a0.x + f * dx - base.x, 0, a0.z + f * dz - base.z);
      if (dir.lengthSq() < 1e-20) dir.set(square ? -dz : 1, 0, dx);
      dir.normalize(); if (p.ia < 0) dir.negate();
    } else if (dir.lengthSq() < 1e-6) q.horizontalEscape(dir);
    else dir.normalize();
    // The horizontal ray exits a convex Minkowski sum once. Projection gives a guaranteed outer bracket.
    const minA = 'a' in ca ? Math.min(q.a0.dot(dir), q.a1.dot(dir)) : q.ra.dot(dir) - ca.radius;
    const maxB = 'a' in cb ? Math.max(q.b0.dot(dir), q.b1.dot(dir)) : q.rb.dot(dir) + cb.radius;
    let hi = radius - minA + maxB;
    let lo = 0;
    const moving: Trajectory = { current: a.current, v: dir, spin: 0 }, fixed: Trajectory = { current: b.current, v: zero, spin: 0 };
    for (let i = 0; i < 28; i++) {
      const mid = (lo + hi) * 0.5;
      q.sample(moving, ca, fixed, cb, mid);
      if (q.distance < radius) lo = mid; else hi = mid;
    }
    distance = hi;
  }
  const da = dir.clone().multiplyScalar(distance * wa / total), db = dir.clone().multiplyScalar(-distance * wb / total);
  if (verticalWeight) {
    da.y = a.vertical ? dir.y * distance * wa / verticalWeight : 0;
    db.y = b.vertical ? -dir.y * distance * wb / verticalWeight : 0;
  }
  let fa = recoveryFraction(a, b, da, states, skin, q), fb = recoveryFraction(b, a, db, states, skin, q);
  // A wall can take away one participant's share of the escape. Give it to the yielding, free participant.
  if (wa > 0 && fa === 1 && fb < 1) {
    da.addScaledVector(db, fb - 1);
    if (!a.vertical) da.y = 0;
    fa = recoveryFraction(a, b, da, states, skin, q);
  } else if (wb > 0 && fb === 1 && fa < 1) {
    db.addScaledVector(da, fa - 1);
    if (!b.vertical) db.y = 0;
    fb = recoveryFraction(b, a, db, states, skin, q);
  }
  a.current.x += da.x * fa; a.current.y += da.y * fa; a.current.z += da.z * fa;
  b.current.x += db.x * fb; b.current.y += db.y * fb; b.current.z += db.z * fb;
  return da.lengthSq() * fa * fa + db.lengthSq() * fb * fb > 1e-18;
}

function halt(s: State, time: number): void {
  waypoint(s, time); s.v.set(0, 0, 0); s.spin = 0; s.weight = 0;
}

function project(p: Pair, q: CapsuleGeometry, skin: number, remaining: number): number {
  const { a, b } = p, n = q.normal;
  const radius = pairMargin(p) + skin;
  let speed = planeBound(q, a, b, radius, remaining, true);
  if (speed >= -SPEED_EPS) return 0;
  // Remove only requested turns that contribute to closing this plane. An immovable moving
  // surface retains its turn and transfers its normal motion to the yielding character.
  const weightA = yieldWeight(a, b), weightB = yieldWeight(b, a);
  let changed = 0;
  if (a.spin && weightA > 0) {
    const spin = a.spin; a.spin = 0;
    const without = planeBound(q, a, b, radius, remaining, true);
    if (without > speed + SPEED_EPS) { changed |= 1; speed = without; } else a.spin = spin;
  }
  if (b.spin && weightB > 0) {
    const spin = b.spin; b.spin = 0;
    const without = planeBound(q, a, b, radius, remaining, true);
    if (without > speed + SPEED_EPS) { changed |= 2; speed = without; } else b.spin = spin;
  }
  if (speed >= -SPEED_EPS) return changed;
  const horizontal = n.x * n.x + n.z * n.z;
  const divisor = weightA * (a.vertical ? 1 : horizontal) + weightB * (b.vertical ? 1 : horizontal);
  if (divisor <= 1e-12) return changed;
  const impulse = -speed / divisor;
  const wa = weightA * impulse, wb = -weightB * impulse;
  a.v.x += wa * n.x; a.v.z += wa * n.z; if (a.vertical) a.v.y += wa * n.y;
  b.v.x += wb * n.x; b.v.z += wb * n.z; if (b.vertical) b.v.y += wb * n.y;
  transferDrive(a, b, weightA, weightB);
  return changed | (weightA ? 1 : 0) | (weightB ? 2 : 0);
}

interface ContactPlane { pair: Pair; normal: Vector3; speed: number; wa: number; wb: number }

/** Inverse-mass weighted dot product of two contact Jacobian rows. */
function coupling(a: ContactPlane, b: ContactPlane): number {
  const xz = a.normal.x * b.normal.x + a.normal.z * b.normal.z, y = a.normal.y * b.normal.y;
  let value = 0;
  for (const s of [a.pair.a, a.pair.b]) {
    const share = s === b.pair.a ? b.wa : s === b.pair.b ? -b.wb : 0;
    value += (s === a.pair.a ? 1 : -1) * share * (s.vertical ? xz + y : xz);
  }
  return value;
}

function impulses(active: ContactPlane[]): number[] | undefined {
  const n = active.length, matrix = active.map(a => [...active.map(b => coupling(a, b)), -a.speed]);
  for (let i = 0; i < n; i++) {
    let pivot = i;
    for (let j = i + 1; j < n; j++) if (Math.abs(matrix[j]![i]!) > Math.abs(matrix[pivot]![i]!)) pivot = j;
    [matrix[i], matrix[pivot]] = [matrix[pivot]!, matrix[i]!];
    const row = matrix[i]!, diag = row[i]!;
    if (Math.abs(diag) <= 1e-13) return undefined;
    for (let k = i; k <= n; k++) row[k] = row[k]! / diag;
    for (let j = 0; j < n; j++) {
      if (i === j) continue;
      const other = matrix[j]!, factor = other[i]!;
      for (let k = i; k <= n; k++) other[k] = other[k]! - factor * row[k]!;
    }
  }
  return matrix.map(row => row[n]!);
}

/** Solve coupled unilateral planes when sequential projection leaves a closing velocity in a crowd. */
function settlePlanes(touching: Pair[], q: CapsuleGeometry, skin: number, remaining: number, out: BodyContactResult, time: number, affected: Set<State>): void {
  const planes: ContactPlane[] = touching.map(pair => {
    samplePair(pair, q);
    return { pair, normal: q.normal.clone(), speed: planeBound(q, pair.a, pair.b, pairMargin(pair) + skin, remaining, true),
      wa: yieldWeight(pair.a, pair.b), wb: yieldWeight(pair.b, pair.a) };
  });
  const active: ContactPlane[] = [];
  for (let iteration = 0; iteration < Math.min(96, 4 * planes.length + 4); iteration++) {
    const lambda = impulses(active);
    if (!lambda) return;
    const pulling = lambda.findIndex(x => x < -SPEED_EPS);
    if (pulling >= 0) { active.splice(pulling, 1); continue; }
    let worst = -SPEED_EPS, violation: ContactPlane | undefined;
    for (const plane of planes) {
      let speed = plane.speed;
      for (let i = 0; i < active.length; i++) speed += coupling(plane, active[i]!) * lambda[i]!;
      if (speed < worst) { worst = speed; violation = plane; }
    }
    if (violation) {
      if (active.includes(violation) || active.length >= 32) return;
      active.push(violation); continue;
    }
    for (const { pair, wa, wb } of active) transferDrive(pair.a, pair.b, wa, wb);
    let reweighted = false;
    for (const row of planes) {
      const a = yieldWeight(row.pair.a, row.pair.b), b = yieldWeight(row.pair.b, row.pair.a);
      if (a !== row.wa || b !== row.wb) { row.wa = a; row.wb = b; reweighted = true; }
    }
    if (reweighted) { active.length = 0; continue; }
    for (let i = 0; i < active.length; i++) {
      const { pair, normal, wa, wb } = active[i]!, magnitude = lambda[i]!;
      samplePair(pair, q); record(out, pair, q, time, 'sweep');
      for (const s of [pair.a, pair.b]) {
        const share = s === pair.a ? wa : -wb;
        if (!share) continue;
        const delta = share * magnitude;
        waypoint(s, time); affected.add(s);
        s.v.x += normal.x * delta; s.v.z += normal.z * delta; if (s.vertical) s.v.y += normal.y * delta;
      }
    }
    return;
  }
}

function moving(s: State): boolean { return motion(s.v) || s.spin !== 0; }

/** Stop just the connected, unresolved contact group. Stationary scenery cannot join distant groups. */
function haltGroup(seeds: Set<State>, touching: Pair[], time: number): void {
  let size = -1;
  while (size !== seeds.size) {
    size = seeds.size;
    for (const { a, b } of touching) {
      if (seeds.has(a) && (a.weight || moving(a))) seeds.add(b);
      if (seeds.has(b) && (b.weight || moving(b))) seeds.add(a);
    }
  }
  for (const s of seeds) halt(s, time);
}

/** Predict all roots over the same normalized clock and return their committed piecewise paths. */
export function solveBodyContacts(inputs: readonly ContactBody[], options: BodyContactOptions = {}): BodyContactResult {
  const skin = Math.max(0, options.skin ?? BODY_CONTACT_SKIN), budget = Math.max(1, Math.floor(options.maxIterations ?? 12));
  const states: State[] = [...inputs].sort((a, b) => a.id < b.id ? -1 : Number(a.id > b.id)).map(body => {
    const start = pose(body.start), desired = pose(body.end, start.yaw), angle = desired.yaw - start.yaw;
    const v = new Vector3().subVectors(desired, start);
    const spin = Math.atan2(Math.sin(angle), Math.cos(angle));
    const turnsVolume = Math.abs(spin) > SPEED_EPS && body.capsules.some(c => c.a.x || c.a.z || c.b.x || c.b.z);
    const hasIntent = v.lengthSq() > SPEED_EPS * SPEED_EPS || turnsVolume;
    return { body, start, desired, current: { ...start }, v, spin, hasIntent, drivingMass: hasIntent ? body.mass ?? 0 : 0,
      weight: Math.max(0, body.mobility ?? 1), vertical: body.grounded === false || (body.grounded === undefined && Math.abs(v.y) > DIST_EPS),
      events: 0, path: [], bounds: new Box3() };
  });
  const out: BodyContactResult = { bodies: Object.create(null), contacts: [], diagnostics: {
    pairs: states.length * (states.length - 1) / 2, candidates: 0, sweeps: 0, iterations: 0, recoveries: 0, truncated: false, maxPenetration: 0,
  } };
  const stats = out.diagnostics, visited = new Set<number>(), q = new CapsuleGeometry();

  for (let pass = 0; pass <= budget * 2; pass++) {
    let changed = false;
    for (const p of candidates(states, 0, skin, visited, q)) {
      // A legal stationary placement inside the query skin needs no displacement.
      // Sweeps still prevent it from moving closer. Actual penetrations recover to the full skin.
      if (samplePair(p, q) >= -DIST_EPS) continue;
      record(out, p, q, 0, 'overlap');
      if (yieldWeight(p.a, p.b) + yieldWeight(p.b, p.a) === 0) {
        if (p.a.weight || p.b.weight || moving(p.a) || moving(p.b)) stats.truncated = true;
        continue;
      }
      if (pass === budget * 2) {
        halt(p.a, 0); halt(p.b, 0); stats.truncated = true;
      } else if (recover(p, states, skin, q)) {
        changed = true; stats.recoveries++;
      } else {
        halt(p.a, 0); halt(p.b, 0); stats.truncated = true;
      }
    }
    if (!changed) break;
  }
  for (const s of states) waypoint(s, 0);
  let time = 0;
  while (time < 1) {
    const duration = 1 - time;
    let first: { p: Pair; hit: Sweep } | undefined;
    for (const p of candidates(states, duration, skin, visited, q)) {
      if (!moving(p.a) && !moving(p.b)) continue;
      stats.sweeps++;
      const hit = sweep(p.a, shape(p.a, p.ia), p.b, shape(p.b, p.ib), skin, duration, q);
      if (hit && (!first || hit.time < first.hit.time)) first = { p, hit };
    }
    const dt = first?.hit.time ?? duration;
    for (const s of states) {
      s.current.x += s.v.x * dt; s.current.y += s.v.y * dt; s.current.z += s.v.z * dt; s.current.yaw += s.spin * dt;
    }
    time = dt === duration ? 1 : time + dt;
    if (!first) break;
    stats.iterations++;
    samplePair(first.p, q); record(out, first.p, q, time, 'sweep');
    if (time >= 1) break;
    const touching = candidates(states, 0, skin, visited, q).filter(p => samplePair(p, q) <= skin + 2 * DIST_EPS);
    const blocked = new Set<State>();
    const affected = new Set<State>();
    if (first.hit.limited || (yieldWeight(first.p.a, first.p.b) > 0 && first.p.a.events >= budget) ||
      (yieldWeight(first.p.b, first.p.a) > 0 && first.p.b.events >= budget)) {
      blocked.add(first.p.a); blocked.add(first.p.b);
    } else {
      // Revisit all planes at this time. A projection against a third actor can reactivate
      // the first wall. Every retained velocity is certified again by the next swept query.
      for (let pass = 0; pass < 3; pass++) {
        let changed = false;
        for (const p of touching) {
          samplePair(p, q);
          const changedBodies = project(p, q, skin, 1 - time);
          if (!changedBodies) continue;
          record(out, p, q, time, 'sweep');
          if (changedBodies & 1) { waypoint(p.a, time); affected.add(p.a); }
          if (changedBodies & 2) { waypoint(p.b, time); affected.add(p.b); }
          changed = true;
        }
        if (!changed) break;
        if (pass === 2) settlePlanes(touching, q, skin, 1 - time, out, time, affected);
      }
      for (const p of touching) {
        samplePair(p, q);
        const radius = pairMargin(p) + skin;
        if (planeBound(q, p.a, p.b, radius, 1 - time, true) < -SPEED_EPS) { blocked.add(p.a); blocked.add(p.b); }
      }
      if (!affected.size) { blocked.add(first.p.a); blocked.add(first.p.b); }
    }
    for (const s of affected) s.events++;
    if (blocked.size) { haltGroup(blocked, touching, time); stats.truncated = true; }
  }
  for (const p of candidates(states, 0, 0, visited, q)) stats.maxPenetration = Math.max(stats.maxPenetration, -samplePair(p, q));
  stats.candidates = visited.size;
  for (const s of states) {
    waypoint(s, 1);
    out.bodies[s.body.id] = { id: s.body.id, start: s.start, desired: s.desired, actual: s.current, path: s.path,
      correction: { x: s.current.x - s.desired.x, y: s.current.y - s.desired.y, z: s.current.z - s.desired.z } };
  }
  return out;
}
