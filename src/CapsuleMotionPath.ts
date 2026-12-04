import { sampleBodyPath, type BodyPathPoint, type BodyPoint, type BodyPoseWithYaw } from './BodyContacts.js';

export type BodyMotionPaths = Readonly<Record<string, readonly BodyPathPoint[]>>;
export interface EndpointCapsule {
  ax: number;
  ay: number;
  az: number;
  bx: number;
  by: number;
  bz: number;
  radius: number;
}

/** Keep the animated endpoints in their actor's frame as its root travels along a contact surface. */
export function transformCapsuleEndpoints(
  cap: EndpointCapsule,
  yaw: number,
  from: BodyPoint,
  to: BodyPoint,
): EndpointCapsule {
  const sin = Math.sin(yaw),
    cos = Math.cos(yaw);
  const ax = cap.ax - from.x,
    az = cap.az - from.z,
    bx = cap.bx - from.x,
    bz = cap.bz - from.z;
  return {
    ax: to.x + ax * cos + az * sin,
    ay: cap.ay - from.y + to.y,
    az: to.z - ax * sin + az * cos,
    bx: to.x + bx * cos + bz * sin,
    by: cap.by - from.y + to.y,
    bz: to.z - bx * sin + bz * cos,
    radius: cap.radius,
  };
}

export function capsuleAtBodyTime(
  cap: EndpointCapsule,
  original: BodyPoseWithYaw,
  path: readonly BodyPathPoint[],
  t: number,
): EndpointCapsule {
  const solved = sampleBodyPath(path, t);
  return transformCapsuleEndpoints(cap, solved.yaw - original.yaw, original, solved);
}

/** Use the bends of both trajectories so a straight chord cannot cut through a corner. */
export function bodyPathBreakpoints(
  start: number,
  end: number,
  paths: Iterable<readonly BodyPathPoint[]>,
): number[] {
  const times = new Set([start, end]);
  for (const path of paths)
    for (let i = 1; i < path.length - 1; i++) {
      const t = path[i]!.time;
      if (t > start && t < end) times.add(t);
    }
  return [...times].sort((a, b) => a - b);
}
