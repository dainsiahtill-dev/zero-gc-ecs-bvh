import { Vector3, type BufferGeometry, type Ray } from 'three';

export interface BVHRayHit {
  distance: number;
  triangleIndex: number;
  point: Vector3;
  normal: Vector3;
  u: number;
  v: number;
}

export interface BVHClosestPoint {
  distanceSq: number;
  triangleIndex: number;
  point: Vector3;
  normal: Vector3;
}

const MAX_LEAF_TRIS = 6;
const SAH_BINS = 8;

/**
 * High-performance cache-coherent Surface-Area-Heuristic (SAH) Flat-Array BVH.
 *
 * Uses compact TypedArray node storage (6 floats AABB + 4 int32 metadata per node)
 * and a reusable fixed-size stack for zero-GC $O(\log N)$ raycasting and closest-point queries.
 */
export class FlatBVH {
  readonly positions: Float32Array;
  readonly indices: Uint32Array;
  readonly triCount: number;
  readonly nodeCount: number;

  // Flat node arrays: node `n` stores AABB at bounds[n*6 .. n*6+5]
  // meta[n*4+0] = leftChild (or triOffset if count > 0)
  // meta[n*4+1] = rightChild
  // meta[n*4+2] = triCount (0 for interior nodes, >0 for leaf nodes)
  // meta[n*4+3] = splitAxis
  private readonly bounds: Float32Array;
  private readonly meta: Int32Array;
  private readonly triOrder: Uint32Array;

  // Reusable traversal stack (non-reentrant single-thread fast path)
  private readonly stack: Int32Array;
  private readonly projected = [0, 0, 0];

  private constructor(
    positions: Float32Array,
    indices: Uint32Array,
    bounds: Float32Array,
    meta: Int32Array,
    triOrder: Uint32Array,
    nodeCount: number,
  ) {
    this.positions = positions;
    this.indices = indices;
    this.triCount = indices.length / 3;
    this.bounds = bounds;
    this.meta = meta;
    this.triOrder = triOrder;
    this.nodeCount = nodeCount;
    this.stack = new Int32Array(nodeCount);
  }

  static fromGeometry(geometry: BufferGeometry): FlatBVH {
    const posAttr = geometry.getAttribute('position');
    if (!posAttr) throw new Error('FlatBVH: BufferGeometry missing position attribute');
    const positions =
      posAttr.array instanceof Float32Array
        ? posAttr.array
        : Float32Array.from(posAttr.array as ArrayLike<number>);

    let indices: Uint32Array;
    if (geometry.index) {
      const raw = geometry.index.array;
      indices = raw instanceof Uint32Array ? raw : Uint32Array.from(raw as ArrayLike<number>);
    } else {
      const count = posAttr.count;
      indices = new Uint32Array(count);
      for (let i = 0; i < count; i++) indices[i] = i;
    }

    return FlatBVH.build(positions, indices);
  }

  static build(positions: Float32Array, indices: Uint32Array): FlatBVH {
    const triCount = Math.floor(indices.length / 3);
    const maxNodes = Math.max(1, triCount * 2);
    const bounds = new Float32Array(maxNodes * 6);
    const meta = new Int32Array(maxNodes * 4);
    const triOrder = new Uint32Array(triCount);

    // Precompute per-triangle AABBs & centroids once
    const triMinX = new Float32Array(triCount);
    const triMinY = new Float32Array(triCount);
    const triMinZ = new Float32Array(triCount);
    const triMaxX = new Float32Array(triCount);
    const triMaxY = new Float32Array(triCount);
    const triMaxZ = new Float32Array(triCount);
    const centX = new Float32Array(triCount);
    const centY = new Float32Array(triCount);
    const centZ = new Float32Array(triCount);

    for (let t = 0; t < triCount; t++) {
      triOrder[t] = t;
      const i0 = indices[t * 3]! * 3;
      const i1 = indices[t * 3 + 1]! * 3;
      const i2 = indices[t * 3 + 2]! * 3;

      const ax = positions[i0]!, ay = positions[i0 + 1]!, az = positions[i0 + 2]!;
      const bx = positions[i1]!, by = positions[i1 + 1]!, bz = positions[i1 + 2]!;
      const cx = positions[i2]!, cy = positions[i2 + 1]!, cz = positions[i2 + 2]!;

      const minX = ax < bx ? (ax < cx ? ax : cx) : bx < cx ? bx : cx;
      const minY = ay < by ? (ay < cy ? ay : cy) : by < cy ? by : cy;
      const minZ = az < bz ? (az < cz ? az : cz) : bz < cz ? bz : cz;
      const maxX = ax > bx ? (ax > cx ? ax : cx) : bx > cx ? bx : cx;
      const maxY = ay > by ? (ay > cy ? ay : cy) : by > cy ? by : cy;
      const maxZ = az > bz ? (az > cz ? az : cz) : bz > cz ? bz : cz;

      triMinX[t] = minX; triMinY[t] = minY; triMinZ[t] = minZ;
      triMaxX[t] = maxX; triMaxY[t] = maxY; triMaxZ[t] = maxZ;
      centX[t] = (minX + maxX) * 0.5;
      centY[t] = (minY + maxY) * 0.5;
      centZ[t] = (minZ + maxZ) * 0.5;
    }

    // Scratch arrays for SAH binning
    const binCounts = new Int32Array(SAH_BINS);
    const binMinX = new Float32Array(SAH_BINS);
    const binMinY = new Float32Array(SAH_BINS);
    const binMinZ = new Float32Array(SAH_BINS);
    const binMaxX = new Float32Array(SAH_BINS);
    const binMaxY = new Float32Array(SAH_BINS);
    const binMaxZ = new Float32Array(SAH_BINS);
    const leftArea = new Float32Array(SAH_BINS - 1);
    const leftCount = new Int32Array(SAH_BINS - 1);

    let nextNode = 0;

    function buildNode(start: number, count: number): number {
      const nodeIdx = nextNode++;
      const b6 = nodeIdx * 6;
      const m4 = nodeIdx * 4;

      let minX = Infinity, minY = Infinity, minZ = Infinity;
      let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
      let cMinX = Infinity, cMinY = Infinity, cMinZ = Infinity;
      let cMaxX = -Infinity, cMaxY = -Infinity, cMaxZ = -Infinity;

      for (let i = start; i < start + count; i++) {
        const t = triOrder[i]!;
        if (triMinX[t]! < minX) minX = triMinX[t]!;
        if (triMinY[t]! < minY) minY = triMinY[t]!;
        if (triMinZ[t]! < minZ) minZ = triMinZ[t]!;
        if (triMaxX[t]! > maxX) maxX = triMaxX[t]!;
        if (triMaxY[t]! > maxY) maxY = triMaxY[t]!;
        if (triMaxZ[t]! > maxZ) maxZ = triMaxZ[t]!;

        const x = centX[t]!, y = centY[t]!, z = centZ[t]!;
        if (x < cMinX) cMinX = x;
        if (y < cMinY) cMinY = y;
        if (z < cMinZ) cMinZ = z;
        if (x > cMaxX) cMaxX = x;
        if (y > cMaxY) cMaxY = y;
        if (z > cMaxZ) cMaxZ = z;
      }

      bounds[b6] = minX; bounds[b6 + 1] = minY; bounds[b6 + 2] = minZ;
      bounds[b6 + 3] = maxX; bounds[b6 + 4] = maxY; bounds[b6 + 5] = maxZ;

      if (count <= MAX_LEAF_TRIS) {
        meta[m4] = start;
        meta[m4 + 1] = -1;
        meta[m4 + 2] = count;
        meta[m4 + 3] = 0;
        return nodeIdx;
      }

      const ex = cMaxX - cMinX;
      const ey = cMaxY - cMinY;
      const ez = cMaxZ - cMinZ;
      const axis = ex >= ey && ex >= ez ? 0 : ey >= ez ? 1 : 2;
      const axisMin = axis === 0 ? cMinX : axis === 1 ? cMinY : cMinZ;
      const axisExtent = axis === 0 ? ex : axis === 1 ? ey : ez;
      const centroids = axis === 0 ? centX : axis === 1 ? centY : centZ;

      if (axisExtent < 1e-7) {
        meta[m4] = start;
        meta[m4 + 1] = -1;
        meta[m4 + 2] = count;
        meta[m4 + 3] = axis;
        return nodeIdx;
      }

      // Binned SAH evaluation
      binCounts.fill(0);
      binMinX.fill(Infinity); binMinY.fill(Infinity); binMinZ.fill(Infinity);
      binMaxX.fill(-Infinity); binMaxY.fill(-Infinity); binMaxZ.fill(-Infinity);

      const scale = SAH_BINS / axisExtent;
      for (let i = start; i < start + count; i++) {
        const t = triOrder[i]!;
        const b = Math.min(SAH_BINS - 1, Math.max(0, Math.floor((centroids[t]! - axisMin) * scale)));
        binCounts[b] = binCounts[b]! + 1;
        if (triMinX[t]! < binMinX[b]!) binMinX[b] = triMinX[t]!;
        if (triMinY[t]! < binMinY[b]!) binMinY[b] = triMinY[t]!;
        if (triMinZ[t]! < binMinZ[b]!) binMinZ[b] = triMinZ[t]!;
        if (triMaxX[t]! > binMaxX[b]!) binMaxX[b] = triMaxX[t]!;
        if (triMaxY[t]! > binMaxY[b]!) binMaxY[b] = triMaxY[t]!;
        if (triMaxZ[t]! > binMaxZ[b]!) binMaxZ[b] = triMaxZ[t]!;
      }

      // Left sweep
      let lMinX = Infinity, lMinY = Infinity, lMinZ = Infinity;
      let lMaxX = -Infinity, lMaxY = -Infinity, lMaxZ = -Infinity;
      let lCnt = 0;
      for (let b = 0; b < SAH_BINS - 1; b++) {
        lCnt += binCounts[b]!;
        leftCount[b] = lCnt;
        if (binCounts[b]! > 0) {
          if (binMinX[b]! < lMinX) lMinX = binMinX[b]!;
          if (binMinY[b]! < lMinY) lMinY = binMinY[b]!;
          if (binMinZ[b]! < lMinZ) lMinZ = binMinZ[b]!;
          if (binMaxX[b]! > lMaxX) lMaxX = binMaxX[b]!;
          if (binMaxY[b]! > lMaxY) lMaxY = binMaxY[b]!;
          if (binMaxZ[b]! > lMaxZ) lMaxZ = binMaxZ[b]!;
        }
        const dx = Math.max(0, lMaxX - lMinX);
        const dy = Math.max(0, lMaxY - lMinY);
        const dz = Math.max(0, lMaxZ - lMinZ);
        leftArea[b] = lCnt > 0 ? dx * dy + dy * dz + dz * dx : 0;
      }

      // Right sweep + best split selection
      let rMinX = Infinity, rMinY = Infinity, rMinZ = Infinity;
      let rMaxX = -Infinity, rMaxY = -Infinity, rMaxZ = -Infinity;
      let rCnt = 0;
      let bestBin = -1;
      let bestCost = Infinity;

      for (let b = SAH_BINS - 1; b > 0; b--) {
        rCnt += binCounts[b]!;
        if (binCounts[b]! > 0) {
          if (binMinX[b]! < rMinX) rMinX = binMinX[b]!;
          if (binMinY[b]! < rMinY) rMinY = binMinY[b]!;
          if (binMinZ[b]! < rMinZ) rMinZ = binMinZ[b]!;
          if (binMaxX[b]! > rMaxX) rMaxX = binMaxX[b]!;
          if (binMaxY[b]! > rMaxY) rMaxY = binMaxY[b]!;
          if (binMaxZ[b]! > rMaxZ) rMaxZ = binMaxZ[b]!;
        }
        const lc = leftCount[b - 1]!;
        if (lc === 0 || rCnt === 0) continue;
        const dx = Math.max(0, rMaxX - rMinX);
        const dy = Math.max(0, rMaxY - rMinY);
        const dz = Math.max(0, rMaxZ - rMinZ);
        const rArea = dx * dy + dy * dz + dz * dx;
        const cost = lc * leftArea[b - 1]! + rCnt * rArea;
        if (cost < bestCost) {
          bestCost = cost;
          bestBin = b;
        }
      }

      // Partition in-place around best SAH split (fallback to midpoint if degenerate)
      let mid = start;
      if (bestBin > 0) {
        const splitPos = axisMin + (bestBin * axisExtent) / SAH_BINS;
        let i = start;
        let j = start + count - 1;
        while (i <= j) {
          if (centroids[triOrder[i]!]! < splitPos) {
            i++;
          } else {
            const tmp = triOrder[i]!;
            triOrder[i] = triOrder[j]!;
            triOrder[j] = tmp;
            j--;
          }
        }
        mid = i;
      }
      if (mid <= start || mid >= start + count) {
        mid = start + (count >> 1);
      }

      const left = buildNode(start, mid - start);
      const right = buildNode(mid, start + count - mid);
      meta[m4] = left;
      meta[m4 + 1] = right;
      meta[m4 + 2] = 0;
      meta[m4 + 3] = axis;
      return nodeIdx;
    }

    if (triCount > 0) buildNode(0, triCount);
    return new FlatBVH(
      positions,
      indices,
      bounds.subarray(0, nextNode * 6),
      meta.subarray(0, nextNode * 4),
      triOrder,
      nextNode,
    );
  }

  /**
   * Intersects a ray with the mesh in local space and returns the closest hit.
   * Zero-allocation inner loop with front-to-back child ordering.
   */
  raycastFirst(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    maxDistance = Infinity,
    doubleSide = true,
    result?: BVHRayHit,
  ): BVHRayHit | undefined {
    if (this.nodeCount === 0) return undefined;

    const invX = 1 / dx;
    const invY = 1 / dy;
    const invZ = 1 / dz;

    let bestDist = maxDistance;
    let bestTri = -1;
    let bestU = 0;
    let bestV = 0;

    const bounds = this.bounds;
    const meta = this.meta;
    const triOrder = this.triOrder;
    const positions = this.positions;
    const indices = this.indices;
    const stack = this.stack;

    if (rayBox(bounds, 0, ox, oy, oz, invX, invY, invZ, bestDist) === Infinity) return undefined;

    let sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
      const node = stack[--sp]!;
      const m4 = node * 4;
      const count = meta[m4 + 2]!;

      if (count > 0) {
        const start = meta[m4]!;
        for (let i = start; i < start + count; i++) {
          const tIdx = triOrder[i]!;
          const i0 = indices[tIdx * 3]! * 3;
          const i1 = indices[tIdx * 3 + 1]! * 3;
          const i2 = indices[tIdx * 3 + 2]! * 3;

          const ax = positions[i0]!, ay = positions[i0 + 1]!, az = positions[i0 + 2]!;
          const e1x = positions[i1]! - ax, e1y = positions[i1 + 1]! - ay, e1z = positions[i1 + 2]! - az;
          const e2x = positions[i2]! - ax, e2y = positions[i2 + 1]! - ay, e2z = positions[i2 + 2]! - az;

          const px = dy * e2z - dz * e2y;
          const py = dz * e2x - dx * e2z;
          const pz = dx * e2y - dy * e2x;
          const det = e1x * px + e1y * py + e1z * pz;
          const detTolerance=8*Number.EPSILON*(Math.abs(e1x*px)+Math.abs(e1y*py)+Math.abs(e1z*pz));
          if (doubleSide ? Math.abs(det) <= detTolerance : det <= detTolerance) continue;

          const invDet = 1 / det;
          const tx = ox - ax, ty = oy - ay, tz = oz - az;
          const u = (tx * px + ty * py + tz * pz) * invDet;
          if (u < -1e-7 || u > 1 + 1e-7) continue;

          const qx = ty * e1z - tz * e1y;
          const qy = tz * e1x - tx * e1z;
          const qz = tx * e1y - ty * e1x;
          const v = (dx * qx + dy * qy + dz * qz) * invDet;
          if (v < -1e-7 || u + v > 1 + 1e-7) continue;

          const dist = (e2x * qx + e2y * qy + e2z * qz) * invDet;
          if (dist >= 0 && dist <= bestDist && (dist < bestDist || bestTri < 0 || tIdx < bestTri)) {
            bestDist = dist;
            bestTri = tIdx;
            bestU = u;
            bestV = v;
          }
        }
      } else {
        const left = meta[m4]!;
        const right = meta[m4 + 1]!;
        const dl = rayBox(bounds, left, ox, oy, oz, invX, invY, invZ, bestDist);
        const dr = rayBox(bounds, right, ox, oy, oz, invX, invY, invZ, bestDist);
        if (dl < dr) {
          if (Number.isFinite(dr) && dr <= bestDist) stack[sp++] = right;
          if (Number.isFinite(dl) && dl <= bestDist) stack[sp++] = left;
        } else {
          if (Number.isFinite(dl) && dl <= bestDist) stack[sp++] = left;
          if (Number.isFinite(dr) && dr <= bestDist) stack[sp++] = right;
        }
      }
    }

    if (bestTri < 0) return undefined;

    const i0 = indices[bestTri * 3]! * 3;
    const i1 = indices[bestTri * 3 + 1]! * 3;
    const i2 = indices[bestTri * 3 + 2]! * 3;
    const ax = positions[i0]!, ay = positions[i0 + 1]!, az = positions[i0 + 2]!;
    const e1x = positions[i1]! - ax, e1y = positions[i1 + 1]! - ay, e1z = positions[i1 + 2]! - az;
    const e2x = positions[i2]! - ax, e2y = positions[i2 + 1]! - ay, e2z = positions[i2 + 2]! - az;
    const hit=result ?? { distance:0,triangleIndex:0,point:new Vector3(),normal:new Vector3(),u:0,v:0 };
    hit.normal.set(
      e1y * e2z - e1z * e2y,
      e1z * e2x - e1x * e2z,
      e1x * e2y - e1y * e2x,
    ).normalize();
    hit.distance=bestDist; hit.triangleIndex=bestTri; hit.u=bestU; hit.v=bestV;
    hit.point.set(ox+dx*bestDist,oy+dy*bestDist,oz+dz*bestDist);
    return hit;
  }

  raycastFirstInto(out:BVHRayHit, ox:number,oy:number,oz:number,dx:number,dy:number,dz:number,maxDistance=Infinity,doubleSide=true): boolean {
    return this.raycastFirst(ox,oy,oz,dx,dy,dz,maxDistance,doubleSide,out)!==undefined;
  }

  closestPointInto(out:BVHClosestPoint,x:number,y:number,z:number,maxDistanceSq=Infinity):boolean {
    return this.closestPointToPoint(x,y,z,maxDistanceSq,out)!==undefined;
  }

  intersectRay(ray: Ray, maxDistance = Infinity, doubleSide = true): BVHRayHit | undefined {
    return this.raycastFirst(
      ray.origin.x,
      ray.origin.y,
      ray.origin.z,
      ray.direction.x,
      ray.direction.y,
      ray.direction.z,
      maxDistance,
      doubleSide,
    );
  }

  /**
   * Computes the closest point on the triangle mesh to a query point in $O(\log N)$ average time.
   */
  closestPointToPoint(px: number, py: number, pz: number, maxDistSq = Infinity, result?: BVHClosestPoint): BVHClosestPoint | undefined {
    if (this.nodeCount === 0) return undefined;

    let bestDistSq = maxDistSq;
    let bestTri = -1;
    let bestX = 0, bestY = 0, bestZ = 0;

    const bounds = this.bounds;
    const meta = this.meta;
    const triOrder = this.triOrder;
    const positions = this.positions;
    const indices = this.indices;
    const stack = this.stack;

    if (boxDistSq(bounds, 0, px, py, pz) > bestDistSq) return undefined;

    let sp = 0;
    stack[sp++] = 0;
    const out = this.projected;

    while (sp > 0) {
      const node = stack[--sp]!;
      const m4 = node * 4;
      const count = meta[m4 + 2]!;
      if (count > 0) {
        const start = meta[m4]!;
        for (let i = start; i < start + count; i++) {
          const tIdx = triOrder[i]!;
          const i0 = indices[tIdx * 3]! * 3;
          const i1 = indices[tIdx * 3 + 1]! * 3;
          const i2 = indices[tIdx * 3 + 2]! * 3;
          const dSq = closestPointOnTriangle(
            px, py, pz,
            positions[i0]!, positions[i0 + 1]!, positions[i0 + 2]!,
            positions[i1]!, positions[i1 + 1]!, positions[i1 + 2]!,
            positions[i2]!, positions[i2 + 1]!, positions[i2 + 2]!,
            out,
          );
          if (dSq <= bestDistSq && (dSq < bestDistSq || bestTri < 0 || tIdx < bestTri)) {
            bestDistSq = dSq;
            bestTri = tIdx;
            bestX = out[0]!; bestY = out[1]!; bestZ = out[2]!;
          }
        }
      } else {
        const left = meta[m4]!;
        const right = meta[m4 + 1]!;
        const dl = boxDistSq(bounds, left, px, py, pz);
        const dr = boxDistSq(bounds, right, px, py, pz);
        if (dl < dr) {
          if (dr <= bestDistSq) stack[sp++] = right;
          if (dl <= bestDistSq) stack[sp++] = left;
        } else {
          if (dl <= bestDistSq) stack[sp++] = left;
          if (dr <= bestDistSq) stack[sp++] = right;
        }
      }
    }

    if (bestTri < 0) return undefined;
    const i0 = indices[bestTri * 3]! * 3;
    const i1 = indices[bestTri * 3 + 1]! * 3;
    const i2 = indices[bestTri * 3 + 2]! * 3;
    const ax = positions[i0]!, ay = positions[i0 + 1]!, az = positions[i0 + 2]!;
    const e1x = positions[i1]! - ax, e1y = positions[i1 + 1]! - ay, e1z = positions[i1 + 2]! - az;
    const e2x = positions[i2]! - ax, e2y = positions[i2 + 1]! - ay, e2z = positions[i2 + 2]! - az;
    const hit=result ?? {distanceSq:0,triangleIndex:0,point:new Vector3(),normal:new Vector3()};
    hit.normal.set(
      e1y * e2z - e1z * e2y,
      e1z * e2x - e1x * e2z,
      e1x * e2y - e1y * e2x,
    ).normalize();
    hit.distanceSq=bestDistSq; hit.triangleIndex=bestTri;
    hit.point.set(bestX,bestY,bestZ);
    return hit;
  }
}

function rayBox(b:Float32Array,node:number,ox:number,oy:number,oz:number,ix:number,iy:number,iz:number,limit:number):number {
  const j=node*6;
  let lo=0,hi=limit;
  for(let k=0;k<3;k++){
    const o=k===0?ox:k===1?oy:oz, inv=k===0?ix:k===1?iy:iz, min=b[j+k]!, max=b[j+k+3]!;
    if(!Number.isFinite(inv)){if(o<min || o>max)return Infinity;continue;}
    const a=(min-o)*inv, c=(max-o)*inv;
    lo=Math.max(lo,Math.min(a,c)); hi=Math.min(hi,Math.max(a,c));
    if(lo>hi)return Infinity;
  }
  return lo;
}

function boxDistSq(bounds: Float32Array,node:number,px:number,py:number,pz:number):number {
      const b6 = node * 6;
      const cx = px < bounds[b6]! ? bounds[b6]! : px > bounds[b6 + 3]! ? bounds[b6 + 3]! : px;
      const cy = py < bounds[b6 + 1]! ? bounds[b6 + 1]! : py > bounds[b6 + 4]! ? bounds[b6 + 4]! : py;
      const cz = pz < bounds[b6 + 2]! ? bounds[b6 + 2]! : pz > bounds[b6 + 5]! ? bounds[b6 + 5]! : pz;
      const dx = px - cx, dy = py - cy, dz = pz - cz;
      return dx * dx + dy * dy + dz * dz;
}

// Christer Ericson "Real-Time Collision Detection" Section 5.1.5 exact point-triangle projection
function closestPointOnTriangle(
  px: number, py: number, pz: number,
  ax: number, ay: number, az: number,
  bx: number, by: number, bz: number,
  cx: number, cy: number, cz: number,
  out: number[],
): number {
  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;

  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) {
    out[0] = ax; out[1] = ay; out[2] = az;
    return (px - ax) ** 2 + (py - ay) ** 2 + (pz - az) ** 2;
  }

  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) {
    out[0] = bx; out[1] = by; out[2] = bz;
    return (px - bx) ** 2 + (py - by) ** 2 + (pz - bz) ** 2;
  }

  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const x = ax + v * abx, y = ay + v * aby, z = az + v * abz;
    out[0] = x; out[1] = y; out[2] = z;
    return (px - x) ** 2 + (py - y) ** 2 + (pz - z) ** 2;
  }

  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) {
    out[0] = cx; out[1] = cy; out[2] = cz;
    return (px - cx) ** 2 + (py - cy) ** 2 + (pz - cz) ** 2;
  }

  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const x = ax + w * acx, y = ay + w * acy, z = az + w * acz;
    out[0] = x; out[1] = y; out[2] = z;
    return (px - x) ** 2 + (py - y) ** 2 + (pz - z) ** 2;
  }

  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    const x = bx + w * (cx - bx), y = by + w * (cy - by), z = bz + w * (cz - bz);
    out[0] = x; out[1] = y; out[2] = z;
    return (px - x) ** 2 + (py - y) ** 2 + (pz - z) ** 2;
  }

  const denom = 1 / (va + vb + vc);
  const v = vb * denom;
  const w = vc * denom;
  const x = ax + abx * v + acx * w;
  const y = ay + aby * v + acy * w;
  const z = az + abz * v + acz * w;
  out[0] = x; out[1] = y; out[2] = z;
  return (px - x) ** 2 + (py - y) ** 2 + (pz - z) ** 2;
}
