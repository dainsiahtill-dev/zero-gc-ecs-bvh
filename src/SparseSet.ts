/**
 * Cache-friendly Dense Sparse-Set storage for Entity Component Systems.
 *
 * Guarantees $O(1)$ insert, lookup, membership test, and swap-and-pop deletion,
 * while storing active entity indices & components contiguously for fast iteration.
 */
export class SparseSet<T> {
  private sparse: Int32Array;
  private dense: Uint32Array;
  private values: T[] = [];
  private count = 0;

  constructor(initialCapacity = 64) {
    const cap = Math.max(16, initialCapacity);
    this.sparse = new Int32Array(cap).fill(-1);
    this.dense = new Uint32Array(cap);
  }

  get size(): number {
    return this.count;
  }

  private ensureSparse(entityIndex: number): void {
    if (entityIndex < this.sparse.length) return;
    let nextCap = this.sparse.length;
    while (nextCap <= entityIndex) nextCap *= 2;
    const grown = new Int32Array(nextCap).fill(-1);
    grown.set(this.sparse);
    this.sparse = grown;
  }

  private ensureDense(needed: number): void {
    if (needed <= this.dense.length) return;
    let nextCap = this.dense.length;
    while (nextCap < needed) nextCap *= 2;
    const grown = new Uint32Array(nextCap);
    grown.set(this.dense.subarray(0, this.count));
    this.dense = grown;
  }

  has(entityIndex: number): boolean {
    return entityIndex >= 0 && entityIndex < this.sparse.length && this.sparse[entityIndex]! >= 0;
  }

  get(entityIndex: number): T | undefined {
    if (entityIndex < 0 || entityIndex >= this.sparse.length) return undefined;
    const denseIdx = this.sparse[entityIndex]!;
    return denseIdx >= 0 ? this.values[denseIdx] : undefined;
  }

  set(entityIndex: number, value: T): void {
    this.ensureSparse(entityIndex);
    const existing = this.sparse[entityIndex]!;
    if (existing >= 0) {
      this.values[existing] = value;
      return;
    }
    const denseIdx = this.count;
    this.ensureDense(denseIdx + 1);
    this.sparse[entityIndex] = denseIdx;
    this.dense[denseIdx] = entityIndex;
    this.values[denseIdx] = value;
    this.count++;
  }

  delete(entityIndex: number): boolean {
    if (entityIndex < 0 || entityIndex >= this.sparse.length) return false;
    const denseIdx = this.sparse[entityIndex]!;
    if (denseIdx < 0) return false;

    const lastIdx = this.count - 1;
    if (denseIdx !== lastIdx) {
      const movedEntity = this.dense[lastIdx]!;
      this.dense[denseIdx] = movedEntity;
      this.values[denseIdx] = this.values[lastIdx]!;
      this.sparse[movedEntity] = denseIdx;
    }
    this.values.pop();
    this.sparse[entityIndex] = -1;
    this.count--;
    return true;
  }

  clear(): void {
    for (let i = 0; i < this.count; i++) {
      this.sparse[this.dense[i]!] = -1;
    }
    this.values.length = 0;
    this.count = 0;
  }

  entityAt(denseIndex: number): number {
    return this.dense[denseIndex]!;
  }

  valueAt(denseIndex: number): T {
    return this.values[denseIndex]!;
  }

  forEach(callback: (value: T, entityIndex: number) => void): void {
    for (let i = 0; i < this.count; i++) {
      callback(this.values[i]!, this.dense[i]!);
    }
  }
}
