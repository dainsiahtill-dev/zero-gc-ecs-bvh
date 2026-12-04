import { SparseSet } from './SparseSet.js';

/**
 * Generational Entity Handle:
 * - Lower 20 bits: slot index (up to 1,048,575 concurrent live entities)
 * - Upper 12 bits: generation counter (ABA-safe stale handle rejection)
 */
export type Entity = number;

const INDEX_MASK = 0x000fffff;
const GEN_SHIFT = 20;
const GEN_MASK = 0xfff;

export function entityIndex(entity: Entity): number {
  return entity & INDEX_MASK;
}

export function entityGeneration(entity: Entity): number {
  return (entity >>> GEN_SHIFT) & GEN_MASK;
}

function makeEntity(index: number, generation: number): Entity {
  return ((generation & GEN_MASK) << GEN_SHIFT) | (index & INDEX_MASK);
}

let nextComponentTypeId = 1;

export interface ComponentType<T> {
  readonly id: number;
  readonly name: string;
  readonly __phantom?: T;
}

export function defineComponent<T>(name: string): ComponentType<T> {
  return { id: nextComponentTypeId++, name };
}

export interface ResourceType<T> {
  readonly id: number;
  readonly name: string;
  readonly __phantom?: T;
}

let nextResourceTypeId = 1;

export function defineResource<T>(name: string): ResourceType<T> {
  return { id: nextResourceTypeId++, name };
}

export type SystemPhase = 'input' | 'simulation' | 'kinematics' | 'render';

const PHASE_ORDER: Record<SystemPhase, number> = {
  input: 0,
  simulation: 1,
  kinematics: 2,
  render: 3,
};

export interface EcsSystem {
  readonly name: string;
  readonly phase: SystemPhase;
  readonly priority?: number;
  enabled?: boolean;
  update(world: World, dt: number, elapsed: number): void;
}

/**
 * MonsterWorld Data-Oriented Sparse-Set Entity Component System (ECS) World.
 *
 * Designed to scale from single-creature Creator Test-Drive arenas to open-world
 * ecosystems with thousands of autonomous creatures, particles, and projectiles.
 */
export class World {
  private generations = new Uint16Array(128);
  private aliveFlags = new Uint8Array(128);
  private freeList: number[] = [];
  private highWater = 0;
  private liveCount = 0;

  private readonly stores = new Map<number, SparseSet<unknown>>();
  private readonly resources = new Map<number, unknown>();
  private readonly systems: EcsSystem[] = [];
  private systemsDirty = false;

  get entityCount(): number {
    return this.liveCount;
  }

  private ensureEntityCapacity(index: number): void {
    if (index < this.generations.length) return;
    let nextCap = this.generations.length;
    while (nextCap <= index) nextCap *= 2;
    const nextGen = new Uint16Array(nextCap);
    nextGen.set(this.generations);
    this.generations = nextGen;
    const nextAlive = new Uint8Array(nextCap);
    nextAlive.set(this.aliveFlags);
    this.aliveFlags = nextAlive;
  }

  spawn(): Entity {
    let idx: number;
    if (this.freeList.length > 0) {
      idx = this.freeList.pop()!;
    } else {
      if (this.highWater > INDEX_MASK) throw new RangeError("Entity slot capacity exhausted");
      idx = this.highWater++;
      this.ensureEntityCapacity(idx);
    }
    this.aliveFlags[idx] = 1;
    this.liveCount++;
    return makeEntity(idx, this.generations[idx]!);
  }

  isAlive(entity: Entity): boolean {
    if (!Number.isInteger(entity) || entity !== (entity | 0)) return false;
    const idx = entityIndex(entity);
    if (idx >= this.highWater || !this.aliveFlags[idx]) return false;
    return (this.generations[idx]! & GEN_MASK) === entityGeneration(entity);
  }

  destroy(entity: Entity): boolean {
    if (!this.isAlive(entity)) return false;
    const idx = entityIndex(entity);
    for (const store of this.stores.values()) {
      store.delete(idx);
    }
    this.aliveFlags[idx] = 0;
    // Retire an exhausted slot so a stale 32-bit handle can never become live again.
    if (this.generations[idx]! < GEN_MASK) {
      this.generations[idx] = this.generations[idx]! + 1;
      this.freeList.push(idx);
    }
    this.liveCount--;
    return true;
  }

  private getOrCreateStore<T>(type: ComponentType<T>): SparseSet<T> {
    let store = this.stores.get(type.id) as SparseSet<T> | undefined;
    if (!store) {
      store = new SparseSet<T>();
      this.stores.set(type.id, store as SparseSet<unknown>);
    }
    return store;
  }

  addComponent<T>(entity: Entity, type: ComponentType<T>, data: T): T {
    if (!this.isAlive(entity)) {
      throw new Error(`ECS World: cannot add component '${type.name}' to dead entity ${entity}`);
    }
    this.getOrCreateStore(type).set(entityIndex(entity), data);
    return data;
  }

  getComponent<T>(entity: Entity, type: ComponentType<T>): T | undefined {
    if (!this.isAlive(entity)) return undefined;
    const store = this.stores.get(type.id) as SparseSet<T> | undefined;
    return store?.get(entityIndex(entity));
  }

  hasComponent<T>(entity: Entity, type: ComponentType<T>): boolean {
    if (!this.isAlive(entity)) return false;
    const store = this.stores.get(type.id);
    return store ? store.has(entityIndex(entity)) : false;
  }

  removeComponent<T>(entity: Entity, type: ComponentType<T>): boolean {
    if (!this.isAlive(entity)) return false;
    const store = this.stores.get(type.id);
    return store ? store.delete(entityIndex(entity)) : false;
  }

  setResource<T>(type: ResourceType<T>, value: T): T {
    this.resources.set(type.id, value);
    return value;
  }

  getResource<T>(type: ResourceType<T>): T | undefined {
    return this.resources.get(type.id) as T | undefined;
  }

  /**
   * Zero-overhead single-component dense query.
   */
  forEach1<A>(typeA: ComponentType<A>, fn: (entity: Entity, a: A) => void): void {
    const storeA = this.stores.get(typeA.id) as SparseSet<A> | undefined;
    if (!storeA || storeA.size === 0) return;
    for (let i = 0; i < storeA.size; i++) {
      const idx = storeA.entityAt(i);
      const ent = makeEntity(idx, this.generations[idx]!);
      fn(ent, storeA.valueAt(i));
    }
  }

  /**
   * Cache-optimal 2-component join iterating the smaller sparse set first.
   */
  forEach2<A, B>(
    typeA: ComponentType<A>,
    typeB: ComponentType<B>,
    fn: (entity: Entity, a: A, b: B) => void,
  ): void {
    const storeA = this.stores.get(typeA.id) as SparseSet<A> | undefined;
    const storeB = this.stores.get(typeB.id) as SparseSet<B> | undefined;
    if (!storeA || !storeB || storeA.size === 0 || storeB.size === 0) return;

    if (storeA.size <= storeB.size) {
      for (let i = 0; i < storeA.size; i++) {
        const idx = storeA.entityAt(i);
        const b = storeB.get(idx);
        if (b !== undefined) {
          fn(makeEntity(idx, this.generations[idx]!), storeA.valueAt(i), b);
        }
      }
    } else {
      for (let i = 0; i < storeB.size; i++) {
        const idx = storeB.entityAt(i);
        const a = storeA.get(idx);
        if (a !== undefined) {
          fn(makeEntity(idx, this.generations[idx]!), a, storeB.valueAt(i));
        }
      }
    }
  }

  /**
   * Cache-optimal 3-component join iterating the smallest sparse set first.
   */
  forEach3<A, B, C>(
    typeA: ComponentType<A>,
    typeB: ComponentType<B>,
    typeC: ComponentType<C>,
    fn: (entity: Entity, a: A, b: B, c: C) => void,
  ): void {
    const storeA = this.stores.get(typeA.id) as SparseSet<A> | undefined;
    const storeB = this.stores.get(typeB.id) as SparseSet<B> | undefined;
    const storeC = this.stores.get(typeC.id) as SparseSet<C> | undefined;
    if (!storeA || !storeB || !storeC) return;
    if (storeA.size === 0 || storeB.size === 0 || storeC.size === 0) return;

    // Pick smallest driver store
    const driver =
      storeA.size <= storeB.size && storeA.size <= storeC.size
        ? storeA
        : storeB.size <= storeC.size
          ? storeB
          : storeC;

    for (let i = 0; i < driver.size; i++) {
      const idx = driver.entityAt(i);
      const a = storeA.get(idx);
      if (a === undefined) continue;
      const b = storeB.get(idx);
      if (b === undefined) continue;
      const c = storeC.get(idx);
      if (c === undefined) continue;
      fn(makeEntity(idx, this.generations[idx]!), a, b, c);
    }
  }

  hasSystem(name: string): boolean {
    return this.systems.some((s) => s.name === name);
  }

  addSystem(system: EcsSystem): () => void {
    this.systems.push(system);
    this.systemsDirty = true;
    return () => this.removeSystem(system.name);
  }

  /** Registers a system by name only if not already present (safe for shared controllers). */
  ensureSystem(system: EcsSystem): () => void {
    if (this.hasSystem(system.name)) {
      return () => {};
    }
    return this.addSystem(system);
  }

  removeSystem(name: string): boolean {
    const idx = this.systems.findIndex((s) => s.name === name);
    if (idx < 0) return false;
    this.systems.splice(idx, 1);
    return true;
  }

  step(dt: number, elapsed = 0): void {
    if (this.systemsDirty) {
      this.systems.sort((a, b) => {
        const pd = PHASE_ORDER[a.phase] - PHASE_ORDER[b.phase];
        if (pd !== 0) return pd;
        return (a.priority ?? 0) - (b.priority ?? 0);
      });
      this.systemsDirty = false;
    }

    const clampedDt = Math.min(Math.max(dt, 0), 0.1);
    for (let i = 0; i < this.systems.length; i++) {
      const sys = this.systems[i]!;
      if (sys.enabled === false) continue;
      sys.update(this, clampedDt, elapsed);
    }
  }

  clear(): void {
    for (const store of this.stores.values()) store.clear();
    for (let idx=0; idx<this.highWater; idx++) {
      if (!this.aliveFlags[idx]) continue;
      this.aliveFlags[idx]=0;
      if (this.generations[idx]! < GEN_MASK) {
        this.generations[idx]=this.generations[idx]!+1;
        this.freeList.push(idx);
      }
    }
    this.liveCount = 0;
  }
}
