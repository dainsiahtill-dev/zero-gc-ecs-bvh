/** Each operation is a single WebAssembly IEEE 754 instruction. NaN payloads are
 * canonicalized at the raw-word boundary; signed zero and subnormals survive. */
export interface FloatArithmetic {
  add(a: number, b: number): number;
  sub(a: number, b: number): number;
  mul(a: number, b: number): number;
  div(a: number, b: number): number;
  sqrt(a: number): number;
}
const words = new DataView(new ArrayBuffer(8));
export function bits32(n: number) {
  if (Number.isNaN(n)) return 0x7fc00000;
  words.setFloat32(0, n, true);
  return words.getUint32(0, true);
}
export function fromBits32(n: number) {
  words.setUint32(0, n, true);
  return words.getFloat32(0, true);
}
export function bits64(n: number) {
  if (Number.isNaN(n)) return 0x7ff8000000000000n;
  words.setFloat64(0, n, true);
  return words.getBigUint64(0, true);
}
export function fromBits64(n: bigint) {
  words.setBigUint64(0, n, true);
  return words.getFloat64(0, true);
}

function makeArithmetic(type: number, firstOpcode: number, sqrtOpcode: number): FloatArithmetic {
  // Two signatures; locals are parameters. These small sections all fit single-byte LEB128.
  const names = ['add', 'sub', 'mul', 'div', 'sqrt'];
  const section = (id: number, payload: number[]) => [id, payload.length, ...payload];
  const binary = [
    0,
    0x61,
    0x73,
    0x6d,
    1,
    0,
    0,
    0,
    ...section(1, [2, 0x60, 2, type, type, 1, type, 0x60, 1, type, 1, type]),
    ...section(3, [5, 0, 0, 0, 0, 1]),
    ...section(7, [
      5,
      ...names.flatMap((name, i) => [name.length, ...Array.from(name, (c) => c.charCodeAt(0)), 0, i]),
    ]),
    ...section(10, [
      5,
      ...names.flatMap((_, i) =>
        i === 4 ? [5, 0, 0x20, 0, sqrtOpcode, 0x0b] : [7, 0, 0x20, 0, 0x20, 1, firstOpcode + i, 0x0b],
      ),
    ]),
  ];
  const fn = new WebAssembly.Instance(new WebAssembly.Module(Uint8Array.from(binary)))
    .exports as unknown as FloatArithmetic;
  const canon = (n: number) => (Number.isNaN(n) ? NaN : n);
  return {
    add: (a, b) => canon(fn.add(a, b)),
    sub: (a, b) => canon(fn.sub(a, b)),
    mul: (a, b) => canon(fn.mul(a, b)),
    div: (a, b) => canon(fn.div(a, b)),
    sqrt: (a) => canon(fn.sqrt(a)),
  };
}
let arithmetic: { f32: FloatArithmetic; f64: FloatArithmetic } | undefined;
/** Lazy so applications using only ECS or BVH do not compile a module. */
export function deterministicFloats() {
  return (arithmetic ??= { f32: makeArithmetic(0x7d, 0x92, 0x91), f64: makeArithmetic(0x7c, 0xa0, 0x9f) });
}
