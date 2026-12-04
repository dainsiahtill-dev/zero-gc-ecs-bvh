import assert from 'node:assert/strict';
import { deterministicFloats, bits32 } from '../dist/index.js';
import { replay } from '../examples/reference.js';
export async function verify({ values, range, select, capture }) {
  await range('rays', 144);
  const rays = await values();
  assert.equal(rays.entities, 144);
  assert.equal(rays.differences, 0);
  assert.ok(rays.maxError < 1e-8 && rays.hits > 80 && rays.bvhMs > 0 && rays.bruteMs > 0);
  const fingerprint = replay(deterministicFloats().f32, bits32);
  assert.equal(rays.fingerprint, fingerprint);
  await select('mode', 'sweep');
  const contact = await values();
  assert.ok(Math.abs(contact.toi - (1.65 - 0.43 - 0.46) / 3.3) < 0.0001);
  await capture('contact');
  await range('offset', 0.75);
  assert.equal((await values()).toi, null);
  return { rays, contact, missAt: 0.75, nodeAndBrowserFingerprint: fingerprint };
}
