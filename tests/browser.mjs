import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdir, writeFile, readFile } from 'node:fs/promises';
import { resolve, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { verify } from './interactions.mjs';

const root = fileURLToPath(new URL('../', import.meta.url));
const folder = process.env.LAB_OUTPUT || resolve(root, 'artifacts');
await mkdir(folder, { recursive: true });
let host, browser;
try {
  let url = process.env.LAB_URL;
  if (!url) {
    host = spawn(process.execPath, ['examples/serve.mjs'], {
      cwd: root,
      env: { ...process.env, PORT: '0' },
      stdio: ['ignore', 'pipe', 'inherit'],
    });
    url = await new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(Error('Lab startup timed out')), 35000);
      host.once('error', reject);
      host.once('exit', (code) => {
        clearTimeout(timer);
        reject(Error('Lab server exited ' + code));
      });
      host.stdout.on('data', (b) => {
        const match = b.toString().match(/http:\/\/127\.0\.0\.1:\d+\//);
        if (match) {
          clearTimeout(timer);
          resolve(match[0]);
        }
      });
    });
  }
  const options = { headless: true, args: ['--enable-unsafe-swiftshader'] };
  if (process.env.CHROME_PATH)
    browser = await chromium.launch({ ...options, executablePath: process.env.CHROME_PATH });
  else {
    try {
      browser = await chromium.launch({ ...options, channel: 'chrome' });
    } catch {
      browser = await chromium.launch(options);
    }
  }
  const page = await browser.newPage({ viewport: { width: 1230, height: 870 }, deviceScaleFactor: 1 });
  const errors = [],
    external = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('console', (m) => {
    if (m.type() === 'error') errors.push(m.text());
  });
  page.on('response', (r) => {
    if (r.status() >= 400) errors.push(r.status() + ' ' + r.url());
  });
  page.on('requestfailed', (r) => errors.push(r.url() + ' ' + r.failure()?.errorText));
  page.on('request', (r) => {
    if (/^https?:/.test(r.url()) && new URL(r.url()).origin !== new URL(url).origin) external.push(r.url());
  });
  await page.goto(url);
  await page.waitForFunction(() => window.lab?.ready && window.lab.rendered > 1);
  const values = () => page.evaluate(() => structuredClone(window.lab.values));
  const settle = () =>
    page.evaluate(() => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r))));
  const range = async (id, value) => {
    await page.locator('#' + id).evaluate((el, v) => {
      el.value = v;
      el.dispatchEvent(new Event('input', { bubbles: true }));
    }, String(value));
    await settle();
  };
  const select = async (id, v) => {
    await page.locator('#' + id).selectOption(v);
    await settle();
  };
  const capture = async (name) => {
    await settle();
    const stats = await page.evaluate(() => {
      const c = document.querySelector('.stage>canvas'),
        gl = c.getContext('webgl2'),
        w = c.width,
        h = c.height,
        b = new Uint8Array(w * h * 4);
      gl.readPixels(0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, b);
      const bins = new Set();
      let changed = 0,
        hash = 2166136261;
      for (let y = 0; y < h; y += 3)
        for (let x = 0; x < w; x += 3) {
          const i = 4 * (y * w + x),
            rgb = (b[i] << 16) | (b[i + 1] << 8) | b[i + 2];
          bins.add(rgb);
          hash = Math.imul(hash ^ rgb, 16777619) >>> 0;
          if (Math.abs(b[i] - b[0]) + Math.abs(b[i + 1] - b[1]) + Math.abs(b[i + 2] - b[2]) > 20) changed++;
        }
      const debug = gl.getExtension('WEBGL_debug_renderer_info');
      return {
        width: w,
        height: h,
        colors: bins.size,
        foreground: changed,
        fingerprint: hash,
        renderer: debug ? gl.getParameter(debug.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER),
      };
    });
    assert.ok(stats.colors > 35 && stats.foreground > 280, 'Empty viewport ' + JSON.stringify(stats));
    await page.screenshot({ path: join(folder, name + '.png'), fullPage: true, animations: 'disabled' });
    return stats;
  };
  const first = await values(),
    desktop = await capture('preview'),
    result = await verify({ page, values, range, select, settle, capture, folder });
  await page.setViewportSize({ width: 390, height: 844 });
  await settle();
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= window.innerWidth + 1));
  const mobile = await capture('mobile');
  assert.deepEqual(errors, []);
  assert.deepEqual(external, []);
  const pkg = JSON.parse(await readFile(join(root, 'package.json'))).name;
  const report = {
    package: pkg,
    chrome: browser.version(),
    first,
    desktop,
    mobile,
    result,
    errors,
    external,
  };
  await writeFile(join(folder, 'browser.json'), JSON.stringify(report, null, 2) + '\n');
  console.log(JSON.stringify(report));
} finally {
  await browser?.close();
  host?.kill();
}
