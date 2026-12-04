import http from 'node:http';
import { createReadStream, existsSync, statSync } from 'node:fs';
import { readFile } from 'node:fs/promises';
import { dirname, resolve, extname, sep } from 'node:path';
import { createRequire } from 'node:module';
import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
const root = fileURLToPath(new URL('../', import.meta.url)),
  pkg = JSON.parse(await readFile(new URL('../package.json', import.meta.url)));
if (!existsSync(resolve(root, 'dist/index.js'))) {
  const build = spawnSync(
    process.execPath,
    [
      resolve(dirname(createRequire(import.meta.url).resolve('typescript/package.json')), 'bin/tsc'),
      '-p',
      'tsconfig.json',
    ],
    { cwd: root, stdio: 'inherit' },
  );
  if (build.status !== 0) process.exit(build.status ?? 1);
  if (existsSync(resolve(root, 'scripts/kernel.mjs'))) await import('../scripts/kernel.mjs');
}
const three = resolve(dirname(createRequire(import.meta.url).resolve('three')), '..');
const mime = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css',
  '.json': 'application/json',
  '.png': 'image/png',
  '.wasm': 'application/wasm',
};
const port = Number(process.env.PORT || pkg.config.labPort);
const server = http.createServer((req, res) => {
  try {
    const url = decodeURIComponent(new URL(req.url, 'http://localhost').pathname);
    const routes = [
      ['/vendor/build/', resolve(three, 'build')],
      ['/vendor/addons/', resolve(three, 'examples/jsm')],
      ['/dist/', resolve(root, 'dist')],
      ['/', resolve(root, 'examples')],
    ];
    const [prefix, dir] = routes.find(([p]) => url.startsWith(p)),
      path = resolve(dir, url === '/' ? 'index.html' : url.slice(prefix.length));
    if (!(path.startsWith(dir + sep) && existsSync(path) && statSync(path).isFile())) {
      res.writeHead(404).end();
      return;
    }
    res.writeHead(200, {
      'Content-Type': mime[extname(path)] || 'application/octet-stream',
      'Cache-Control': 'no-cache',
    });
    createReadStream(path).pipe(res);
  } catch {
    res.writeHead(400).end();
  }
});
server.listen(port, '127.0.0.1', () =>
  console.log(pkg.name + '  http://127.0.0.1:' + server.address().port + '/'),
);
