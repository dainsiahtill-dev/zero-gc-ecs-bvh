import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { build } from 'vite';

const root = fileURLToPath(new URL('../', import.meta.url));
const three = resolve(dirname(createRequire(import.meta.url).resolve('three')), '..');
const result = await build({
  root,
  configFile: false,
  publicDir: false,
  logLevel: 'error',
  resolve: { alias: [{ find: '/vendor/addons', replacement: resolve(three, 'examples/jsm') }] },
  build: {
    target: 'esnext',
    write: false,
    minify: true,
    lib: { entry: resolve(root, 'examples/lab.js'), name: 'Specimen', formats: ['es'] },
  },
});
const output = (Array.isArray(result) ? result[0] : result).output;
if (
  output.length !== 1 ||
  output[0].type !== 'chunk' ||
  output[0].imports.length ||
  output[0].dynamicImports.length
)
  throw new Error('The standalone lab must be one self-contained ES module');
const [template, style, license, threeLicense] = await Promise.all([
  readFile(resolve(root, 'examples/index.html'), 'utf8'),
  readFile(resolve(root, 'examples/lab.css'), 'utf8'),
  readFile(resolve(root, 'LICENSE'), 'utf8'),
  readFile(resolve(three, 'LICENSE'), 'utf8'),
]);
const bundle = output[0].code.replace(/<\/script/gi, '<\\/script');
const html = template
  .replace(/<link\b[^>]*href=["']\.\/lab\.css["'][^>]*>/i, () => '<style>' + style + '</style>')
  .replace(/<script\s+type="importmap">[\s\S]*?<\/script>/, '')
  .replace(
    /<script\s+type="module">[\s\S]*?<\/script>/,
    () => '<script type="module">' + bundle + '</script>',
  )
  .replace('</head>', () => '<!--\n' + license + '\nThree.js\n' + threeLicense + '\n-->\n</head>');
const dest = resolve(root, 'docs');
await mkdir(dest, { recursive: true });
await writeFile(resolve(dest, 'index.html'), html);
console.log('docs/index.html  ' + Buffer.byteLength(html) + ' bytes');
