# @monster-world/zero-gc-ecs-bvh

Flat typed-array BVH queries, continuous capsule contacts, generational sparse-set entities, and deterministic IEEE 754 arithmetic for browser and Node.js simulations.

![Spatial queries interactive laboratory](examples/preview.png)

## 实验室

[打开在线实验室 / Open the interactive lab](https://dainsiahtill-dev.github.io/zero-gc-ecs-bvh/)

金点标记 BVH 查到的最近交点。每次测量还会让同一批射线逐一穿过地形的所有三角形。切换到胶囊扫掠，改变横向偏移，可以看到首次接触或完整穿过。

已构建的单文件实验室可下载后直接用浏览器打开。页面包含运行代码、Three.js 和程序生成的试件，支持离线操作。[独立实验室文件](docs/index.html)

浏览器实测数据随示例提供。[验收结果](examples/verification.json)

## Run and verify

Use Node.js 22.12 or later. In a standalone checkout run the following commands.

```sh
npm install
npm test
npm run lab
```

The local server listens at [127.0.0.1:4315](http://127.0.0.1:4315/). Set `PORT` to override it. Run `npm run test:browser` for desktop/mobile captures and numeric assertions. It starts a temporary server, uses installed Chrome or Playwright Chromium, and writes screenshots and `browser.json` to `artifacts/`. Use `npx playwright-core install chromium` to install the latter, or set `CHROME_PATH` to a browser executable.

`npm run lab:standalone` regenerates the single-file HTML. `npm pack` builds an installable ESM tarball with declarations, original source, the interactive example and its tests.

## API

```js
import { SphereGeometry, Vector3 } from 'three';
import { FlatBVH, World, defineComponent, deterministicFloats, bits32 } from '@monster-world/zero-gc-ecs-bvh';

const tree = FlatBVH.fromGeometry(new SphereGeometry(1, 40, 24));
const hit = { distance: 0, triangleIndex: -1, point: new Vector3(), normal: new Vector3(), u: 0, v: 0 };
const intersects = tree.raycastFirstInto(hit, 0, 0, 4, 0, 0, -1);
const world = new World(), Position = defineComponent('Position');
const id = world.spawn();
world.addComponent(id, Position, { x: 0 });
const { f32 } = deterministicFloats();
const word = bits32(f32.add(1, 2 ** -24));
```

Supply unit ray directions for distances in world units. The two `Into` queries reuse the tree traversal stack and caller-owned point/normal buffers on both hit and miss. Convenience query methods return fresh output objects on hits. Rebuild a tree when its input vertex positions or topology change.

Capsule CCD interpolates both endpoints and radii over the step. The contact fraction is in [0,1] with a spatial tolerance of 0.0001 in input units. The sparse set uses swap-and-pop, and the world retires exhausted generation slots. The `/ecs` and `/float` subpaths can be imported independently.

The floating-point module exposes single-step binary32/binary64 add, subtract, multiply, divide and square root via WebAssembly. Raw-word accessors preserve signed zero and subnormals and canonicalize NaNs. A 600-step oscillator produces the same two final words in Node and Chromium. The browser measures medians against exhaustive Three.js triangle intersection on identical rays and reports hit discrepancies and timings. Throughput depends on the mesh, rays and machine.

## License

The package and its procedural examples use the MIT license. The standalone page includes the Three.js MIT notice. [License](LICENSE)
