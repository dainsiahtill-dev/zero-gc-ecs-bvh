import * as THREE from 'three';
import { OrbitControls } from '/vendor/addons/controls/OrbitControls.js';
export { THREE };
export const state = (window.lab = { ready: false, values: {}, rendered: 0 });
export function stage({ camera = [3, 2, 5], target = [0, 0, 0], span = 4 } = {}) {
  const panel = document.querySelector('.stage');
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75));
  panel.prepend(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#1b282d');
  scene.fog = new THREE.FogExp2('#1b282d', 0.035);
  const cam = new THREE.PerspectiveCamera(35, 1, 0.02, 100);
  cam.position.set(...camera);
  const orbit = new OrbitControls(cam, renderer.domElement);
  orbit.target.set(...target);
  orbit.enableDamping = true;
  orbit.minDistance = span * 0.45;
  orbit.maxDistance = span * 5;
  orbit.update();
  scene.add(new THREE.HemisphereLight(0xdcebea, 0x756251, 1.75));
  const key = new THREE.DirectionalLight(0xffedd2, 2.8);
  key.position.set(-3, 5, 4);
  scene.add(key);
  const rim = new THREE.DirectionalLight(0x7abfd6, 2.1);
  rim.position.set(4, 2, -3);
  scene.add(rim);
  const grid = new THREE.GridHelper(18, 36, 0x536363, 0x34474c);
  grid.position.y = -1.3;
  scene.add(grid);
  const resize = () => {
    const w = panel.clientWidth,
      h = panel.clientHeight;
    renderer.setSize(w, h, false);
    cam.aspect = w / h;
    cam.updateProjectionMatrix();
  };
  new ResizeObserver(resize).observe(panel);
  resize();
  let previous = 0;
  const tick = (t) => {
    requestAnimationFrame(tick);
    const dt = previous ? Math.min(0.06, (t - previous) * 0.001) : 0;
    previous = t;
    state.frame?.(dt, t * 0.001);
    orbit.update();
    renderer.render(scene, cam);
    state.rendered++;
  };
  requestAnimationFrame(tick);
  return { scene, renderer, camera: cam, orbit, grid };
}
const controls = document.querySelector('#controls');
export function range(id, title, min, max, step, value, change) {
  const label = document.createElement('label'),
    out = document.createElement('output'),
    input = document.createElement('input');
  label.textContent = title;
  input.type = 'range';
  Object.assign(input, { id, min, max, step, value });
  out.value = value;
  label.append(out, input);
  controls.append(label);
  input.oninput = () => {
    out.value = input.value;
    change(Number(input.value));
  };
  return input;
}
export function select(id, title, items, value, change) {
  const label = document.createElement('label'),
    sel = document.createElement('select');
  label.textContent = title;
  sel.id = id;
  for (const [key, text] of items) sel.add(new Option(text, key));
  sel.value = value;
  sel.onchange = () => change(sel.value);
  label.append(sel);
  controls.append(label);
  return sel;
}
export function button(id, title, change) {
  const b = document.createElement('button');
  b.id = id;
  b.textContent = title;
  b.onclick = change;
  controls.append(b);
  return b;
}
export function metrics(values) {
  const list = document.querySelector('#metrics');
  list.replaceChildren();
  for (const [k, v] of Object.entries(values)) {
    const label = document.createElement('dt'),
      out = document.createElement('dd');
    label.textContent = k;
    out.textContent = v;
    const pair = document.createElement('div');
    pair.append(label, out);
    list.append(pair);
  }
}
export function caption(text) {
  document.querySelector('.caption').textContent = text;
}
export function ready() {
  state.ready = true;
}
export function download(name, blob) {
  const a = document.createElement('a'),
    url = URL.createObjectURL(blob);
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
export function replaceMesh(mesh, geo) {
  mesh.geometry.dispose();
  mesh.geometry = geo;
}
