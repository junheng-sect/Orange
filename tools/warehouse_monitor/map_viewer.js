import { Box3, Group, MathUtils, PerspectiveCamera, Scene, Vector3, WebGLRenderer } from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { decodeMap, styles } from "./map_layers.js";
import { makeCloud } from "./scene_parts.js";

const el = id => document.getElementById(id);
const select = el("viewer-map");
const status = el("viewer-status");
const viewport = el("viewer-viewport");
const reset = el("reset-view");
const showAll = el("show-all");
const wallList = el("wall-list");
const countFormat = new Intl.NumberFormat("zh-CN");

function start() {
  const renderer = new WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setClearColor(0x101922);
  viewport.append(renderer.domElement);
  const scene = new Scene();
  const layers = new Group();
  scene.add(layers);
  const camera = new PerspectiveCamera(40, 1, .015, 800);
  camera.up.set(0, 0, 1);
  camera.position.set(1, 2, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.mouseButtons.RIGHT = null;
  let frame = 0;
  function redraw() {
    if (frame) return;
    frame = requestAnimationFrame(() => {
      frame = 0;
      renderer.render(scene, camera);
    });
  }
  controls.addEventListener("change", redraw);
  function resize() {
    const width = Math.max(1, viewport.clientWidth), height = Math.max(1, viewport.clientHeight);
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    redraw();
  }
  new ResizeObserver(resize).observe(viewport);
  resize();

  const bounds = new Box3();
  function fitMap() {
    if (bounds.isEmpty()) return;
    const center = bounds.getCenter(new Vector3());
    const radius = Math.max(.1, bounds.getSize(new Vector3()).length() / 2);
    const direction = new Vector3(.46, 1, .34).normalize();
    const right = new Vector3().crossVectors(camera.up, direction).normalize();
    const up = new Vector3().crossVectors(direction, right);
    const tanY = Math.tan(MathUtils.degToRad(camera.fov / 2));
    const tanX = tanY * camera.aspect;
    let distance = .4;
    // Fit all eight corners, including their depth in this oblique view.
    for (const x of [bounds.min.x, bounds.max.x]) {
      for (const y of [bounds.min.y, bounds.max.y]) {
        for (const z of [bounds.min.z, bounds.max.z]) {
          const delta = new Vector3(x, y, z).sub(center);
          const margin = Math.max(Math.abs(delta.dot(right)) / tanX, Math.abs(delta.dot(up)) / tanY);
          distance = Math.max(distance, delta.dot(direction) + 1.17 * margin);
        }
      }
    }
    controls.minDistance = Math.min(.1, radius / 10);
    controls.maxDistance = distance * 6;
    camera.far = distance * 12;
    camera.updateProjectionMatrix();
    controls.target.copy(center);
    camera.position.copy(center).addScaledVector(direction, distance);
    controls.update();
    redraw();
  }
  reset.onclick = fitMap;

  function updateVisibility() {
    let count = 0;
    for (const layer of layers.children) {
      if (layer.visible) count += layer.geometry.getAttribute("position").count;
    }
    el("point-count").textContent = "可见 " + countFormat.format(count) + " 点";
    showAll.disabled = !wallList.querySelector("input:not(:checked)");
    redraw();
  }
  showAll.onclick = () => {
    for (const box of wallList.querySelectorAll("input")) box.checked = true;
    for (const layer of layers.children) layer.visible = true;
    updateVisibility();
  };

  function clearMap() {
    for (const layer of [...layers.children]) {
      layer.removeFromParent();
      layer.geometry.dispose();
      layer.material.dispose();
    }
    bounds.makeEmpty();
    wallList.replaceChildren();
    el("wall-note").textContent = "";
    el("point-count").textContent = "";
    reset.disabled = showAll.disabled = true;
    redraw();
  }
  function drawMap(map) {
    for (const [key, coords] of Object.entries(map.layers)) {
      if (!coords.length) continue;
      const wall = map.wallNames?.[key];
      const style = wall ? [0x72a6ab, 2.1, .62] : (styles[key.split(".")[0]] ?? styles.structure);
      const layer = makeCloud(coords, ...style);
      layers.add(layer);
      layer.geometry.computeBoundingBox();
      bounds.union(layer.geometry.boundingBox);
      if (wall) {
        const label = document.createElement("label");
        const box = document.createElement("input");
        box.type = "checkbox";
        box.checked = true;
        box.onchange = () => {
          layer.visible = box.checked;
          updateVisibility();
        };
        label.append(box, wall);
        wallList.append(label);
      }
    }
    if (bounds.isEmpty()) throw new Error("地图没有可显示的点");
    if (!wallList.childElementCount) el("wall-note").textContent = "这版地图尚未标注墙面。";
    updateVisibility();
    fitMap();
    reset.disabled = false;
  }

  let pending;
  async function loadMap() {
    pending?.abort();
    const request = new AbortController();
    pending = request;
    clearMap();
    const option = select.selectedOptions[0];
    el("map-identity").textContent = option.dataset.id;
    status.hidden = false;
    status.textContent = "正在加载点云…";
    try {
      const response = await fetch("/viewer-map?key=" + encodeURIComponent(option.value), { signal: request.signal });
      if (!response.ok) throw new Error("无法读取该版本的点云缓存，请重新同步地图。");
      const data = await response.arrayBuffer();
      if (pending !== request) return;
      drawMap(decodeMap(data));
      status.hidden = true;
    } catch (error) {
      if (pending !== request) return;
      clearMap();
      status.textContent = error.message;
    }
  }
  select.onchange = loadMap;
  async function loadCatalog() {
    const response = await fetch("/maps");
    if (!response.ok) throw new Error("无法读取本机地图列表。");
    const maps = await response.json();
    if (!maps.length) {
      status.textContent = "暂无本机地图。请先用 warehouse-monitor --sync 同步地图，再刷新页面。";
      return;
    }
    const seen = new Set();
    for (const { key, id, version } of maps) {
      const match = /^(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})\d{2}_(.+)$/.exec(id);
      let name = match ? match[2] + "/" + match[3] + " " + match[4] + ":" + match[5] + " · " + match[6] : id;
      if (seen.has(id)) name += " · 版本 " + version;
      seen.add(id);
      const option = new Option(name, key);
      option.dataset.id = id;
      select.add(option);
    }
    select.disabled = false;
    await loadMap();
  }
  loadCatalog().catch(error => { status.textContent = error.message; });
}

try {
  start();
} catch {
  status.textContent = "无法启动三维视图，请使用支持 WebGL 2 的浏览器并启用图形加速。";
}
