import { Box3, BufferAttribute, Group, MathUtils, PerspectiveCamera, Scene, Vector3, WebGLRenderer } from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { decodeMap, styles } from "./map_layers.js";
import { makeCloud } from "./scene_parts.js";

const el = id => document.getElementById(id);
const select = el("viewer-map");
const status = el("viewer-status");
const viewport = el("viewer-viewport");
const reset = el("reset-view");
const focusRoom = el("focus-room");
const topView = el("top-view");
const showAll = el("show-all");
const wallList = el("wall-list");
const layerList = el("layer-list");
const countFormat = new Intl.NumberFormat("zh-CN");

function start() {
  const renderer = new WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setClearColor(0x111b25);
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
  let focusBounds, comparisonGroup;
  let indoorBounds;
  function fitMap(top = false, frameBounds = bounds) {
    if (frameBounds.isEmpty()) return;
    const center = frameBounds.getCenter(new Vector3());
    const radius = Math.max(.1, frameBounds.getSize(new Vector3()).length() / 2);
    const direction = top ? new Vector3(0, -.001, 1).normalize() : new Vector3(.79, 1.01, .69).normalize();
    const right = new Vector3().crossVectors(camera.up, direction).normalize();
    const up = new Vector3().crossVectors(direction, right);
    const tanY = Math.tan(MathUtils.degToRad(camera.fov / 2));
    const tanX = tanY * camera.aspect;
    let distance = .4;
    // Fit all eight corners, including their depth in this oblique view.
    for (const x of [frameBounds.min.x, frameBounds.max.x]) {
      for (const y of [frameBounds.min.y, frameBounds.max.y]) {
        for (const z of [frameBounds.min.z, frameBounds.max.z]) {
          const delta = new Vector3(x, y, z).sub(center);
          const margin = Math.max(Math.abs(delta.dot(right)) / tanX, Math.abs(delta.dot(up)) / tanY);
          distance = Math.max(distance, delta.dot(direction) + 1.17 * margin);
        }
      }
    }
    controls.minDistance = Math.min(.1, radius / 10);
    const extent = frameBounds === bounds ? distance : Math.max(distance, bounds.getSize(new Vector3()).length());
    controls.maxDistance = extent * 6;
    camera.far = extent * 12;
    camera.updateProjectionMatrix();
    controls.target.copy(center);
    camera.position.copy(center).addScaledVector(direction, distance);
    if (indoorBounds && !top) {
      // Same room origin and oblique camera as the console's 全图 view.
      const extent = new Vector3(...indoorBounds[1]).sub(new Vector3(...indoorBounds[0]));
      const width = Math.max(2.5, extent.x, extent.y, extent.z);
      const scale = width * Math.max(1, 1.15 / Math.max(.42, camera.aspect));
      controls.target.set(-.85, -.18, .65);
      camera.position.copy(controls.target).addScaledVector(new Vector3(.79, 1.01, .69), scale);
    }
    controls.update();
    redraw();
  }
  reset.onclick = () => fitMap();
  topView.onclick = () => fitMap(true, focusBounds ?? bounds);
  focusRoom.onclick = () => fitMap(false, focusBounds);

  const checkboxes = new Map();
  const parts = [];
  function updateVisibility() {
    let count = 0;
    for (const cloud of layers.children) {
      let start = 0, shown = 0;
      const index = cloud.geometry.index;
      for (const { end, part } of cloud.userData.runs) {
        if (part.visible) {
          if (index) {
            for (let i = start; i < end; i++) index.array[shown + i - start] = i;
          }
          shown += end - start;
        }
        start = end;
      }
      if (index) index.needsUpdate = true;
      cloud.geometry.setDrawRange(0, shown);
      cloud.visible = shown > 0;
      count += shown;
    }
    for (const [box, members] of checkboxes) {
      box.checked = members.every(part => part.visible);
      box.indeterminate = !box.checked && members.some(part => part.visible);
    }
    el("point-count").textContent = "地图 " + countFormat.format(count) + " 点";
    showAll.disabled = parts.every(part => part.visible);
    redraw();
  }
  showAll.onclick = () => {
    for (const part of parts) part.visible = true;
    updateVisibility();
  };
  function addCheckbox(container, title, members) {
    if (!members.length) return;
    const label = document.createElement("label");
    const box = document.createElement("input");
    box.type = "checkbox";
    box.onchange = () => {
      for (const part of members) part.visible = box.checked;
      updateVisibility();
    };
    checkboxes.set(box, members);
    label.append(box, title);
    container.append(label);
  }

  function clearMap() {
    for (const layer of [...layers.children]) {
      layer.removeFromParent();
      layer.geometry.dispose();
      layer.material.dispose();
    }
    bounds.makeEmpty();
    indoorBounds = null;
    focusBounds = null;
    focusRoom.hidden = true;
    parts.length = 0;
    checkboxes.clear();
    layerList.replaceChildren();
    wallList.replaceChildren();
    el("wall-note").textContent = "";
    el("point-count").textContent = "";
    reset.disabled = topView.disabled = showAll.disabled = true;
    redraw();
  }
  function drawMap(map, id) {
    for (const [key, coords] of Object.entries(map.layers)) {
      if (!coords.length) continue;
      const layer = makeCloud(coords, ...(styles[key] ?? styles.structure));
      const segments = map.wallRuns?.[key] ?? [[coords.length / 3, null]];
      const owners = new Map();
      layer.userData.runs = segments.map(([end, wall]) => {
        if (!owners.has(wall)) {
          const part = { kind: key, wall, visible: key !== "near" && key !== "roof" };
          owners.set(wall, part);
          parts.push(part);
        }
        return { end, part: owners.get(wall) };
      });
      if (owners.size > 1) {
        layer.geometry.setIndex(new BufferAttribute(new Uint32Array(coords.length / 3), 1));
      }
      layers.add(layer);
      layer.geometry.computeBoundingBox();
      bounds.union(layer.geometry.boundingBox);
    }
    if (bounds.isEmpty()) throw new Error("地图没有可显示的点");
    if (map.focusBounds) {
      focusBounds = new Box3(...map.focusBounds.map(corner => new Vector3(...corner)));
      focusRoom.hidden = false;
    }
    const hasIndoorLayers = Boolean(map.layers.near && map.layers.roof);
    if (hasIndoorLayers && ["20261114_101654_indoor_fly_raw_000001", "20261021_110311_indoor"].includes(id)) {
      indoorBounds = map.bounds;
    }
    const names = { floor: "地面", structure: hasIndoorLayers ? "室内陈设" : "环境结构",
      walls: "外侧墙", near: "近侧墙", roof: "顶棚" };
    for (const [kind, title] of Object.entries(names)) {
      addCheckbox(layerList, title, parts.filter(part => part.kind === kind));
    }
    for (const [wall, name] of Object.entries(map.wallNames ?? {})) {
      addCheckbox(wallList, name, parts.filter(part => part.wall === wall));
    }
    if (!wallList.childElementCount) el("wall-note").textContent = "这版地图尚未标注墙面。";
    updateVisibility();
    if (!map.comparisonGroup || map.comparisonGroup !== comparisonGroup) {
      fitMap(false, focusBounds ?? bounds);
    }
    comparisonGroup = map.comparisonGroup;
    reset.disabled = topView.disabled = false;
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
      drawMap(decodeMap(data), option.dataset.id);
      status.hidden = true;
    } catch (error) {
      if (pending !== request) return;
      clearMap();
      status.textContent = error.message;
    }
  }
  select.onchange = () => {
    const url = new URL(location.href);
    url.searchParams.set("map", select.value);
    history.replaceState(null, "", url);
    loadMap();
  };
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
    const requested = new URLSearchParams(location.search).get("map");
    const choice = maps.find(map => map.key === requested || map.id === requested);
    if (choice) select.value = choice.key;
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
