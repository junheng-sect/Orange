import { BufferAttribute } from "three";
import { makeCloud } from "./scene_parts.js";
import { styles } from "./map_layers.js";

const el = id => document.getElementById(id);
const countFormat = new Intl.NumberFormat("zh-CN");

// The map, wall and region controls operate on a common set of point ranges.
// No second copy of the map, WebGL renderer, or fetch is needed for wall viewing.
export function createLayers(rig, redraw, onRegion) {
  const showAll = el("show-all");
  const controls = new Map(), regions = new Map();
  const layers = [], parts = [];
  let preset;
  const indoorOnly = () => !!regions.get("indoor")?.checked && !regions.get("outdoor")?.checked;
  const isVisible = kind => parts.some(part => part.kind === kind && part.visible);
  const visibleByDefault = kind => preset ? !!preset[kind]?.visible : !["near", "roof", "rear"].includes(kind);

  function update() {
    let count = 0;
    for (const {cloud, region, runs} of layers) {
      const enabled = !region || regions.get(region)?.checked;
      let start = 0, shown = 0;
      const index = cloud?.geometry.index;
      for (const {end, part} of runs) {
        if (enabled && part.visible) {
          if (index) {
            for (let i = start; i < end; i++) index.array[shown + i - start] = i;
          }
          shown += end - start;
        }
        start = end;
      }
      if (index) index.needsUpdate = true;
      if (cloud) {
        cloud.geometry.setDrawRange(0, shown);
        cloud.visible = shown > 0;
      }
      count += shown;
    }
    for (const [box, members] of controls) {
      box.checked = members.every(part => part.visible);
      box.indeterminate = !box.checked && members.some(part => part.visible);
    }
    el("point-count").textContent = layers.length ? "地图 " + countFormat.format(count) + " 点" : "";
    showAll.disabled = parts.every(part => part.visible) && [...regions.values()].every(box => box.checked);
    redraw();
  }

  showAll.onclick = () => {
    const fit = indoorOnly();
    for (const part of parts) part.visible = true;
    for (const box of regions.values()) box.checked = true;
    update();
    if (fit || preset) onRegion();
  };

  function showOnly(...kinds) {
    if (!preset) return;
    for (const part of parts) part.visible = kinds.includes(part.kind);
    update();
  }

  function checkbox(container, title, key, members) {
    if (members && !members.length) return;
    const label = document.createElement("label");
    const box = document.createElement("input");
    box.type = "checkbox";
    if (key) box.dataset.layer = key;
    const color = preset?.[key]?.style?.[0];
    if (color !== undefined) box.style.accentColor = "#" + color.toString(16).padStart(6, "0");
    if (members) controls.set(box, members);
    else {
      box.checked = true;
      regions.set(key, box);
    }
    box.onchange = () => {
      if (members) for (const part of members) part.visible = box.checked;
      update();
      if (!members) onRegion();
    };
    label.append(box, title);
    el(container).append(label);
  }

  function setMap(map, layerPreset = null) {
    preset = layerPreset;
    for (const {cloud} of layers) {
      cloud?.removeFromParent();
      cloud?.geometry.dispose();
      cloud?.material.dispose();
    }
    controls.clear();
    regions.clear();
    layers.length = parts.length = 0;
    for (const id of ["map-regions", "map-layer-list", "wall-list"]) el(id).replaceChildren();
    el("map-layers").hidden = el("scene-walls").hidden = !map;
    for (const [key, coords] of Object.entries(map?.layers ?? {})) {
      if (!coords.length) continue;
      const [kind, region] = key.split(".");
      const style = preset?.[kind]?.style ?? styles[kind] ?? styles.structure;
      const cloud = rig && makeCloud(coords, ...style);
      const owners = new Map();
      const segments = map.wallRuns?.[key] ?? [[coords.length / 3, null]];
      const runs = segments.map(([end, wall]) => {
        if (!owners.has(wall)) {
          const part = {kind, wall, visible: visibleByDefault(kind)};
          owners.set(wall, part);
          parts.push(part);
        }
        return {end, part: owners.get(wall)};
      });
      if (cloud) {
        cloud.name = key;
        if (owners.size > 1) cloud.geometry.setIndex(new BufferAttribute(new Uint32Array(coords.length / 3), 1));
        rig.layers.add(cloud);
      }
      layers.push({cloud, region, runs});
    }
    for (const [key, title] of [["indoor", "室内"], ["outdoor", "室外"]]) {
      if (layers.some(layer => layer.region === key)) checkbox("map-regions", title, key);
    }
    const names = {
      floor: "地面", structure: map?.layers.rear ? "室外结构" : map?.layers.near ? "室内陈设" : "环境结构",
      rear: "后方树木与高处点云", walls: "外侧墙", near: "近侧墙", roof: "顶棚",
    };
    for (const key of Object.keys(preset ?? names)) {
      checkbox("map-layer-list", preset?.[key].title ?? names[key], key, parts.filter(part => part.kind === key));
    }
    for (const [wall, title] of Object.entries(map?.wallNames ?? {})) {
      checkbox("wall-list", title, null, parts.filter(part => part.wall === wall));
    }
    el("wall-note").textContent = el("wall-list").childElementCount ? "" : "这版地图尚未标注墙面。";
    update();
  }

  return { setMap, indoorOnly, isVisible, showOnly };
}
