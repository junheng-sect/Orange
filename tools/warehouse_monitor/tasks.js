import { ConeGeometry, Group, Mesh, MeshBasicMaterial, SphereGeometry, Vector3 } from "three";
import { CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";
import { wideLine } from "../warehouse_common/scene_parts.js";

const byId = id => document.getElementById(id);
const purple = "#dabdff";
const up = new Vector3(0, 1, 0);

function addDirectionMarkers(overlay, points) {
  for (let index = 1; index < points.length; index++) {
    const start = new Vector3(...points[index - 1]);
    const direction = new Vector3(...points[index]).sub(start);
    const length = direction.length();
    if (length < 1e-6) continue;
    const height = Math.min(.56, length * .26);
    const arrow = new Mesh(new ConeGeometry(height * .28, height, 8),
                           new MeshBasicMaterial({ color: "#f2dbff" }));
    arrow.position.copy(start).addScaledVector(direction, .62);
    arrow.quaternion.setFromUnitVectors(up, direction.normalize());
    overlay.add(arrow);
  }
}

function closesRoute(points) {
  const end = points[points.length - 1];
  return points.length > 1 && points[0].every((value, axis) => value === end[axis]);
}

function stopLabels(task, closes) {
  let number = 0;
  return new Map([...(task.stops || [])].sort((a, b) => a.index - b.index).map(stop => {
    let badge = "";
    if (task.fixed) {
      if (closes && stop.index === task.points.length - 1) badge = "返航";
      else if (stop.index === 0 && !stop.name) badge = "起点";
      else badge = String(++number);
    }
    const name = stop.name ?? `P${String(stop.index).padStart(2, "0")}`;
    return [stop.index, {
      badge,
      description: `${badge ? `${badge} · ` : ""}${name} · ${stop.seconds} s`,
    }];
  }));
}

// The active route and an explicit preview share the same read-only overlay.
// Map IDs are insufficient here: several revisions can be cached at once.
export function createRoutes({rig, focusRoute, redraw}) {
  const overlay = new Group(), scanOverlay = new Group();
  rig?.world.add(overlay, scanOverlay);
  let map, active, catalog, preview, current, scanKey, scanId;
  let focusPending = false;

  function clear(overlay) {
    for (const child of [...overlay.children]) {
      child.geometry?.dispose();
      child.material?.dispose();
      if (child.isCSS2DObject) child.element.remove();
      overlay.remove(child);
    }
  }

  function paintRoute(task) {
    clear(overlay);
    const shown = Boolean(rig && task);
    document.querySelector(".task-key").hidden = !shown;
    if (shown) {
      const closes = closesRoute(task.points);
      const stops = stopLabels(task, closes);
      overlay.add(wideLine(task.points.flat(), { color: purple, linewidth: 3 }));
      addDirectionMarkers(overlay, task.points);
      for (const [index, point] of task.points.entries()) {
        const last = index === task.points.length - 1;
        if (closes && last) continue;
        const stop = stops.get(index) ?? (index === 0 && closes ? stops.get(task.points.length - 1) : undefined);
        const marker = new Mesh(new SphereGeometry(stop ? .07 : .04, 10, 8),
                                new MeshBasicMaterial({ color: stop ? "#fff0bc" : purple }));
        marker.position.fromArray(point);
        overlay.add(marker);
        const badge = task.groundOnly ? (index === 0 ? "点 1 · 起终点" : "第 1 列 · 掉头") : index === 0 && closes ? "起/返"
          : stop?.badge || (index === 0 ? "起" : last ? "终" : "");
        if (badge) {
          const span = document.createElement("span");
          span.className = "task-waypoint";
          span.textContent = badge;
          span.title = stop?.description ?? "";
          const label = new CSS2DObject(span);
          label.center.set(.5, 1.3);
          label.position.fromArray(point);
          overlay.add(label);
        }
      }
    }
    redraw();
  }

  function paintScan(active) {
    const scan = active?.scan;
    const route = map && active?.mapKey === map.key ? scan?.route : null;
    const key = JSON.stringify(route || null);
    if (key === scanKey) return;
    scanKey = key;
    clear(scanOverlay);
    const showScan = !!(rig && route?.ids?.length && route.points?.length === route.ids.length + 2);
    document.querySelector(".scan-key").hidden = !showScan;
    if (showScan) {
      scanOverlay.add(wideLine(route.points.flat(), { color: "#6ee7d0", linewidth: 3 }));
      for (const [i, id] of route.ids.entries()) {
        const point = route.points[i + 1];
        const marker = new Mesh(new SphereGeometry(.045, 10, 8),
                                new MeshBasicMaterial({ color: "#6ee7d0" }));
        marker.position.fromArray(point);
        scanOverlay.add(marker);
        const span = document.createElement("span");
        span.className = "task-waypoint";
        span.textContent = `${i + 1} · Tag ${id}`;
        const label = new CSS2DObject(span);
        label.center.set(.5, 1.5);
        label.position.fromArray(point);
        scanOverlay.add(label);
      }
    }
    redraw();
  }

  function sync() {
    const task = preview?.task ?? catalog?.tasks?.find(item => item.id === active?.taskId);
    const key = task?.mapKey ?? catalog?.maps?.[task?.mapId]?.key ?? preview?.key;
    const match = !!(task?.fixed && task.points?.length && map && task.mapId === map.id &&
      key === map.key && (preview ? preview.key : active?.mapKey) === map.key);
    const next = match ? task : null;
    if (current !== next) {
      current = next;
      paintRoute(current);
    }
    paintScan(active);
    byId("route-preview").hidden = !preview;
    if (preview) {
      byId("route-name").textContent = "预览 · " + (preview.task.title || preview.task.id) + (map && !match ? " · 地图版本不符" : "");
      byId("route-focus").disabled = !rig || !current;
      if (focusPending && current) {
        focusRoute(current.points);
        focusPending = false;
      }
    }
  }

  byId("route-focus").onclick = () => {
    if (current) focusRoute(current.points);
  };
  byId("route-close").onclick = () => {
    preview = null;
    sync();
  };

  return {
    setMap(value) {
      map = value;
      sync();
    },
    preview(task, key) {
      preview = task ? {task, key} : null;
      focusPending = !!task;
      sync();
    },
    setTask(snapshot, data) {
      if (catalog?.site?.revision !== data?.site?.revision) preview = null;
      catalog = data;
      active = snapshot?.online === false ? null : snapshot?.board?.active;
      if (active && (active.siteSignature !== data?.siteSignature ||
          !data.tasks.some(t => t.id === active.taskId && t.revision === active.revision))) active = null;
      if (active?.scan && active.id !== scanId) {
        scanId = active.id;
        byId("scan-panel").open = true;
      }
      sync();
    },
  };
}
