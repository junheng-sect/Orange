import { ArrowHelper, Group, Mesh, MeshBasicMaterial, SphereGeometry, BufferGeometry, Float32BufferAttribute, Quaternion, Vector3 } from "three";
import { CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";
import { LineGeometry } from "three/addons/lines/LineGeometry.js";
import { createMapScene } from "../warehouse_common/map_scene.js";
import { decodeMap, asFloats, indoorMap, previousIndoorMap, singleAisleMap, mapNames } from "../warehouse_common/map_layers.js";
import { createLayers } from "../warehouse_common/map_viewer.js";
import { warehouseAisle } from "./warehouse_aisle.js";
import { createInspection } from "./inspection.js";
import { createRoutes } from "./tasks.js";
import { createTether } from "./tether.js";
import mixedMapRooms from "../warehouse_common/mixed_map_rooms.json";

const byId = id => document.getElementById(id);

let catalogRequest;
function getMapCatalog() {
  return catalogRequest ??= fetch("/maps").then(response => {
    if (response.status === 404) return null; // standalone monitor.py
    if (!response.ok) throw new Error(`地图列表读取失败（HTTP ${response.status}）`);
    return response.json();
  }).catch(error => {
    catalogRequest = null;
    throw error;
  });
}

export function createScene({onCamera, onTelemetry, onMap}) {
  const root = byId("scene-view");
  const mapSelector = byId("display-map");
  const views = [...root.querySelectorAll("[data-view]")];
  const panels = [...root.querySelectorAll("[data-panel]")];
  const colors = {trail: "#4fdfec", plan: "#ffd182"};
  const pos = new Vector3(), orient = new Quaternion();
  let active = false, rig, ugv, config, frame, refreshTimer;
  let panel = "monitor", targetMarker;
  let boardOnly = document.documentElement.dataset.mode === "board";
  let catalog, requestedMap = new URLSearchParams(location.search).get("map");
  const followSite = byId("follow-site"), returnSite = byId("return-site");
  followSite.checked = !requestedMap;
  let running, selectedSite, managed, session;
  let loadedMap = null, wantedMap = null, mapError = "", loading, retry;
  let lastResult = null, lastResponse = 0, online = false, offline = false;
  let telemetryTimer, telemetryRequest;
  let epoch = "", trailId = 0, cloudId = 0, planId = 0;
  let pose, pending, trail = [], plan = new Float32Array(0), cloud = new Float32Array(0);
  let view = "room", focus = {}, previousGroup, aisleBounds, registration, originMarker;

  function redraw() {
    if (frame || !active || document.hidden || !rig) return;
    frame = requestAnimationFrame(() => {
      frame = null;
      if (!active || document.hidden) return;
      rig.renderer.render(rig.world, rig.camera);
      rig.labels.render(rig.world, rig.camera);
    });
  }

  try {
    rig = createMapScene(byId("viewport"), colors, redraw);
  } catch {
    const error = byId("render-error");
    error.hidden = false;
    error.textContent = "三维视图需要 WebGL 2。其他监控面板仍可查看。";
  }
  const layers = createLayers(rig, redraw, () => {
    if (view === "room" || view === "top") setView(view, true);
  });
  const routes = createRoutes({rig, focusRoute, redraw});
  const tether = createTether(rig, redraw, paintStatus);
  const inspection = createInspection({
    rig, viewport: byId("viewport"), redraw, setView, focusRoute,
    currentPose() {
      const uav = focus.uav;
      return visible() && uav && performance.now() - lastResponse < 1500
        ? {position: [uav.x, uav.y, uav.z], yaw: uav.yawDeg} : null;
    },
  });

  function showPanel(name) {
    if (!panels.some(button => button.dataset.panel === name)) return;
    for (const button of panels) button.setAttribute("aria-pressed", String(button.dataset.panel === name));
    for (const content of root.querySelectorAll("[data-content]")) content.hidden = content.dataset.content !== name;
    panel = name;
    inspection.setVisible(active && name === "layers");
    if (name === "camera") onCamera?.();
  }
  for (const button of panels) button.onclick = () => showPanel(button.dataset.panel);
  for (const button of views) button.onclick = () => setView(button.dataset.view);
  byId("focus-room").onclick = () => setView("room", true, "indoor");
  byId("show-racks").onclick = () => {
    layers.showOnly("rackLeft", "rackRight");
    setView("room", true);
    byId("viewport").scrollIntoView({block: "nearest"});
  };
  function showRegistration(region) {
    layers.showOnly("uavSlice", "ugvGrid");
    setView("top", true, region);
    byId("viewport").scrollIntoView({block: "nearest"});
  }
  byId("focus-registration").onclick = () => showRegistration("grid");
  byId("focus-origin").onclick = () => showRegistration("origin");
  byId("show-origin").onchange = showOrigin;

  function showOrigin() {
    if (!rig) return;
    if (registration && !originMarker) {
      originMarker = new Group();
      const tag = document.createElement("span");
      tag.className = "initial-origin";
      tag.textContent = "初始点 · 0, 0";
      const label = new CSS2DObject(tag);
      label.center.set(0, 1);
      originMarker.add(label,
        new ArrowHelper(new Vector3(1,0,0), new Vector3(), 1, 0xf87379, .24, .17),
        new ArrowHelper(new Vector3(0,1,0), new Vector3(), 1, 0x98efad, .24, .17));
      rig.world.add(originMarker);
    }
    if (originMarker) originMarker.visible = !!registration && byId("show-origin").checked;
    redraw();
  }

  // Only fresh, aligned telemetry for the exact selected revision belongs here.
  function wrongMap() {
    return loadedMap && ((running && running.mapKey !== loadedMap.key) ||
      (online && lastResult?.mapKey && lastResult.mapKey !== loadedMap.key));
  }

  function sessionMatches() {
    const s = lastResult?.ugvBridge?.status;
    return !managed || (running && selectedSite?.cacheOk && running.revision === selectedSite.revision &&
      s?.session_id === session && s.site_signature === running.siteSignature &&
      s.site_id === running.siteId && s.uav_map_ok && s.map_ok && s.valid && s.actual_uav_map === running.mapId);
  }

  function visible() {
    return Boolean(!wrongMap() && sessionMatches() && online && lastResult?.aligned && loadedMap && loadedMap.key === lastResult.mapKey);
  }

  function setView(mode, fitMap = false, region = "") {
    view = mode;
    views.forEach(button => button.setAttribute("aria-pressed", String(button.dataset.view === mode)));
    if (!rig) return;
    const {camera, controls, uav} = rig;
    const room = mixedMapRooms[loadedMap?.id]?.bounds ?? loadedMap?.focusBounds;
    const rackView = aisleBounds && !["floor", "structure", "roof"].some(layers.isVisible);
    let bounds = (region === "indoor" || layers.indoorOnly()) && room ? room : loadedMap?.bounds;
    if (rackView) bounds = aisleBounds;
    if (registration && rackView && ["ugvGrid", "uavSlice"].some(layers.isVisible)) {
      bounds = registration.compareBounds;
      if (region === "origin") bounds = [[-3, -4, 0], [5, 4, 0]];
    }
    const target = bounds ? new Vector3(...bounds[0]).lerp(new Vector3(...bounds[1]), .5) : new Vector3();
    const extent = bounds ? new Vector3(...bounds[1]).sub(new Vector3(...bounds[0])) : new Vector3(5,4,3);
    const width = Math.max(2.5, extent.x, extent.y, extent.z);
    const scale = Math.max(1, 1.15 / Math.max(.42, camera.aspect));
    const focusPose = !fitMap && pose && visible();
    let offset;
    if (mode === "dual" && (focus.uav || focus.vehicle)) {
      const {center, minimum} = dualFrame();
      target.copy(center);
      offset = new Vector3(.78, .95, .72).multiplyScalar(Math.max(2.3, minimum) * scale);
    } else if (mode === "close" && focusPose) {
      target.copy(pos);
      offset = new Vector3(1.25, 1.65, 1.25).multiplyScalar(scale);
    } else if (mode === "top" && focusPose) {
      target.copy(pos);
      offset = new Vector3(0, -.002, 3.65).multiplyScalar(scale);
    } else if (mode !== "top" && [indoorMap, previousIndoorMap].includes(loadedMap?.id)) {
      target.set(-.85, -.18, .65);
      offset = new Vector3(.79, 1.01, .69).multiplyScalar(width * scale);
    } else {
      // Fit the full bounding box, including its depth in the oblique view.
      const direction = (mode === "top" ? new Vector3(0, -.001, 1)
        : rackView ? new Vector3(-1, .4, 1.45) : new Vector3(.79, 1.01, .69)).normalize();
      if (registration) {
        if (mode === "top") direction.set(-.001, 0, 1).normalize();
        else direction.applyAxisAngle(camera.up, -registration.uavFromHome.yaw_deg * Math.PI / 180);
      }
      const right = new Vector3().crossVectors(camera.up, direction).normalize();
      const up = new Vector3().crossVectors(direction, right);
      const tanY = Math.tan(camera.fov * Math.PI / 360), tanX = tanY * camera.aspect;
      let distance = .4;
      for (const i of [-.5, .5]) for (const j of [-.5, .5]) for (const k of [-.5, .5]) {
        const delta = new Vector3(i, j, k).multiply(extent);
        const margin = Math.max(Math.abs(delta.dot(right)) / tanX, Math.abs(delta.dot(up)) / tanY);
        distance = Math.max(distance, delta.dot(direction) + 1.17 * margin);
      }
      offset = direction.multiplyScalar(distance);
    }
    controls.maxDistance = Math.max(360, offset.length() * 6);
    camera.far = Math.max(800, controls.maxDistance * 2);
    camera.updateProjectionMatrix();
    uav.scale.setScalar(mode === "room" ? Math.max(1.35, width / 6) : 1);
    camera.position.copy(target).add(offset);
    controls.target.copy(target);
    controls.update();
    redraw();
  }

  function dualFrame() {
    const poses = [focus.uav, focus.vehicle].filter(Boolean).map(p => new Vector3(p.x, p.y, p.z));
    const minimum = poses.length === 2 ? 1.7 * poses[0].distanceTo(poses[1]) : 0;
    const center = poses.length === 2 ? poses[0].lerp(poses[1], .5) : poses[0];
    return {center, minimum};
  }

  function follow(next) {
    const fresh = (!focus.uav && next.uav) || (view === "dual" && !focus.vehicle && next.vehicle);
    focus = next;
    if (!rig || !(view === "dual" ? focus.uav || focus.vehicle : view === "close" && focus.uav)) return;
    if (fresh) return setView(view);
    const {camera, controls} = rig;
    const {center, minimum} = view === "dual" ? dualFrame() : {center: pos, minimum: 0};
    const offset = camera.position.clone().sub(controls.target);
    offset.clampLength(minimum * Math.max(1, 1 / camera.aspect), Infinity);
    controls.target.copy(center);
    camera.position.copy(center).add(offset);
    controls.update();
  }

  function focusRoute(positions) {
    if (!rig) return;
    const { camera, controls } = rig;
    const lower = new Vector3(Infinity, Infinity, Infinity);
    const upper = new Vector3(-Infinity, -Infinity, -Infinity);
    for (const point of positions) {
      const p = new Vector3(...point);
      lower.min(p);
      upper.max(p);
    }
    const center = lower.clone().lerp(upper, .5);
    const extent = upper.sub(lower);
    const width = Math.max(1.4, extent.length());
    const scale = width * Math.max(1, .9 / camera.aspect);
    camera.position.copy(center).add(new Vector3(.75, 1.05, 1.1).multiplyScalar(scale));
    controls.target.copy(center);
    controls.update();
    view = "route";
    views.forEach(button => button.setAttribute("aria-pressed", "false"));
    redraw();
  }

  function updateGeometry(trailChanged, planChanged, cloudChanged) {
    if (!rig) return;
    if (trailChanged) {
      const geometry = rig.trail.geometry;
      const segments = geometry.getAttribute("instanceStart").data;
      const count = Math.max(0, trail.length - 1);
      for (let i = 0; i < count; i++) {
        segments.array.set(trail[i], i * 6);
        segments.array.set(trail[i + 1], i * 6 + 3);
      }
      geometry.instanceCount = count;
      segments.needsUpdate = true;
    }
    if (planChanged && plan.length >= 6) {
      rig.plan.geometry.dispose();
      rig.plan.geometry = new LineGeometry().setPositions(plan);
      rig.plan.material.color.set(pending ? "#f1c78b" : colors.plan);
      rig.plan.material.opacity = pending ? .62 : 1;
      rig.plan.material.transparent = pending;
    }
    if (cloudChanged) {
      const geometry = new BufferGeometry();
      geometry.setAttribute("position", new Float32BufferAttribute(cloud, 3));
      rig.cloud.geometry.dispose();
      rig.cloud.geometry = geometry;
    }
    if (pose) {
      rig.uav.position.copy(pos);
      rig.uav.quaternion.copy(orient);
    }
  }

  function setMap(map) {
    const aisle = warehouseAisle(map);
    loadedMap = map;
    aisleBounds = aisle?.bounds;
    registration = aisle?.registration;
    layers.setMap(aisle ?? map, aisle?.preset);
    byId("registration-panel").hidden = !registration;
    byId("show-origin").checked = true;
    showOrigin();
    byId("show-racks").hidden = byId("aisle-note").hidden = !aisle;
    if (aisle) byId("scene-walls").hidden = true;
    byId("inspection-panel").hidden = boardOnly || !map;
    inspection.setMap(boardOnly ? null : map);
    byId("focus-room").hidden = !(map?.focusBounds || mixedMapRooms[map?.id]);
    if (map) {
      if (!map.comparisonGroup || map.comparisonGroup !== previousGroup) setView(registration ? "top" : "room", true);
      previousGroup = map.comparisonGroup;
    }
    routes.setMap(map);
    paintStatus();
  }

  async function loadMap({key, id}) {
    const controller = new AbortController();
    loading = controller;
    const timer = setTimeout(() => controller.abort(), 20000);
    try {
      const url = (boardOnly ? "/map" : "/viewer-map") + "?key=" + encodeURIComponent(key);
      const response = await fetch(url, {signal: controller.signal});
      if (!response.ok) throw new Error(response.status === 404 ? "未缓存该版本，请重新同步地图" : "地图读取失败");
      const data = await response.arrayBuffer();
      if (loading !== controller) return;
      const map = decodeMap(data, id);
      mapError = "";
      setMap({...map, id, key});
    } catch (error) {
      if (loading !== controller) return;
      mapError = error.name === "AbortError" ? "地图读取超时" : error.message;
      retry = setTimeout(syncMap, 3000);
      paintStatus();
    } finally {
      clearTimeout(timer);
      if (loading === controller) loading = null;
    }
  }

  function syncMap() {
    if (!active || (!boardOnly && !catalog)) return;
    const selected = boardOnly
      ? (lastResult?.mapKey && {key: lastResult.mapKey, id: lastResult.mapId})
      : catalog.find(map => map.key === mapSelector.value);
    const key = selected?.key ?? null;
    if (wantedMap !== key) {
      loading?.abort();
      loading = null;
      clearTimeout(retry);
      wantedMap = key;
      mapError = "";
      setMap(null);
    }
    if (selected && !loadedMap && !loading) void loadMap(selected);
  }

  function selectMap(value) {
    if (!value || boardOnly) return;
    requestedMap = value;
    if (!catalog) return;
    const selected = catalog.find(map => map.key === value || map.id === value);
    mapSelector.value = selected?.key ?? "";
    syncMap();
    if (!selected) {
      mapError = "本机未缓存指定地图版本，请重新同步或选择其他地图。";
      paintStatus();
    }
  }

  function browse(key) {
    followSite.checked = false;
    returnSite.hidden = !running;
    routes.preview(null);
    selectMap(key);
  }
  followSite.onchange = () => {
    returnSite.hidden = !running || followSite.checked;
    if (followSite.checked) {
      routes.preview(null);
      onMap?.("");
      if (running) selectMap(running.mapKey);
    }
  };
  returnSite.onclick = () => {
    followSite.checked = true;
    followSite.onchange();
  };
  mapSelector.onchange = () => {
    browse(mapSelector.value);
    onMap?.(mapSelector.value);
  };

  async function loadCatalog() {
    if (boardOnly) {
      mapSelector.parentElement.hidden = true;
      return;
    }
    try {
      catalog = await getMapCatalog();
      mapError = "";
      if (!catalog) {
        boardOnly = true;
        mapSelector.parentElement.hidden = true;
        syncMap();
        return;
      }
      const seen = new Set();
      mapSelector.replaceChildren();
      for (const {key, id, version} of catalog) {
        const title = mapNames[id] || id;
        const option = new Option(title + (seen.has(id) ? " · 版本 " + version : ""), key);
        seen.add(id);
        option.dataset.id = id;
        option.title = key;
        mapSelector.add(option);
      }
      mapSelector.disabled = !catalog.length;
      if (catalog.length) {
        const fallback = [singleAisleMap, indoorMap].find(id => seen.has(id));
        selectMap(requestedMap || fallback || catalog[0].key);
      } else mapSelector.add(new Option("暂无本机地图", ""));
    } catch (error) {
      mapError = error.message;
      setTimeout(loadCatalog, 2500);
    }
    paintStatus();
  }

  function paintStatus() {
    if (!active || document.hidden) return;
    const result = online ? lastResult : null;
    const dynamic = visible();
    if (rig) {
      if (!targetMarker) {
        targetMarker = new Mesh(new SphereGeometry(.065, 16, 12), new MeshBasicMaterial({color: "#ffd182"}));
        rig.world.add(targetMarker);
      }
      targetMarker.visible = dynamic && !!result?.target;
      if (targetMarker.visible) targetMarker.position.fromArray(result.target.xyz);
      rig.uav.visible = dynamic && !!pose;
      rig.trail.visible = dynamic && trail.length > 1;
      rig.plan.visible = dynamic && plan.length >= 6;
      rig.cloud.visible = dynamic && cloud.length > 0;
    }
    const blocked = wrongMap() || !sessionMatches();
    const floor = ugv?.floor;
    const mismatch = running && floor && (running.ugvMapId !== String(floor.mapId) ||
      running.floorId !== String(floor.floorId));
    follow(tether(blocked ? null : loadedMap, blocked ? null : result, mismatch ? null : ugv, config,
      running ? {...running,running:true} : selectedSite));
    inspection.poseChanged();
    byId("map-id").textContent = result?.mapId ?? "—";
    byId("map-identity").textContent = wantedMap || "—";
    byId("loc-status").textContent = offline ? "定位 · 离线预览"
      : !online ? "定位 · 等待连接" : result.aligned ? "定位 · 已对齐"
      : result.relocation === "LOCALIZED" ? "定位 · 等待地图 TF" : "定位 · 等待";
    byId("cloud-status").textContent = dynamic && cloudId
      ? "点云 · 实时 (" + (result.cloudCount ?? cloud.length / 3).toLocaleString("en-US") + " 点)" : "点云 · 等待";
    byId("plan-status").textContent = dynamic && planId
      ? "规划 · " + (pending ? "机头对齐候选" : "执行器当前轨迹") : "规划 · " + (result?.executor || "等待");
    byId("map-status").textContent = result?.mapError || (loadedMap ? (boardOnly ? "地图 · Orange Pi" : "地图 · 本机缓存") : mapError);
    const notice = byId("notice");
    notice.textContent = mapError || (catalog && !catalog.length ? "暂无本机地图，请先用 warehouse-monitor --sync 同步。"
      : wantedMap && !loadedMap ? "正在加载地图"
      : wrongMap() ? "所选版本与运行或定位地图不符，已隐藏实时叠加"
      : managed && !sessionMatches() ? "等待当前场地和车机定位核验"
      : focus.uncalibrated ? "当前地图未标定车图外参"
      : offline ? "" : !online ? "等待 Orange Pi"
      : !result.mapKey ? result.mapError || "等待定位地图"
      : !result.aligned ? "等待重定位对齐"
      : !pose ? "等待位姿" : "");
    notice.hidden = !notice.textContent;
    const showPose = dynamic && pose;
    byId("phase").textContent = !showPose ? (result?.localPosition ?
      "FAST-LIO · uav_odom · " + result.localPosition.map(v=>v.toFixed(2)).join(" / ") + " m" : "等待地图与定位对齐")
      : result.poseSource === "uav" ? "/uav/odom · " + (result.uav?.state || "等待") +
        (result.target ? (result.target.follow ? " · 随动目标" : " · 固定目标") : "")
      : result.poseSource === "navigation" ? "/uav_nav/odom"
          : "/fastlio/odom_world";
    const drift = dynamic && result?.dllComparison;
    byId("dll-comparison").hidden = !drift;
    if (drift) {
      byId("dll-state").textContent = drift.valid ? "TRACKING" : `不可用 · ${drift.state} · ${drift.reason}`;
      const signed = x => (x > 0 ? "+" : "") + x.toFixed(2);
      byId("dll-xy").textContent = drift.valid ? (100 * drift.horizontal_m).toFixed(2) : "—";
      byId("dll-z").textContent = drift.valid ? signed(100 * drift.dz_m) : "—";
      byId("dll-yaw").textContent = drift.valid ? signed(drift.yaw_deg) : "—";
    }
    redraw();
  }

  function watching() {
    return active && !offline && !document.hidden;
  }

  function pause() {
    inspection.setVisible(false);
    clearInterval(refreshTimer);
    clearTimeout(telemetryTimer);
    telemetryRequest?.abort();
    telemetryRequest = null;
    online = false;
    onTelemetry?.(null);
  }

  function resume() {
    if (!active || document.hidden) return;
    syncMap();
    inspection.setVisible(panel === "layers");
    paintStatus();
    clearInterval(refreshTimer);
    refreshTimer = setInterval(() => {
      // A quiet connection must not leave an old pose or a moving anchor on the map.
      if (online && performance.now() - lastResponse > 1500) {
        online = false;
        onTelemetry?.(null);
        paintStatus();
      } else if (!online && ugv?.online) paintStatus();
    }, 250);
    clearTimeout(telemetryTimer);
    void poll();
  }

  function consume(result) {
    lastResult = result;
    lastResponse = performance.now();
    online = true;
    if (boardOnly && wantedMap !== result.mapKey) syncMap();
    if (epoch !== result.epoch) {
      epoch = result.epoch;
      trail = [];
      plan = cloud = new Float32Array(0);
      trailId = planId = cloudId = 0;
    }
    const trailChanged = trailId !== result.trailId;
    const planChanged = planId !== result.planId;
    const cloudChanged = cloudId !== result.cloudId;
    if (trailChanged) {
      if (result.trailReset) trail = [];
      trail.push(...result.trail || []);
      if (trail.length > 4800) trail.splice(0, trail.length - 4800);
    }
    if (planChanged) plan = result.plan ? asFloats(result.plan) : new Float32Array(0);
    if (cloudChanged) cloud = result.cloud ? asFloats(result.cloud) : new Float32Array(0);
    trailId = result.trailId;
    planId = result.planId;
    cloudId = result.cloudId;
    pending = result.pending;
    pose = result.pose;
    if (pose) {
      pos.fromArray(pose, 1);
      orient.fromArray(pose, 4).normalize();
    }
    updateGeometry(trailChanged, planChanged, cloudChanged);
    paintStatus();
    onTelemetry?.(result);
  }

  async function poll() {
    if (!watching() || telemetryRequest) return;
    const controller = new AbortController();
    telemetryRequest = controller;
    const timer = setTimeout(() => controller.abort(), 950);
    try {
      const params = new URLSearchParams({ epoch, trail: trailId, plan: planId, cloud: cloudId });
      const response = await fetch("/telemetry?" + params, { signal: controller.signal });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const result = await response.json();
      if (telemetryRequest !== controller) return;
      if (result.offline) {
        offline = true;
        online = false;
        onTelemetry?.(null);
        paintStatus();
        return;
      }
      consume(result);
    } catch {
      if (telemetryRequest === controller && (performance.now() - lastResponse > 1050 || !lastResponse)) {
        online = false;
        onTelemetry?.(null);
        paintStatus();
      }
    } finally {
      clearTimeout(timer);
      if (telemetryRequest === controller) {
        telemetryRequest = null;
        if (watching()) telemetryTimer = setTimeout(poll, online ? 100 : 800);
      }
    }
  }

  document.addEventListener("visibilitychange", () => document.hidden ? pause() : resume());
  window.addEventListener("pagehide", pause);
  window.addEventListener("pageshow", resume);
  void loadCatalog();

  return {
    setVisible(value) {
      if (active === value) return;
      active = value;
      if (active) resume();
      else {
        if (byId("align").open) byId("align").close();
        pause();
      }
    },
    setUgv(value) {
      ugv = value;
      if (!ugv?.online) paintStatus();
    },
    setConfig(value) { config = value; paintStatus(); },
    setTask(task, data, stack) {
      selectedSite = data?.site;
      managed = stack?.profile === "ugv";
      session = stack?.session;
      running = managed && stack.online && stack.state === "ready" ? stack.site : null;
      byId("site-follow").hidden = document.documentElement.dataset.mode !== "online";
      byId("running-site").textContent = "运行场地 · "+(running?.title ||
        (managed ? "等待确认" : stack?.profile === "fixed" ? "固定系留" : stack?.online ? "未启动" : "未知"));
      returnSite.hidden = !running || followSite.checked;
      if (running && followSite.checked && requestedMap !== running.mapKey) selectMap(running.mapKey);
      const verified = !managed || (running && selectedSite?.cacheOk && running.revision === selectedSite.revision);
      routes.setTask(verified ? task : null, data);
      paintStatus();
    },
    preview(task, mapKey) {
      if (mapKey) browse(mapKey);
      routes.preview(task, mapKey);
    },
    selectMap: browse,
    showPanel,
  };
}
