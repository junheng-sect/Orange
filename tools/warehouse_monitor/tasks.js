import { SCAN_SYNC, isTrack, trackConfirm, paintTrackHint, stampTrack } from "./tether_track.js";
import { ConeGeometry, Group, Mesh, MeshBasicMaterial, SphereGeometry, Vector3 } from "three";
import { CSS2DObject } from "three/addons/renderers/CSS2DRenderer.js";
import { wideLine } from "./scene_parts.js";

const byId = id => document.getElementById(id);
const terminal = new Set(["done", "failed", "cancelled", "expired"]);
const labels = {
  approach: "驶向起点", verify_start: "起点复核", queued: "等待上电", waiting_fcu: "等待启动", preparing: "定位与预检",
  wait_pilot: "等待遥控起飞", wait_offboard: "等待遥控切 OFFBOARD",
  wait_arm: "等待遥控解锁", running: "执行中", action_done: "动作结束，等待收尾",
  ev_interrupted: "外部里程计中断",
  stopping: "正在收尾", done: "已收尾", failed: "任务失败", cancelled: "已取消",
  expired: "任务已过期", delivered: "已送达板端",
  sending: "正在派发", unconfirmed: "回执未确认（不重发）",
};
const stateLevel = {
  approach: "warn", verify_start: "warn", done: "ok", action_done: "ok",
  failed: "bad", expired: "bad", ev_interrupted: "warn",
  cancelled: "warn", queued: "warn", waiting_fcu: "warn", stopping: "warn",
  running: "live", preparing: "live", wait_pilot: "live", wait_offboard: "live", wait_arm: "live", delivered: "live",
};
const purple = "#dabdff";
const up = new Vector3(0, 1, 0);
const MAX_DOM_LINES = 400;
const timeFormatter = new Intl.DateTimeFormat("zh-CN", {
  hour12: false, hour: "2-digit", minute: "2-digit", second: "2-digit",
});

function nowStamp() {
  return timeFormatter.format(new Date());
}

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
  return new Map([...task.stops].sort((a, b) => a.index - b.index).map(stop => {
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

function drawRelative(canvas, task) {
  const shelf = task.id === SCAN_SYNC;
  const side = task.points.every(p => p[1] === 0) && task.points.some(p => p[2] !== 0);
  const points = task.points.map(p => shelf ? [task.points[0][0] - p[0], p[2]] : [p[0], p[side ? 2 : 1]]);
  const width = 360, height = 112;
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext("2d");
  ctx.font = "13px sans-serif";
  const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
  const spanX = Math.max(...xs) - Math.min(...xs), spanY = Math.max(...ys) - Math.min(...ys);
  const centerX = (Math.max(...xs) + Math.min(...xs)) / 2;
  const centerY = (Math.max(...ys) + Math.min(...ys)) / 2;
  const scale = Math.min(260 / Math.max(.5, spanX), 62 / Math.max(.5, spanY));
  const projected = points.map(p => [width / 2 + (p[0] - centerX) * scale, 48 - (p[1] - centerY) * scale]);
  ctx.strokeStyle = purple;
  ctx.lineWidth = 2;
  ctx.beginPath();
  projected.forEach(([x, y], i) => i && (!shelf || i !== 2) ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
  ctx.stroke();
  projected.forEach(([x, y], i) => {
    ctx.fillStyle = i === 0 ? "#fff" : purple;
    ctx.beginPath();
    ctx.arc(x, y, i === 0 ? 5 : 3.5, 0, 2 * Math.PI);
    ctx.fill();
    if (shelf) {
      ctx.textAlign = i < 2 ? "right" : "left";
      ctx.fillText(`${i + 1} ${task.stops[i].name} ${task.points[i][2].toFixed(2)} m`, x + (i < 2 ? -12 : 12), y + 4);
    }
  });
  ctx.fillStyle = "#b7c9d7";
  if (shelf) {
    ctx.textAlign = "center";
    ctx.fillText("同步转场 →", width / 2, 30);
    ctx.fillText("货架正视图 · P1 左站 → P2 右站", width / 2, 102);
  } else {
    ctx.fillText(side ? "侧视 · 向右为前方 · 向上为升高" : "俯视 · 向右为机头前方", 12, 102);
  }
}

export function createTasks({ rig, focusRoute, redraw }) {
  const selector = byId("task-choice");
  const dialog = byId("task-auto-dialog");
  const logEl = byId("task-log");
  const bottomBtn = byId("task-log-bottom");
  const overlay = new Group();
  const scanOverlay = new Group();
  rig?.world.add(overlay, scanOverlay);
  let scanKey = "";
  let data = { maps: {}, tasks: [] };
  let requestedTask = new URLSearchParams(location.search).get("task");
  let map = null;
  let status = null;
  let stackStatus = null;
  let busy = false;
  let confirmation = null;
  let nextId = null;
  let requestSerial = 0;
  let timer;
  let autoFollow = true;
  let lastOnline = null;
  let currentLogTaskId = "";
  const lastBackendLogs = new Map();
  let lastFallbackByTask = new Map();

  const selected = () => data.tasks.find(task => task.id === selector.value);

  function ensureEmptyHint(text = "等待选择并确认预设任务…") {
    if (!logEl.querySelector(".log-line")) {
      const hint = document.createElement("div");
      hint.className = "log-empty";
      hint.textContent = text;
      logEl.replaceChildren(hint);
    }
  }

  function isNearBottom() {
    return logEl.scrollHeight - logEl.scrollTop - logEl.clientHeight <= 28;
  }

  function appendLogLines(items) {
    if (!items.length) return;
    const empty = logEl.querySelector(".log-empty");
    if (empty) empty.remove();
    const shouldScroll = autoFollow || isNearBottom();
    const fragment = document.createDocumentFragment();
    for (const item of items) {
      const row = document.createElement("div");
      row.className = "log-line";
      if (item.level) row.dataset.level = item.level;
      const stamp = document.createElement("span");
      stamp.className = "log-time";
      stamp.textContent = item.time || nowStamp();
      const text = document.createElement("span");
      text.className = "log-text";
      text.textContent = item.text;
      row.append(stamp, text);
      fragment.append(row);
    }
    logEl.append(fragment);
    while (logEl.children.length > MAX_DOM_LINES) logEl.firstElementChild.remove();
    if (shouldScroll) {
      autoFollow = true;
      logEl.scrollTop = logEl.scrollHeight;
      bottomBtn.hidden = true;
    } else {
      bottomBtn.hidden = false;
    }
  }

  function syncLogs(current, taskLabel, fallbackText, fallbackLevel) {
    if (!current) {
      ensureEmptyHint();
      return;
    }
    const id = current.id || "default";
    const toAppend = [];
    if (id !== currentLogTaskId) {
      currentLogTaskId = id;
      if (taskLabel) {
        toAppend.push({ time: nowStamp(), text: `── ${taskLabel} ──`, level: "phase" });
      }
    }
    const backendLogs = Array.isArray(status?.logs) ? status.logs : [];
    if (backendLogs.length) {
      const sigs = backendLogs.map(item => `${item.time}|${item.text}`);
      // A board acknowledgement can replace the desktop's pending line at the same index.
      const previous = lastBackendLogs.get(id);
      let start = sigs.length;
      while (start > 0 && !previous?.has(sigs[start - 1])) start--;
      for (let i = start; i < backendLogs.length; i++) {
        toAppend.push(backendLogs[i]);
      }
      lastBackendLogs.set(id, new Set(sigs));
      if (lastBackendLogs.size > 4) lastBackendLogs.delete(lastBackendLogs.keys().next().value);
    } else if (fallbackText) {
      const key = `${current.state}|${fallbackText}`;
      if (lastFallbackByTask.get(id) !== key) {
        lastFallbackByTask.set(id, key);
        toAppend.push({ time: nowStamp(), text: fallbackText, level: fallbackLevel });
      }
    }
    if (status?.board?.active && lastOnline !== null && lastOnline !== status.online) {
      toAppend.push({
        time: nowStamp(),
        text: status.online ? "板端连接已恢复" : "板端连接中断，等待重连…",
        level: status.online ? "ok" : "warn",
      });
    }
    if (status?.board?.active) lastOnline = status.online;
    else lastOnline = null;
    appendLogLines(toAppend);
  }

  function report(message = "") {
    const info = byId("task-error");
    info.hidden = !message;
    info.textContent = message;
    if (message) appendLogLines([{ time: nowStamp(), text: message, level: "error" }]);
  }

  function paintRoute(task, closes, stops) {
    for (const child of [...overlay.children]) {
      child.geometry?.dispose();
      child.material?.dispose();
      if (child.isCSS2DObject) child.element.remove();
      overlay.remove(child);
    }
    const shown = Boolean(rig && task?.fixed && matchesMap(task));
    document.querySelector(".task-key").hidden = !shown;
    if (shown) {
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
        const badge = index === 0 && closes ? "起/返"
          : stop?.badge || (index === 0 ? "起" : last ? "终" : "");
        if (badge) {
          const span = document.createElement("span");
          span.className = "task-waypoint";
          span.textContent = badge;
          const label = new CSS2DObject(span);
          label.center.set(.5, 1.3);
          label.position.fromArray(point);
          overlay.add(label);
        }
      }
    }
    redraw();
  }

  function paintDetails() {
    const task = selected();
    const closes = task ? closesRoute(task.points) : false;
    const stops = task ? stopLabels(task, closes) : new Map();
    byId("task-details").hidden = !task;
    byId("task-damper-row").hidden = task?.id !== "test_indoor3_5";
    const fields = byId("task-vertical");
    const paramSpec = task?.verticalParameters || task?.followParameters || null;
    byId("task-scan-row").hidden = !task?.scanSaveFramesOptions;
    fields.hidden = !paramSpec;
    if (fields.dataset.task !== (task?.id ?? "")) {
      fields.replaceChildren();
      fields.dataset.task = task?.id ?? "";
      if (task?.scanSaveFramesOptions) byId("task-scan-save").value = task.scanSaveFramesDefault;
    }
    if (!fields.hidden && !fields.childElementCount) {
      for (const [name, spec] of Object.entries(paramSpec)) {
        const row = document.createElement("div");
        const term = document.createElement("dt");
        const description = document.createElement("dd");
        const label = document.createElement("label");
        const input = document.createElement("input");
        input.id = "vertical-" + name;
        Object.assign(input, {type: "number", min: spec.min, max: spec.max ?? "",
          step: spec.integer ? "1" : "any", required: true, value: spec.default});
        label.htmlFor = input.id;
        label.textContent = spec.label + "（" + spec.unit + "）";
        term.append(label);
        description.append(input);
        row.append(term, description);
        fields.append(row);
      }
    }
    if (task) {
      byId("task-trigger").textContent = task.manual ? "全程遥控手飞"
        : task.automatic
        ? "地面遥控解锁后自动切 OFFBOARD 并起飞"
        : "遥控定点起飞，悬停后手动切 OFFBOARD";
      byId("task-route").textContent = task.route;
      byId("task-finish").textContent = task.finish;
      byId("task-focus").hidden = !task.fixed || !rig || !matchesMap(task);
      const diagram = byId("task-diagram");
      diagram.hidden = task.fixed || !task.points.length;
      if (!diagram.hidden) drawRelative(diagram, task);
      const stopList = byId("task-stops");
      stopList.hidden = !stops.size;
      stopList.replaceChildren(...Array.from(stops.values(), stop => {
        const li = document.createElement("li");
        li.textContent = stop.description;
        return li;
      }));
    }
    paintRoute(task, closes, stops);
    paintStatus();
  }

  function matchesMap(task) {
    if (task?.mapId === null) return true;
    return Boolean(map && task && task.mapId === map.id && (task.mapKey ?? data.maps[task.mapId]?.key) === map.key);
  }

  function populate() {
    const previous = selector.value;
    selector.length = 1;
    const available = data.tasks.filter(matchesMap);
    for (const task of available.reverse()) {
      selector.add(new Option(`${task.label} · ${task.title}`, task.id));
    }
    if (requestedTask && available.some(task => task.id === requestedTask)) {
      selector.value = requestedTask;
      requestedTask = null;
    } else {
      selector.value = previous;
    }
    if (selector.selectedIndex < 0) selector.selectedIndex = 0;
    const empty = byId("task-empty");
    const stale = !available.some(task => task.mapId !== null) && data.maps[map?.id] && data.maps[map.id].key !== map.key;
    empty.hidden = selector.length > 1 && !stale;
    empty.textContent = stale ? "地图任务需要同步对应版本，手飞融合可直接使用。"
      : map ? "这张地图没有预设任务。" : "先选择并加载地图。";
    selector.disabled = selector.length < 2;
    paintDetails();
  }

  function paintScan(active) {
    const scan = active?.scan;
    const route = active?.mapKey === map?.key ? scan?.route : null;
    const key = JSON.stringify(route || null);
    if (key === scanKey) return;
    scanKey = key;
    for (const item of [...scanOverlay.children]) {
      item.geometry?.dispose();
      item.material?.dispose();
      if (item.isCSS2DObject) item.element.remove();
      scanOverlay.remove(item);
    }
    if (route?.ids?.length && route.points.length === route.ids.length + 2) {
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

  function paintStatus() {
    const request = status?.request;
    const active = status?.board?.active;
    const current = active ?? request;
    const activeTask = data.tasks.find(t => t.id === active?.taskId);
    const label = paintTrackHint(status, stackStatus, matchesMap(activeTask) ? activeTask : null, busy, paintStatus);
    paintScan(active);
    const sel = selected();
    const reqProfile = sel?.attachProfile || "";
    const readyProfiles = status?.online && stackStatus?.online ? stackStatus.readyProfiles || [] : [];
    const baseReady = readyBase(sel);
    const anyBase = Object.values(stackStatus?.modules || {}).some(
      item => item.state === "RUNNING" || item.state === "DEGRADED");
    const banner = byId("task-base-banner");
    if (banner) {
      const showBanner = Boolean(anyBase || readyProfiles.length || sel?.attachOnly);
      banner.hidden = !showBanner;
      if (showBanner) {
        banner.dataset.ready = String(reqProfile ? baseReady : true);
        byId("task-base-text").textContent = reqProfile
          ? (baseReady ? `底座 ${reqProfile} 已就绪 · 附着派发` : `需底座 ${reqProfile} 就绪并匹配任务地图`)
          : "常驻底座运行中，整链任务需先停止底座";
      }
    }
    const checksBar = byId("task-checks-bar");
    const receipt = status?.board?.request;
    const activeChecks = active ? active.checks
      : (request ? (receipt?.id === request.id ? receipt.checks : null)
        : status?.board?.recent?.[0]?.checks);
    if (checksBar) {
      checksBar.hidden = !activeChecks;
      if (activeChecks) {
        const mapBadge = { ok: "通过", live: "进行中", recording: "录包中", pairing: "待配对", warn: "注意", bad: "异常", pending: "待命", na: "—" };
        for (const [elId, key, title] of [
          ["tcheck-configure", "configureRun", "装参"],
          ["tcheck-prewind", "prewind", "预收"],
          ["tcheck-carstop", "carStop", "停车"],
          ["tcheck-recording", "recording", "录包"],
        ]) {
          const item = activeChecks[key] || {};
          const el = byId(elId);
          el.dataset.state = item.state || "pending";
          el.title = item.detail || "";
          el.textContent = `${title}：${mapBadge[item.state] || item.state || "—"}`;
        }
      }
    }
    const blockedBase = (sel?.attachOnly || anyBase)
      && (!baseReady || !stackStatus?.canOperate);
    const outstanding = Boolean(active || (request && !terminal.has(request.state)));
    byId("task-confirm").disabled = busy || !status?.enabled || !sel
      || !matchesMap(sel) || outstanding || blockedBase;
    byId("task-confirm").textContent = status?.enabled === false
      ? "离线预览" : blockedBase ? "请检查底座状态" : (baseReady ? "附着底座，立即派发" : "确认任务，等待上电");

    const phaseEl = byId("task-phase");
    const labelEl = byId("task-active-label");
    const finishHint = byId("task-finish-hint");
    if (!current) {
      labelEl.textContent = "任务终端";
      phaseEl.textContent = status?.enabled === false ? "离线预览" : "待命";
      phaseEl.dataset.level = "";
      byId("task-cancel").hidden = true;
      byId("task-stop").hidden = true;
      finishHint.hidden = true;
      syncLogs(null, "", "", "info");
      return;
    }

    const task = data.tasks.find(item => item.id === current.taskId);
    const region = !task?.mapId ? "" : task.id.startsWith("test_indoor") || task.id.startsWith("tether_test") ? "室内 " : "室外 ";
    const taskLabel = task ? (task.mission ? task.title : `${region}${task.label} · ${task.title}`) : "当前任务";
    labelEl.textContent = taskLabel;
    const phaseText = (label || labels[current.state] || current.state)
      + (active && !status.online ? " · 连接中断" : "");
    phaseEl.textContent = phaseText;
    phaseEl.dataset.level = label || (active && !status.online) ? "warn" : (stateLevel[current.state] || "");

    const mode = status.online && active?.mode ? ` · 飞控 ${active.mode}` : "";
    let fallbackText = ((request?.state === "queued" && active?.id !== request.id)
      ? request.message : status?.board?.error ?? active?.message ?? request?.message ?? "") + mode;
    const scan = active?.scan;
    if (isTrack(current.taskId) && current.state === "wait_arm") {
      fallbackText = "起点复核以本趟实时提示为准";
    } else if (scan && current.state === "running") {
      const tag = scan.tagId != null ? ` · Tag ${scan.tagId}` : "";
      const order = scan.route?.ids?.length ? ` · 顺序 ${scan.route.ids.join(" → ")}` : "";
      fallbackText =
        `${scan.observation} · ${scan.phase}${tag} · 发现 ${scan.discovered} 张 · 成功 ${scan.success} · 失败 ${scan.failed}${order}${mode}`;
    }
    const fallbackLevel = stateLevel[current.state] === "bad" ? "error"
      : stateLevel[current.state] === "warn" ? "warn"
      : stateLevel[current.state] === "ok" ? "ok" : "info";
    syncLogs(current, taskLabel, `[${labels[current.state] ?? current.state}] ${fallbackText}`, fallbackLevel);

    byId("task-cancel").hidden = !(active ? active.canCancel : request?.state === "queued");
    const stop = byId("task-stop");
    const actionDone = active?.state === "action_done";
    stop.hidden = !actionDone && (!active?.canStop || !status.online);
    stop.disabled = busy || !status.online || !active?.canStop;
    byId("task-cancel").disabled = busy;
    finishHint.hidden = !actionDone;
    if (actionDone) {
      finishHint.textContent = !status.online
        ? "等待 Orange Pi 重连后再收尾。"
        : task?.mapId === null
          ? "着地上锁后点「结束任务并收尾」。"
        : !active.canStop
          ? "等待飞控确认着地并上锁。"
          : "关通道 6，确认封包后点「结束任务并收尾」。显示「已收尾」后再断电。";
    }
  }

  function accept(snapshot) {
    status = snapshot;
    paintStatus();
  }

  async function poll() {
    clearTimeout(timer);
    if (document.hidden) return;
    const serial = ++requestSerial;
    const sent = performance.now();
    try {
      const response = await fetch("/task");
      if (!response.ok) throw Error("读取任务状态失败");
      const snapshot = await response.json();
      try {
        const sRes = await fetch("/api/stack");
        const next = sRes.ok ? await sRes.json() : null;
        if (serial === requestSerial) stackStatus = next;
      } catch { if (serial === requestSerial) stackStatus = null; }
      if (serial === requestSerial) accept(stampTrack(snapshot, sent));
    } catch (error) {
      if (serial === requestSerial) {
        if (status) accept({ ...status, online: false });
        else report(error.message);
      }
    }
    if (serial === requestSerial) timer = setTimeout(poll, isTrack(status?.board?.active?.taskId) ? 500 : 1500);
  }

  async function action(verb, body) {
    if (busy) return;
    busy = true;
    requestSerial++;
    clearTimeout(timer);
    report();
    paintStatus();
    try {
      const response = await fetch(`/task/${verb}`, {
        method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
      });
      const result = await response.json();
      if (!response.ok) throw Error(result.error ?? "任务请求失败");
      accept(result);
      if (verb === "submit") {
        nextId = null;
        byId("task-damper").value = "";
      }
    } catch (error) {
      report(error.message);
    } finally {
      busy = false;
      paintStatus();
      void poll();
    }
  }

  function randomId() {
    return Array.from(crypto.getRandomValues(new Uint8Array(16)),
                      value => value.toString(16).padStart(2, "0")).join("");
  }

  function readyBase(task) {
    const profile = task?.attachProfile;
    const baseMap = stackStatus?.profileStates?.[profile]?.mapId;
    return Boolean(status?.online && stackStatus?.online && profile
      && stackStatus.readyProfiles?.includes(profile)
      && (!task.mapId || !baseMap || baseMap === task.mapId));
  }

  function payload(task, confirmAuto) {
    nextId ??= randomId();
    const body = { id: nextId, taskId: task.id, mapKey: task.mapId === null ? "" : map.key, confirmAuto };
    if (task.carTrack) body.trackId = task.carTrack.track_id;
    if (task.scanSaveFramesOptions) body.scanSaveFrames = byId("task-scan-save").value;
    const input = byId("task-damper");
    if (task.id === "test_indoor3_5" && input.value !== "") body.damperDeg = input.valueAsNumber;
    if (task.verticalParameters) {
      body.vertical = {};
      for (const name of Object.keys(task.verticalParameters)) {
        const field = byId("vertical-" + name);
        if (!field.reportValidity()) return null;
        body.vertical[name] = field.valueAsNumber;
      }
    }
    if (task.followParameters) {
      body.follow = {};
      for (const [name, spec] of Object.entries(task.followParameters)) {
        const field = byId("vertical-" + name);
        if (!field.reportValidity()) return null;
        body.follow[name] = spec.integer ? Math.trunc(field.valueAsNumber) : field.valueAsNumber;
      }
    }
    if (readyBase(task)) {
      body.attachBase = true;
    }
    return body;
  }

  logEl.addEventListener("scroll", () => {
    autoFollow = isNearBottom();
    bottomBtn.hidden = autoFollow;
  });
  bottomBtn.addEventListener("click", () => {
    autoFollow = true;
    logEl.scrollTop = logEl.scrollHeight;
    bottomBtn.hidden = true;
  });
  byId("task-log-clear").addEventListener("click", () => {
    logEl.replaceChildren();
    ensureEmptyHint("已清空当前日志，等待新输出…");
    autoFollow = true;
    bottomBtn.hidden = true;
  });

  byId("task-vertical").addEventListener("input", () => { nextId = null; });
  byId("task-scan-save").addEventListener("change", () => { nextId = null; });
  byId("task-damper").addEventListener("input", () => { nextId = null; });
  selector.addEventListener("change", () => {
    requestedTask = null;
    byId("task-damper").value = "";
    nextId = null;
    report();
    paintDetails();
  });
  byId("task-confirm").addEventListener("click", () => {
    const task = selected();
    if (!task) return;
    if (task.id === "test_indoor3_5" && !byId("task-damper").reportValidity()) return;
    const body = payload(task, task.automatic);
    if (!body) return;
    if (task.automatic) {
      confirmation = body;
      byId("task-delay").textContent = String(body.vertical?.delay ?? task.delay ?? 3);
      const summary = byId("task-vertical-confirm");
      summary.hidden = !body.vertical && !body.follow && !task.carTrack;
      if (task.carTrack) {
        summary.textContent = trackConfirm(task.id);
      } else if (body.vertical) {
        const prewind = task.id === "tether_test1" ? "保持小车静止，飞控上锁时绞盘会先预收。" : "";
        const distance = body.vertical.distance ?? 1;
        const follow = task.id === "tether_test2" ? `上锁预收，飞机先飞 ${distance} m，停稳后小车跟进 ${distance} m。确认停车并对准车顶后下降。` : "";
        summary.textContent = `${follow}${prewind}起飞高度 ${body.vertical.height} m，停稳后悬停 ${body.vertical.hover ?? task.hover} s，以 ${body.vertical.land_vel} m/s 降至近地下压阶段。`;
      } else if (body.follow) {
        summary.textContent = `附着底座连续跟随：起飞 ${body.follow.height} m，${body.follow.steps} 段 × ${body.follow.step_distance} m，悬停 ${body.follow.hover} s，降速 ${body.follow.land_vel} m/s。`;
      }
      dialog.returnValue = "cancel";
      dialog.showModal();
    } else {
      void action("submit", body);
    }
  });
  dialog.addEventListener("close", () => {
    if (dialog.returnValue === "confirm" && confirmation && confirmation.mapKey === map?.key
        && confirmation.taskId === selected()?.id && !byId("task-confirm").disabled
        && Boolean(confirmation.attachBase) === readyBase(selected())) {
      void action("submit", confirmation);
    }
    confirmation = null;
  });
  byId("task-cancel").addEventListener("click", () => {
    const id = status?.board?.active?.id ?? status?.request?.id;
    if (id) void action("cancel", { id });
  });
  byId("task-stop").addEventListener("click", () => {
    const id = status?.board?.active?.id;
    if (id) void action("stop", { id });
  });
  byId("task-focus").addEventListener("click", () => {
    const task = selected();
    if (task?.fixed) focusRoute(task.points);
  });
  document.addEventListener("visibilitychange", () => document.hidden ? paintStatus() : void poll());
  ensureEmptyHint();
  fetch("/tasks").then(response => {
    if (!response.ok) throw Error("任务目录不可用");
    return response.json();
  }).then(value => {
    data = value;
    populate();
    void poll();
  }).catch(error => report(error.message));

  return {
    setMap(value) {
      if (map?.key === value?.key) return;
      map = value;
      if (selected()?.mapId !== null) selector.value = "";
      nextId = null;
      report();
      populate();
    },
  };
}
