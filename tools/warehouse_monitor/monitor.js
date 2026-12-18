import { baseName, baseNotice } from "./base_names.js";
import { createScene } from "./scene.js";
import { createStack } from "./stack.js";
import { startCamera } from "./camera.js";
import { startScans } from "./scans.js";
import { startUavStatus } from "./uav-status.js";

const el = id => document.getElementById(id);
const mode = document.documentElement.dataset.mode;
const desktop = mode !== "board", online = mode === "online";
const views = { "/": "scene-view", "/stack": "stack-view", "/ugv": "ugv-view" };
const tabs = [...el("tabs").querySelectorAll("a")];
const drawer = el("winch-drawer");
const stops = [...document.querySelectorAll(".stop-ugv")];
let scene, stack, ugvUI, ugv, config, snapshot;
let devices = false, camera = false, path = "", noticeTimer;
let mapKey = "", lastTelemetry = null;

function chip(id, text, ready) {
  const target = el(id);
  if (target.textContent !== text) target.textContent = text;
  target.dataset.ready = ready == null ? "" : String(ready);
}

function updateUgv(value) {
  ugv = value;
  scene?.setUgv(ugv);
  const percent = Number.isFinite(ugv.battery) ? " " + ugv.battery + "%" : "";
  chip("ugv-chip", ugv.online ? "M65" + (percent || " 在线") : "M65 离线", ugv.online);
  for (const button of stops) button.disabled = !ugv.online;
}

function notify(text) {
  clearTimeout(noticeTimer);
  el("ugv-message").textContent = text;
  noticeTimer = setTimeout(() => { el("ugv-message").textContent = ""; }, 5000);
}

function canSwitchMap(status) {
  return snapshot?.task?.online && snapshot.task.board?.session === status?.session &&
    !snapshot.task.request && status?.online && status.state === "stopped" && !status.profile && !status.pending &&
    !status.active && performance.now() < status.expires;
}

async function checkMapSwitch() {
  const status = snapshot?.stack;
  if (!canSwitchMap(status)) return false;
  try {
    const sent = performance.now();
    const response = await fetch("/api/stack", {cache:"no-store"});
    if (!response.ok) return false;
    const current = await response.json();
    current.expires = sent + current.freshMs;
    return current.session === status.session && canSwitchMap(current) && canSwitchMap(snapshot?.stack);
  } catch { return false; }
}

async function connectDevices() {
  if (devices || !desktop) return;
  devices = true;
  el("connect-devices").hidden = true;
  window.consoleWinch?.start();
  try {
    const reply = await fetch("/api/tether/config");
    if (!reply.ok) throw Error("无法读取小车配置");
    config = await reply.json();
    scene?.setConfig(config);
    const override = new URLSearchParams(location.search).get("ws");
    if (override && !config.ugvWsUrls.includes(override)) throw Error("所选车端地址未配置");
    const urls = override ? [override] : config.ugvWsUrls;
    ugvUI = window.mountUgv(el("ugv-view"), urls, updateUgv, checkMapSwitch);
    ugvUI.setVisible(path === "/ugv");
    updateWinch();
    el("ugv-startup").hidden = true;
  } catch (error) {
    devices = false;
    chip("ugv-chip", "M65 未连接", false);
    el("ugv-startup").textContent = error.message;
    el("connect-devices").hidden = false;
    notify(error.message);
  }
}

function updateDevices({stack: status, task, catalog, summary, checks, canCancel, canStop}) {
  snapshot = {stack: status, task, catalog};
  const ready = status?.online && status.readyProfiles?.length;
  const active = status?.online && status.state !== "stopped";
  const up = status?.online || task?.online;
  chip("board-chip", online ? (up ? "板端在线" : "板端离线") : "离线预览", online ? Boolean(up) : null);
  chip("base-chip", ready ? "底座就绪" : active ? "底座未就绪" : status?.online ? "底座停用" : "底座未知",
    ready ? true : active ? false : null);
  el("base-chip").title = ready ? status.readyProfiles.map(baseName).join(" / ") : baseNotice(status?.error) || "在底座与任务中查看模块详情";
  el("current-trip").textContent = (task?.board?.active || task?.request)
    ? summary : "当前任务 · 待命";
  for (const lamp of el("trip-lamps").children) {
    const check = checks?.[lamp.dataset.check];
    lamp.dataset.state = check?.state || "pending";
    lamp.title = lamp.textContent + " · " + (check?.detail || "等待本趟回执");
    lamp.setAttribute("aria-label", lamp.title);
  }
  el("trip-cancel").hidden = !canCancel;
  el("trip-stop").hidden = !canStop;
  scene?.setTask(task, catalog, status);
  updateWinch();
}

function updateWinch() {
  const status = snapshot?.stack;
  const current = path === "/" ? lastTelemetry?.winch : status?.stackHealth?.winch;
  el("auto-warning").hidden = !current?.enabled;
  window.consoleWinch?.telemetry(current, status);
  ugvUI?.setMapLocked?.(!canSwitchMap(status));
  const data = snapshot?.catalog;
  const consistent = !status?.profile || (status.profile === "ugv" && status.siteRevision === data?.site?.revision);
  ugvUI?.setSiteTrack?.(consistent ? data?.tasks?.find(t => t.ugvTrack)?.ugvTrack ?? null : null);
  ugvUI?.setLocked?.(!status?.online || !!status.active || !!snapshot?.task?.board?.active ||
    status.state === "starting" || status.state === "stopping" ||
    (!status.profile && !!status.stackHealth?.uav) || (status.profile && !status.driveAllowed));
}

function openCamera() {
  if (!online) {
    el("camera-placeholder").textContent = "相机需要桌面在线监看";
    el("camera-mode").disabled = true;
    return;
  }
  if (camera) return;
  camera = true;
  startCamera();
  startScans();
}

function updateMap(key) {
  mapKey = key;
  if (path !== "/" || !desktop) return;
  const url = new URL(location.href);
  if (key) url.searchParams.set("map", key);
  else url.searchParams.delete("map");
  history.replaceState(history.state, "", url);
}

function toggleDrawer(open) {
  if (open) {
    ugvUI?.release();
    el("flight-status").open = false;
    window.consoleWinch?.start();
  } else window.consoleWinch?.release();
  drawer.hidden = !open;
  el("c-winch").setAttribute("aria-expanded", String(open));
  if (open) el("winch-close").focus();
  else if (drawer.contains(document.activeElement)) el("c-winch").focus();
}

function route() {
  const url = new URL(location.href);
  const previous = path;
  path = url.pathname in views ? url.pathname : "/";
  if (previous && previous !== path) {
    toggleDrawer(false);
    ugvUI?.release();
    for (const dialog of document.querySelectorAll("dialog[open]")) dialog.close("cancel");
  }
  el("flight-status").open = false;
  for (const [name, id] of Object.entries(views)) el(id).hidden = name !== path;
  for (const link of tabs) {
    if (link.pathname === path) {
      link.setAttribute("aria-current", "page");
      document.title = link.textContent + " · 空地控制台";
    } else link.removeAttribute("aria-current");
  }
  const inStack = path === "/stack";
  el("console").classList.toggle("show-stack", inStack);
  el(inStack ? "device-bar" : "activity").append(el("ugv-stop"));
  el(inStack ? "device-bar" : "activity").insertBefore(el("connect-devices"), el("ugv-stop"));
  el("trip-strip").hidden = inStack;
  el("ugv-stop").hidden = path === "/ugv";
  ugvUI?.setVisible(path === "/ugv");
  if (path === "/" && !scene) {
    scene = createScene({
      onCamera: openCamera, onMap: updateMap,
      onTelemetry(result) { lastTelemetry = result; updateWinch(); },
    });
    if (config) scene.setConfig(config);
    if (ugv) scene.setUgv(ugv);
    if (snapshot) scene.setTask(snapshot.task, snapshot.catalog, snapshot.stack);
  }
  scene?.setVisible(path === "/");
  if (path === "/") {
    const wanted = url.searchParams.get("map");
    if (wanted) {
      mapKey = wanted;
      scene.selectMap(wanted);
    }
    if (url.searchParams.has("panel")) scene.showPanel(url.searchParams.get("panel"));
  } else if (path === "/stack" && url.searchParams.has("task")) {
    stack?.select(url.searchParams.get("task"));
  }
}

function go(url) {
  if (url.href !== location.href) history.pushState(null, "", url);
  route();
}

if (desktop && location.protocol !== "file:") {
  const legacyTask = new URLSearchParams(location.search).get("task");
  if (legacyTask && location.pathname === "/") {
    history.replaceState(null, "", "/stack?" + new URLSearchParams({task: legacyTask}));
  }
  stack = createStack({
    onUpdate: updateDevices,
    onPreview(task, key) {
      const url = new URL("/", location.href);
      if (key) url.searchParams.set("map", key);
      go(url);
      scene.preview(task, key);
    },
  });
  el("trip-cancel").onclick = () => stack.cancel();
  el("trip-stop").onclick = () => stack.stop();
  if (online) {
    startUavStatus();
    void connectDevices();
  } else {
    el("flight-lamp").textContent = "离线";
    chip("ugv-chip", "M65 未连接");
    el("ugv-startup").textContent = "离线预览中。点击上方按钮连接小车。";
    el("connect-devices").hidden = false;
  }
  el("connect-devices").onclick = connectDevices;
  el("c-winch").onclick = () => toggleDrawer(drawer.hidden);
  el("winch-close").onclick = () => toggleDrawer(false);
  for (const button of stops) {
    const stop = () => {
      if (!ugv?.online) return;
      notify(ugvUI.stop() ? "已发小车停止指令，请核对停车状态" : "小车未连接，停止指令未发送");
    };
    button.onpointerdown = e => { if (e.isPrimary && e.button === 0) stop(); };
    button.onclick = e => { if (!e.detail) stop(); };
  }
  document.addEventListener("keydown", e => {
    if (e.key === "Escape" && !drawer.hidden) toggleDrawer(false);
  });
  document.addEventListener("click", e => {
    if (!el("flight-status").contains(e.target)) el("flight-status").open = false;
    const link = e.target.closest("a[data-route]");
    if (!link || e.defaultPrevented || e.button !== 0 || e.ctrlKey || e.metaKey || e.shiftKey || e.altKey) return;
    e.preventDefault();
    const url = new URL(link.href);
    if (url.pathname === "/" && mapKey) url.searchParams.set("map", mapKey);
    go(url);
  });
  window.addEventListener("popstate", route);
}
if (location.protocol === "file:") el("stack-view").hidden = false;
else route();
