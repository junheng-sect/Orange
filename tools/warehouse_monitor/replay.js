import {createReplayScene} from "./replay_scene.js";
import {decodeMap, mapNames} from "./map_layers.js";
import {library, request, reportError, pager, runTitle} from "./replay_library.js";
import {clock, sample, stepTime, poseStats, relative} from "./replay_time.mjs";

const el = id => document.getElementById(id);
const all = selector => [...document.querySelectorAll(selector)];
const seek = el("seek"), mapSelect = el("map");
let scene, data, job, phases, ticks, mapRequest;
let playing = false, raf, time = 0, last = 0, speed = 1;
const layers = Object.fromEntries(all("#overlays input").map(box => [box.dataset.layer, box.checked]));

function metrics(id, names, decimals) {
  const fields = names.map(label => {
    const div = document.createElement("div");
    const b = document.createElement("b");
    div.append(label,b);
    el(id).append(div);
    return b;
  });
  return values => fields.forEach((b, i) => {
    const text = Number.isFinite(values[i]) ? values[i].toFixed(decimals[i]) : "—";
    if (b.textContent !== text) b.textContent = text;
  });
}

const poseNames = ["X (m)", "Y (m)", "Z (m)", "航向 (°)", "速度 (m/s)"];
const airStats = metrics("air-values", poseNames, [3,3,3,1,2]);
const carStats = metrics("ground-values", poseNames, [3,3,3,1,2]);
const pairStats = metrics("relative", ["水平间距 (m)", "机车高度差 (m)", "端点间距 (m)", "与竖直方向夹角 (°)"], [3,3,3,1]);

function paint(t) {
  time = Math.min(data.duration, Math.max(0,t));
  const frame = {t:time};
  for (const key of ["drone","car","target","ends"]) frame[key] = sample(data[key], time);
  scene?.draw(frame, layers);
  seek.value = time;
  el("elapsed").textContent = clock(time);
  airStats(poseStats(data.drone, frame.drone));
  carStats(poseStats(data.car, frame.car));
  pairStats(relative(frame));
  for (const [id,key] of [["air-state","drone"], ["ground-state","car"]]) {
    const state = frame[key] ? data.frame : data[key].length ? "当前无采样" : "本包无位姿";
    if (el(id).textContent !== state) el(id).textContent = state;
  }
  const latest = name => {
    const rows = data.channels?.[name] || [];
    let l = 0, r = rows.length;
    while (l < r) {
      const m = (l + r) >> 1;
      if (rows[m][0] <= time) l = m + 1;
      else r = m;
    }
    return l && time - rows[l - 1][0] <= 1.5 ? rows[l - 1][1] : null;
  };
  const duty = latest("/winch/duty"), distance = latest("/winch/distance");
  const winch = latest("/winch/state");
  el("winch-replay").textContent = winch ? [winch, duty === -1 ? "写出失败" :
    duty == null ? "写出未知" : "DUTY " + duty, Number.isFinite(distance) ? distance.toFixed(2) + " m" : ""].join(" · ") : "";
  const phase = phases.find(e => e.t <= time);
  const text = phase ? phase.label.split(" · ").at(-1) : "无阶段记录";
  if (el("phase").textContent !== text) el("phase").textContent = el("phase-mini").textContent = text;
}

function pause() {
  playing = false;
  cancelAnimationFrame(raf);
  el("play").setAttribute("aria-label","播放");
  el("play-icon").setAttribute("d","M6 3 21 12 6 21z");
}

function tick(now) {
  const t = time + Math.max(0, now - last) / 1000 * speed;
  last = now;
  if (t >= data.duration && !el("loop").checked) {
    paint(data.duration);
    pause();
    return;
  }
  paint(t % data.duration);
  raf = requestAnimationFrame(tick);
}

function toggle() {
  if (playing) return pause();
  if (!data || data.duration <= 0) return;
  if (time >= data.duration) paint(0);
  last = performance.now();
  playing = true;
  el("play").setAttribute("aria-label","暂停");
  el("play-icon").setAttribute("d","M5 4h5v16H5zM14 4h5v16h-5z");
  raf = requestAnimationFrame(tick);
}

function jump(t) {
  pause();
  paint(t);
}

function step(direction) {
  jump(stepTime(ticks, time, direction, data.duration));
}
el("prev").onclick = () => step(-1);
el("next").onclick = () => step(1);
el("start").onclick = () => jump(0);
el("play").onclick = toggle;
seek.oninput = () => jump(Number(seek.value));
el("speed").onchange = e => { speed = Number(e.target.value); };
document.addEventListener("visibilitychange", () => { if (document.hidden) pause(); });
window.addEventListener("pagehide", pause);
document.addEventListener("keydown", e => {
  if (!data || e.ctrlKey || e.metaKey || e.altKey || document.querySelector("dialog[open]")) return;
  if (e.key === "Escape") return showDrawer(false);
  if (e.target.matches("select, input:not([type=range])")) return;
  if (![" ","ArrowLeft","ArrowRight"].includes(e.key)) return;
  e.preventDefault();
  if (e.key === " ") { if (!e.repeat) toggle(); }
  else step(e.key === "ArrowLeft" ? -1 : 1);
});

function showDrawer(open) {
  el("inspector").dataset.open = open;
  el("panel-open").setAttribute("aria-expanded", open);
  drawEvents();
}
el("panel-open").onclick = () => showDrawer(true);
el("panel-close").onclick = () => showDrawer(false);
for (const button of all("[data-panel]")) button.onclick = () => {
  for (const b of all("[data-panel]")) b.setAttribute("aria-pressed", b === button);
  for (const pane of all("[data-pane]")) pane.hidden = pane.dataset.pane !== button.dataset.panel;
  drawEvents();
};
for (const b of all("[data-view]")) b.onclick = () => {
  for (const other of all("[data-view]")) other.setAttribute("aria-pressed", b === other);
  scene?.setView(b.dataset.view);
};
for (const box of all("#overlays input")) box.onchange = () => {
  layers[box.dataset.layer] = box.checked;
  paint(time);
};

const eventPage = pager(el("events"), drawEvents);
function drawEvents(reset = false) {
  if (!data || el("events").hidden) return;
  const list = el("event-list");
  const count = Math.max(1, Math.floor(list.clientHeight / 36));
  const start = eventPage(data.events.length, count, reset);
  list.replaceChildren(...data.events.slice(start,start+count).map(event => {
    const b = document.createElement("button");
    const ts = document.createElement("time"), name = document.createElement("span");
    ts.textContent = clock(event.t);
    b.title = name.textContent = event.label;
    b.append(ts,name);
    b.onclick = () => { jump(event.t); showDrawer(false); };
    return b;
  }));
  if (!data.events.length) list.textContent = "录包内没有可用事件";
}
new ResizeObserver(() => drawEvents()).observe(el("event-list"));

function ruler() {
  if (!data) return;
  const bar = el("ruler");
  bar.replaceChildren();
  // Reserve space for actual airborne / landed events before labelling nearby commands.
  const used = [];
  const events = data.events.filter(e => e.kind !== "info")
    .sort((a,b) => Number(a.kind === "phase") - Number(b.kind === "phase") || a.t - b.t);
  for (const e of events) {
    const b = document.createElement("button");
    b.dataset.kind = e.kind;
    b.textContent = e.kind === "takeoff" ? "离地" : e.kind === "landing" ? "着地" : e.label.split(" · ").at(-1);
    b.title = clock(e.t) + " · " + e.label;
    b.onclick = () => jump(e.t);
    bar.append(b);
    const ratio = data.duration ? e.t / data.duration : 0;
    const x = ratio * bar.clientWidth, w = b.offsetWidth;
    const alignRight = x + w >= bar.clientWidth;
    const left = alignRight ? x - w : x;
    if (alignRight) b.dataset.edge = "end";
    if (left < -1 || used.some(([a,z]) => left+w+10 > a && left < z+10)) {
      b.remove();
      continue;
    }
    used.push([left,left+w]);
    b.style.left = ratio * 100 + "%";
  }
}
new ResizeObserver(ruler).observe(el("ruler"));

const detailsPage = pager(el("details"), details);
function details(reset = false) {
  if (!data || !el("details").open) return;
  const d = data;
  const lines = [...d.warnings,
    "主包 · " + d.name, "SHA-256 · " + d.sha,
    "实验 · " + (d.run || "未匹配归档，仅使用当前文件"),
    "点云地图 · " + (d.mapId || "无地图标识"),
    "地图版本 · " + (mapSelect.selectedOptions[0]?.text || "未选择"),
    "坐标系 · " + d.frame,
    "无人机 · " + (d.sources.drone || "无") + " · " + d.drone.length + " 帧",
    "小车 · " + (d.sources.car || "无") + " · " + d.car.length + " 帧",
    "位置差分估算速度，系留夹角取两端连线与竖直方向的夹角。连线仅为示意。",
    "固定航点 " + d.goals.length + " 个 · 动态目标 " + d.target.length + " 帧 · 系留端点 " + d.ends.length + " 帧",
  ];
  const n = Math.max(1,Math.min(9,Math.floor((innerHeight-174)/(innerWidth < 600 ? 98 : 66))));
  const start = detailsPage(lines.length, n, reset);
  el("detail-rows").replaceChildren(...lines.slice(start,start+n).map((value,i) => {
    const p = document.createElement("p");
    if (start+i < d.warnings.length) p.className = "warn";
    p.textContent = value;
    return p;
  }));
}
window.addEventListener("resize", () => details());
el("notes").onclick = () => {
  pause();
  el("details").showModal();
  details(true);
};

async function chooseMap(key) {
  mapRequest?.abort();
  const controller = mapRequest = new AbortController();
  const item = data.maps.find(m => m.key === key && !m.conflict);
  const status = el("verification");
  scene?.setMap(null);
  status.dataset.verified = false;
  mapSelect.value = item?.key || "";
  mapSelect.title = item?.title || "";
  if (!item) {
    status.textContent = data.frame !== "drone_map" ? "仅本地轨迹" :
      data.maps.some(m => !m.conflict) ? "仅轨迹 · 可选图" : "无匹配地图";
    return;
  }
  status.textContent = "读取中…";
  try {
    const bytes = await request("map?" + new URLSearchParams({job,key}), {signal:controller.signal}, true);
    if (mapRequest !== controller) return;
    scene?.setMap({...decodeMap(bytes, item.id), id:item.id, key});
    status.textContent = item.verified ? "地图已核验" : "地图版本未核验";
    status.dataset.verified = item.verified;
  } catch (e) {
    if (mapRequest !== controller) return;
    mapSelect.value = "";
    status.textContent = "仅显示轨迹";
    reportError("点云读取失败 · " + e.message);
  }
}
mapSelect.onchange = () => chooseMap(mapSelect.value);

async function loaded(result, token) {
  job = token;
  data = result;
  phases = data.events.filter(e => e.kind === "phase").reverse();
  ticks = data.drone.length ? data.drone : data.car;
  el("source").title = el("source").textContent = runTitle(data.run, data.name);
  el("home").hidden = true;
  el("player").hidden = false;
  el("notes").dataset.warning = Boolean(data.warnings.length);
  el("notes").textContent = data.warnings.length ? "提示 " + data.warnings.length : "数据来源";
  if (!scene) {
    try {
      scene = createReplayScene();
    } catch (e) {
      console.error(e);
      el("render-error").hidden = false;
      el("render-error").textContent = "无法初始化 WebGL 2，仍可查看时间轴和位姿。";
    }
  }
  scene?.setData(data);
  document.querySelector(data.car.length ? '[data-view="dual"]' : '[data-view="close"]').click();
  const choices = data.maps.map(m => {
    const title = m.title.replace(m.id, mapNames[m.id] || m.id);
    const item = new Option((m.conflict ? "冲突 · " : "") + title, m.key);
    item.title = m.title;
    item.disabled = m.conflict;
    return item;
  });
  mapSelect.replaceChildren(new Option("仅显示轨迹",""), ...choices);
  mapSelect.disabled = !choices.some(o => !o.disabled);
  el("duration").textContent = clock(data.duration);
  seek.max = data.duration;
  el("play").disabled = !(data.duration > 0);
  el("legend").querySelector(".air").hidden = !data.drone.length;
  el("legend").querySelector(".ground").hidden = !data.car.length;
  el("legend").querySelector(".cable").hidden = !data.ends.length;
  el("legend").querySelector(".reference").hidden = !(data.goals.length || data.target.length);
  el("event-list").replaceChildren();
  eventPage(0, 1, true);
  drawEvents(true);
  ruler();
  // Open paused at the first complete pose, leaving the full bag lead-in seekable.
  const first = Math.max(data.drone[0]?.[0] || 0, data.car[0]?.[0] || 0);
  paint(first < 1 ? first : ticks[0][0]);
  await chooseMap(data.mapKey);
}
library(pause, loaded);
