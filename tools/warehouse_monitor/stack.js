import { baseDescription, baseName, baseNotice } from "./base_names.js";
import { TRACK, SCAN_SYNC, isTrack, trackConfirm, paintTrackMap, paintTrackHint, liveCar, stampCar, stampTrack, flightPncReady, pncSupports } from "./tether_track.js";
import { paintRecording, recordingView, paintRecorderModule } from "./recording.js";
import { createLogPages } from "./log_pages.js";
import { getMapCatalog } from "./map_layers.js";
import { createMissionForm, taskLabel, taskMapKey, isAttached } from "./mission_form.js";

const byId = id => document.getElementById(id);
const TERMINAL = new Set(["done", "failed", "cancelled", "expired"]);
const MODULE_ORDER = [
  "fusion", "reloc", "car_bridge", "recorder",
  "winch", "car_motion", "drone_gateway", "ego_planner", "camera_scan",
];

const TASK_LABELS = {
  approach: "驶向起点", verify_start: "起点复核",
  queued: "等待上电", waiting_fcu: "等待飞控", preparing: "准备与预检", ev_interrupted: "外部里程计中断",
  wait_pilot: "等待遥控起飞", wait_offboard: "等待切 OFFBOARD",
  wait_arm: "等待遥控解锁", running: "执行中", action_done: "动作结束",
  stopping: "正在退出本趟", done: "已完成", failed: "任务失败",
  cancelled: "已取消", expired: "已过期", delivered: "已送达板端",
  sending: "正在派发", unconfirmed: "回执未确认（不重发）",
};
const TASK_LEVEL = {
  approach: "warn", verify_start: "warn",
  done: "ok", action_done: "ok",
  failed: "bad", expired: "bad", ev_interrupted: "warn", unconfirmed: "warn",
  cancelled: "warn", queued: "warn", waiting_fcu: "warn", stopping: "warn",
  running: "live", preparing: "live", wait_pilot: "live", wait_offboard: "live", wait_arm: "live", delivered: "live",
};
const PROFILE_STATE_META = {
  ready: { text: "全部就绪", level: "ok" },
  waiting: { text: "等待遥测", level: "warn" },
  partial: { text: "部分运行", level: "warn" },
  conflict: { text: "工况冲突", level: "bad" },
  stopped: { text: "未启动", level: "" },
};
const CHECK_BADGE = {
  ok: "通过", live: "进行中", recording: "录包中", pairing: "待配对",
  warn: "注意", bad: "异常", pending: "待命", na: "不适用",
};
const JOB_BADGE = {
  running: { text: "底座操作中", level: "live" },
  done: { text: "底座操作完成", level: "ok" },
  blocked: { text: "守卫已拦截", level: "bad" },
  failed: { text: "底座操作失败", level: "bad" },
};

const offline = document.documentElement.dataset.mode === "offline";
let maps = [];
let stackFresh = false;
let taskFresh = false;
let form, onUpdate;
let stackSnap = null;
let taskSnap = null;
let catalogData = { maps: {}, tasks: [] };
let stackBusy = false;
let missionBusy = false;
let nextRequestId = null;
let submittingTripId = null;
let pendingConfirm = null;
let pollTimer = null;
let pollSerial = 0;
let stackRevision = 0;
let taskRevision = 0;
let stackLog, missionLog;
let historyPage = 0;
let renderedStackLogs = "";
let renderedMissionLogs = "";

function randomId() {
  return Array.from(crypto.getRandomValues(new Uint8Array(16)), v => v.toString(16).padStart(2, "0")).join("");
}

function selectedProfileId() {
  return byId("profile-select").value;
}

function formatParamsSummary(params) {
  if (!params || typeof params !== "object") return "默认参数";
  const parts = [];
  if (params.damperDeg != null) parts.push("硬度=" + params.damperDeg);
  if (params.delay != null) parts.push("倒计时=" + params.delay + "s");
  if (params.height != null) parts.push(`H=${params.height}m`);
  if (params.distance != null) parts.push(`D=${params.distance}m`);
  if (params.step_distance != null) parts.push(`步距=${params.step_distance}m`);
  if (params.steps != null) parts.push(`${params.steps}段`);
  if (params.hover != null) parts.push(`悬停=${params.hover}s`);
  if (params.low_z != null) parts.push(`底Z=${params.low_z}m`);
  if (params.hold != null) parts.push(`点停=${params.hold}s`);
  if (params.land_vel != null) parts.push(`V=${params.land_vel}`);
  if (params.pncMode) parts.push(pncLabel(params.pncMode));
  if (params.scanSaveFrames != null) parts.push(`存图=${params.scanSaveFrames}`);
  if (params.carMode != null) parts.push(params.carMode === "path" ? "直线路径 0.15 m/s" : "单点导航 厂家自动速度");
  if (params.skipPrewind) parts.push("跳过预收");
  return parts.join(" · ") || "默认参数";
}

function populateProfiles() {
  const select = byId("profile-select");
  const available = stackSnap?.profiles || [];
  if (!available.length) return;
  const scanBase = available.find(profile => profile.id === "tether_scan_base");
  const profiles = scanBase ? [scanBase, ...available.filter(profile => profile !== scanBase)] : available;
  const existing = [...select.options].map(o => o.value).join(",");
  const wanted = profiles.map(p => p.id).join(",");
  if (existing !== wanted) {
    const prev = select.value;
    select.replaceChildren();
    for (const p of profiles) {
      select.add(new Option(baseName(p.id), p.id));
    }
    select.value = profiles.some(p => p.id === prev) ? prev : profiles[0].id;
  }
}

let pncBackend = "orange", pncSource = "";
function selectedPnc() {
  if (pncBackend === "vendor") return "vendor";
  const sensor = byId("pnc-mode").value;
  return byId("pnc-role").value === "car" ? (sensor === "lower" ? "car_lower" : "car") : sensor;
}

function currentPnc(pnc) {
  if (!pnc) return null;
  return pnc.owned ? (pnc.mode || "unknown") : (pnc.backend === "vendor" ? "vendor" : "off");
}

function pncLabel(mode) {
  return ({lower:"载机激光＋下深度", car_lower:"空车激光＋下深度", laser:"载机监护纯激光",
    car:"空车监护纯激光", full:"历史双深度", vendor:"厂商 PNC"})[mode] || "模式待复核";
}

function pncStatus(car) {
  const pnc = car?.pnc;
  if (!pnc) return "等待 M65 运动控制状态";
  if (pnc.backend === "vendor" && !pnc.owned) return car.state === "MOVING" ? "厂商 PNC · 导航中" : "厂商 PNC · 接口已核验";
  if (!pnc.owned) return "控制器未准备";
  const phase = ["track_start", "scan_start"].includes(car.trackPhase) ? "厂商 PNC 归位"
    : car.pathBackend === "vendor" && car.state === "MOVING" ? "厂商 PNC 导航"
    : car.trackPhase === "track_lap" ? "OrangePNC 绕圈"
    : car.trackPhase === "scan_transfer" ? "OrangePNC 转场" : "OrangePNC";
  const reason = pnc.reason === "camera_scan" ? "等待下深度有效数据" : pnc.reason;
  return [phase, pncLabel(pnc.mode), pnc.held ? "遇障停等，请人工复核" :
    pnc.ready ? "就绪" : reason || pnc.state].filter(Boolean).join(" · ");
}

function paintPnc(profile, canOp) {
  const panel = byId("pnc-panel");
  panel.hidden = !profile?.modules.includes("car_motion");
  if (panel.hidden) { pncSource = ""; return; }
  const module = stackSnap.modules?.car_motion;
  const running = Boolean(module?.running);
  const car = stackFresh && running ? liveCar(stackSnap, taskSnap?.board?.active, performance.now()) : null;
  const actual = currentPnc(car?.pnc);
  const debug = profile.id === "debug_car_winch";
  const source = [stackSnap.boot, profile.id, running, actual].join("/");
  if (source !== pncSource && (actual || !running)) {
    pncSource = source;
    pncBackend = actual === "vendor" ? "vendor" : "orange";
    byId("pnc-role").value = debug || ["car_lower", "car"].includes(actual) ? "car" : "flight";
    byId("pnc-mode").value = ["laser", "car"].includes(actual) ? "laser" : "lower";
  }
  const stopped = Boolean(car?.stopped && car.stopConfirmed && !car.trackPhase && !car.leaseActive);
  const busy = !canOp || !taskFresh || (running && (!actual || !stopped));
  for (const name of ["orange", "vendor"]) {
    const button = byId("pnc-" + name);
    button.setAttribute("aria-pressed", String(name === pncBackend));
    button.disabled = busy;
  }
  for (const id of ["pnc-role", "pnc-mode"]) {
    byId(id).hidden = pncBackend === "vendor";
    byId(id).disabled = busy || (debug && id === "pnc-role");
  }
  const switcher = byId("pnc-prepare"), release = byId("pnc-release");
  const changed = actual !== selectedPnc();
  switcher.hidden = !running || actual === "unknown" || (!changed && actual !== "vendor");
  switcher.textContent = actual === "off" ? "准备控制器" : changed ? "切换控制器" : "重新核验";
  switcher.disabled = busy;
  release.hidden = !car?.pnc?.owned;
  release.disabled = busy;
  const status = byId("pnc-status");
  status.textContent = running ? pncStatus(car) : "启动底座时准备控制器，不发车";
  status.dataset.ready = String(Boolean(car?.pnc?.ready));
  status.dataset.idle = String(!running);
  if (busy || (running && changed && actual !== "off")) byId("btn-profile-up").disabled = true;
}

function confirmPnc(operation) {
  if (operation === "release") return window.confirm("确认任务结束、车辆停稳，释放本次 OrangePNC？");
  if (operation === "vendor") return window.confirm("确认停稳后选用厂商 PNC？将释放已有 OrangePNC，test6 和 test7 不能派发。");
  const ground = ["car_lower", "car"].includes(operation) ? "已移走无人机和拖缆" : "飞机已着地上锁";
  const laser = ["laser","car"].includes(operation) ? "下深度可以缺失，" : "";
  return window.confirm("准备 OrangePNC · " + pncLabel(operation) + "。确认" + ground +
    "、车辆停稳，" + laser + "已核对全高度净空、系留线及现场急停监护？本操作不发车。");
}

function paintStack() {
  populateProfiles();
  const online = Boolean(stackSnap?.online);
  const job = stackSnap?.job;
  const target = job?.target;
  const targetName = job?.action === "pnc" ? (target === "vendor" ? "厂商 PNC" : "OrangePNC") : target === "all" ? "全部底座" : stackSnap?.modules?.[target]?.label || baseName(target);
  const jobBadge = byId("stack-job-badge");
  if (job && JOB_BADGE[job.state]) {
    jobBadge.textContent = `${JOB_BADGE[job.state].text} · ${targetName}`;
    jobBadge.dataset.level = JOB_BADGE[job.state].level;
  } else {
    jobBadge.textContent = "底座空闲";
    jobBadge.dataset.level = "";
  }

  // Selected profile details
  const profileId = selectedProfileId();
  const profile = (stackSnap?.profiles || []).find(p => p.id === profileId);
  const pState = stackSnap?.profileStates?.[profileId];
  byId("profile-options-title").textContent = profile ? `${baseName(profileId)} · 高级设置` : "底座模块与启动选项";
  byId("advanced-description").textContent = byId("profile-desc").textContent = profile ? baseDescription(profile) : "";
  const moduleNames = profile?.modules.map(id => stackSnap.modules?.[id]?.label || id);
  byId("profile-modules-list").textContent = moduleNames?.join(" · ") || "";
  const pBadge = byId("profile-state-badge");
  const pMeta = PROFILE_STATE_META[pState?.state] || PROFILE_STATE_META.stopped;
  pBadge.textContent = pState?.state === "partial"
    ? `${pMeta.text} (${pState.runningCount}/${pState.totalCount})`
    : pMeta.text;
  pBadge.dataset.level = pMeta.level;

  const canOp = !offline && stackFresh && online && stackSnap.enabled && stackSnap.canOperate &&
    !stackBusy && !missionBusy && !hasOutstandingTask();
  byId("btn-profile-up").disabled = !canOp || !profile;
  paintPnc(profile, canOp);
  byId("btn-profile-down").disabled = !canOp || !profile || pState?.state === "stopped";
  const anyRunning = MODULE_ORDER.some(m => {
    const st = stackSnap?.modules?.[m]?.state;
    return st && st !== "STOPPED";
  });
  byId("btn-stack-down-all").disabled = !canOp || !anyRunning;

  for (const [btnId, mod] of [["btn-restart-ego", "ego_planner"], ["btn-restart-reloc", "reloc"]]) {
    const info = stackSnap?.modules?.[mod];
    const btn = byId(btnId);
    btn.disabled = !canOp || !info || info.state === "STOPPED";
  }

  // Alert banner (guard block / error / task lock)
  const alertEl = byId("stack-alert");
  let alertMsg = "";
  let alertLevel = "bad";
  if (stackSnap?.hasActiveTask) {
    alertMsg = "当前有飞行任务正在运行，底座启停与单模块重启已安全锁定。";
    alertLevel = "warn";
  } else if (job?.state === "blocked") {
    alertMsg = job.message || "安全守卫已拦截底座停机操作";
    alertLevel = "bad";
  } else if (job?.state === "failed") {
    alertMsg = job.message || "底座操作失败";
    alertLevel = "bad";
  } else if (stackSnap?.error) {
    alertMsg = stackSnap.error;
    alertLevel = "bad";
  } else if (pState?.state === "conflict") {
    alertMsg = pState.detail;
    alertLevel = "warn";
  }
  alertEl.hidden = !alertMsg;
  alertEl.textContent = baseNotice(alertMsg);
  alertEl.dataset.level = alertLevel;

  // Module status lamp grid
  const grid = byId("module-grid");
  const frag = document.createDocumentFragment();
  for (const modName of MODULE_ORDER) {
    const info = stackSnap?.modules?.[modName] || {
      name: modName, label: modName, lamp: "stopped", lampText: "已停止",
      detail: "未启动", pids: [], state: "STOPPED",
      restartable: modName === "ego_planner" || modName === "reloc",
      quickRestart: modName === "ego_planner" || modName === "reloc",
      fcuGuarded: false,
    };
    const card = document.createElement("article");
    card.className = "module-card";
    card.dataset.module = modName;
    card.dataset.lamp = info.lamp || "stopped";
    if (info.quickRestart) card.dataset.quick = "true";

    const head = document.createElement("button");
    head.type = "button";
    head.className = "module-head";
    head.title = [modName, info.detail, ...(info.pids || [])].filter(Boolean).join(" · ");
    const dot = document.createElement("span");
    dot.className = "lamp-dot";
    const title = document.createElement("span");
    title.className = "module-title";
    title.textContent = info.label || modName;
    const key = document.createElement("span");
    key.className = "module-key";
    key.textContent = modName;
    key.hidden = modName === title.textContent;
    title.title = modName;
    const lampText = document.createElement("span");
    lampText.className = "module-lamp-text";
    lampText.textContent = info.lampText || info.state;
    head.append(dot, title, key, lampText);
    if (modName === "recorder") paintRecorderModule(head, info, online);
    else head.onclick = () => showStatus(title.textContent, head.title);

    const detail = document.createElement("div");
    detail.className = "module-detail";
    detail.title = info.detail || "";
    detail.textContent = info.detail || "—";

    const foot = document.createElement("div");
    foot.className = "module-foot";
    const pid = document.createElement("span");
    pid.className = "pid-text";
    pid.textContent = info.pids?.length ? `PID ${info.pids.join(",")}` : "PID —";
    pid.title = pid.textContent;
    foot.append(pid);

    if (info.restartable) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "module-restart-btn" + (info.quickRestart ? " quick-btn" : "");
      btn.dataset.restartModule = modName;
      btn.textContent = "重启";
      btn.disabled = !canOp || info.state === "STOPPED";
      foot.append(btn);
    } else if (info.fcuGuarded) {
      const tag = document.createElement("span");
      tag.className = "module-guard-tag";
      tag.textContent = "飞控守卫";
      foot.append(tag);
    }
    card.append(head, detail, foot);
    frag.append(card);
  }
  grid.replaceChildren(frag);

  // Stack job logs
  const action = {up:"启动", down:"停止", restart:"重启", pnc:target === "release" ? "释放" : "准备"}[job?.action] || job?.action;
  byId("stack-term-label").title = byId("stack-term-label").textContent = job
    ? `底座终端 · ${action}${targetName}`
    : "底座操作终端";
  const logs = job?.logs || [];
  const sig = JSON.stringify(logs);
  if (sig !== renderedStackLogs) {
    renderedStackLogs = sig;
    // Localise the board's operation header without rewriting raw command output.
    const lines = logs.map(row => /^(启动底座|停止受管底座)/.test(row.text)
      ? {...row, text:baseNotice(row.text)} : row);
    stackLog.render(lines, "等待执行底座启停或单模块重启操作…");
  }
}

function paintCheckCard(id, data) {
  const card = byId(id);
  const state = data?.state || "pending";
  card.dataset.state = state;
  card.querySelector(".check-badge").textContent = CHECK_BADGE[state] || state;
  const text = data?.detail || "—";
  card.querySelector(".check-detail").textContent = text;
  card.title = text;
}

function paintHistory(recent) {
  const tbody = byId("trip-history-body");
  const all = Array.isArray(recent) ? recent : [];
  const pageSize = innerWidth < 680 ? 2 : Math.max(1, Math.min(6, Math.floor((innerHeight - 220) / 100)));
  const pages = Math.max(1, Math.ceil(all.length / pageSize));
  historyPage = Math.min(historyPage, pages - 1);
  const items = all.slice(historyPage * pageSize, (historyPage + 1) * pageSize);
  byId("history-count").textContent = all.length + " 趟";
  byId("history-prev").disabled = !historyPage;
  byId("history-next").disabled = historyPage + 1 >= pages;
  byId("history-page").textContent = (historyPage + 1) + " / " + pages;
  if (!items.length) {
    tbody.innerHTML = '<tr class="history-empty"><td colspan="4">尚无派发记录。</td></tr>';
    return;
  }
  const frag = document.createDocumentFragment();
  for (const item of items) {
    const tr = document.createElement("tr");
    const taskObj = (catalogData.tasks || []).find(t => t.id === item.taskId);
    const tdSeq = document.createElement("td");
    tdSeq.textContent = item.seq ? `#${item.seq}` : "—";

    const tdInfo = document.createElement("td");
    const strong = document.createElement("strong");
    strong.textContent = taskObj ? taskLabel(taskObj) : item.taskId;
    const sub = document.createElement("div");
    sub.className = "dim mono-line";
    sub.textContent = formatParamsSummary(item.params);
    tdInfo.append(strong, sub);

    const tdChecks = document.createElement("td");
    const wrap = document.createElement("div");
    wrap.className = "mini-badges";
    const checks = item.checks || {};
    for (const [k, shortName] of [
      ["configureRun", "装参"],
      ["prewind", "预收"],
      ["carStop", "停车"],
      ["recording", "录包"],
    ]) {
      const b = document.createElement("span");
      b.className = "mini-badge";
      const st = checks[k]?.state || "na";
      b.dataset.state = st;
      b.title = checks[k]?.detail || "";
      b.textContent = `${shortName}:${CHECK_BADGE[st] || st}`;
      wrap.append(b);
    }
    tdChecks.append(wrap);

    const tdRes = document.createElement("td");
    const pill = document.createElement("span");
    pill.className = "pill";
    pill.dataset.level = TASK_LEVEL[item.state] || "";
    pill.textContent = TASK_LABELS[item.state] || item.state || "—";
    pill.title = baseNotice(item.message) || "";
    tdRes.append(pill);

    tr.append(tdSeq, tdInfo, tdChecks, tdRes);
    frag.append(tr);
  }
  tbody.replaceChildren(frag);
}

function hasOutstandingTask() {
  const request = taskSnap?.request;
  return Boolean(taskSnap?.board?.active || (request && !TERMINAL.has(request.state)));
}

function cachedVersion(task) {
  const key = taskMapKey(task, catalogData);
  return maps?.find(m => m.id === task.mapId && m.key === key);
}

function admission(task) {
  if (!task) return [false, "未找到所选任务，请重新选择。"];
  if (offline || !taskSnap?.enabled || stackSnap?.enabled === false) {
    return [false, offline || taskSnap?.enabled === false ? "离线预览模式" : "等待读取任务状态…"];
  }
  if (task.mapId !== null) {
    const version = cachedVersion(task);
    if (!version || version.planning === false) return [false, "本机缺少匹配的地图版本，请同步后刷新。"];
  }
  if (!stackSnap || !stackFresh || !taskFresh) return [false, "等待刷新底座与任务状态…"];
  if (stackBusy || stackSnap.job?.state === "running") return [false, "请等待底座操作完成。"];
  if (stackSnap.hasActiveTask || hasOutstandingTask()) return [false, "已有任务在运行或等待派发。"];
  if (!isAttached(task)) {
    const running = Object.values(stackSnap.modules || {}).some(m => m.state === "RUNNING" || m.state === "DEGRADED");
    if (running || stackSnap.readyProfiles?.length) return [false, "请先停止常驻底座，再单独运行任务。"];
    if (stackSnap.online && !stackSnap.canOperate) return [false, "等待底座空闲。"];
    return [true, "独立运行 · 确认后等待上电，15 分钟内有效，可取消。"];
  }
  if (!stackSnap.online || !taskSnap.online) return [false, "等待板端在线，附着任务不会排队。"];
  const profile = task.attachProfile;
  const state = stackSnap.profileStates?.[profile];
  if (task.mapId && state?.mapId && state.mapId !== task.mapId) {
    return [false, `底座地图 ${state.mapId} 与任务地图不匹配。`, profile];
  }
  const scanReady = task.id === SCAN_SYNC && state?.scanTransferReady === true;
  if (!scanReady && !stackSnap.readyProfiles?.includes(profile)) {
    return [false, `需要「${baseName(profile)}」底座 · ${state?.detail || "尚未启动"}`, profile];
  }
  if (!stackSnap.canOperate) return [false, "等待底座空闲。"];
  if (isTrack(task.id)) {
    const pnc = stackSnap.modules?.car_motion?.ros?.pnc;
    if (pnc?.owned && !byId("pnc-panel").hidden && selectedPnc() !== pnc.mode) {
      return [false, "控制器选择尚未生效，请先切换或选回当前模式。"];
    }
    if (pnc?.backend === "vendor") return [false, "固定路线仅使用 OrangePNC，请在底座控制区切换。"];
    if (pnc?.owned && ["car_lower", "car"].includes(pnc.mode)) return [false, "当前是空车会话，请在底座控制区切换到载机模式。"];
    if (task.id === SCAN_SYNC && pnc?.owned && !pncSupports(pnc, task.carTrack.track_id)) {
      return [false, "当前 OrangePNC 会话不支持本版 test7，请在地面核对控制器版本和路线。"];
    }
    if (!flightPncReady(pnc, task.carTrack.track_id)) return [false,
      pnc?.owned && pnc.reason ? "载机 OrangePNC 未就绪 · " + pnc.reason : "请在地面选择载机模式并准备本版 OrangePNC。"];
  }
  if (scanReady || state?.optional?.includes("recorder")) {
    return [true, `「${baseName(profile)}」飞行模块已就绪，录包未确认`];
  }
  return [true, `「${baseName(profile)}」底座已就绪`];
}

function canCancel() {
  const active = taskSnap?.board?.active;
  return Boolean(!missionBusy && taskFresh && !offline && taskSnap?.enabled &&
    (active ? taskSnap.online && active.canCancel : taskSnap.request?.state === "queued"));
}

function canStop() {
  return Boolean(!missionBusy && taskFresh && !offline && taskSnap?.enabled &&
    taskSnap.online && taskSnap.board?.active?.canStop);
}

function paintMission() {
  const task = form.selected();
  const [ready, explanation, profile] = admission(task);
  byId("base-gate").dataset.ready = String(ready);
  byId("base-gate-text").textContent = explanation;
  const gateBtn = byId("btn-select-profile");
  gateBtn.hidden = !profile || selectedProfileId() === profile;
  gateBtn.dataset.profile = profile || "";
  const brief = byId("mission-brief");
  brief.textContent = task?.route || "";
  brief.title = brief.textContent;
  const outcome = byId("mission-outcome");
  outcome.textContent = task?.finish ? "结束 · " + task.finish : "";
  outcome.title = outcome.textContent;
  byId("mission-preview").disabled = !task || !cachedVersion(task);
  const dispatchBtn = byId("btn-mission-dispatch");
  dispatchBtn.disabled = missionBusy || !ready;
  dispatchBtn.textContent = offline || taskSnap?.enabled === false ? "离线预览"
    : hasOutstandingTask() ? "任务进行中…" : isAttached(task) ? "派发本趟任务（附着底座）" : "确认任务，等待上电";

  const request = taskSnap?.request;
  const active = taskSnap?.board?.active;
  const recent = taskSnap?.board?.recent || [];
  const track = catalogData.tasks.find(t => t.id === active?.taskId);
  const now = performance.now();
  const car = stackFresh ? liveCar(stackSnap, active, now) : null;
  if (isTrack(active?.taskId) && !car && !byId("pnc-panel").hidden) {
    byId("pnc-status").textContent = "等待 M65 运动控制状态";
    byId("pnc-status").dataset.ready = "false";
  }
  const trackLabel = paintTrackHint(taskSnap, stackSnap, track, car, now, missionBusy, paintMission);
  const shownTask = isTrack(active?.taskId) ? track : task;
  byId("mission-pnc").hidden = !isTrack(shownTask?.id);
  byId("mission-pnc").textContent = "原厂归位 · 固定路线仅用 OrangePNC · " + pncStatus(car);
  paintTrackMap(shownTask?.carTrack, car || {mapId: stackSnap?.modules?.car_motion?.ros?.mapId});
  byId("mission-details-open").textContent = byId("track-map").hidden ? "任务详情"
    : shownTask.id === TRACK ? "跑道详情" : "扫码路线";
  const nextSeq = recent.reduce((acc, item) => Math.max(acc, Number(item.seq || 0)), 0) + 1;
  byId("mission-next-seq").textContent = `下一趟编号 #${nextSeq}`;
  const current = active || request;
  const definition = catalogData.tasks.find(t => t.id === current?.taskId);
  const phase = byId("mission-phase");
  const label = definition ? taskLabel(definition) : current?.taskId;
  const seq = current?.seq ? " #" + current.seq : "";
  const disconnected = active && !taskSnap.online;
  phase.textContent = !current ? (offline || taskSnap?.enabled === false ? "离线预览" : "待命")
    : (trackLabel || TASK_LABELS[current.state] || current.state) + (disconnected ? " · 连接中断" : "");
  phase.dataset.level = trackLabel || disconnected ? "warn" : TASK_LEVEL[current?.state] || "";
  const summary = current ? `${label}${seq} · ${phase.textContent}` : phase.textContent;
  const title = definition && !definition.mission ? `${label} · ${definition.title}` : label;
  const activeLabel = byId("mission-active-label");
  activeLabel.title = activeLabel.textContent = current ? title + seq : "任务终端";

  const cancelBtn = byId("btn-mission-cancel");
  cancelBtn.hidden = !(active ? active.canCancel : request?.state === "queued");
  cancelBtn.disabled = !canCancel();
  const stopBtn = byId("btn-mission-stop");
  stopBtn.hidden = !(active?.canStop || active?.state === "action_done");
  stopBtn.disabled = !canStop();
  stopBtn.textContent = active?.attachBase ? "结束本趟（保留底座）" : "结束任务并收尾";
  const hint = byId("mission-finish-hint");
  hint.hidden = active?.state !== "action_done";
  hint.textContent = disconnected ? "等待 Orange Pi 重连后再收尾。"
    : !active?.canStop ? "等待飞控确认着地并上锁。"
    : definition?.mapId === null && !active.attachBase ? "着地上锁后可结束任务。"
    : "确认通道 6 已关闭、录包已封口，再结束本趟。";

  // Never use a previous trip's positive checks while the next request is in flight.
  const receipt = taskSnap?.board?.request;
  const tripId = submittingTripId ?? current?.id;
  const trip = active || (tripId ? (receipt?.id === tripId ? receipt : recent.find(r => r.id === tripId)) : recent[0]);
  const checks = {...trip?.checks};
  checks.recording = recordingView(checks.recording, taskSnap?.online);
  paintRecording(byId("check-recording"), checks.recording, trip?.id);
  paintRecording(document.querySelector('#trip-lamps [data-check="recording"]'), checks.recording, trip?.id);
  const tripDef = catalogData.tasks.find(t => t.id === trip?.taskId);
  const standalone = trip?.attachBase === false || (!trip && !submittingTripId && request && !request.attachBase);
  const seqTag = trip?.seq ? `#${trip.seq} ` : "";
  byId("checks-trip-tag").title = byId("checks-trip-tag").textContent = trip
    ? `${seqTag}${tripDef ? taskLabel(tripDef) : trip.taskId} · ${formatParamsSummary(trip.params || trip.vertical || trip.follow)}`
    : submittingTripId ? "等待本趟回执" : "等待派发";
  for (const [id, key, detail] of [
    ["configure", "configureRun", "等待网关地面装参回读"],
    ["prewind", "prewind", "等待绞盘串行预收"],
    ["carstop", "carStop", "等待 M65 停车复核状态"],
    ["recording", "recording", "等待录包会话切换"],
  ]) {
    checks[key] ??= standalone ? {state: "na", detail: "独立任务"} : {state: "pending", detail};
    paintCheckCard("check-" + id, checks[key]);
  }

  const logs = taskSnap?.logs || [];
  // Only the expiring banner may display the live authorization, even if
  // the receipt has no log lines yet.
  const emptyLog = isTrack(current?.taskId) && current.state === "wait_arm"
    ? "起点复核以本趟实时提示为准" : baseNotice(current?.message) || "等待派发任务…";
  const sig = JSON.stringify([current?.id, emptyLog, logs]);
  if (sig !== renderedMissionLogs) {
    renderedMissionLogs = sig;
    missionLog.render(logs, emptyLog);
  }

  paintHistory(recent);
  onUpdate({ stack: stackSnap, task: taskSnap, catalog: catalogData, summary, checks: current ? checks : {},
             canCancel: canCancel(), canStop: canStop() });
}

function reportMissionError(msg = "") {
  const el = byId("mission-error");
  el.hidden = !msg;
  el.textContent = baseNotice(msg);
}

async function postJson(url, body) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || `请求失败（HTTP ${res.status}）`);
  return data;
}

async function runStackAction(endpoint, body) {
  if (offline || !stackFresh || stackBusy || missionBusy || !stackSnap?.canOperate || !stackSnap?.online || hasOutstandingTask()) return;
  stackBusy = true;
  paintStack();
  paintMission();
  try {
    stackSnap = await postJson(`/api/stack/${endpoint}`, body);
  } catch (err) {
    stackSnap = { ...(stackSnap || {}), error: err.message };
  } finally {
    stackRevision++;
    stackBusy = false;
    paintStack();
    paintMission();
    schedulePoll(400);
  }
}

function buildMissionPayload(task) {
  nextRequestId ??= randomId();
  const mapKey = taskMapKey(task, catalogData);
  const body = {
    id: nextRequestId,
    taskId: task.id,
    mapKey,
    confirmAuto: Boolean(task.automatic),
  };
  if (isAttached(task)) body.attachBase = true;
  if (task.carTrack) body.trackId = task.carTrack.track_id;
  if (isTrack(task.id)) body.pncMode = stackSnap.modules?.car_motion?.ros?.pnc?.mode;
  if (task.id === "test_indoor3_5") {
    const field = byId("mission-damper");
    if (!field.reportValidity()) return null;
    if (field.value !== "") body.damperDeg = field.valueAsNumber;
  }
  if (task.verticalParameters) {
    body.vertical = {};
    for (const name of Object.keys(task.verticalParameters)) {
      const input = byId("mparam-" + name);
      if (!input.reportValidity()) return null;
      body.vertical[name] = input.valueAsNumber;
    }
  }
  if (task.followParameters) {
    body.follow = {};
    for (const [name, spec] of Object.entries(task.followParameters)) {
      const input = byId("mparam-" + name);
      if (!input.reportValidity()) return null;
      body.follow[name] = spec.integer ? Math.trunc(input.valueAsNumber) : input.valueAsNumber;
    }
  }
  if (task.id === "handfly_winch") {
    body.skipPrewind = byId("opt-skip-prewind").checked;
  }
  if (task.scanSaveFramesOptions) {
    const mode = byId("opt-scan-save-frames").value;
    if (!task.scanSaveFramesOptions.includes(mode)) return null;
    body.scanSaveFrames = mode;
  }
  if (task.carModes) {
    const mode = byId("opt-car-mode").value;
    if (!task.carModes.includes(mode)) return null;
    body.carMode = mode;
  }
  return body;
}

async function runMissionAction(verb, body) {
  if (offline || missionBusy) return;
  missionBusy = true;
  if (verb === "submit") submittingTripId = body.id;
  reportMissionError("");
  paintStack();
  paintMission();
  try {
    taskSnap = await postJson(`/task/${verb}`, body);
    if (verb === "submit") {
      nextRequestId = null;
      byId("mission-damper").value = "";
    }
  } catch (err) {
    reportMissionError(err.message);
  } finally {
    taskRevision++;
    submittingTripId = null;
    missionBusy = false;
    paintStack();
    paintMission();
    schedulePoll(400);
  }
}

async function pollAll() {
  clearTimeout(pollTimer);
  if (document.hidden) return;
  const serial = ++pollSerial;
  const sent = performance.now();
  const stackAt = stackRevision;
  const taskAt = taskRevision;
  async function read(url) {
    const res = await fetch(url, {signal: AbortSignal.timeout(4500)});
    if (!res.ok) throw Error("读取板端状态失败");
    return res.json();
  }
  const [stackResult, taskResult] = await Promise.allSettled([read("/api/stack"), read("/task")]);
  if (serial !== pollSerial) return;
  if (!stackBusy && stackAt === stackRevision) {
    stackFresh = stackResult.status === "fulfilled";
    stackSnap = stackFresh ? stampCar(stackResult.value, sent)
      : (stackSnap && { ...stackSnap, online: false });
  }
  if (!missionBusy && taskAt === taskRevision) {
    taskFresh = taskResult.status === "fulfilled";
    taskSnap = taskFresh ? stampTrack(taskResult.value, sent)
      : (taskSnap && { ...taskSnap, online: false });
  }
  paintStack();
  paintMission();
  const fast = stackSnap?.job?.state === "running" || Boolean(taskSnap?.board?.active);
  schedulePoll(isTrack(taskSnap?.board?.active?.taskId)
    ? Math.max(0, 500 - (performance.now() - sent)) : fast ? 1000 : 1800);
}

function schedulePoll(delayMs) {
  clearTimeout(pollTimer);
  if (!document.hidden) pollTimer = setTimeout(pollAll, delayMs);
}

async function init() {
  if (location.protocol === "file:") return;
  const detail = byId("stack-startup-detail");
  // Status and permitted ground controls must survive a missing catalog or map.
  void pollAll();
  detail.textContent = "正在读取任务目录…";
  try {
    const [res, versions] = await Promise.all([fetch("/tasks"), getMapCatalog().catch(() => null)]);
    maps = versions;
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const catalog = await res.json();
    if (!Array.isArray(catalog?.tasks)) throw new Error("返回的任务目录格式无效");
    catalogData = catalog;
    form.load(catalogData);
  } catch (err) {
    detail.textContent = "读取任务目录失败：" + err.message;
    return;
  }
  byId("stack-startup").hidden = true;
  byId("stack-console").hidden = false;
}

function cancel() {
  if (!canCancel()) return;
  const id = taskSnap.board?.active?.id || taskSnap.request?.id;
  if (id) return runMissionAction("cancel", { id });
}

function stop() {
  if (!canStop()) return;
  const id = taskSnap.board.active.id;
  if (id) return runMissionAction("stop", { id });
}

function selectPane(name) {
  byId("stack-console").dataset.pane = name;
  for (const button of document.querySelectorAll(".stack-switch button")) {
    button.setAttribute("aria-pressed", String(button.id === "jump-" + name));
  }
}

function showStatus(label, text) {
  byId("status-label").textContent = label;
  byId("status-content").textContent = text;
  byId("status-detail").showModal();
}

function setupLayout() {
  if (new URLSearchParams(location.search).has("task")) selectPane("mission");
  for (const pane of ["base", "mission", "logs"]) {
    byId("jump-" + pane).onclick = () => selectPane(pane);
  }
  byId("mission-details").addEventListener("close", () => byId("track-inline").append(byId("track-map")));
  const redrawHistory = () => paintHistory(taskSnap?.board?.recent);
  byId("history-prev").onclick = () => { historyPage--; redrawHistory(); };
  byId("history-next").onclick = () => { historyPage++; redrawHistory(); };
  window.addEventListener("resize", redrawHistory);
  for (const button of document.querySelectorAll("#stack-console [data-sheet]")) {
    button.onclick = () => {
      if (button.id === "history-open") { historyPage = 0; redrawHistory(); }
      if (button.dataset.sheet === "mission-details") byId("track-expanded").append(byId("track-map"));
      byId(button.dataset.sheet).showModal();
    };
  }
  for (const close of document.querySelectorAll(".stack-sheet [data-close]")) {
    close.onclick = () => close.closest("dialog").close();
  }
  for (const input of byId("profile-options").querySelectorAll("input")) {
    input.onchange = () => {
      byId("advanced-state").textContent = [
        byId("opt-live-grid").checked && "仅实时栅格",
        byId("opt-no-car-bag").checked && "车包关闭",
      ].filter(Boolean).join(" · ");
    };
  }
  for (const card of byId("trip-checks").children) {
    if (card.id === "check-recording") continue;
    card.tabIndex = 0;
    card.setAttribute("role", "button");
    card.onclick = () => showStatus(card.querySelector("strong").textContent, card.title);
    card.onkeydown = e => {
      if (["Enter", " "].includes(e.key)) { e.preventDefault(); card.click(); }
    };
  }
}

// A single instance services all three views, even when the form is hidden.
export function createStack({ onUpdate: publish, onPreview }) {
  onUpdate = publish;
  stackLog = createLogPages(byId("stack-log"));
  missionLog = createLogPages(byId("mission-log"));
  setupLayout();
  form = createMissionForm({
    onPreview,
    onChange() {
      nextRequestId = null;
      pendingConfirm = null;
      reportMissionError("");
      paintMission();
    },
  });
  byId("profile-select").addEventListener("change", () => {
    paintStack();
    paintMission();
  });

  byId("btn-profile-up").addEventListener("click", () => {
    const profile = selectedProfileId();
    if (!profile) return;
    const options = {};
    if (byId("opt-live-grid").checked) options.liveGridOnly = true;
    if (byId("opt-no-car-bag").checked) options.noCarBag = true;
    if (!byId("pnc-panel").hidden) {
      const operation = selectedPnc();
      if (!confirmPnc(operation)) return;
      options.pncBackend = pncBackend;
      options.pncConfirmed = true;
      if (pncBackend === "orange") options.pncMode = operation;
    }
    void runStackAction("up", { profile, options });
  });

  byId("btn-profile-down").addEventListener("click", () => {
    const target = selectedProfileId();
    if (target) void runStackAction("down", { target });
  });

  byId("btn-stack-down-all").addEventListener("click", () => {
    void runStackAction("down", { target: "all" });
  });

  byId("base-panel").addEventListener("click", event => {
    const btn = event.target.closest("[data-restart-module]");
    if (!btn || btn.disabled) return;
    void runStackAction("restart", { module: btn.dataset.restartModule });
  });

  byId("stack-log-clear").addEventListener("click", () => {
    stackLog.clear();
  });

  byId("btn-select-profile").addEventListener("click", event => {
    const target = event.currentTarget.dataset.profile;
    if (target) {
      byId("profile-select").value = target;
      selectPane("base");
      paintStack();
      paintMission();
    }
  });

  const autoDialog = byId("mission-auto-dialog");
  const changePnc = () => {
    paintStack();
    paintMission();
  };
  for (const value of ["orange", "vendor"]) {
    byId("pnc-" + value).onclick = () => { pncBackend = value; changePnc(); };
  }
  byId("pnc-role").onchange = byId("pnc-mode").onchange = changePnc;
  function pncAction(operation) {
    const expected = currentPnc(stackSnap.modules?.car_motion?.ros?.pnc);
    if (!expected || !confirmPnc(operation)) return;
    void runStackAction("pnc", { operation, expected, confirmed: true });
  }
  byId("pnc-prepare").onclick = () => pncAction(selectedPnc());
  byId("pnc-release").onclick = () => pncAction("release");
  byId("btn-mission-dispatch").addEventListener("click", () => {
    const task = form.selected();
    if (missionBusy || !admission(task)[0]) return;
    const body = buildMissionPayload(task);
    if (!body) return;
    if (!task.automatic) {
      void runMissionAction("submit", body);
      return;
    }
    pendingConfirm = { body, boot: stackSnap.boot };
    byId("mission-confirm-mode").textContent = body.attachBase
      ? `使用「${baseName(task.attachProfile)}」底座，结束后底座保持运行。`
      : "独立运行，确认后等待上电，15 分钟内有效。";
    const details = [task.mission ? task.title : `${taskLabel(task)} · ${task.title}`];
    if (task.carTrack) details.push(trackConfirm(task.id), pncLabel(body.pncMode));
    if (body.pncMode === "laser") details.push("小车不要求下深度，请确认全高度净空、系留线和现场急停监护。");
    if (task.id === "tether_test1") details.push("保持小车静止，上锁后先预收");
    if (task.id === "tether_test2") {
      details.push(`飞机先飞 ${body.vertical.distance} m，小车跟进 ${body.vertical.distance} m`);
    }
    if (body.vertical) {
      const v = body.vertical;
      details.push(`起飞高度 ${v.height} m，悬停 ${v.hover ?? task.hover} s，降速 ${v.land_vel} m/s`);
      if (v.hold != null) details.push(`下排高度 ${v.low_z} m，停留 ${v.hold} s`);
    }
    if (task.fixedParameters || body.follow || body.scanSaveFrames) {
      details.push(formatParamsSummary({ ...task.fixedParameters, ...body.follow,
        scanSaveFrames: body.scanSaveFrames, carMode: body.carMode }));
    }
    byId("mission-confirm-summary").textContent = details.join(" · ");
    const checks = task.attachProfile ? "预检和预收通过、拨通道 6 录包" : "预检通过";
    byId("mission-confirm-safety").textContent =
      `保持飞机在 POSCTL 地面上锁，确认${checks}后再遥控解锁。解锁 ${body.vertical?.delay ?? task.delay ?? 3} 秒后自动切 OFFBOARD 并起飞。`;
    autoDialog.returnValue = "cancel";
    autoDialog.showModal();
  });

  autoDialog.addEventListener("close", () => {
    const pending = pendingConfirm;
    pendingConfirm = null;
    if (autoDialog.returnValue !== "confirm" || !pending) return;
    const task = form.selected();
    const body = pending.body;
    if (missionBusy || !admission(task)[0] || task.id !== body.taskId || nextRequestId !== body.id
        || body.trackId !== task.carTrack?.track_id
        || (isTrack(task.id) && body.pncMode !== stackSnap.modules?.car_motion?.ros?.pnc?.mode)
        || body.mapKey !== taskMapKey(task, catalogData) || Boolean(body.attachBase) !== isAttached(task)
        || (body.attachBase && pending.boot !== stackSnap.boot)) {
      reportMissionError("任务参数或运行条件已变化，请重新确认。");
      return;
    }
    void runMissionAction("submit", body);
  });

  byId("btn-mission-cancel").addEventListener("click", cancel);
  byId("btn-mission-stop").addEventListener("click", stop);

  byId("mission-log-clear").onclick = () => missionLog.clear();

  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      clearTimeout(pollTimer);
      pollSerial++;
      stackFresh = taskFresh = false;
      if (autoDialog.open) autoDialog.close("cancel");
      paintStack();
      paintMission();
    } else void pollAll();
  });

  void init();
  return { select(id) { form.select(id); selectPane("mission"); }, cancel, stop };
}
