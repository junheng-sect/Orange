import { TRACK, SCAN_SYNC, isTrack, trackConfirm, paintTrackMap, paintTrackHint, stampTrack } from "./tether_track.js";
import { startDroneStatus } from "./drone-status.js";

const byId = id => document.getElementById(id);
const TERMINAL = new Set(["done", "failed", "cancelled", "expired"]);
const ATTACH_TASK_ORDER = [SCAN_SYNC, TRACK, "tether_test5", "tether_test4", "tether_test3", "tether_test2", "tether_test1", "continuous_follow", "handfly_winch"];
const MODULE_ORDER = [
  "fusion", "reloc", "car_bridge", "recorder",
  "winch", "car_motion", "drone_gateway", "ego_planner", "camera_scan",
];

const TASK_LABELS = {
  approach: "驶向起点", verify_start: "起点复核", queued: "等待上电", waiting_fcu: "等待飞控", preparing: "装参预收与预检",
  wait_pilot: "等待遥控起飞", wait_offboard: "等待切 OFFBOARD",
  wait_arm: "等待遥控解锁", running: "执行中", action_done: "动作结束",
  stopping: "正在退出本趟", done: "已完成", failed: "任务失败",
  cancelled: "已取消", expired: "已过期", delivered: "已送达板端",
  sending: "正在派发", unconfirmed: "回执未确认（不重发）",
};
const TASK_LEVEL = {
  approach: "warn", verify_start: "warn", done: "ok", action_done: "ok",
  failed: "bad", expired: "bad",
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

const timeFmt = new Intl.DateTimeFormat("zh-CN", {
  hour12: false, hour: "2-digit", minute: "2-digit", second: "2-digit",
});
const nowStamp = () => timeFmt.format(new Date());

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
let autoFollowMission = true;
let renderedStackLogs = "";
let renderedMissionLogs = "";

function randomId() {
  return Array.from(crypto.getRandomValues(new Uint8Array(16)), v => v.toString(16).padStart(2, "0")).join("");
}

function attachTasks() {
  const map = new Map((catalogData.tasks || []).map(t => [t.id, t]));
  return ATTACH_TASK_ORDER.map(id => map.get(id)).filter(Boolean);
}

function selectedProfileId() {
  return byId("profile-select").value;
}

function selectedTask() {
  const id = byId("mission-choice").value;
  return (catalogData.tasks || []).find(t => t.id === id) || null;
}

function renderLogStream(container, entries, emptyText, keepBottomBtn) {
  if (!entries || !entries.length) {
    container.replaceChildren();
    const div = document.createElement("div");
    div.className = "log-empty";
    div.textContent = emptyText;
    container.append(div);
    if (keepBottomBtn) keepBottomBtn.hidden = true;
    return;
  }
  const nearBottom = container.scrollHeight - container.scrollTop - container.clientHeight <= 28;
  const shouldScroll = keepBottomBtn ? (autoFollowMission || nearBottom) : nearBottom || container.scrollTop === 0;
  const frag = document.createDocumentFragment();
  for (const item of entries.slice(-250)) {
    const row = document.createElement("div");
    row.className = "log-line";
    if (item.level) row.dataset.level = item.level;
    const t = document.createElement("span");
    t.className = "log-time";
    t.textContent = item.time || nowStamp();
    const msg = document.createElement("span");
    msg.className = "log-text";
    msg.textContent = item.text || "";
    row.append(t, msg);
    frag.append(row);
  }
  container.replaceChildren(frag);
  if (shouldScroll) {
    container.scrollTop = container.scrollHeight;
    if (keepBottomBtn) {
      autoFollowMission = true;
      keepBottomBtn.hidden = true;
    }
  } else if (keepBottomBtn) {
    keepBottomBtn.hidden = false;
  }
}

function formatParamsSummary(params) {
  if (!params || typeof params !== "object") return "默认参数";
  const parts = [];
  if (params.height != null) parts.push(`H=${params.height}m`);
  if (params.distance != null) parts.push(`D=${params.distance}m`);
  if (params.step_distance != null) parts.push(`步距=${params.step_distance}m`);
  if (params.steps != null) parts.push(`${params.steps}段`);
  if (params.hover != null) parts.push(`悬停=${params.hover}s`);
  if (params.low_z != null) parts.push(`底Z=${params.low_z}m`);
  if (params.hold != null) parts.push(`点停=${params.hold}s`);
  if (params.land_vel != null) parts.push(`V=${params.land_vel}`);
  if (params.scanSaveFrames != null) parts.push(`存图=${params.scanSaveFrames}`);
  if (params.carMode != null) parts.push(params.carMode === "path" ? "直线路径 0.15 m/s" : "单点导航 厂家自动速度");
  if (params.trackId) parts.push(params.trackId);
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
      const label = p.debug ? `[调试] ${p.id}` : p.id;
      select.add(new Option(label, p.id));
    }
    select.value = profiles.some(p => p.id === prev) ? prev : profiles[0].id;
  }
}

function paintStack() {
  populateProfiles();
  const online = Boolean(stackSnap?.online);
  const enabled = stackSnap?.enabled !== false;
  const conn = byId("connection");
  conn.dataset.online = String(online);
  conn.textContent = !enabled ? "离线预览" : online ? "Orange Pi 已连接" : "等待板端连接";

  const readyList = online ? stackSnap.readyProfiles || [] : [];
  byId("stack-active-profiles").textContent = "就绪底座 · " + (readyList.length ? readyList.join(" / ") : "无");
  byId("stack-ready-summary").textContent = !enabled
    ? "离线模式：仅供查看底座结构与参数"
    : readyList.length
      ? `底座已就绪：${readyList.join("、")}`
      : "尚未有完整就绪的底座 Profile";

  const job = stackSnap?.job;
  const jobBadge = byId("stack-job-badge");
  if (job && JOB_BADGE[job.state]) {
    jobBadge.textContent = `${JOB_BADGE[job.state].text} · ${job.target}`;
    jobBadge.dataset.level = JOB_BADGE[job.state].level;
  } else {
    jobBadge.textContent = "底座空闲";
    jobBadge.dataset.level = "";
  }

  // Selected profile details
  const profileId = selectedProfileId();
  const profile = (stackSnap?.profiles || []).find(p => p.id === profileId);
  const pState = stackSnap?.profileStates?.[profileId];
  byId("profile-desc").textContent = profile ? profile.description : "";
  byId("profile-modules-list").textContent = profile ? `包含模块：${profile.modules.join(" · ")}` : "";
  const pBadge = byId("profile-state-badge");
  const pMeta = PROFILE_STATE_META[pState?.state] || PROFILE_STATE_META.stopped;
  pBadge.textContent = pState?.state === "partial"
    ? `${pMeta.text} (${pState.runningCount}/${pState.totalCount})`
    : pMeta.text;
  pBadge.dataset.level = pMeta.level;

  const canOp = online && Boolean(stackSnap?.canOperate) && !stackBusy;
  byId("btn-profile-up").disabled = !canOp || !profile;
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
  alertEl.textContent = alertMsg;
  alertEl.dataset.level = alertLevel;

  // 8-module status lamp grid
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

    const head = document.createElement("div");
    head.className = "module-head";
    const dot = document.createElement("span");
    dot.className = "lamp-dot";
    const title = document.createElement("span");
    title.className = "module-title";
    title.textContent = info.label || modName;
    const key = document.createElement("span");
    key.className = "module-key";
    key.textContent = modName;
    const lampText = document.createElement("span");
    lampText.className = "module-lamp-text";
    lampText.textContent = info.lampText || info.state;
    head.append(dot, title, key, lampText);

    const detail = document.createElement("div");
    detail.className = "module-detail";
    detail.title = info.detail || "";
    detail.textContent = info.detail || "—";

    const foot = document.createElement("div");
    foot.className = "module-foot";
    const pid = document.createElement("span");
    pid.className = "pid-text";
    pid.textContent = info.pids?.length ? `PID ${info.pids.join(",")}` : "PID —";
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
  byId("stack-term-label").textContent = job
    ? `底座终端 · ${job.action} ${job.target}`
    : "底座操作终端";
  const logs = job?.logs || [];
  const sig = JSON.stringify(logs);
  if (sig !== renderedStackLogs) {
    renderedStackLogs = sig;
    renderLogStream(byId("stack-log"), logs, "等待执行底座启停或单模块重启操作…");
  }
}

function populateTasks() {
  const select = byId("mission-choice");
  const tasks = attachTasks();
  if (!tasks.length) return;
  const prev = select.value;
  const requested = new URLSearchParams(location.search).get("task");
  select.replaceChildren();
  for (const task of tasks) {
    select.add(new Option(`${task.label} · ${task.title}`, task.id));
  }
  if (requested && tasks.some(t => t.id === requested)) {
    select.value = requested;
  } else if (tasks.some(t => t.id === prev)) {
    select.value = prev;
  } else {
    select.value = tasks[0].id;
  }
  renderMissionForm();
}

function renderMissionForm() {
  const task = selectedTask();
  byId("mission-route").textContent = task?.route || "—";
  byId("mission-finish").textContent = task?.finish || "—";
  const paramsEl = byId("mission-params");
  const specs = task?.verticalParameters || task?.followParameters || null;
  byId("mission-handfly-opts").hidden = task?.id !== "handfly_winch";
  byId("mission-scan-opts").hidden = !task?.scanSaveFramesOptions;
  byId("mission-car-opts").hidden = !task?.carModes;
  if (paramsEl.dataset.task !== (task?.id || "")) {
    paramsEl.replaceChildren();
    paramsEl.dataset.task = task?.id || "";
    if (task?.carModes) byId("opt-car-mode").value = task.carModes[0];
    if (task?.scanSaveFramesOptions) {
      byId("opt-scan-save-frames").value = task.scanSaveFramesDefault;
    }
    if (specs) {
      for (const [name, spec] of Object.entries(specs)) {
        const box = document.createElement("div");
        box.className = "param-field";
        const label = document.createElement("label");
        const input = document.createElement("input");
        input.id = "mparam-" + name;
        Object.assign(input, {
          type: "number",
          min: spec.min,
          max: spec.max ?? "",
          step: spec.integer ? "1" : "any",
          required: true,
          value: spec.default,
        });
        label.htmlFor = input.id;
        label.textContent = `${spec.label}（${spec.unit}）`;
        box.append(label, input);
        paramsEl.append(box);
      }
    }
  }
  paintMission();
}

function paintCheckCard(id, data) {
  const card = byId(id);
  const state = data?.state || "pending";
  card.dataset.state = state;
  card.querySelector(".check-badge").textContent = CHECK_BADGE[state] || state;
  card.querySelector(".check-detail").textContent = data?.detail || "—";
}

function paintHistory(recent) {
  const tbody = byId("trip-history-body");
  const items = Array.isArray(recent) ? recent : [];
  byId("history-count").textContent = `${items.length} 趟`;
  if (!items.length) {
    tbody.innerHTML = '<tr class="history-empty"><td colspan="4">尚无派发记录；底座就绪后可连续派发多趟不同参数任务。</td></tr>';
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
    strong.textContent = taskObj ? taskObj.label : item.taskId;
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
    pill.title = item.message || "";
    tdRes.append(pill);

    tr.append(tdSeq, tdInfo, tdChecks, tdRes);
    frag.append(tr);
  }
  tbody.replaceChildren(frag);
}

function paintMission() {
  const task = selectedTask();
  const reqProfile = task?.attachProfile || "";
  const pState = stackSnap?.profileStates?.[reqProfile];
  const online = stackSnap?.online && taskSnap?.online;
  const wrongMap = Boolean(task?.mapId && pState?.mapId && pState.mapId !== task.mapId);
  const baseReady = Boolean(online && reqProfile && stackSnap?.readyProfiles?.includes(reqProfile) && !wrongMap);
  const gate = byId("base-gate");
  const gateBtn = byId("btn-select-profile");
  gate.dataset.ready = String(baseReady);
  if (!task) {
    byId("base-gate-text").textContent = "等待加载任务目录…";
    gateBtn.hidden = true;
  } else if (stackSnap?.enabled === false) {
    byId("base-gate-text").textContent = `离线预览模式（需要底座 ${reqProfile}）`;
    gateBtn.hidden = true;
  } else if (!online) {
    byId("base-gate-text").textContent = "等待板端在线状态；附着任务不会离线排队";
    gateBtn.hidden = true;
  } else if (isTrack(taskSnap?.board?.active?.taskId)) {
    byId("base-gate-text").textContent = "当前任务已附着底座 · 等待本趟完成";
    gateBtn.hidden = true;
  } else if (baseReady) {
    byId("base-gate-text").textContent = `底座 ${reqProfile} 已就绪，可连续派发多趟不同参数任务`;
    gateBtn.hidden = true;
  } else {
    const why = wrongMap ? `底座地图 ${pState.mapId} 与任务地图 ${task.mapId} 不匹配`
      : pState?.detail || "尚未启动";
    byId("base-gate-text").textContent = `需先就绪底座 ${reqProfile}（当前：${why}）`;
    gateBtn.hidden = selectedProfileId() === reqProfile;
    gateBtn.dataset.profile = reqProfile;
  }

  const request = taskSnap?.request;
  const active = taskSnap?.board?.active;
  const recent = taskSnap?.board?.recent || [];
  const tracking = isTrack(active?.taskId);
  const track = (catalogData.tasks || []).find(t => t.id === active?.taskId);
  const label = paintTrackHint(taskSnap, stackSnap, track, missionBusy, paintMission);
  const car = stackSnap?.modules?.car_motion?.ros;
  const poseCurrent = online && (!tracking || active.trackExpires > performance.now());
  paintTrackMap(tracking ? track?.carTrack : task?.carTrack, poseCurrent ? car : {mapId: car?.mapId});
  const outstanding = Boolean(active || (request && !TERMINAL.has(request.state)));
  const jobRunning = stackSnap?.job?.state === "running";

  const dispatchBtn = byId("btn-mission-dispatch");
  dispatchBtn.disabled = missionBusy || !taskSnap?.enabled || !task || !baseReady || !stackSnap?.canOperate || outstanding || jobRunning;
  dispatchBtn.textContent = taskSnap?.enabled === false
    ? "离线预览"
    : outstanding ? "本趟任务进行中…" : "派发本趟任务（附着底座）";
  const nextSeq = recent.reduce((acc, item) => Math.max(acc, Number(item.seq || 0)), 0) + 1;
  byId("mission-next-seq").textContent = `下一趟编号 #${nextSeq}`;

  // Current task summary
  const phaseEl = byId("mission-phase");
  const topSummary = byId("stack-task-summary");
  const activeLabel = byId("mission-active-label");
  if (!active && !request) {
    phaseEl.textContent = taskSnap?.enabled === false ? "离线预览" : "待命";
    phaseEl.dataset.level = "";
    topSummary.textContent = "当前任务 · 待命";
    activeLabel.textContent = "任务终端";
    byId("btn-mission-cancel").hidden = true;
    byId("btn-mission-stop").hidden = true;
    byId("mission-finish-hint").hidden = true;
  } else {
    const cur = active || request;
    const tObj = (catalogData.tasks || []).find(t => t.id === cur.taskId);
    const seqTxt = cur.seq ? ` #${cur.seq}` : "";
    const title = (tObj ? `${tObj.label} · ${tObj.title}` : cur.taskId) + seqTxt;
    activeLabel.textContent = title;
    const stateText = (label || TASK_LABELS[cur.state] || cur.state) + (active && !taskSnap.online ? " · 连接中断" : "");
    phaseEl.textContent = stateText;
    phaseEl.dataset.level = label || (active && !taskSnap.online) ? "warn" : (TASK_LEVEL[cur.state] || "");
    topSummary.textContent = `当前任务 · ${tObj?.label || cur.taskId}${seqTxt} · ${stateText}`;

    byId("btn-mission-cancel").hidden = !(active ? active.canCancel : request?.state === "queued");
    byId("btn-mission-cancel").disabled = missionBusy;
    const stopBtn = byId("btn-mission-stop");
    const showStop = Boolean(active && (active.canStop || active.state === "action_done"));
    stopBtn.hidden = !showStop;
    stopBtn.disabled = missionBusy || !taskSnap.online || !active?.canStop;

    const hint = byId("mission-finish-hint");
    if (active?.state === "action_done") {
      hint.hidden = false;
      hint.textContent = active.canStop
        ? "飞控已着地上锁；关通道 6 后可点「终止本趟（保留底座）」，自动任务完成后会自动释放。"
        : "等待飞控确认着地并上锁。";
    } else {
      hint.hidden = true;
    }
  }

  // 4 closure check cards
  const receipt = taskSnap?.board?.request;
  const tripId = submittingTripId ?? request?.id;
  const latestWithChecks = active
    || (tripId ? (receipt?.id === tripId ? receipt : recent.find(r => r.id === tripId))
      : recent.find(r => r.checks));
  if (latestWithChecks?.checks) {
    const tObj = (catalogData.tasks || []).find(t => t.id === latestWithChecks.taskId);
    const seqTag = latestWithChecks.seq ? `#${latestWithChecks.seq} ` : "";
    byId("checks-trip-tag").textContent = `${seqTag}${tObj ? tObj.label : latestWithChecks.taskId} · ${formatParamsSummary(latestWithChecks.params || latestWithChecks.vertical || latestWithChecks.follow)}`;
    paintCheckCard("check-configure", latestWithChecks.checks.configureRun);
    paintCheckCard("check-prewind", latestWithChecks.checks.prewind);
    paintCheckCard("check-carstop", latestWithChecks.checks.carStop);
    paintCheckCard("check-recording", latestWithChecks.checks.recording);
  } else {
    byId("checks-trip-tag").textContent = "等待派发";
    paintCheckCard("check-configure", { state: "pending", detail: "等待网关地面装参回读" });
    paintCheckCard("check-prewind", { state: "pending", detail: "等待绞盘串行预收" });
    paintCheckCard("check-carstop", { state: "pending", detail: "等待 M65 停车复核状态" });
    paintCheckCard("check-recording", { state: "pending", detail: "等待录包会话切换" });
  }

  // Mission logs
  const mLogs = taskSnap?.logs || [];
  const mSig = JSON.stringify(mLogs);
  if (mSig !== renderedMissionLogs) {
    renderedMissionLogs = mSig;
    renderLogStream(
      byId("mission-log"), mLogs,
      "底座就绪后选择任务与参数，点击「派发本趟任务」…",
      byId("mission-log-bottom"),
    );
  }

  paintHistory(recent);
}

function reportMissionError(msg = "") {
  const el = byId("mission-error");
  el.hidden = !msg;
  el.textContent = msg;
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
  if (stackBusy) return;
  stackBusy = true;
  paintStack();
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
  const mapKey = task.mapId === null ? "" : (catalogData.maps?.[task.mapId]?.key || "");
  const body = {
    id: nextRequestId,
    taskId: task.id,
    mapKey,
    confirmAuto: Boolean(task.automatic),
    attachBase: true,
  };
  if (task.carTrack) body.trackId = task.carTrack.track_id;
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
  if (missionBusy) return;
  missionBusy = true;
  if (verb === "submit") submittingTripId = body.id;
  reportMissionError("");
  paintMission();
  try {
    taskSnap = await postJson(`/task/${verb}`, body);
    if (verb === "submit") nextRequestId = null;
  } catch (err) {
    reportMissionError(err.message);
  } finally {
    taskRevision++;
    submittingTripId = null;
    missionBusy = false;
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
    const res = await fetch(url);
    if (!res.ok) throw Error("读取板端状态失败");
    return res.json();
  }
  const [stackResult, taskResult] = await Promise.allSettled([read("/api/stack"), read("/task")]);
  if (serial !== pollSerial) return;
  if (!stackBusy && stackAt === stackRevision) {
    stackSnap = stackResult.status === "fulfilled" ? stackResult.value
      : (stackSnap && { ...stackSnap, online: false });
  }
  if (!missionBusy && taskAt === taskRevision) {
    taskSnap = taskResult.status === "fulfilled" ? stampTrack(taskResult.value, sent)
      : (taskSnap && { ...taskSnap, online: false });
  }
  paintStack();
  paintMission();
  const fast = stackSnap?.job?.state === "running" || Boolean(taskSnap?.board?.active);
  schedulePoll(isTrack(taskSnap?.board?.active?.taskId) ? 500 : fast ? 1000 : 1800);
}

function schedulePoll(delayMs) {
  clearTimeout(pollTimer);
  if (!document.hidden) pollTimer = setTimeout(pollAll, delayMs);
}

// Event bindings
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
  renderedStackLogs = "__cleared__";
  renderLogStream(byId("stack-log"), [], "已清空显示，等待新的底座日志…");
});

byId("btn-select-profile").addEventListener("click", event => {
  const target = event.currentTarget.dataset.profile;
  if (target) {
    byId("profile-select").value = target;
    paintStack();
    paintMission();
  }
});

byId("mission-choice").addEventListener("change", () => {
  nextRequestId = null;
  reportMissionError("");
  renderMissionForm();
});

byId("mission-params").addEventListener("input", () => { nextRequestId = null; });
byId("opt-skip-prewind").addEventListener("change", () => { nextRequestId = null; });
byId("opt-scan-save-frames").addEventListener("change", () => { nextRequestId = null; });
byId("opt-car-mode").addEventListener("change", () => { nextRequestId = null; });

const autoDialog = byId("mission-auto-dialog");
byId("btn-mission-dispatch").addEventListener("click", () => {
  const task = selectedTask();
  if (!task) return;
  const body = buildMissionPayload(task);
  if (!body) return;
  if (task.automatic) {
    pendingConfirm = body;
    byId("mission-confirm-summary").textContent =
      `${task.label}（${task.title}）· ${formatParamsSummary({
        ...task.fixedParameters, ...body.vertical, ...body.follow, scanSaveFrames: body.scanSaveFrames,
        carMode: body.carMode,
      })}`;
    if (task.carTrack) byId("mission-confirm-summary").textContent += "。" + trackConfirm(task.id);
    autoDialog.returnValue = "cancel";
    autoDialog.showModal();
  } else {
    void runMissionAction("submit", body);
  }
});

autoDialog.addEventListener("close", () => {
  if (autoDialog.returnValue === "confirm" && pendingConfirm && !byId("btn-mission-dispatch").disabled) {
    void runMissionAction("submit", pendingConfirm);
  }
  pendingConfirm = null;
});

byId("btn-mission-cancel").addEventListener("click", () => {
  const id = taskSnap?.board?.active?.id || taskSnap?.request?.id;
  if (id) void runMissionAction("cancel", { id });
});

byId("btn-mission-stop").addEventListener("click", () => {
  const id = taskSnap?.board?.active?.id;
  if (id) void runMissionAction("stop", { id });
});

const missionLog = byId("mission-log");
const bottomBtn = byId("mission-log-bottom");
missionLog.addEventListener("scroll", () => {
  autoFollowMission = missionLog.scrollHeight - missionLog.scrollTop - missionLog.clientHeight <= 28;
  bottomBtn.hidden = autoFollowMission;
});
bottomBtn.addEventListener("click", () => {
  autoFollowMission = true;
  missionLog.scrollTop = missionLog.scrollHeight;
  bottomBtn.hidden = true;
});
byId("mission-log-clear").addEventListener("click", () => {
  renderedMissionLogs = "__cleared__";
  renderLogStream(missionLog, [], "已清空当前日志，等待新输出…", bottomBtn);
});

document.addEventListener("visibilitychange", () => {
  if (!document.hidden) void pollAll();
  else paintMission();
});

async function init() {
  if (location.protocol === "file:") return;
  const detail = byId("stack-startup-detail");
  detail.textContent = "正在读取任务目录…";
  try {
    const res = await fetch("/tasks");
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    catalogData = await res.json();
    if (!Array.isArray(catalogData?.tasks)) throw new Error("返回的任务目录格式无效");
    populateTasks();
  } catch (err) {
    detail.textContent = "读取任务目录失败：" + err.message;
    return;
  }
  byId("stack-startup").hidden = true;
  byId("stack-console").hidden = false;
  startDroneStatus();
  await pollAll();
}

void init();
