// Shared read-only view. No command endpoints, file downloads or additional polling.
const fmt = new Intl.NumberFormat("zh-CN", { maximumFractionDigits: 1 });
const number = value => Number.isFinite(value) ? fmt.format(value) : "—";
const size = value => !Number.isFinite(value) ? "—"
  : value >= 2 ** 30 ? number(value / 2 ** 30) + " GiB" : number(value / 2 ** 20) + " MiB";
const phases = { idle: "等待触发", writing: "正在录包", checking: "正在检查", ok: "检查通过", warn: "检查有提示", bad: "检查异常" };
const views = new Map();

function node(tag, text, className) {
  const el = document.createElement(tag);
  if (className) el.className = className;
  if (text != null) el.textContent = text;
  return el;
}

function makePanel(card) {
  const panel = node("section", null, "rec-panel");
  const header = node("div", null, "rec-head");
  const close = node("button", "关闭");
  close.type = "button";
  header.append(node("h2", "录包质量"), close);
  const summary = node("div", null, "rec-summary");
  const scroll = node("div", null, "rec-scroll");
  panel.append(header, summary, scroll);
  panel.id = card.id + "-quality";
  panel.setAttribute("aria-label", "录包质量");
  panel.setAttribute("role", "dialog");
  document.body.append(panel);
  const native = typeof panel.showPopover === "function";
  if (native) panel.popover = "auto";
  else panel.hidden = true;
  function hide() {
    if (native) panel.hidePopover();
    else panel.hidden = true;
  }
  const view = { summary, scroll, hide, panel };
  views.set(card.id, view);
  close.onclick = () => { hide(); view.card.focus(); };
  panel.onkeydown = event => { if (event.key === "Escape") close.click(); };
  view.show = () => {
    if (native) panel.showPopover();
    else panel.hidden = false;
    close.focus({ preventScroll: true });
  };
  return view;
}

function attach(card, view) {
  view.card = card;
  card.classList.add("rec-open");
  card.setAttribute("role", "button");
  card.setAttribute("aria-controls", view.panel.id);
  card.setAttribute("aria-haspopup", "dialog");
  card.tabIndex = 0;
  card.onclick = view.show;
  card.onkeydown = e => {
    if (e.key === "Enter" || e.key === " ") { e.preventDefault(); card.click(); }
  };
}

export function paintRecorderModule(head, module, online) {
  head.id = "recorder-module";
  const q = module.ros?.recordingQuality;
  const item = {
    quality: q, recording: module.ros?.state === "REC", expectCarBag: module.meta?.car_bag,
    detail: q?.detail || module.detail, state: q?.state, droneBag: q?.path?.split("/").pop(),
  };
  paintRecording(head, recordingView(item, online), q?.directory);
}

function topicTable(rows, audit) {
  const table = node("table");
  const head = table.createTHead().insertRow();
  const columns = audit ? ["话题", "频率 Hz", "写入 / 读回", "最大间隔", "检查"]
    : ["话题", "发布者", "实测 / 下限 Hz", "接收 / 写入", "状态"];
  for (const text of columns) head.append(node("th", text));
  const body = table.createTBody();
  const priority = row => row.state === "bad" ? 0 : row.state === "warn" ? 1 : row.required ? 2 : 3;
  for (const row of [...rows].sort((a,b) => priority(a) - priority(b))) {
    const line = body.insertRow();
    line.dataset.health = row.state;
    const title = line.insertCell();
    title.append(node("strong", row.label || row.topic));
    if (row.required) title.append(node("span", "必录", "rec-required"));
    if (row.label && row.topic !== row.label) title.append(node("small", row.topic));
    if (audit) {
      line.insertCell().textContent = number(row.hz);
      line.insertCell().textContent = number(row.written) + " / " + number(row.count);
      line.insertCell().textContent = Number.isFinite(row.gap_s) ? number(1000 * row.gap_s) + " ms" : "—";
    } else {
      line.insertCell().textContent = row.connected == null ? "—" : row.connected ? "已连接" : "未连接";
      line.insertCell().textContent = number(row.hz) + " / " + number(row.expected_hz);
      line.insertCell().textContent = number(row.received) + " / " + number(row.written);
    }
    line.insertCell().textContent = row.detail || "—";
    for (const [i, cell] of Array.from(line.cells).entries()) cell.dataset.label = columns[i];
  }
  return table;
}

export function recordingView(item, online) {
  if (!item || online !== false || (item.sealed && item.state !== "live" && item.state !== "pairing")) return item;
  return { ...item, recording: false, quality: null, state: "warn", detail: "板端连接中断，录包状态待确认" };
}

export function paintRecording(card, item, tripId) {
  if (!card) return;
  const view = views.get(card.id) || makePanel(card);
  if (view.card !== card) attach(card, view);
  if (view.trip !== tripId) {
    view.hide();
    view.trip = tripId;
    view.scroll.scrollTop = 0;
  }
  const info = item || {};
  const sig = JSON.stringify(info);
  if (view.sig === sig) return;
  view.sig = sig;
  const q = info.quality || {};
  const rows = q.topics || [];
  const audit = !q.live && ["ok", "warn", "bad"].includes(q.audit);
  const stage = phases[q.audit] || (info.recording ? "正在录包" : info.sealed ? "机包已封" : "状态待确认");
  const fields = node("div", null, "rec-facts");
  const pair = info.expectCarBag == null && !info.carBag ? "—"
    : !info.expectCarBag && !info.carBag ? "仅机包"
    : info.paired && info.sha256Ok ? "M65 已配对" : "M65 未确认";
  for (const [k, v] of [["录包状态", stage], ["持续时间", Number.isFinite(q.duration_s) ? number(q.duration_s) + " s" : "—"],
                         ["文件大小", size(q.size_bytes ?? info.sizeBytes)], ["磁盘可用", size(q.free_bytes)],
                         ["车包", pair]]) {
    const field = node("div");
    field.append(node("span", k), node("strong", v));
    fields.append(field);
  }
  const file = node("p", info.droneBag || "等待本趟机包", "rec-name");
  const note = node("p", info.detail || "等待本趟录包会话", "rec-note");
  note.dataset.health = info.state;
  view.summary.replaceChildren(file, fields, note);
  if (q.detail && !info.detail?.includes(q.detail)) view.summary.append(node("p", q.detail, "rec-note"));
  view.summary.append(node("p", "ULog 留待归档核验。本页不连接飞控或下载日志。", "rec-hint"));
  if (rows.length) {
    const hint = audit ? "写入与读回按整包计数。实际下发目标仅评估已解锁 OFFBOARD 时段的频率和最大间隔。"
      : "实测频率取最近 4 秒，接收和写入在开包时重新计数。下限仅用于必录话题的录包诊断。";
    view.summary.append(node("p", hint, "rec-hint"));
    view.scroll.replaceChildren(topicTable(rows, audit));
  } else {
    view.scroll.replaceChildren(node("p", "暂无逐话题数据。旧版录包器仅支持检查机包索引头和车包回传记录。", "rec-empty"));
  }
}
