import {clock} from "./replay_time.mjs";

const el = id => document.getElementById(id);
const api = "/api/replay/";

export function reportError(message) {
  el("error").querySelector("span").textContent = message;
  el("error").hidden = false;
}
el("error").querySelector("button").onclick = () => { el("error").hidden = true; };

export async function request(path, options, binary = false) {
  const r = await fetch(api + path, options);
  if (!r.ok) {
    const body = await r.json().catch(() => ({}));
    throw new Error(body.error || "本机读取失败 · HTTP " + r.status);
  }
  return binary ? r.arrayBuffer() : r.json();
}

function progress(message, percent) {
  el("progress-label").textContent = message;
  el("loading").querySelector("progress").value = percent;
}

// Send the File directly, without allocating a second in-memory blob.
function upload(file) {
  return new Promise((resolve, reject) => {
    const xhr = new XMLHttpRequest();
    xhr.open("POST", api + "upload?" + new URLSearchParams({name:file.name}));
    xhr.setRequestHeader("Content-Type", "application/octet-stream");
    xhr.responseType = "json";
    xhr.upload.onprogress = e => progress("正在读取本机文件", e.loaded / file.size * 100);
    xhr.onerror = () => reject(new Error("本机文件读取中断"));
    xhr.onload = () => xhr.response?.job ? resolve(xhr.response) :
      reject(new Error(xhr.response?.error || "录包传输失败，请核对文件和可用空间"));
    xhr.send(file);
  });
}

export function pager(container, render) {
  const [back, label, next] = container.querySelector(".pager").children;
  let page = 0;
  function update(length, count, reset = false) {
    const total = Math.max(1, Math.ceil(length / count));
    page = reset ? 0 : Math.min(total - 1, Math.max(page, 0));
    label.textContent = (page + 1) + " / " + total;
    back.disabled = !page;
    next.disabled = page + 1 >= total;
    return page * count;
  }
  back.onclick = () => { page--; render(); };
  next.onclick = () => { page++; render(); };
  return update;
}

export function runTitle(run, name) {
  if (!run) return name;
  const [date, id] = run.split("/");
  const stamp = id.slice(0, 6).replace(/^(\d\d)(\d\d)(\d\d)$/, "$1:$2:$3");
  return date + "  " + stamp + " · " + name.replace(/\.bag$/i, "");
}

export function library(pause, loaded) {
  const dialog = el("library"), loading = el("loading");
  const pageStart = pager(dialog, draw);
  let runs = [], refreshing = false;
  function row(item) {
    const btn = document.createElement("button");
    btn.className = "run";
    btn.dataset.run = item.run;
    const title = document.createElement("b"), sub = document.createElement("small");
    const size = document.createElement("span");
    title.textContent = runTitle(item.run, item.task);
    const extra = item.available?.length ? item.available.join(" / ") + "记录" : "仅主包";
    sub.textContent = extra + " · " + (item.size / 1048576).toFixed(1) + " MB · " + item.name;
    size.textContent = item.duration == null ? "—" : clock(item.duration).split(".")[0];
    btn.title = item.run + " · " + item.name;
    btn.append(title, sub, size);
    btn.onclick = () => open(item.run);
    return btn;
  }

  function draw(reset = false) {
    const q = el("search").value.toLowerCase().trim(), date = el("date").value;
    const filtered = runs.filter(r => (!date || r.run.startsWith(date + "/")) &&
      [r.task, r.run, r.name].some(s => s.toLowerCase().includes(q)));
    const count = Math.max(1, Math.min(9, Math.floor((innerHeight - 210) / 64)));
    const start = pageStart(filtered.length, count, reset);
    el("runs").replaceChildren(...filtered.slice(start,start+count).map(row));
    if (!filtered.length) el("runs").textContent = refreshing ? "读取中…" : runs.length ?
      "没有符合条件的实验" : "未找到实验库，请检查 LOG_ANALYSIS_DIR 和挂载状态，或直接打开 .bag。";
    const recentCount = innerWidth <= 770 ? 4 : Math.min(5, Math.max(2, Math.floor((innerHeight - 148) / 64)));
    el("recents").replaceChildren(...runs.slice(0, recentCount).map(row));
    if (!runs.length) el("recents").textContent = el("runs").textContent;
  }

  async function refresh() {
    if (refreshing) return;
    refreshing = true;
    el("refresh").disabled = true;
    draw();
    try {
      const result = await request("catalog");
      runs = result.runs;
      const days = [...new Set(runs.map(r => r.run.split("/")[0]))];
      const date = el("date"), previous = date.value;
      date.replaceChildren(new Option("全部日期",""), ...days.map(d => new Option(d,d)));
      if (days.includes(previous)) date.value = previous;
    } catch (e) {
      reportError(e.message);
    } finally {
      refreshing = false;
      el("refresh").disabled = false;
      draw(true);
    }
  }

  async function open(run, file) {
    if (loading.open) return;
    if (file && !/\.bag$/i.test(file.name)) return reportError("请选择 ROS1 .bag 主包");
    pause();
    dialog.close();
    el("error").hidden = true;
    loading.showModal();
    progress("准备回放", 0);
    try {
      const {job} = file ? await upload(file) : await request("open", {
        method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify({run}),
      });
      while (true) {
        const state = await request("status?job=" + job);
        if (state.state === "error") throw new Error(state.error);
        if (state.state === "ready") break;
        progress(state.message, state.percent);
        await new Promise(r => setTimeout(r, 220));
      }
      progress("准备点云与轨迹", 100);
      await loaded(await request("data?job=" + job), job);
    } catch (e) {
      reportError(e.message);
    } finally {
      loading.close();
    }
  }

  for (const btn of document.querySelectorAll("[data-catalog]")) btn.onclick = () => {
    pause();
    dialog.showModal();
    draw();
    el("search").focus();
  };
  for (const btn of document.querySelectorAll("[data-file]")) btn.onclick = () => {
    pause();
    el("file").click();
  };
  for (const btn of document.querySelectorAll("[data-dismiss]")) btn.onclick = () => btn.closest("dialog").close();
  el("file").onchange = e => {
    const file = e.target.files[0];
    e.target.value = "";
    if (file) open("",file);
  };
  loading.oncancel = e => e.preventDefault();
  el("date").onchange = el("search").oninput = () => draw(true);
  el("refresh").onclick = refresh;
  window.addEventListener("resize", () => draw());
  window.addEventListener("dragover", e => {
    e.preventDefault();
    if (!document.querySelector("dialog[open]")) el("drop-hint").hidden = false;
  });
  window.addEventListener("dragleave", e => {
    if (!e.relatedTarget) el("drop-hint").hidden = true;
  });
  window.addEventListener("drop", e => {
    e.preventDefault();
    el("drop-hint").hidden = true;
    if (document.querySelector("dialog[open]")) return;
    if (e.dataTransfer.files.length !== 1) return reportError("一次请选择一个主 .bag");
    open("",e.dataTransfer.files[0]);
  });
  refresh();
}
