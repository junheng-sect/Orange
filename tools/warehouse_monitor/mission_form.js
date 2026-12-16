const byId = id => document.getElementById(id);
const ATTACH_TASK_ORDER = ["tether_test6", "tether_test7", "tether_test5", "tether_test4", "tether_test3", "tether_test2", "tether_test1", "continuous_follow", "handfly_winch"];

function isHistorical(task) {
  return /^test(?:_indoor)?\d/.test(task.id);
}

export function taskLabel(task) {
  if (task.mission) return task.title;
  const area = isHistorical(task) ? (task.id.startsWith("test_indoor") ? "室内 " : "室外 ") : "";
  return area + task.label;
}

export function taskMapKey(task, catalog) {
  if (!task || task.mapId === null) return "";
  return task.mapKey || catalog.maps?.[task.mapId]?.key || "";
}

function populateChoices(tasks, current) {
  const select = byId("mission-choice");
  const history = tasks.filter(isHistorical);
  const common = tasks.filter(t => !isHistorical(t) && !t.mission);
  const order = [...ATTACH_TASK_ORDER, "manual_fastlio", "test_indoor_takeoff_land"];
  const rank = task => order.includes(task.id) ? order.indexOf(task.id) : order.length;
  common.sort((a, b) => rank(a) - rank(b));
  select.replaceChildren();
  function group(label, items) {
    if (!items.length) return;
    const el = document.createElement("optgroup");
    el.label = label;
    for (const t of items) {
      el.append(new Option(t.mission ? t.title : taskLabel(t) + " · " + t.title, t.id));
    }
    select.append(el);
  }
  group("常用系留", common.filter(t => t.attachProfile));
  group("基础飞行", common.filter(t => !t.attachProfile));
  group("巡检任务", tasks.filter(t => t.mission));
  byId("mission-history-toggle").hidden = history.length === 0;
  if (byId("show-history").checked) {
    group("室内测试", history.filter(t => t.id.startsWith("test_indoor")));
    group("室外测试", history.filter(t => !t.id.startsWith("test_indoor")));
  }
  if (current) select.value = current;
}

function drawDiagram(canvas, task) {
  const transfer = task.id === "tether_test7";
  const shelf = transfer || task.verticalParameters?.low_z;
  const side = shelf || task.points.every(p => p[1] === 0) && task.points.some(p => p[2] !== 0);
  const lowZ = byId("mparam-low_z")?.valueAsNumber;
  const points = task.points.map((p, i) => [
    transfer ? -p[0] : p[0], shelf && task.stops[i]?.name?.endsWith("下") && Number.isFinite(lowZ) ? lowZ : p[side ? 2 : 1],
  ]);
  const width = 360, height = 112;
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext("2d");
  const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
  const spanX = Math.max(...xs) - Math.min(...xs), spanY = Math.max(...ys) - Math.min(...ys);
  const centerX = (Math.max(...xs) + Math.min(...xs)) / 2;
  const centerY = (Math.max(...ys) + Math.min(...ys)) / 2;
  const scale = Math.min(260 / Math.max(.5, spanX), 62 / Math.max(.5, spanY));
  const projected = points.map(p => [width / 2 + (p[0] - centerX) * scale, 48 - (p[1] - centerY) * scale]);
  ctx.strokeStyle = "#dabdff";
  ctx.lineWidth = 2;
  ctx.beginPath();
  projected.forEach(([x, y], i) => i && !(transfer && i === 2) ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
  ctx.stroke();
  projected.forEach(([x, y], i) => {
    ctx.fillStyle = i === 0 ? "#fff" : "#dabdff";
    ctx.beginPath();
    ctx.arc(x, y, i === 0 ? 5 : 3.5, 0, 2 * Math.PI);
    ctx.fill();
  });
  ctx.font = "13px sans-serif";
  ctx.fillStyle = "#b7c9d7";
  if (transfer) {
    ctx.textAlign = "center";
    ctx.fillText("同步转场 →", width / 2, 30);
    ctx.fillText("货架正视图 · P1 左站 → P2 右站", width / 2, 102);
    projected.forEach(([x, y], i) => {
      ctx.textAlign = i < 2 ? "right" : "left";
      ctx.fillText(task.stops[i].name + " " + points[i][1].toFixed(2) + " m", x + (i < 2 ? -12 : 12), y + 4);
    });
    return;
  }
  ctx.fillText(shelf ? "货架示意 · 地图 X / Z" : side ? "侧视 · 向右为前方 · 向上为升高" : "俯视 · 向右为机头前方", 12, 102);
}

function paintRouteDetails(task) {
  const diagram = byId("mission-diagram");
  diagram.hidden = task?.fixed || !task?.points?.length;
  if (!diagram.hidden) drawDiagram(diagram, task);
  const hold = byId("mparam-hold")?.valueAsNumber;
  const list = byId("mission-stops");
  list.hidden = !task?.stops?.length;
  list.replaceChildren(...(task?.stops || []).map((stop, i) => {
    const item = document.createElement("li");
    const name = stop.name || "P" + String(stop.index).padStart(2, "0");
    item.textContent = `${i + 1} · ${name} · ${Number.isFinite(hold) ? hold : stop.seconds} s`;
    return item;
  }));
}

export function isAttached(task) {
  return Boolean(task?.attachProfile && (task.attachOnly || byId("mission-execution").value === "attached"));
}

export function createMissionForm({ onChange, onPreview }) {
  const select = byId("mission-choice");
  const history = byId("show-history");
  const mode = byId("mission-execution");
  let requested = new URLSearchParams(location.search).get("task");
  let catalog;
  function selected() {
    return catalog?.tasks.find(t => t.id === select.value);
  }

  function render() {
    const task = selected();
    const params = byId("mission-params");
    if (params.dataset.task !== (task?.id || "")) {
      params.replaceChildren();
      params.dataset.task = task?.id || "";
      byId("opt-skip-prewind").checked = false;
      mode.value = task?.attachProfile ? "attached" : "standalone";
      if (task?.carModes) byId("opt-car-mode").value = task.carModes[0];
      if (task?.scanSaveFramesOptions) byId("opt-scan-save-frames").value = task.scanSaveFramesDefault;
      for (const [name, spec] of Object.entries(task?.verticalParameters || task?.followParameters || {})) {
        const box = document.createElement("div");
        box.className = "param-field";
        const label = document.createElement("label");
        const input = document.createElement("input");
        Object.assign(input, {
          id: "mparam-" + name, type: "number", min: spec.min, max: spec.max ?? "",
          step: spec.integer ? "1" : "any", required: true, value: spec.default,
        });
        label.htmlFor = input.id;
        label.textContent = `${spec.label}（${spec.unit}）`;
        box.append(label, input);
        params.append(box);
      }
    }
    params.hidden = !params.childElementCount;
    mode.hidden = !task?.attachProfile || task.attachOnly;
    byId("mission-trigger").textContent = !task ? "—" : task.manual ? "全程遥控手飞"
      : task.carTrack ? "先上锁归位，等页面提示小车已就位后再人工解锁"
      : task.automatic ? "地面遥控解锁后自动切 OFFBOARD 并起飞" : "遥控起飞，悬停后手动切 OFFBOARD";
    byId("mission-map").textContent = task ? taskMapKey(task, catalog) || "无需地图" : "—";
    byId("mission-route").textContent = task?.route || "—";
    byId("mission-finish").textContent = task?.finish || "—";
    byId("mission-handfly-opts").hidden = task?.id !== "handfly_winch";
    byId("mission-scan-opts").hidden = !task?.scanSaveFramesOptions;
    byId("mission-car-opts").hidden = !task?.carModes;
    byId("mission-preview").hidden = !task?.fixed || !task?.points?.length;
    paintRouteDetails(task);
    onChange();
  }

  function choose(taskId) {
    if (!catalog) {
      requested = taskId;
      return;
    }
    const target = catalog.tasks.find(t => t.id === taskId);
    if (target && isHistorical(target)) history.checked = true;
    populateChoices(catalog.tasks, taskId);
    if (taskId && !target) {
      // A retired or stale deep link must never select another flight.
      const missing = new Option("任务不可用，请重新选择", "", false, true);
      missing.disabled = true;
      select.prepend(missing);
      select.value = "";
    }
    render();
  }

  history.addEventListener("change", () => {
    const current = selected();
    if (!current) choose(requested);
    else choose(!isHistorical(current) || history.checked ? current.id : "");
  });
  select.addEventListener("change", render);
  mode.addEventListener("change", onChange);
  byId("mission-params").addEventListener("input", () => {
    paintRouteDetails(selected());
    onChange();
  });
  for (const id of ["opt-skip-prewind", "opt-scan-save-frames", "opt-car-mode"]) {
    byId(id).addEventListener("input", onChange);
  }
  byId("mission-preview").addEventListener("click", () => {
    const task = selected();
    if (task) onPreview(task, taskMapKey(task, catalog));
  });

  return {
    load(data) { catalog = data; choose(requested); },
    select: choose,
    selected,
  };
}
