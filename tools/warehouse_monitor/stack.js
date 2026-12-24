import {paintTrackMap} from "./tether_track.js";
import {createLogPages} from "./log_pages.js";
import {paintRecorderModule, paintRecording, recordingView} from "./recording.js";

const $ = id => document.getElementById(id);
const put = (id,text) => { $(id).textContent = text || "—"; };
const token = () => crypto.randomUUID().replaceAll("-", "");
const phases = {preparing:"准备中", prepared:"待确认", starting:"启动中", running:"执行中",
  finishing:"收尾中", done:"完成", failed:"异常", cancelled:"已取消"};
const modules = {fusion:"定位融合", reloc:"重定位", map_manager:"场地管理", tf_bridge:"车机坐标桥", ugv:"小车 UGV",
  winch:"系留绞盘", recorder:"CH6 录包", uav:"无人机 UAV", ego_planner:"EGO 规划", camera_scan:"相机与扫码"};
const badges = {pending:"等待", ok:"正常", live:"进行中", warn:"待核对", bad:"异常", recording:"录制中", na:"未启用"};
const baseStates = {ready:"已启动", starting:"启动中", stopping:"正在停止", stopped:"未启动", offline:"离线预览"};

async function request(path, body) {
  const response = await fetch(path, body ? {method:"POST", headers:{"Content-Type":"application/json"},
    body:JSON.stringify(body)} : {cache:"no-store"});
  if (response.status === 404) throw Error("HTTP 404");
  const data = await response.json();
  if (!response.ok) throw Error(data.error || "请求失败");
  return data;
}

export function createStack({onUpdate, onPreview}) {
  let catalog, stack = {}, task = {}, busy = false, timer, version = 0, page = 0;
  let requested, stale = false, confirmation, index, loaded, chosen;
  const sites = $("site-select");
  const protocol = document.documentElement.dataset.protocol;
  const profile = $("profile-select"), choice = $("mission-choice");
  const selected = () => catalog?.tasks.find(t => t.id === choice.value);
  const active = () => task.board?.active;
  const online = () => task.online && stack.online && task.board?.session === stack.session;
  const notice = $("track-notice");
  const armTitle = document.createElement("strong"), armHint = document.createElement("span");
  armTitle.textContent = "等待人工解锁";
  const baseLog = createLogPages($("stack-log")), missionLog = createLogPages($("mission-log"));
  $("stack-log-clear").onclick = baseLog.clear;
  $("mission-log-clear").onclick = missionLog.clear;
  const cards = {};
  for (const [id,title] of Object.entries(modules)) {
    const card = document.createElement("article");
    card.className = "module-card";
    card.innerHTML = '<button class="module-head" type="button"><i class="lamp-dot"></i><span class="module-title"></span><span class="module-lamp-text"></span></button><div class="module-detail"></div>';
    card.querySelector(".module-title").textContent = title;
    card.firstElementChild.onclick = () => {
      put("status-label",title);
      put("status-content",card.lastElementChild.textContent);
      $("status-detail").showModal();
    };
    $("module-grid").append(card);
    cards[id] = card;
  }
  function error(text) {
    $("mission-error").textContent = text;
    $("mission-error").hidden = !text;
  }
  function history(items) {
    const size = Math.max(1, Math.min(6, Math.floor((innerHeight-225)/105)));
    const pages = Math.max(1, Math.ceil(items.length/size));
    page = Math.min(page, pages-1);
    put("history-count", items.length+" 趟");
    put("history-page", (page+1)+" / "+pages);
    $("history-prev").disabled = !page;
    $("history-next").disabled = page === pages-1;
    const table = $("trip-history-body");
    table.replaceChildren();
    for (const r of items.slice(page*size,(page+1)*size)) {
      const row = table.insertRow();
      const rec = r.checks?.recording;
      for (const v of [r.id.slice(0,8),r.taskId,[rec?.uavBag || "无机包", r.scanId].filter(Boolean).join(" · "),
        (phases[r.state] || r.state)+" · "+r.message]) row.insertCell().textContent = v;
    }
    if (!items.length) table.insertRow().insertCell().textContent = "尚无派发记录";
  }
  function paintSite(live) {
    const site = catalog.site, mobile = !!site?.ugvMapId;
    const actual = live && stack.actualMap;
    const mismatch = mobile && actual && (actual.mapId !== site.ugvMapId || actual.floorId !== site.floorId);
    const conflict = stack.profile === "ugv" && (!site || stack.siteSignature !== site.siteSignature ||
      stack.siteRevision !== site.revision);
    const locked = busy || !!stack.profile || !!active() || stack.pending ||
      (stack.enabled && (!live || stack.state !== "stopped"));
    sites.disabled = !!locked;
    put("site-map", site && site.mapId+(stack.actualUavMap && stack.actualUavMap !== site.mapId ?
      " · 实际 "+stack.actualUavMap : ""));
    put("site-ugv", mobile ? site.ugvMapId+" / 楼层 "+site.floorId : "无");
    const route = selected()?.ugvTrack ? selected() : catalog.tasks.find(t => t.ugvTrack);
    const stations = route?.ugvTrack?.stations;
    const stationText = route?.groundOnly ? "点 1 ⇄ 第 1 列 · 地面往返" : stations && stations[0].name+" → "+stations.at(-1).name+" · "+
      (stations.length === 4 ? "四站" : stations.length === 10 ? "十站" : stations.length+" 站")+" "+route.points.length+" 点";
    put("site-pair", mobile ? "已配置联合标定 · "+(site.fourStations ? stationText : site.roofOnly ? "点 1 · 车顶起降" : site.trackPoints ? "test7 · "+site.trackPoints+" 点" : "无巡检路线")
      : site ? "仅无人机定位预览" : "不可用");
    $("site-pair").title = site?.calibration || "";
    put("site-actual", actual ? actual.mapId+" / 楼层 "+actual.floorId : "等待车桥回读");
    const status = $("site-status");
    const message = catalog.siteError || (conflict ? "运行场地与本机版本不符" :
      !site?.cacheOk ? "机图缓存缺失或版本不符" :
      !mobile ? "机图缓存匹配" : !actual ? "机图匹配 · 车图待确认" :
      mismatch ? (stack.mapSwitch === "switching" ? "正在切换车图" : "车图或楼层不匹配") : "机图缓存及车图匹配");
    put("site-status", message);
    status.dataset.level = conflict || catalog.siteError ? "bad" :
      !site?.cacheOk || (mobile && (!actual || mismatch)) ? "warn" : "ok";
    $("site-view").disabled = !site?.cacheOk || conflict;
    $("site-preview").hidden = !site?.trackPoints;
    $("site-preview").disabled = $("site-view").disabled;
    const needsSwitch = !!mismatch && profile.value === "ugv";
    put("btn-profile-up", needsSwitch ? "切换车图并启动底座" : "启动底座");
    return {conflict, canStart:profile.value === "fixed" || (mobile && actual && site.cacheOk && !conflict)};
  }

  function installCatalog(data, key, id) {
    if (data.protocol !== protocol) throw Error("请刷新新版主站");
    if (dialog.open) dialog.close("cancel");
    confirmation = null;
    stale = false;
    const previous = catalog?.siteId === data.siteId ? choice.value : null;
    catalog = data;
    loaded = key;
    sites.value = id;
    profile.replaceChildren();
    choice.replaceChildren();
    for (const [name,label] of Object.entries(stack.profiles)) {
      if (name === stack.profile || data.tasks.some(t => t.attachProfile === name)) profile.add(new Option(label,name));
    }
    for (const t of data.tasks) choice.add(new Option(t.label+" · "+t.title,t.id));
    if (previous && data.tasks.some(t => t.id === previous)) choice.value = previous;
    else if (data.tasks.length) choice.value = (data.tasks.find(t =>
      t.attachProfile === (stack.profile || profile.value)) || data.tasks[0]).id;
    $("stack-startup").hidden = true;
    $("stack-console").hidden = false;
    error("");
    if (requested) select(requested);
    requested = null;
  }

  function paint() {
    if (!catalog) return;
    const a = active(), live = online(), health = live ? stack.stackHealth || {} : {};
    const recent = task.board?.recent || [];
    const current = a || recent[0];
    if (a && catalog.tasks.some(t => t.id === a.taskId)) choice.value = a.taskId;
    if (stack.profile) profile.value = stack.profile;
    const t = selected();
    if (!t) return;
    const {conflict,canStart} = paintSite(live);
    const ready = !t.blocked && live && stack.readyProfiles?.includes(t.attachProfile) && !stale && !conflict &&
      (t.attachProfile === "fixed" || catalog.site?.cacheOk);
    const idle = live && stack.canOperate && !busy && !a && !stack.pending;
    const canStop = !!(live && a?.canStop && !busy);
    const canCancel = !!(live && a?.canCancel && !busy);
    const ugv = task.board?.ugv;
    const vehicle = live && ugv?.state ? {ok:!!ugv.pose,detail:ugv.state} : null;
    const w = health.winch;
    const checks = {recording:recordingView(current?.checks?.recording, live)};
    for (const [key,card] of Object.entries(cards)) {
      const v = key === "ugv" ? vehicle : health[key];
      const ok = v?.ok;
      const detail = key === "winch" && live && a?.winchStatus ? a.winchStatus
        : key === "winch" && w?.mode ? w.mode+" · "+(w.communicationError ||
        (w.lastSentDuty == null ? "等待写出" : "DUTY "+w.lastSentDuty)) : v?.detail;
      const state = ok ? "ok" : v?.communicationError ? "bad" : "pending";
      card.dataset.lamp = ok ? "ready" : state === "bad" ? "error" : "stopped";
      card.querySelector(".module-lamp-text").textContent = ok ? "正常" : "—";
      card.lastElementChild.textContent = detail || "等待反馈";
      if (key === "recorder") paintRecorderModule(card.firstElementChild,{ros:v,detail},live);
      if (["winch","uav","ugv"].includes(key)) checks[key] = {state,detail};
    }
    if (t.groundOnly) checks.uav = {state:"na",detail:"全程上锁 · 不启用飞行控制"};
    for (const [key,id] of Object.entries({uav:"configure",winch:"prewind",ugv:"ugvstop",recording:"recording"})) {
      const card = $("check-"+id), value = checks[key];
      card.dataset.state = value?.state || "pending";
      card.querySelector(".check-badge").textContent = badges[card.dataset.state] || "等待";
      card.querySelector(".check-detail").textContent = value?.detail || "等待反馈";
    }
    paintRecording($("check-recording"),checks.recording,current?.id);
    const chip = document.querySelector('#trip-lamps [data-check="recording"]');
    chip.id = "trip-recording";
    paintRecording(chip, checks.recording, current?.id);
    profile.disabled = !!stack.profile || busy;
    choice.disabled = !!a || busy;
    put("stack-job-badge",live ? "板端在线" : "仅预览");
    put("profile-state-badge",baseStates[stack.state] || "等待");
    put("profile-desc",profile.value === "fixed" ? "无需场地地图 · FAST-LIO · 录包 · 固定锚点自动收线" :
      "定位融合 · 重定位 · 车桥 · UGV · 录包 · 移动锚点自动收线");
    $("btn-profile-up").disabled = !idle || !canStart || stack.state !== "stopped";
    $("btn-profile-down").disabled = !idle || !stack.profile;
    $("btn-mission-prepare").disabled = !idle || !ready;
    $("btn-mission-dispatch").disabled = !ready || a?.state !== "prepared" || busy;
    $("btn-mission-cancel").hidden = !canCancel;
    $("btn-mission-stop").hidden = !canStop;
    put("mission-preview",t.groundOnly ? "查看参考车轨" : "查看 3D 航线");
    $("mission-trigger").previousElementSibling.textContent = t.groundOnly ? "发车" : "起飞";
    $("mission-preview").hidden = !t.points.length;
    $("mission-preview").disabled = conflict || !catalog.site?.cacheOk;
    const waiting = a?.phase === "WAIT_ARM";
    const homeWait = waiting && !!t.returnBeforeArm;
    const prompt = waiting && live && task.board.armPrompt;
    const instruction = prompt ? a.message : "状态待核对，请保持上锁";
    // 载机归位后的等待阶段保持稳定，只有顶部操作提示受回执时效影响。
    $("base-gate").dataset.ready = String(!!ready);
    $("base-gate").toggleAttribute("data-wait-arm", homeWait);
    const summary = homeWait ? armTitle.textContent : !live ? "等待板端回执" :
      waiting ? instruction : (a?.message || "待命");
    const need = stack.profiles?.[t.attachProfile] || t.attachProfile;
    const hint = live ? (stack.profile && stack.profile !== t.attachProfile ? "请先停用当前底座，切换到"+need :
      stack.profile ? stack.message : "先启动"+need+"底座，再准备本趟") : stack.error || "离线预览 · 不能派发";
    put("base-gate-text",t.blocked || (a ? summary : hint));
    $("btn-select-profile").hidden = !!stack.profile || t.attachProfile === profile.value;
    const alert = live ? (!stack.profile && stack.message !== "底座未启动" ? stack.message : "") : stack.error;
    $("stack-alert").hidden = !alert;
    put("stack-alert",alert);
    put("mission-phase",a ? phases[a.state] : "待命");
    put("mission-brief",t.blocked || t.route);
    const params = t.groundOnly ? (t.ugvTrack ?
      `参考单程 ${(t.ugvTrack.length_m/2).toFixed(2)} m · 往返 ${t.ugvTrack.length_m.toFixed(2)} m · 静止 5 段 × ${t.dwell} s · 绞盘 OFF`
      : "请核对地面路线和车图") : t.heightFrame === "agl" ?
      `离地 ${t.rows.length > 2 ? t.rows[0].toFixed(2)+"–"+t.rows.at(-1).toFixed(2) : t.rows.map(h => h.toFixed(2)).join(" / ")} m · 每点 ${t.dwell} s · 随车 ${t.ugvTrack.length_m.toFixed(2)} m`
      : t.automatic ? `${t.heightFrame === "map" ? "离地" : "相对起飞"} ${t.height.toFixed(2)} m · 悬停 ${t.hover} s · 慢降 ${t.landVel.toFixed(2)} m/s`
      : "飞手操作 · 不启动 OFFBOARD 任务";
    const station = t.stationPolicy;
    const gates = station ? ` · 首末站 ${Math.round(100*station.end_xy_m)} cm · 中间站 ${Math.round(100*station.middle_xy_m)} cm · 航向 ${station.yaw_deg}° · 各连续 ${station.frames} 帧 · 激光连续命中 ${station.obstacle_frames} 帧停车取消` : "";
    put("mission-outcome",params+gates);
    put("mission-trigger",t.groundOnly ? `CH6 开包，确认数据写入并静止 ${t.dwell} 秒后自动出发` : t.automatic ? "POSCTL 地面人工解锁，倒计时 "+t.delay+" s" : "手飞");
    put("mission-map",t.mapId || "固定锚点 · 无需先验地图");
    put("mission-route",t.route+" · "+params);
    put("mission-finish","着地上锁、停车、关包、绞盘 OFF 并写零，保留底座");
    const opening = a?.phase === "WAIT_RECORD" || a?.phase === "PREWIND";
    notice.hidden = !waiting && !opening;
    if (homeWait) {
      notice.dataset.level = "waiting";
      if (armHint.textContent !== instruction) armHint.textContent = instruction;
      armHint.dataset.current = String(!!prompt);
      if (notice.firstChild !== armTitle) notice.replaceChildren(armTitle, armHint);
    } else {
      notice.dataset.level = prompt ? "ok" : "warn";
      notice.textContent = opening ? (live ? a.message : "等待板端回执，请保持上锁") : waiting ? instruction : "";
    }
    put("checks-trip-tag",current?.id?.slice(0,8) || "等待派发");
    $("mission-finish-hint").hidden = !current || homeWait;
    put("mission-finish-hint",a ? summary : current ? `上一趟 ${current.id.slice(0,8)} · ${current.message}` : "");
    history(recent);
    const entries = lines => (lines || []).map(text => typeof text === "string" ? {text} : text);
    baseLog.render(entries(stack.logs),"等待启动底座");
    missionLog.render(entries(current?.logs),"等待本趟任务");
    const beforeDispatch = ready && (!a || a.state === "prepared");
    paintTrackMap(conflict || t.blocked ? null : t.ugvTrack, live ? ugv : null, beforeDispatch, a?.groundPoints);
    onUpdate({task, stack, catalog, track:t.blocked ? null : t.ugvTrack, summary, checks, canCancel, canStop});
  }
  function select(id) {
    if (!catalog) { requested = id; return; }
    if (active()) { pane("mission"); return; }
    const t = catalog.tasks.find(t => t.id === id);
    stale = !t;
    error(stale ? "旧任务已停用，请重新选择任务。" : catalog.siteError || "");
    if (t) { choice.value = id; if (!stack.profile) profile.value = t.attachProfile; }
    if (t) pane("mission");
    paint();
  }
  async function poll() {
    clearTimeout(timer);
    const n = ++version;
    const sent = performance.now();
    try {
      const [s,r] = await Promise.all([request("/api/stack"), request("/task")]);
      if (n !== version) return;
      stack = s;
      if (s.online && Number.isFinite(s.freshMs)) {
        s.expires = sent + s.freshMs;
        setTimeout(() => {
          if (stack === s) { s.online = false; paint(); }
        }, Math.max(0, s.expires - performance.now()));
      }
      task = r;
      if (r.board?.armPrompt) {
        const remaining = Math.max(0,r.board.armFreshMs - (performance.now()-sent));
        if (!remaining) r.board.armPrompt = false;
        else setTimeout(() => {
          if (task === r) { r.board.armPrompt = false; paint(); }
        },remaining);
      }
      if (!index) {
        const result = await request("/api/sites");
        if (n !== version) return;
        if (result.protocol !== protocol) throw Error("控制台版本已变更，请刷新");
        index = result;
        const saved = new URLSearchParams(location.search).get("siteId") || sessionStorage.getItem("orange-site");
        chosen = index.sites.some(site => site.siteId === saved) ? saved : index.defaultSite;
        for (const row of index.sites) {
          const label = row.title === row.siteId ? row.title : row.title+" · "+row.siteId;
          sites.add(new Option(label+(row.error ? "（不可用）" : ""),row.siteId));
        }
      }
      const id = s.profile === "ugv" && s.siteId || chosen;
      const key = JSON.stringify([id,s.session,s.profile,s.siteRevision]);
      if (key !== loaded) {
        if (!Array.from(sites.options).some(o => o.value === id)) sites.add(new Option(id+"（板端）",id));
        let data;
        try { data = await request("/tasks?siteId="+encodeURIComponent(id)); }
        catch (e) {
          data = await request("/tasks?fixedOnly=1");
          data.siteError = e.message;
        }
        if (n !== version) return;
        installCatalog(data,key,id);
      }
      paint();
    } catch(e) {
      if (n !== version) return;
      stack.online = task.online = false;
      stack.error = e.message;
      put("stack-startup-detail",e.message);
      paint();
    } finally {
      if (n === version) timer = setTimeout(poll, 500);
    }
  }
  async function post(path, fields) {
    if (busy || !online()) return;
    busy = true;
    version++;
    clearTimeout(timer);
    error("");
    paint();
    try { await request(path,{protocol:catalog.protocol,session:stack.session,...fields}); }
    catch(e) { error(e.message); }
    finally { await poll(); busy = false; paint(); }
  }
  sites.onchange = async () => {
    if (sites.disabled) return;
    chosen = sites.value;
    sessionStorage.setItem("orange-site", chosen);
    busy = true;
    paint();
    await poll();
    busy = false;
    paint();
  };
  $("site-view").onclick = () => onPreview(null,catalog.site.mapKey);
  $("site-preview").onclick = () => onPreview(selected()?.ugvTrack ? selected() : catalog.tasks.find(t => t.ugvTrack),catalog.site.mapKey);
  $("btn-profile-up").onclick = () => {
    const fields = {id:token(),profile:profile.value,confirmed:true};
    let message = "启动"+stack.profiles[profile.value]+"底座？";
    if (profile.value === "ugv") {
      const site = catalog.site, observedMap = stack.actualMap;
      if (!observedMap || !site?.ugvMapId || !site.cacheOk) return;
      const switchMap = observedMap.mapId !== site.ugvMapId || observedMap.floorId !== site.floorId;
      Object.assign(fields,{siteId:site.siteId,siteSignature:site.siteSignature,siteRevision:site.revision,
        switchMap,observedMap});
      message = (switchMap ? "切换车图并启动车载底座？" : message)+"\n场地 "+site.title+" · "+site.siteId+
        "\n机图 "+site.mapId+"\n当前车图 "+observedMap.mapId+" / 楼层 "+observedMap.floorId+
        "\n目标车图 "+site.ugvMapId+" / 楼层 "+site.floorId+"\n";
    }
    if (confirm(message+"检查通过后会自动收线，请保持着地上锁并确认设备周围净空。"))
      post("/api/stack/up",fields);
  };
  $("btn-profile-down").onclick = () => {
    if (confirm("确认已着地上锁、停车、关包，停止当前底座？"))
      post("/api/stack/down",{id:token(),profile:stack.profile,confirmed:true});
  };
  const fields = (t,id) => ({id, taskId:t.id, mapKey:t.mapKey, revision:t.revision, confirmed:true});
  $("btn-mission-prepare").onclick = () => post("/task/prepare",fields(selected(),token()));
  const dialog = $("mission-auto-dialog");
  $("btn-mission-dispatch").onclick = () => {
    const t = selected();
    confirmation = {...fields(t,active().id), session:stack.session};
    put("mission-confirm-mode",t.label+" · "+t.title);
    put("mission-confirm-summary",t.heightFrame === "agl" ?
      t.route+" · 最高离地 "+t.rows.at(-1).toFixed(2)+" m" : t.route);
    put("mission-confirm-safety",(t.returnBeforeArm ? "注意！人工解锁前小车将自动发车归位。请确认全程净空与现场急停监护，保持上锁，等归位后再解锁。" : "")+
      (t.automatic ? "请等解锁提示，在 POSCTL 人工解锁，3 秒后自动起飞。" : "手飞由飞手负责起降。")+
      (t.recordBeforeHome ? " 派发后绞盘先预紧一次，请保持 CH6 低位。等预紧归零、出现开包提示后再拨高 CH6。开包确认后自动归位 P1。" : " 请用 CH6 录包。"));
    if (t.heightFrame === "map") put("mission-confirm-safety",
      `确认点 1 车头朝向、前方 ${t.ugvTrack.length_m} m、上方和系留线净空。保持上锁及 CH6 低位，预紧后按提示开包。在 POSCTL 人工解锁，倒计时 ${t.delay} 秒后自动升至离地 ${t.height} m。进入跟随后自动发车。遇障停车，悬停等接管。`);
    if (t.heightFrame === "agl") put("mission-confirm-safety",
      `点 1 仅供参考。确认从当前车位到 S29 的通道、转向范围、车顶及系留线净空，现场有人监护急停。着地上锁，CH6 低位，预紧后按提示开包。小车会自动转向并载机驶至 S29。停稳且绞盘 AUTO 确认后，等提示在 POSCTL 人工解锁，3 秒后起飞。全程激光连续命中 ${t.stationPolicy.obstacle_frames} 帧才停车取消，确认前继续行驶。中止后请核实停车并接管。`);
    if (t.groundOnly) put("mission-confirm-safety",
      `小车在点 1 附近停稳，按实测车位往返。无人机固定并保持上锁，绞盘 OFF。确认全程和两端转向净空，现场监护急停。派发后按提示拨高 CH6，录包并静止 ${t.dwell} 秒后自动发车。单程连续行驶，不设整段超时。断网时须现场核实停车。`);
    if (t.ugvTrack) dialog.querySelector("form").insertBefore($("track-map"),dialog.querySelector(".group"));
    dialog.returnValue = "";
    dialog.showModal();
  };
  dialog.onclose = () => {
    $("track-inline").append($("track-map"));
    if (dialog.returnValue === "confirm" && active()?.id === confirmation?.id && active().state === "prepared")
      post("/task/submit",confirmation);
    confirmation = null;
  };
  function control(verb) {
    const id = active()?.id;
    if (id && confirm(verb === "cancel" ? (selected()?.groundOnly ? "取消地面往返？请现场确认小车已停稳。" : "确认取消本趟？请现场核对停车，空中由飞手接管。") : "确认结束手飞并保留底座？"))
      post("/task/"+verb,{id});
  }
  $("btn-mission-stop").onclick = () => control("stop");
  $("btn-mission-cancel").onclick = () => control("cancel");
  $("mission-preview").onclick = () => onPreview(selected(), selected().mapKey);
  choice.onchange = () => select(choice.value);
  profile.onchange = () => {
    if (selected()?.attachProfile !== profile.value) {
      choice.value = catalog.tasks.find(t => t.attachProfile === profile.value).id;
      stale = false;
    }
    paint();
  };
  $("btn-select-profile").onclick = () => { profile.value = selected().attachProfile; pane("base"); paint(); };
  $("history-prev").onclick = () => { page--; paint(); };
  $("history-next").onclick = () => { page++; paint(); };
  for (const b of document.querySelectorAll("#stack-console [data-sheet]")) b.onclick = () => {
    if (b.dataset.sheet === "trip-history") { page = 0; paint(); }
    if (b.dataset.sheet === "mission-details") $("track-expanded").append($("track-map"));
    $(b.dataset.sheet).showModal();
  };
  $("mission-details").onclose = () => $("track-inline").append($("track-map"));
  for (const b of document.querySelectorAll("#stack-console [data-close]")) b.onclick = () => b.closest("dialog").close();
  function pane(name) {
    $("stack-console").dataset.pane = name;
    for (const k of ["base","mission","logs"]) $("jump-"+k).setAttribute("aria-pressed",String(k === name));
  }
  for (const k of ["base","mission","logs"]) $("jump-"+k).onclick = () => pane(k);
  poll();
  return {select,cancel:() => control("cancel"),stop:() => control("stop")};
}
