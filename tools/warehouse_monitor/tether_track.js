import { baseNotice } from "./base_names.js";

// Both dispatch pages use the board's per-trip gate. A cached poll must never
// re-enable the prompt after a disconnect, hidden page, or expired response.
export const TRACK = "tether_test6";
export const SCAN_SYNC = "tether_test7";
export const isTrack = id => id === TRACK || id === SCAN_SYNC;

export function pncSupports(pnc, trackId) {
  if (!pnc || !trackId || (pnc.track_id !== "" && pnc.track_id !== trackId)) return false;
  const routes = pnc.supported_track_ids ?? [pnc.track_id];
  return Array.isArray(routes) && routes.includes(trackId);
}

export function flightPncReady(pnc, trackId, expectedMode) {
  return pnc?.owned === true && pnc.ready === true && pncSupports(pnc, trackId)
    && (expectedMode === undefined || expectedMode === pnc.mode)
    && ((pnc.mode === "lower" && pnc.laser_only === false) || (pnc.mode === "laser" && pnc.laser_only === true));
}

export function trackConfirm(id) {
  const scan = id === SCAN_SYNC;
  const start = scan ? "左站 P1" : "固定起点 P";
  return "确认后小车可能立即驶向" + start + "。请先确认沿途净空，保持飞机上锁，等页面提示小车已就位再人工解锁。"
    + (scan ? "起飞前机头与车头同向。原厂归位，左站精扫后由 OrangePNC 转场，右站精扫后在 P2 车顶降落。"
      : "起飞后在车顶上方 0.70 m 随车到 Q 停稳，再回 P。两段由 OrangePNC 跟踪，禁止厂家补位，只在 P 对准后降落。");
}

let expiry, hiddenAt = -Infinity;

function deadline(sent, ms) {
  return Number.isFinite(ms) && ms > 0 ? sent + ms : sent;
}

export function stampTrack(snapshot, sent) {
  const active = snapshot?.board?.active;
  if (isTrack(active?.taskId)) {
    active.trackSent = sent;
    active.trackExpires = deadline(sent, active.trackFreshMs);
  }
  return snapshot;
}

export function stampCar(snapshot, sent) {
  const car = snapshot?.modules?.car_motion?.ros;
  if (car) {
    car.sent = sent;
    car.expires = deadline(sent, car.freshMs);
  }
  return snapshot;
}

export function liveCar(stack, active, now) {
  if (!stack?.online || document.hidden) return null;
  const car = stack.modules?.car_motion?.ros;
  if (!isTrack(active?.taskId)) return car;
  return car?.sent > hiddenAt && car.expires > now ? car : null;
}

function carPose(track, car) {
  const pose = car?.pose;
  return car?.online !== false && car?.mapId === track.map_id && Array.isArray(pose) && pose.length === 3
    && pose.every(Number.isFinite) ? pose : null;
}

export function paintTrackHint(status, stack, task, car, now, busy, repaint) {
  const box = document.getElementById("track-notice");
  const active = status?.board?.active;
  clearTimeout(expiry);
  box.hidden = !isTrack(active?.taskId);
  if (box.hidden) {
    box.textContent = "";
    return "";
  }
  // If either API hangs, withdraw only the data that has actually expired.
  const deadlines = [active.trackExpires, car?.expires].filter(t => t > now);
  if (deadlines.length) expiry = setTimeout(repaint, Math.min(...deadlines) - now + 1);
  const receipt = status.online && !document.hidden && active.trackSent > hiddenAt && active.trackExpires > now;
  const route = active.taskId === task?.id && task.carTrack && active.trackId === task.carTrack.track_id;
  const current = receipt && stack?.online && route && (!car?.mapId || car.mapId === task.carTrack.map_id);
  const located = route && car?.online === true && Boolean(carPose(task.carTrack, car));
  const ready = active.state === "wait_arm" && current && !busy && located
    && active.armed === false && active.landed === 1 && active.mode === "POSCTL"
    && flightPncReady(car.pnc, task.carTrack.track_id, active.pncMode)
    && car.pnc.track_id === active.trackId && car.pathBackend === "orange"
    && (active.taskId !== SCAN_SYNC || (car.stopped && car.stopConfirmed && car.driveModeOk && car.state === "READY"
      && car.trackId === active.trackId && car.trackPhase === "scan_transfer"));
  const awaiting = ["approach", "verify_start", "wait_arm", "preparing", "waiting_fcu"].includes(active.state);
  let label = "";
  let text = baseNotice(active.message) || "等待任务状态";
  if (ready) {
    text = "小车已就位，请拨通道 6 录包，可在 POSCTL 人工解锁";
    if (active.taskId === SCAN_SYNC) {
      if (stack.modules?.recorder?.lamp !== "ready") text = "小车已就位，录包未确认，可在 POSCTL 人工解锁";
      if (stack.modules?.camera_scan?.lamp !== "ready") text += " · 扫码链路异常，缺失结果将记录";
    }
  } else if (awaiting && active.state !== "waiting_fcu" && (!current || active.state === "wait_arm")) {
    if (!receipt) label = "等待本趟任务状态更新";
    else if (!stack?.online || !car) label = "等待 M65 遥测更新";
    else if (!current) label = "等待路线与地图复核";
    else if (!located) label = "等待 M65 实时定位";
    else if (!car.pnc) label = "等待 M65 运动控制状态";
    else label = "等待起点复核";
    text = label + "，请保持上锁";
  } else if (!current && !awaiting) {
    text = "任务状态待更新";
  }
  box.dataset.level = ready ? "ok" : awaiting || !current ? "warn" : "live";
  if (box.textContent !== text) box.textContent = text;
  return label;
}

document.addEventListener("visibilitychange", () => {
  if (document.hidden) hiddenAt = performance.now();
});

function gridCanvas(grid) {
  const canvas = document.createElement("canvas");
  canvas.width = grid.width;
  canvas.height = grid.height;
  const ctx = canvas.getContext("2d");
  for (const [i, v] of grid.data.entries()) {
    ctx.fillStyle = v < 0 ? "#101b26" : v === 0 ? "#294152" : "#98acba";
    ctx.fillRect(i % grid.width, grid.height - 1 - Math.floor(i / grid.width), 1, 1);
  }
  return canvas;
}

const gridLayers = new WeakMap();
export function paintTrackMap(track, car) {
  const pane = document.getElementById("track-map");
  pane.hidden = !track || Boolean(car?.mapId && car.mapId !== track.map_id);
  if (pane.hidden) return;
  const {grid, points, breaks} = track;
  const transfer = breaks.length === 2;
  const title = transfer ? "M65 车图 · P1 → P2" : "M65 车图 · " + [...track.labels].join(" → ");
  document.getElementById("track-title").textContent = title;
  if (!gridLayers.has(grid)) gridLayers.set(grid, gridCanvas(grid));
  const canvas = document.getElementById("track-canvas");
  canvas.setAttribute("aria-label", title);
  const ctx = canvas.getContext("2d");
  const width = 480, height = 278;
  const scale = Math.min(width / grid.width, height / grid.height);
  ctx.setTransform(canvas.width / width, 0, 0, canvas.height / height, 0, 0);
  ctx.imageSmoothingEnabled = false;
  ctx.clearRect(0, 0, width, height);
  ctx.drawImage(gridLayers.get(grid), 0, 0, scale * grid.width, scale * grid.height);
  const project = ([x, y]) => [scale * (x - grid.origin[0]) / grid.resolution,
    scale * (grid.height - (y - grid.origin[1]) / grid.resolution)];
  function arrow(point, size, color) {
    ctx.save();
    ctx.translate(...project(point));
    ctx.rotate(-point[2]);
    ctx.fillStyle = color;
    ctx.strokeStyle = "#071723";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(size, 0);
    ctx.lineTo(-size * .75, -size * .75);
    ctx.lineTo(-size * .45, 0);
    ctx.lineTo(-size * .75, size * .75);
    ctx.closePath();
    ctx.stroke();
    ctx.fill();
    ctx.restore();
  }
  const pose = carPose(track, car);
  const following = pose && car.trackId === track.track_id
    && car.trackPhase === (transfer ? "scan_transfer" : "track_lap");
  ctx.lineJoin = "round";
  ctx.font = "bold 14px sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  const segments = transfer ? ["P1P2"] : breaks.slice(1).map((_, i) => track.labels.slice(i, i + 2));
  for (const [i, segment] of segments.entries()) {
    const start = breaks[i], end = breaks[i+1];
    const color = following && car.segment === segment ? "#ffcb74" : "#63efe7";
    ctx.beginPath();
    ctx.moveTo(...project(points[start]));
    for (let j = start + 1; j <= end; j++) ctx.lineTo(...project(points[j]));
    ctx.lineWidth = 3.5;
    ctx.strokeStyle = color;
    ctx.stroke();
    if (transfer || end - start > 6) arrow(points[Math.round((start + end) / 2)], 6, color);
  }
  const offsets = transfer ? [[0, 19], [0, -18]]
    : [[2, 19], [19, -1], [0, -18], [-3, -19], [-18, 5], [0, 19]];
  for (const [i, [dx, dy]] of offsets.entries()) {
    const [x,y] = project(points[breaks[i]]);
    ctx.beginPath();
    const label = transfer ? ["P1 左站", "P2 右站"][i] : track.labels[i];
    const stop = !i || label === "Q";
    ctx.fillStyle = stop ? "#ffcb74" : "#c2fbff";
    ctx.arc(x, y, stop ? 5.5 : 3.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.lineWidth = 4;
    ctx.strokeStyle = "#102433";
    ctx.strokeText(label, x + dx, y + dy);
    ctx.fillText(label, x + dx, y + dy);
  }
  if (pose) arrow(pose, 11, "#ff934f");
  ctx.fillStyle = "#d7e4ec";
  ctx.fillRect(16, height - 17, scale / grid.resolution, 2);
  ctx.fillText("1 m", 16 + scale / grid.resolution / 2, height - 28);
  const position = ([x, y, yaw]) => "(" + x.toFixed(2) + ", " + y.toFixed(2) + ") m · " + Math.round(yaw * 180 / Math.PI) + "°";
  document.getElementById("track-start").textContent = (transfer ? "P1 起飞  " : "P 起终点  ") + position(points[0]);
  document.getElementById("track-geometry").textContent = transfer
    ? "P2 降落  " + position(points[breaks[1]]) + "\n直移 " + track.length_m.toFixed(2) + " m · 地图高度 1.35 m"
    : "Q 停车  " + position(points[breaks[track.labels.indexOf("Q")]]) +
      "\n半径 " + track.radius_m.toFixed(2) + " m · 一圈 " + track.length_m.toFixed(2) + " m";
  const live = document.getElementById("track-pose");
  live.textContent = pose ? "M65  " + position(pose)
    + (following && Number.isFinite(car.progress) ? " · " + Math.round(100 * car.progress) + "%" : "")
    : "等待小车实时定位";
  live.dataset.live = String(Boolean(pose));
}
