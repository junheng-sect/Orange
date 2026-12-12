// Both dispatch pages use the board's per-trip gate. A cached poll must never
// re-enable the prompt after a disconnect, hidden page, or expired response.
export const TRACK = "tether_test6";
export const TRACK_CONFIRM = "确认后小车可能立即驶向固定起点 A。请先确认沿途净空，保持飞机上锁，等页面提示小车已就位再人工解锁。";

let expiry, hiddenAt = -Infinity;

export function stampTrack(snapshot, sent) {
  const active = snapshot?.board?.active;
  if (active?.taskId === TRACK) active.trackExpires = sent + (active.trackFreshMs || 0);
  return snapshot;
}

export function paintTrackHint(status, stack, task, busy, repaint) {
  const box = document.getElementById("track-notice");
  const active = status?.board?.active;
  clearTimeout(expiry);
  box.hidden = active?.taskId !== TRACK;
  if (box.hidden) {
    box.textContent = "";
    return "";
  }
  const now = performance.now();
  const left = active.trackExpires - now;
  const current = status.online && stack?.online && !document.hidden && left > 0
    && active.trackExpires - active.trackFreshMs > hiddenAt
    && active.trackId === task?.carTrack?.track_id;
  const ready = active.state === "wait_arm" && current && !busy
    && active.armed === false && active.landed === 1 && active.mode === "POSCTL";
  if (current) expiry = setTimeout(repaint, left + 1);
  const awaiting = ["approach", "verify_start", "wait_arm", "preparing", "waiting_fcu"].includes(active.state);
  const text = ready ? "小车已就位，请拨通道 6 录包，可在 POSCTL 人工解锁"
    : !current && active.state !== "waiting_fcu" ? (awaiting ? "起点状态待复核，请保持上锁" : "任务状态待更新")
    : active.state === "wait_arm" ? "起点状态待复核，请保持上锁"
    : active.message || "等待任务状态";
  box.dataset.level = ready ? "ok" : awaiting || !current ? "warn" : "live";
  if (box.textContent !== text) box.textContent = text;
  return active.state === "wait_arm" && !ready ? "等待起点复核" : "";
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

let gridLayer;
export function paintTrackMap(track, car) {
  const pane = document.getElementById("track-map");
  pane.hidden = !track;
  if (!track) return;
  const {grid, points, breaks} = track;
  gridLayer ??= gridCanvas(grid);
  const canvas = document.getElementById("track-canvas");
  const ctx = canvas.getContext("2d");
  const width = 480, height = 278;
  const scale = Math.min(width / grid.width, height / grid.height);
  ctx.setTransform(canvas.width / width, 0, 0, canvas.height / height, 0, 0);
  ctx.imageSmoothingEnabled = false;
  ctx.clearRect(0, 0, width, height);
  ctx.drawImage(gridLayer, 0, 0, scale * grid.width, scale * grid.height);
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
  const pose = car?.mapId === track.map_id && car.pose?.length === 3 && car.pose.every(Number.isFinite) ? car.pose : null;
  const lap = pose && car.trackId === track.track_id && car.trackPhase === "track_lap";
  ctx.lineJoin = "round";
  ctx.font = "bold 14px sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (const [i, segment] of ["AB", "BC", "CD", "DA"].entries()) {
    const start = breaks[i], end = breaks[i+1];
    const color = lap && car.segment === segment ? "#ffcb74" : "#63efe7";
    ctx.beginPath();
    ctx.moveTo(...project(points[start]));
    for (let j = start + 1; j <= end; j++) ctx.lineTo(...project(points[j]));
    ctx.lineWidth = 3.5;
    ctx.strokeStyle = color;
    ctx.stroke();
    arrow(points[Math.round((start + end) / 2)], 6, color);
  }
  for (const [i, [dx, dy]] of [[-2, 19], [17, 7], [-1, -18], [-17, -6]].entries()) {
    const [x,y] = project(points[breaks[i]]);
    ctx.beginPath();
    ctx.fillStyle = i ? "#c2fbff" : "#ffcb74";
    ctx.arc(x, y, i ? 3.5 : 5.5, 0, Math.PI * 2);
    ctx.fill();
    const label = "ABCD"[i];
    ctx.lineWidth = 4;
    ctx.strokeStyle = "#102433";
    ctx.strokeText(label, x + dx, y + dy);
    ctx.fillText(label, x + dx, y + dy);
  }
  if (pose) arrow(pose, 11, "#ff934f");
  ctx.fillStyle = "#d7e4ec";
  ctx.fillRect(16, height - 17, scale / grid.resolution, 2);
  ctx.fillText("1 m", 16 + scale / grid.resolution / 2, height - 28);
  const [x,y,yaw] = points[0];
  document.getElementById("track-start").textContent = "A 起终点  (" + x.toFixed(2) + ", " + y.toFixed(2) + ") m · " + Math.round(yaw * 180 / Math.PI) + "°";
  document.getElementById("track-geometry").textContent = "直道 " + track.straight_m.toFixed(2) + " m × 2 · 半径 " + track.radius_m.toFixed(2) + " m\n一圈 " + track.length_m.toFixed(2) + " m";
  const live = document.getElementById("track-pose");
  live.textContent = pose ? "M65  (" + pose[0].toFixed(2) + ", " + pose[1].toFixed(2) + ") m · " + Math.round(pose[2] * 180 / Math.PI) + "°"
    + (lap && Number.isFinite(car.progress) ? " · " + Math.round(100 * car.progress) + "%" : "")
    : car?.mapId && car.mapId !== track.map_id ? "车图不匹配，仅显示固定路线" : "等待小车实时定位";
  live.dataset.live = String(Boolean(pose));
}
