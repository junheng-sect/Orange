function ugvPose(track, ugv) {
  const pose = ugv?.pose;
  return ugv?.online !== false && ugv?.mapId === track.map_id && ugv.floorId === track.floor_id && Array.isArray(pose) && pose.length === 3
    && pose.every(Number.isFinite) ? pose : null;
}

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
export function paintTrackMap(track, ugv, beforeDispatch, groundPoints) {
  const pane = document.getElementById("track-map");
  pane.hidden = !track || Boolean(ugv?.mapId && ugv.mapId !== track.map_id);
  if (pane.hidden) return;
  const {grid, breaks} = track;
  const transfer = breaks.length === 2;
  const roof = Number.isFinite(track.height_map_m);
  const four = !!track.stations;
  const pose = ugvPose(track, ugv);
  // 只在派发前替换显示起点，避免换列时从移动中的车位反画归位路线。
  const measured = (four || track.roundtrip) && beforeDispatch && pose && ["IDLE", "ARRIVED"].includes(ugv.state);
  const points = track.roundtrip && groundPoints ? groundPoints
    : measured ? [pose, ...track.points.slice(1)] : track.points;
  const startLabel = measured || (track.roundtrip && groundPoints) ? "实测起点" : "点 1 参考";
  const stops = track.stations;
  const title = track.roundtrip ? "地图 2 · "+startLabel+" ⇄ 第 1 列" : four ? startLabel + " → S29 起飞 → " +
    (stops.length === 4 ? "S28 → S27 → " : "逐站至 ") + stops.at(-1).name + " 回收" : roof ? "地图 2 · 点 1 沿车头直行" : transfer ? "M65 车图 · P1 → P2" : "M65 车图 · " + [...track.labels].join(" → ");
  document.getElementById("track-title").textContent = title;
  if (!gridLayers.has(grid)) gridLayers.set(grid, gridCanvas(grid));
  const canvas = document.getElementById("track-canvas");
  canvas.setAttribute("aria-label", title);
  const ctx = canvas.getContext("2d");
  const width = 480, height = 278;
  const scale = Math.min(width / grid.width, height / grid.height);
  const left = (width - scale * grid.width)/2, top = (height - scale * grid.height)/2;
  ctx.setTransform(canvas.width / width, 0, 0, canvas.height / height, 0, 0);
  ctx.imageSmoothingEnabled = false;
  ctx.clearRect(0, 0, width, height);
  ctx.drawImage(gridLayers.get(grid), left, top, scale * grid.width, scale * grid.height);
  const project = ([x, y]) => [left + scale * (x - grid.origin[0]) / grid.resolution,
    top + scale * (grid.height - (y - grid.origin[1]) / grid.resolution)];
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
  const following = pose && ugv.trackId === track.track_id
    && ugv.trackPhase === (transfer ? "scan_transfer" : "track_lap");
  ctx.lineJoin = "round";
  ctx.font = "bold 14px sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  const segments = transfer ? ["P1P2"] : breaks.slice(1).map((_, i) => track.labels.slice(i, i + 2));
  for (const [i, segment] of segments.entries()) {
    const start = breaks[i], end = breaks[i+1];
    const color = four && !i ? "#ffcb74" : following && ugv.segment === segment ? "#ffcb74" : "#63efe7";
    ctx.beginPath();
    if (track.roundtrip && i) continue; // 去回共线，只画一次
    ctx.moveTo(...project(points[start]));
    for (let j = start + 1; j <= end; j++) ctx.lineTo(...project(points[j]));
    ctx.lineWidth = 3.5;
    ctx.strokeStyle = color;
    ctx.stroke();
    if (track.roundtrip) {
      const [a,b] = points;
      const [x,y] = project(a), [u,v] = project(b);
      ctx.fillStyle = "#c2fbff";
      ctx.font = "bold 19px sans-serif";
      ctx.fillText(startLabel, Math.max(x,43), y-55);
      ctx.fillText("第 1 列", u, v-55);
      ctx.fillText("去程  →", width/2, y-55);
      ctx.fillStyle = "#ffcb74";
      ctx.fillText("←  原路返回", width/2, v+55);
      for (const [f,p,c] of [[.65,b,color],[.35,points[2],"#ffcb74"]]) {
        arrow([a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),p[2]],10,c);
      }
    } else if (four || roof) {
      const [x,y] = points[start], [u,v] = points[end];
      arrow([(x+u)/2,(y+v)/2,Math.atan2(v-y,u-x)], stops?.length > 10 ? 4 : 8, color);
    }
    else if (transfer || end - start > 6) arrow(points[Math.round((start + end) / 2)], 6, color);
  }
  const offsets = track.roundtrip ? [[0,53],[-18,54]] : four ? breaks.map((_, i) =>
    i ? [0, stops.length > 10 ? -20 - ((i-1)%3)*19 : -19] : [-12,18]) : transfer ? [[0, 19], [0, -18]]
    : [[2, 19], [19, -1], [0, -18], [-3, -19], [-18, 5], [0, 19]];
  for (const [i, [dx, dy]] of offsets.entries()) {
    const [x,y] = project(points[breaks[i]]);
    ctx.beginPath();
    const label = track.roundtrip ? ["起终点","掉头"][i] : four && !i ? startLabel : roof ? ["点 1 参考", "参考终点"][i] : transfer ? ["P1 左站", "P2 右站"][i] : track.labels[i];
    const stop = !i || label === "Q";
    ctx.fillStyle = stop ? "#ffcb74" : "#c2fbff";
    ctx.arc(x, y, stop ? 5.5 : 3.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.lineWidth = 4;
    ctx.strokeStyle = "#102433";
    ctx.strokeText(label, x + dx, y + dy);
    ctx.fillText(label, x + dx, y + dy);
  }
  ctx.font = "bold 14px sans-serif";
  if (pose) arrow(pose, 11, "#ff934f");
  ctx.fillStyle = "#d7e4ec";
  ctx.fillRect(16, height - 17, scale / grid.resolution, 2);
  ctx.fillText("1 m", 16 + scale / grid.resolution / 2, height - 28);
  const position = ([x, y, yaw]) => "(" + x.toFixed(2) + ", " + y.toFixed(2) + ") m · " + Math.round(yaw * 180 / Math.PI) + "°";
  document.getElementById("track-start").textContent = track.roundtrip ? startLabel+"  "+position(points[0]) : four
    ? (measured ? "实测车位至 S29 " + Math.hypot(pose[0]-points[1][0],pose[1]-points[1][1]).toFixed(2)
                : "点 1 参考距离 " + track.approach_m.toFixed(2)) + " m · S29 停稳后切 AUTO"
    : (roof ? "点 1 参考  " : transfer ? "P1 起飞  " : "P 起终点  ") + position(points[0]);
  document.getElementById("track-geometry").textContent = track.roundtrip
    ? "折返点  "+position(points[1])+"\n单程 "+Math.hypot(points[1][0]-points[0][0],points[1][1]-points[0][1]).toFixed(2)+" m · 返回时恢复出发朝向"
    : four
    ? "随车 " + (stops.length-1) + " 段 · " + track.length_m.toFixed(2) + " m · " + stops.at(-1).name + " 返顶\n换列离地 " +
      (stops.length > 4 ? stops.slice(0,2).map(s => s.targets.at(-1).agl.toFixed(2)).join(" / ") + " m 交替"
        : stops.slice(0,-1).map(s => s.targets.at(-1).agl.toFixed(2)).join(" → ") + " m")
    : roof
    ? "参考终点  " + position(points[1]) + "\n从实测车位直行 " + track.length_m.toFixed(2) + " m · 离地 " + track.height_map_m.toFixed(2) + " m"
    : transfer ? "P2 降落  " + position(points[breaks[1]]) + "\n直移 " + track.length_m.toFixed(2) + " m · 地图高度 1.35 m"
      : "Q 停车  " + position(points[breaks[track.labels.indexOf("Q")]]) +
        "\n半径 " + track.radius_m.toFixed(2) + " m · 一圈 " + track.length_m.toFixed(2) + " m";
  const live = document.getElementById("track-pose");
  live.textContent = pose ? "M65  " + position(pose)
    + (following && Number.isFinite(ugv.progress) ? " · " + Math.round(100 * ugv.progress) + "%" : "")
    : "等待小车实时定位";
  live.dataset.live = String(Boolean(pose));
}
