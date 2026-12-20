'use strict';

// 独立页面和联合控制台共用同一套连接与控车逻辑。只在独立入口自动启动。
window.mountUgv = function (host, urls, onState = () => {}, checkMapSwitch = null) {
const embedded = host !== document;
let mapLocked = !!checkMapSwitch;
let locked = embedded, ugvState = null, ugvAt = -Infinity, ugvPoseAt = -Infinity;
const ugvFresh = () => performance.now() - ugvAt < POSE_STALE_MS;
const root = embedded ? host.attachShadow({ mode: 'open' }) : document;
if (embedded) {
  const css = document.createElement('link');
  css.rel = 'stylesheet';
  css.href = '/ugv.css';
  const template = host.querySelector('template');
  root.append(css);
  if (template) root.append(template.content);
  else root.append(...host.childNodes);
  css.addEventListener('load', () => {
    // 刚加载的样式会改变画布大小，按最终视口适配第一帧地图。
    if (visible) {
      view.fitted = false;
      resize();
    }
  });
  $('bar').prepend($('c-map'));
  $('b-pause').parentElement.hidden = true;
  $('b-pause').parentElement.style.display = 'none';
  root.addEventListener('click', e => {
    if (locked && e.target.closest('button:not(#b-stop)') &&
        e.target.closest('#ctl,#map-switch,#cf-go,#rl-raw,#rl-go,#points')) {
      e.stopImmediatePropagation();
      toast('车机占用或状态待确认，仅可停车');
    }
  }, true);
  root.querySelector('.col-control').append($('pose-panel'));
} else {
  $('bar').append($('c-winch'));
  root.querySelector('.col-control').append($('winch-panel'));
}
let visible = !embedded;
function $(id) {
  return root.getElementById(id);
}
// 小车网页控制台。浏览器直接连车端 rosbridge（Melodic，rosbridge_server 0.11.16），没有后端。
// 阶段 1：只读显示。阶段 2：停止、暂停/继续、点地图设目标、按点位导航、摇杆；
// 发目标前先用 /get_plan_movebase 规划（不动车），再按车身轮廓做碰撞检查，确认后才发。
// 阶段 3：手动重定位（拖出初值，网页里用激光和地图局部匹配微调，再调 /set_relocation）、回充（/autocharge）。
// base_footprint→scan 只有 z=0.2（2026-10-18 实测 /tf），平面上和车体原点重合。
// /tracked_pose 就是 map→base_footprint，激光直接按它投到地图上。
const POSE_STALE_MS = 2000;
// 车身按规格书 650×550 mm 取圆角矩形，车体原点在中心，圆角半径按外观照片估。显示和碰撞检查都用它。
// 车端 /clean_pnc/cost_map/footprint 是 6 个 r=0.1375 的圆（10.18 实测，包络 0.675×0.55 m），不再用。
const BODY_L = 0.65, BODY_W = 0.55, BODY_R = 0.08;

// ---------- 状态 ----------
const st = {
  map: null,        // {info, canvas, key}
  costmap: null,
  gcost: null,      // 全局代价图：规划禁行区，设目标时叠加显示
  pose: null,       // {x, y, yaw, t}
  scan: null,
  path: [],         // [[x, y]]
  points: [],       // [{name, x, y, sys}]
  trail: [],        // [[x, y]]
  nav: null,        // {x, y, status, t}
  floor: null,      // /current_floormap，含楼层、地图的 ID 与名称
  mapMode: null,    // /map_status：0 导航，1 建图，2 扩图
  stopped: false,   // 本页叫停过：强停后 /navigation_status 会一直停在 1，没有「取消」状态
  active: null,     // 本页发出、还在执行的目标（带规划路径）
  vel: null,        // {v, w}，/raw_odom
  loc: null,        // /location_status
  charge: null,     // /androidmsg_chargestatus
  task: null,       // /androidmsg_navigationstatus：manager 的任务状态
  charging: null,   // 本页发起、还没结束的回充 {before, moved}
};
const view = { scale: 80, rot: 0, ox: 0, oy: 0, follow: false, fitted: false };

const LAYERS = {
  scan:      { label: '激光', def: true },
  path:      { label: '规划路径', def: true },
  trail:     { label: '轨迹', def: true },
  transfer:  { label: '系留 test7 双站扫码', def: true },
  points:    { label: '导航点', def: true },
  costmap:   { label: '局部代价图', def: false },
  gcost:     { label: '全局代价图', note: '设目标时自动显示', def: false },
  score:     { label: '定位分数', note: '860 Hz 话题，车端开销大', def: false },
};
const layers = loadPrefs('ugv_web.layers', Object.fromEntries(Object.entries(LAYERS).map(([k, v]) => [k, v.def])));
view.rot = loadPrefs('ugv_web.rot', 0);

function loadPrefs(key, def) {
  try {
    const v = JSON.parse(localStorage.getItem(key));
    return v === null ? def : (typeof def === 'object' ? { ...def, ...v } : v);
  } catch (e) {
    return def;
  }
}

function savePrefs(key, v) {
  try { localStorage.setItem(key, JSON.stringify(v)); } catch (e) { /* 隐私模式等情况下存不了，忽略 */ }
}

// ---------- 订阅 ----------
const ros = new window.UgvRosbridge(urls, onConnState);
const maps = window.UgvRosbridge.createMapControls({
  $, st, ros, navBusy, relocating, driving: () => Boolean(joyTimer), setChip, toast,
  clearMapContext, displayMap, loadPoints, applyLayerSubs,
  mapLocked: () => locked || mapLocked, checkMapSwitch,
});

// 保留系留视图的角度、数据时效与定位约定。只共享轻量状态，不传入 2D 画布和占据栅格。
const ugv = {
  online: false, session: 0, pose: null, floor: null, points: [], speed: null,
  loc: null, androidLoc: null, charge: null, battery: null,
  fresh: () => ugv.online && !!ugv.pose && performance.now() - ugv.pose.at < 1500,
  locLost: () => ugv.loc === 1 || ugv.androidLoc === 9,
  localized: () => ugv.fresh() && (ugv.loc !== null || ugv.androidLoc !== null)
    && (ugv.loc === null || [3, 13].includes(ugv.loc)) && (ugv.androidLoc === null || ugv.androidLoc === 10),
};

if (embedded) {
  ros.subscribe('/ugv/pose', 'geometry_msgs/PoseStamped', m => {
    if (m.header.frame_id.replace(/^\//,'') !== 'map') return;
    ugvPoseAt = performance.now();
    onPose(m);
  }, 100);
  ros.subscribe('/ugv/odom', 'nav_msgs/Odometry', onOdom, 100);
  ros.subscribe('/ugv/loc_score', 'std_msgs/Float32', m => {
    if (Number.isFinite(m.data)) onScore({data:[0,m.data]});
  });
  ros.subscribe('/ugv/state', 'std_msgs/String', m => {
    ugvState = m.data;
    ugvAt = performance.now();
    if (ugvState === 'MOVING') {
      if (st.active) st.active.moving = true;
      st.stopped = false;
    } else if (st.active?.moving && (ugvState === 'IDLE' || ugvState === 'ARRIVED')) {
      st.active = null;
      st.path = [];
    }
    updateNavChip();
  });
  ros.advertise('/ugv/path', 'nav_msgs/Path');
  ros.advertise('/ugv/stop', 'std_msgs/Empty');
}
ros.subscribe('/tracked_pose', 'geometry_msgs/PoseStamped', m => {
  if (!embedded || !ugvFresh()) onPose(m);
}, embedded ? 100 : 0);
ros.subscribe('/navigation_status', 'map_msgs/NavigationStatusResult', onNav);
ros.subscribe('/power_report', 'std_msgs/Int16', onPower);
ros.subscribe('/location_status', 'std_msgs/Int16', onLoc);
ros.subscribe('/raw_odom', 'nav_msgs/Odometry', m => {
  if (!embedded || !ugvFresh()) onOdom(m);
}, 200);
ros.subscribe('/androidmsg_locationstatus', 'std_msgs/Int16', m => {
  if (maps.changing) return;
  ugv.androidLoc = m.data;
  onState(ugv);
});
ros.subscribe('/current_floormap', 'map_msgs/RobotFloorMap', m => {
  if (!ugv.floor || m.mapId !== ugv.floor.mapId || m.floorId !== ugv.floor.floorId) ugv.session++;
  ugv.floor = m;
  maps.onFloor(m);
  onState(ugv);
});
ros.subscribe('/androidmsg_mapstatus', 'std_msgs/Int16', maps.onMapLoad);
ros.subscribe('/map_status', 'std_msgs/Int16', (m) => { st.mapMode = m.data; });
ros.subscribe('/androidmsg_chargestatus', 'std_msgs/Int16', onCharge);
ros.subscribe('/androidmsg_navigationstatus', 'std_msgs/Int16', onTaskStatus);
ros.advertise('/navi_stop', 'std_msgs/Int16');
if (!embedded) ros.advertise('/task_op', 'std_msgs/Int16');
if (!embedded) ros.advertise('/move_base_simple/goal', 'geometry_msgs/PoseStamped');
ros.advertise('/cmd_vel', 'geometry_msgs/Twist');
ros.advertise('/autocharge', 'std_msgs/Int16');

// 激光、代价图、定位分数数据量大，只在图层打开时订阅；重定位要用激光，期间强制订阅。
function onGlobalCostmap(m) {
  if (maps.changing) return;
  st.gcost = { ...gridToImage(m, costColor), data: m.data };
  redraw();
}

function applyLayerSubs() {
  const showing = visible && !document.hidden;
  const scan = showing && (layers.scan || relocating());
  // 切图中必须继续等待 /map、加载状态和车图 ID。切回车控页只恢复订阅，不重发指令。
  toggleSub(showing || maps.changing, '/map', 'nav_msgs/OccupancyGrid', maps.onMap, 1000);
  toggleSub(showing, '/clean_pnc/cost_map/global_costmap', 'nav_msgs/OccupancyGrid', onGlobalCostmap, 2000);
  toggleSub(!embedded && showing && layers.path, '/clean_pnc/global_planner/plan', 'nav_msgs/Path', onPath, 500);
  toggleSub(scan, '/scan', 'sensor_msgs/LaserScan', onScan, 200);
  toggleSub(showing && layers.costmap, '/clean_pnc/cost_map/local_costmap', 'nav_msgs/OccupancyGrid', onCostmap, 500);
  toggleSub(!embedded && showing && layers.score, '/local_global_score', 'std_msgs/Float64MultiArray', onScore, 500);
  if (!scan) st.scan = null;
  if (!showing || !layers.costmap) st.costmap = null;
  if (!showing || !layers.path) st.path = [];
  if (!showing) {
    maps.forgetEarlyGrid();
    st.gcost = null;
  }
  $('c-score').hidden = !layers.score;
}

function toggleSub(on, topic, type, cb, throttle) {
  if (!on) ros.unsubscribe(topic);
  else if (!ros.subs.has(topic)) ros.subscribe(topic, type, cb, throttle);
}

// ---------- 消息处理 ----------
function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

function onConnState(s, host) {
  if (s === 'open') setChip('c-conn', '已连接 ' + host, 'ok');
  else if (s === 'connecting') setChip('c-conn', '连接中', 'warn');
  else setChip('c-conn', '断开，重连中', 'bad');
  ugv.online = s === 'open';
  $('b-stop').disabled = !ugv.online;
  for (const btn of $('ctl').querySelectorAll('button:not(#b-stop)')) btn.disabled = !ugv.online || maps.changing;
  if (s === 'closed') {
    ugvAt = ugvPoseAt = -Infinity;
    ugvState = null;
    ugv.session++;
    ugv.battery = ugv.charge = ugv.floor = ugv.speed = st.charge = null;
    setChip('c-batt', '—');
    setChip('c-chg', '—');
    maps.onMapDisconnect();
  }
  if (ugv.online && $('maps').classList.contains('open')) maps.loadMapCatalog();
  onState(ugv);
}

function displayMap(m) {
  const i = m.info;
  const key = [i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y].join(',');
  const changed = !st.map || st.map.key !== key;
  st.map = { ...gridToImage(m, mapColor), key, data: m.data, frame: m.header?.frame_id };
  verifyTrackGrid();
  if (changed) {
    if (st.floor && pointsFloor !== st.floor) loadPoints();
    if (visible && W && H) fitView();
    else view.fitted = false;
  }
  redraw();
}

function onCostmap(m) {
  if (maps.changing) return;
  st.costmap = gridToImage(m, costColor);
  redraw();
}

function onPose(m) {
  if (maps.changing) return;
  const p = m.pose;
  const pose = { x: p.position.x, y: p.position.y, yaw: yawOf(p.orientation), t: performance.now() };
  if (![pose.x, pose.y, pose.yaw].every(Number.isFinite)) return;
  ugv.pose = { x: pose.x, y: pose.y, yawDeg: pose.yaw * 180 / Math.PI, at: pose.t };
  onState(ugv);
  const last = st.trail[st.trail.length - 1];
  if (!last || Math.hypot(pose.x - last[0], pose.y - last[1]) > 0.03) {
    st.trail.push([pose.x, pose.y]);
    if (st.trail.length > 3000) st.trail.shift();
  }
  st.pose = pose;
  if (view.follow) centerOn(pose.x, pose.y);
  updatePoseChip();
  redraw();
}

function onScan(m) {
  if (maps.changing) return;
  st.scan = m;
  redraw();
}

function onPath(m) {
  if (maps.changing) return;
  st.path = m.poses.map((p) => [p.pose.position.x, p.pose.position.y]);
  redraw();
}

// status：1 进行中，2 到达。强停后会一直停在 1，没有「取消」状态。
function onNav(m) {
  if (maps.changing) return;
  st.nav = { ...m, t: performance.now() };
  if (m.status === 2 && (!embedded || st.charging)) {
    st.stopped = false;
    st.active = null;
  }
  updateNavChip();
  redraw();
}

function updateNavChip() {
  if (st.charging) {
    const v = st.charging.moved ? st.task : null;
    return setChip('c-nav', '回充·' + (v === null ? '已下发' : TASK_TEXT[v] || '状态 ' + v), v === 87 ? 'bad' : 'warn');
  }
  if (st.stopped) return setChip('c-nav', '已叫停', 'bad');
  if (embedded && ugvFresh()) return setChip('c-nav', 'UGV · ' + ugvState, ugvState === 'MOVING' ? 'warn' : 'ok');
  if (!st.nav) return setChip('c-nav', '—');
  const s = st.nav.status;
  setChip('c-nav', { 1: '进行中', 2: '已到达' }[s] || '状态 ' + s, s === 1 ? 'warn' : s === 2 ? 'ok' : '');
}

function onPower(m) {
  const v = ugv.battery = m.data;
  onState(ugv);
  setChip('c-batt', v + '%', v > 30 ? 'ok' : v > 15 ? 'warn' : 'bad');
}

// 3/13 正常，1 丢失。重启后旧位姿错了也会报正常，真假要看定位分数。
function onLoc(m) {
  const v = m.data;
  if (maps.changing) return;
  ugv.loc = st.loc = v;
  onState(ugv);
  setChip('c-loc', locText(v), v === 3 || v === 13 ? 'ok' : v === 1 ? 'bad' : 'warn');
}

function locText(v) {
  return v === 3 || v === 13 ? '正常' : v === 1 ? '丢失' : '状态 ' + v;
}

// /androidmsg_chargestatus（manager 发）：41 没充电，44 充电失败，45/46 自动/手动充电中，47/48 自动/手动充满。
const CHARGE_TEXT = { 41: '未充电', 44: '充电失败', 45: '自动充电中', 46: '手动充电中', 47: '已充满', 48: '已充满' };
const CHARGING = new Set([45, 46, 47, 48]);

function onCharge(m) {
  const v = m.data;
  ugv.charge = st.charge = v;
  onState(ugv);
  setChip('c-chg', CHARGE_TEXT[v] || '状态 ' + v, CHARGING.has(v) ? 'ok' : v === 44 ? 'bad' : '');
  if (st.charging && CHARGING.has(v)) endCharging('已对上桩，开始充电', true);
}

// /androidmsg_navigationstatus：manager 主循环一直在发。回充依次是 71 去充电桩 → 85 开始对桩 → 86 对桩成功；
// 87 对桩失败（manager 会自己重试），51 去桩失败，52 没有充电桩，84 开机后没重定位过，3 导航失败。
// 任务结束后 manager 会把状态复位成 83，所以对桩成功后也会看到 83，成功与否以充电状态为准。
const TASK_TEXT = { 71: '去充电桩', 85: '对桩中', 86: '对桩成功', 87: '对桩失败，重试中', 51: '去桩失败',
                    52: '没有充电桩', 84: '没重定位过', 83: '已取消', 3: '导航失败' };

function onTaskStatus(m) {
  const v = m.data, c = st.charging;
  st.task = v;
  if (!c) return;
  // 刚发 /autocharge 时还是旧状态，变过一次之后才算 manager 接手了。
  if (v !== c.before) c.moved = true;
  if (!c.moved) return updateNavChip();
  if (v === 86 || (v === 83 && CHARGING.has(st.charge))) endCharging('已对上桩，开始充电', true);
  else if (v === 51 || v === 52 || v === 3 || v === 83) endCharging('回充结束：' + TASK_TEXT[v]);
  else updateNavChip();
}

function endCharging(text, ok = false) {
  st.charging = null;
  st.active = null;
  toast(text, ok);
  updateNavChip();
  redraw();
}

// /local_global_score[1]：定位对时约 0.86，错时约 0.29。
function onScore(m) {
  const v = m.data[1];
  if (v === undefined || v === null) return;
  setChip('c-score', v.toFixed(2), v >= 0.6 ? 'ok' : v >= 0.4 ? 'warn' : 'bad');
}

function onOdom(m) {
  const t = m.twist.twist;
  ugv.speed = Number.isFinite(t.linear.x) ? t.linear.x : null;
  onState(ugv);
  if (!Number.isFinite(t.angular?.z) || !Number.isFinite(ugv.speed)) return;
  st.vel = { v: t.linear.x, w: t.angular.z, time: performance.now() };
  $('m-vel').textContent = t.linear.x.toFixed(2);
  $('turn-rate').textContent = '角速度 ' + deg(t.angular.z) + '°/s';
  setChip('c-vel', `${t.linear.x.toFixed(2)} m/s ${(t.angular.z * 180 / Math.PI).toFixed(0)}°/s`);
}

// 车端每次调用都会 check_map 重读地图 json，所以只在连上和地图变化时调用。
let pointsRequest = 0, pointsFloor = null;
async function loadPoints() {
  if (maps.changing || !st.floor) return;
  pointsFloor = st.floor;
  const request = ++pointsRequest;
  try {
    const r = await ros.call('/list_navi_points');
    if (request !== pointsRequest) return;
    // z 是朝向，单位是度。
    const conv = (sys) => (p) => ({ name: p.point_name, id: p.point_id, x: p.x, y: p.y,
                                     yaw: p.z * Math.PI / 180, sys });
    st.points = [...(r.list_navi_points || []).map(conv(false)),
                 ...(r.list_system_points || []).map(conv(true))];
    ugv.points = (r.list_navi_points || []).map(p => ({
      id: p.point_id, name: p.point_name, x: p.x, y: p.y, yawDeg: p.z,
    }));
    onState(ugv);
    redraw();
  } catch (e) {
    if (request !== pointsRequest) return;
    pointsFloor = null;
    toast('导航点读取失败：' + e.message);
  }
}

function clearMapContext() {
  ++pointsRequest;
  pointsFloor = null;
  ugv.pose = ugv.loc = ugv.androidLoc = null;
  ugv.points = [];
  onState(ugv);
  st.map = st.costmap = st.gcost = st.pose = st.scan = st.nav = st.active = null;
  st.path = []; st.points = []; st.trail = [];
  st.loc = null;
  $('point-list').replaceChildren();
  $('points').classList.remove('open');
  joyRelease();
  $('joy').classList.remove('open');
  setPressed('b-joy', false);
  closeConfirm();
  closeReloc();
  setPickMode(null);
  setFollow(false);
  updatePoseChip();
  setChip('c-loc', '—');
  setChip('c-score', '—');
  setChip('c-cur', '—');
  updateNavChip();
}

// ---------- 栅格 ----------
function gridToImage(m, color) {
  const { width: w, height: h } = m.info;
  const cv = document.createElement('canvas');
  cv.width = w;
  cv.height = h;
  const g = cv.getContext('2d');
  const img = g.createImageData(w, h);
  for (let i = 0; i < w * h; i++) color(m.data[i], img.data, i * 4);
  g.putImageData(img, 0, 0);
  return { info: m.info, canvas: cv };
}

function mapColor(v, d, k) {
  if (v < 0) {
    d[k] = 112; d[k + 1] = 120; d[k + 2] = 130;
  } else {
    const g = 245 - Math.round(v * 2.15);
    d[k] = d[k + 1] = d[k + 2] = g;
  }
  d[k + 3] = 255;
}

// 代价图是 int8：0 空闲，-1 未知（255），其余按障碍着色。
function costColor(v, d, k) {
  d[k] = 230; d[k + 1] = 40; d[k + 2] = 200;
  d[k + 3] = v === 0 || v === -1 ? 0 : v > 0 ? 20 + v : 140;
}

// ---------- 视图变换 ----------
// 地图 x 朝右、y 朝上，再整体旋转 view.rot。
function w2s(x, y) {
  const c = Math.cos(view.rot), s = Math.sin(view.rot);
  return [view.ox + view.scale * (x * c - y * s), view.oy - view.scale * (x * s + y * c)];
}

function s2w(px, py) {
  const c = Math.cos(view.rot), s = Math.sin(view.rot);
  const xr = (px - view.ox) / view.scale, yr = (view.oy - py) / view.scale;
  return [xr * c + yr * s, -xr * s + yr * c];
}

// 平移视图，让世界点 (wx, wy) 落到屏幕 (px, py)。
function anchor(wx, wy, px, py) {
  const [sx, sy] = w2s(wx, wy);
  view.ox += px - sx;
  view.oy += py - sy;
}

function centerOn(x, y) {
  anchor(x, y, W / 2, H / 2);
}

function fitView() {
  if (!st.map) {
    centerOn(st.pose ? st.pose.x : 0, st.pose ? st.pose.y : 0);
    return redraw();
  }
  const i = st.map.info, o = i.origin.position;
  const w = i.width * i.resolution, h = i.height * i.resolution;
  const c = Math.abs(Math.cos(view.rot)), s = Math.abs(Math.sin(view.rot));
  view.scale = Math.min(Math.max(W - 40, 1) / (w * c + h * s), Math.max(H - 40, 1) / (w * s + h * c));
  centerOn(o.x + w / 2, o.y + h / 2);
  view.fitted = true;
  redraw();
}

function clampScale(k) {
  return Math.min(1000, Math.max(5, k));
}

// ---------- 绘制 ----------
const cv = $('map');
const ctx = cv.getContext('2d');
let dpr = 1, W = 0, H = 0, dirty = false;

function resize() {
  dpr = window.devicePixelRatio || 1;
  const previousCenter = s2w(W / 2, H / 2);
  const viewport = $('viewport');
  if (!visible || !viewport.clientWidth || !viewport.clientHeight) return;
  W = viewport.clientWidth;
  H = viewport.clientHeight;
  cv.width = W * dpr;
  cv.height = H * dpr;
  if (view.follow && st.pose) centerOn(st.pose.x, st.pose.y);
  else if (view.fitted) centerOn(...previousCenter);
  else fitView();
  redraw();
}

function redraw() {
  if (dirty || !visible || document.hidden) return;
  dirty = true;
  requestAnimationFrame(draw);
}

function draw() {
  dirty = false;
  if (!visible || !W || !H) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#111b25';
  ctx.fillRect(0, 0, W, H);
  if (st.map) drawGrid(st.map);
  if (st.gcost && (layers.gcost || pickMode === 'goal' || pending)) drawGrid(st.gcost);
  if (layers.costmap && st.costmap) drawGrid(st.costmap);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  drawMeterGrid();
  drawAxes();
  for (const name of Object.keys(trackSpecs)) {
    if (layers[name] && trackVisible(name)) drawTrack(name);
  }
  if (layers.trail) drawPolyline(st.trail, 'rgba(88,166,255,0.55)', 2, 0.5);
  if (layers.path) drawPolyline(st.path, '#3fb950', 2.5);
  if (st.active) drawPlan(st.active, 'rgba(240,136,62,0.55)');
  if (pending) drawPlan(pending, '#f0883e');
  if (picking) drawPick();
  if (layers.points) drawPoints();
  drawGoal();
  // 重定位拖动和确认时激光画在候选位姿上，车现在位姿上的那份不画，免得两份重叠看不清；发出后再画回来用来核对。
  if ((pickMode === 'reloc' && picking) || (reloc && !reloc.sent)) drawReloc();
  else if (layers.scan || relocating()) drawScan();
  drawRobot();
  drawScaleBar();
}

// Read-only overlay, independent of goal selection and manufacturer navigation.
const trackSpecs = { transfer: null };
if (!checkMapSwitch && location.protocol !== 'file:') {
  for (const [name, url] of [['transfer', '/api/tether-test7']]) {
    fetch(url).then(r => r.ok ? r.json() : null).then(track => {
      trackSpecs[name] = track;
      verifyTrackGrid();
      redraw();
    }).catch(() => { trackSpecs[name] = null; });
  }
}

function verifyTrackGrid() {
  if (!st.map) return;
  const i = st.map.info, p = i.origin.position;
  st.map.matchesTrack = {};
  for (const [name, spec] of Object.entries(trackSpecs)) {
    const g = spec?.grid;
    if (!g) continue;
    // MN 任务只保存整格裁图。叠加前逐格比对车端原图的对应区域，其他路线仍要求全图一致。
    const x = Math.round((g.origin[0] - p.x) / i.resolution);
    const y = Math.round((g.origin[1] - p.y) / i.resolution);
    st.map.matchesTrack[name] = (['map', '/map'].includes(st.map.frame)
      || (st.map.frame === '' && p.z === 0))
      && (spec.stations || (i.width === g.width && i.height === g.height))
      && Math.abs(i.resolution - g.resolution) < 1e-8 && Math.abs(yawOf(i.origin.orientation)) < 1e-6
      && x >= 0 && y >= 0 && x + g.width <= i.width && y + g.height <= i.height
      && Math.abs(p.x + x*i.resolution - g.origin[0]) < 1e-6
      && Math.abs(p.y + y*i.resolution - g.origin[1]) < 1e-6
      && st.map.data.length === i.width*i.height && g.data.length === g.width*g.height
      && g.data.every((v,k) => v === st.map.data[(y + Math.floor(k/g.width))*i.width + x + k%g.width]);
  }
}

function trackVisible(name) {
  const spec = trackSpecs[name];
  return Boolean(spec && !maps.changing && st.map?.matchesTrack?.[name]
    && String(st.floor?.floorId) === spec.floor_id && String(st.floor?.mapId) === spec.map_id);
}

function drawTrack(name) {
  const { points, breaks } = trackSpecs[name];
  const transfer = name === 'transfer';
  const color = transfer ? '#63efe7' : '#e5aaff';
  drawPolyline(points, color, 3);
  for (let i = 0; i < breaks.length - 1; ++i) {
    const [ax, ay] = w2s(...points[Math.floor((breaks[i]+breaks[i+1])/2)]);
    const [bx, by] = w2s(...points[Math.floor((breaks[i]+breaks[i+1])/2)+1]);
    ctx.save();
    ctx.translate(ax, ay);
    ctx.rotate(Math.atan2(by-ay, bx-ax));
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(7, 0); ctx.lineTo(-5, -5); ctx.lineTo(-5, 5); ctx.closePath();
    ctx.fill();
    ctx.restore();
  }
  const labels = trackSpecs[name].stations ? trackSpecs[name].labels
    : transfer ? ['P1 左站', 'P2 右站'] : ['P 起终点', 'B', 'C', 'Q 停车', 'D', 'A'];
  for (const [i, text] of labels.entries()) {
    const [x, y] = w2s(...points[breaks[i]]);
    ctx.beginPath();
    const stop = !i || (!transfer && i === 3);
    ctx.fillStyle = stop ? '#ffcb74' : color;
    ctx.arc(x, y, stop ? 5 : 3, 0, 2 * Math.PI);
    ctx.fill();
    if (transfer || stop || view.scale >= 55) {
      const below = trackSpecs[name].stations ? !i : transfer ? i : [0, 4, 5].includes(i);
      label(text, x + 6, y + (below ? 16 : -6), ctx.fillStyle);
    }
  }
}

function drawGrid(g) {
  const c = Math.cos(view.rot), s = Math.sin(view.rot), k = view.scale * dpr;
  const o = g.info.origin;
  ctx.setTransform(k * c, -k * s, -k * s, -k * c, dpr * view.ox, dpr * view.oy);
  ctx.translate(o.position.x, o.position.y);
  ctx.rotate(yawOf(o.orientation));
  ctx.scale(g.info.resolution, g.info.resolution);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(g.canvas, 0, 0);
}

// 1 m 网格，范围取屏幕四角对应的世界坐标。
function drawMeterGrid() {
  const corners = [s2w(0, 0), s2w(W, 0), s2w(0, H), s2w(W, H)];
  const xs = corners.map((p) => p[0]), ys = corners.map((p) => p[1]);
  const x0 = Math.floor(Math.min(...xs)), x1 = Math.ceil(Math.max(...xs));
  const y0 = Math.floor(Math.min(...ys)), y1 = Math.ceil(Math.max(...ys));
  if (x1 - x0 > 200 || y1 - y0 > 200) return;
  ctx.strokeStyle = 'rgba(88,166,255,0.18)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = x0; x <= x1; x++) line(x, y0, x, y1);
  for (let y = y0; y <= y1; y++) line(x0, y, x1, y);
  ctx.stroke();
}

function line(xa, ya, xb, yb) {
  const [ax, ay] = w2s(xa, ya), [bx, by] = w2s(xb, yb);
  ctx.moveTo(ax, ay);
  ctx.lineTo(bx, by);
}

function drawAxes() {
  ctx.lineWidth = 2;
  for (const [dx, dy, color] of [[0.5, 0, '#f85149'], [0, 0.5, '#3fb950']]) {
    ctx.strokeStyle = color;
    ctx.beginPath();
    line(0, 0, dx, dy);
    ctx.stroke();
  }
}

// breakDist：相邻两点距离超过它就断开（重定位后位姿会跳）。
function drawPolyline(pts, color, width, breakDist = Infinity) {
  if (pts.length < 2) return;
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = 'round';
  ctx.beginPath();
  for (let i = 0; i < pts.length; i++) {
    const [sx, sy] = w2s(pts[i][0], pts[i][1]);
    const jump = i > 0 && Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) > breakDist;
    if (i === 0 || jump) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  }
  ctx.stroke();
}

function label(text, sx, sy, color) {
  ctx.font = '12px system-ui, "Noto Sans CJK SC", sans-serif';
  ctx.lineWidth = 3;
  ctx.strokeStyle = 'rgba(0,0,0,0.75)';
  ctx.strokeText(text, sx, sy);
  ctx.fillStyle = color;
  ctx.fillText(text, sx, sy);
}

function drawPoints() {
  for (const p of st.points) {
    const [sx, sy] = w2s(p.x, p.y);
    const color = p.sys ? '#58a6ff' : '#f0883e';
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(sx, sy - 6);
    ctx.lineTo(sx + 6, sy);
    ctx.lineTo(sx, sy + 6);
    ctx.lineTo(sx - 6, sy);
    ctx.closePath();
    ctx.fill();
    label(p.name, sx + 8, sy + 4, color);
  }
}

function drawGoal() {
  if (!st.nav || st.nav.status !== 1 || st.stopped) return;
  const [sx, sy] = w2s(st.nav.x, st.nav.y);
  ctx.strokeStyle = '#f85149';
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.arc(sx, sy, 9, 0, 2 * Math.PI);
  ctx.stroke();
  label('目标', sx + 11, sy - 8, '#f85149');
}

function forEachScanPoint(fn) {
  const sc = st.scan, p = st.pose;
  if (!sc || !p) return;
  for (let i = 0; i < sc.ranges.length; i++) {
    const r = sc.ranges[i];
    if (!(r >= sc.range_min && r <= sc.range_max)) continue;
    const a = p.yaw + sc.angle_min + i * sc.angle_increment;
    fn(p.x + r * Math.cos(a), p.y + r * Math.sin(a));
  }
}

function drawScan() {
  ctx.fillStyle = '#ff4d4f';
  forEachScanPoint((x, y) => {
    const [sx, sy] = w2s(x, y);
    ctx.fillRect(sx - 1, sy - 1, 2, 2);
  });
}

// 车体系下的激光端点 pts 摆到位姿 p 上画出来。
function drawScanAt(pts, p, color) {
  const c = Math.cos(p.yaw), s = Math.sin(p.yaw);
  ctx.fillStyle = color;
  for (const [bx, by] of pts) {
    const [sx, sy] = w2s(p.x + bx * c - by * s, p.y + bx * s + by * c);
    ctx.fillRect(sx - 1, sy - 1, 2, 2);
  }
}

function drawPlan(t, color) {
  if (t.pts) {
    ctx.setLineDash([6, 4]);
    drawPolyline(t.pts, color, 2.5);
    ctx.setLineDash([]);
  }
  drawGhost(t.x, t.y, t.yaw, color);
  const c = t.check;
  if (c && c.worstPath && c.minPath < CLEAR_WARN) drawGhost(c.worstPath.x, c.worstPath.y, c.worstPath.yaw, '#f85149');
  if (c && c.worstStart && c.minStart < CLEAR_WARN) drawGhost(c.worstStart.x, c.worstStart.y, c.worstStart.yaw, '#f85149');
  if (t.dock) {
    ctx.setLineDash([4, 3]);
    drawGhost(t.dock.x, t.dock.y, t.dock.yaw, '#3fb950');
    ctx.setLineDash([]);
  }
}

// 车体系下的车身轮廓点，每个圆角用 6 段折线。
const BODY_OUTLINE = (() => {
  const ax = BODY_L / 2 - BODY_R, ay = BODY_W / 2 - BODY_R, out = [];
  for (const [cx, cy, a0] of [[ax, ay, 0], [-ax, ay, 0.5], [-ax, -ay, 1], [ax, -ay, 1.5]]) {
    for (let k = 0; k <= 6; k++) {
      const a = (a0 + k / 12) * Math.PI;
      out.push([cx + BODY_R * Math.cos(a), cy + BODY_R * Math.sin(a)]);
    }
  }
  return out;
})();

// 把车体系下的多边形摆到 (x, y, yaw) 处建成路径，由调用方 fill / stroke。
function bodyPoly(pts, x, y, yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  ctx.beginPath();
  pts.forEach(([bx, by], i) => {
    const [sx, sy] = w2s(x + bx * c - by * s, y + bx * s + by * c);
    if (i === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  });
  ctx.closePath();
}

// 在 (x, y, yaw) 处画车身轮廓和朝向：目标位姿、碰撞检查里最危险的位姿。
function drawGhost(x, y, yaw, color) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  bodyPoly(BODY_OUTLINE, x, y, yaw);
  ctx.stroke();
  const [ax, ay] = w2s(x, y), [bx, by] = w2s(x + 0.3 * c, y + 0.3 * s);
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.moveTo(ax, ay);
  ctx.lineTo(bx, by);
  ctx.stroke();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(ax, ay, 4, 0, 2 * Math.PI);
  ctx.fill();
}

function drawPick() {
  if (pickMode === 'reloc') return;  // 在 drawReloc 里连激光一起画
  drawGhost(picking.x, picking.y, pickYaw(picking), '#f0883e');
}

// 拖的时候：候选位姿和实时激光；确认时：拖的位姿（虚框）、微调后的位姿和匹配用的那帧激光。
function drawReloc() {
  if (picking) {
    const p = { x: picking.x, y: picking.y, yaw: pickYaw(picking) };
    drawScanAt(scanPoints(), p, RELOC_RAW);
    drawGhost(p.x, p.y, p.yaw, RELOC_RAW);
  } else if (reloc) {
    ctx.setLineDash([4, 3]);
    drawGhost(reloc.raw.x, reloc.raw.y, reloc.raw.yaw, RELOC_RAW);
    ctx.setLineDash([]);
    drawScanAt(reloc.pts, reloc.fit, RELOC_FIT);
    drawGhost(reloc.fit.x, reloc.fit.y, reloc.fit.yaw, RELOC_FIT);
  }
}

function drawRobot() {
  const p = st.pose;
  if (!p) return;
  const stale = performance.now() - p.t > POSE_STALE_MS;
  ctx.fillStyle = stale ? 'rgba(110,118,129,0.75)' : 'rgba(47,129,247,0.75)';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.5;
  bodyPoly(BODY_OUTLINE, p.x, p.y, p.yaw);
  ctx.fill();
  ctx.stroke();
  // 车头方向：车身前半部的白色三角。
  ctx.fillStyle = '#ffffff';
  bodyPoly([[0.24, 0], [0.02, 0.13], [0.02, -0.13]], p.x, p.y, p.yaw);
  ctx.fill();
}

function drawScaleBar() {
  const len = [0.1, 0.2, 0.5, 1, 2, 5, 10].find((l) => l * view.scale >= 60) || 10;
  const px = len * view.scale, x = 12, y = H - 44;
  ctx.strokeStyle = '#e6e6e6';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x, y - 5);
  ctx.lineTo(x, y);
  ctx.lineTo(x + px, y);
  ctx.lineTo(x + px, y - 5);
  ctx.stroke();
  label(len >= 1 ? len + ' m' : len * 100 + ' cm', x + px + 6, y + 4, '#e6e6e6');
}

// ---------- 交互 ----------
const ptrs = new Map();
let pinch = null;

function canvasPoint(e) {
  const rect = cv.getBoundingClientRect();
  return [e.clientX - rect.left, e.clientY - rect.top];
}

cv.addEventListener('pointerdown', (e) => {
  const [px, py] = canvasPoint(e);
  cv.setPointerCapture(e.pointerId);
  ptrs.set(e.pointerId, [px, py]);
  if (ptrs.size === 2) {
    picking = null;
    startPinch();
  } else if (ptrs.size === 1 && pickMode) {
    const [x, y] = s2w(px, py);
    picking = { x, y, yaw: null, sx: px, sy: py };
    redraw();
  }
});

cv.addEventListener('pointermove', (e) => {
  const [px, py] = canvasPoint(e);
  showCursor(px, py);
  const prev = ptrs.get(e.pointerId);
  if (!prev) return;
  ptrs.set(e.pointerId, [px, py]);
  if (picking && ptrs.size === 1) {
    if (Math.hypot(px - picking.sx, py - picking.sy) > 12) {
      const [x, y] = s2w(px, py);
      picking.yaw = Math.atan2(y - picking.y, x - picking.x);
    }
    return redraw();
  }
  if (ptrs.size === 1) {
    view.ox += px - prev[0];
    view.oy += py - prev[1];
    setFollow(false);
    redraw();
  } else if (ptrs.size === 2 && pinch) {
    const [a, b] = [...ptrs.values()];
    const mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
    view.scale = clampScale(pinch.scale * Math.hypot(a[0] - b[0], a[1] - b[1]) / pinch.dist);
    anchor(pinch.wx, pinch.wy, mx, my);
    setFollow(false);
    redraw();
  }
});

for (const type of ['pointerup', 'pointercancel']) {
  cv.addEventListener(type, (e) => {
    ptrs.delete(e.pointerId);
    pinch = null;
    if (ptrs.size === 2) startPinch();
    if (picking && ptrs.size === 0) {
      if (type === 'pointerup') finishPick();
      else picking = null;
    }
  });
}

function startPinch() {
  const [a, b] = [...ptrs.values()];
  const [wx, wy] = s2w((a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
  pinch = { wx, wy, scale: view.scale, dist: Math.max(1, Math.hypot(a[0] - b[0], a[1] - b[1])) };
}

cv.addEventListener('wheel', (e) => {
  e.preventDefault();
  const [px, py] = canvasPoint(e);
  const [wx, wy] = s2w(px, py);
  view.scale = clampScale(view.scale * Math.exp(-e.deltaY * 0.0015));
  anchor(wx, wy, px, py);
  if (view.follow && st.pose) centerOn(st.pose.x, st.pose.y);
  redraw();
}, { passive: false });

function showCursor(px, py) {
  const [x, y] = s2w(px, py);
  setChip('c-cur', `${x.toFixed(2)}, ${y.toFixed(2)}`);
}

function setPressed(id, active) {
  $(id).classList.toggle('on', active);
  $(id).setAttribute('aria-pressed', String(active));
}

function showViewport() {
  if (matchMedia('(max-width: 959px)').matches) $('viewport').scrollIntoView({ block: 'center' });
}

function setFollow(on) {
  view.follow = on;
  setPressed('b-follow', on);
  if (on && st.pose) {
    centerOn(st.pose.x, st.pose.y);
    redraw();
  }
}

$('b-follow').onclick = () => setFollow(!view.follow);
$('b-fit').onclick = () => {
  setFollow(false);
  fitView();
};
$('b-rot').onclick = () => {
  const [cx, cy] = s2w(W / 2, H / 2);
  view.rot = (view.rot + Math.PI / 2) % (2 * Math.PI);
  savePrefs('ugv_web.rot', view.rot);
  centerOn(cx, cy);
  redraw();
};
$('b-layers').onclick = () => setPressed('b-layers', $('layers').classList.toggle('open'));
$('b-trail').onclick = () => {
  st.trail = [];
  redraw();
};
$('b-points').onclick = loadPoints;

for (const [k, v] of Object.entries(LAYERS)) {
  const lab = document.createElement('label');
  const box = document.createElement('input');
  box.type = 'checkbox';
  box.checked = layers[k];
  box.onchange = () => {
    layers[k] = box.checked;
    savePrefs('ugv_web.layers', layers);
    applyLayerSubs();
    redraw();
  };
  lab.append(box, ' ' + v.label);
  if (v.note) {
    const note = document.createElement('small');
    note.textContent = '（' + v.note + '）';
    lab.append(note);
  }
  $('layer-list').append(lab);
}

// ---------- 操作（阶段 2） ----------
// 接口 2026-10-16～18 都实测过：/navi_stop 5 最快（约 0.7 s 停住，滑行约 5 cm），驱动也会清掉目标；
// /task_op 1/2 暂停/继续要等驱动 0.5 s 看门狗，约 1.2 s 停住；/cmd_vel 停发约 0.8 s 自停。
const CLEAR_BAD = 0.03;   // 最小间隙低于它算可能碰撞
const CLEAR_WARN = 0.08;  // 低于它提示间隙小
const SEARCH = 0.2;       // 碰撞检查在车身外这么远内搜障碍，更远的间隙显示成「> x cm」
const START_SEG = 0.3;    // 离起点这么近的位姿算起步段（停在充电桩上时本来就贴着桩）
const JOY_SPEEDS = [{ label: '慢 0.2 m/s', v: 0.2, w: 0.4 }, { label: '快 0.4 m/s', v: 0.4, w: 0.6 }];

let pickMode = null;  // 在地图上拖位姿的用途：'goal' 设目标，'reloc' 重定位
let picking = null;   // 正在拖的 {x, y, yaw, sx, sy}
let pending = null;   // 等确认的目标 {kind, title, x, y, yaw, point, dock, note, start, pts, check, danger, armed}
let reloc = null;     // 等确认或复核中的重定位 {raw, fit, now, pts, sent}
let joySpeed = 0, joyVec = null, joyTimer = 0;

function sendOrWarn(topic, msg) {
  if (ros.publish(topic, msg)) return true;
  toast('未连接，指令没发出去');
  return false;
}

function stopAll() {
  joyRelease();
  const sent = embedded && ros.publish('/ugv/stop', {});
  if (!sendOrWarn('/navi_stop', { data: 5 }) && !sent) return false;
  // 仅向当前连接补发两次，不向重连后的设备补发旧指令。
  const ws = ros.ws;
  const repeat = () => { if (ros.ws === ws) ros.publish('/navi_stop', { data: 5 }); };
  setTimeout(repeat, 100);
  setTimeout(repeat, 200);
  st.stopped = true;
  st.active = null;
  st.charging = null;  // /navi_stop 5 也会让驱动退出对桩模式（manager 发 motionmode 2）
  closeConfirm();
  closeReloc();
  setPickMode(null);
  updateNavChip();
  toast('已发停止', true);
  redraw();
  return true;
}

function navBusy() {
  if (embedded && (locked || ugvState === 'MOVING')) return true;
  if (st.charging) return true;
  if (st.stopped) return false;
  if (st.active) return true;
  return !!st.nav && st.nav.status === 1 && performance.now() - st.nav.t < 3000;
}

function deg(r) {
  return (r * 180 / Math.PI).toFixed(0);
}

function wrapAngle(a) {
  return Math.atan2(Math.sin(a), Math.cos(a));
}

function poseMsg(x, y, yaw) {
  return { header: { frame_id: 'map' },
           pose: { position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } } };
}

function twist(v, w) {
  return { linear: { x: v, y: 0, z: 0 }, angular: { x: 0, y: 0, z: w } };
}

// ----- 设目标 -----
function setPickMode(mode) {
  pickMode = mode;
  if (mode) showViewport();
  picking = null;
  setPressed('b-goal', mode === 'goal');
  setPressed('b-reloc', mode === 'reloc');
  cv.style.cursor = mode ? 'crosshair' : '';
  if (mode === 'goal') toast('在地图上按下选位置，拖动定朝向', true);
  if (mode === 'reloc') toast('在地图上按下车的实际位置，往车头方向拖', true);
  applyLayerSubs();
  redraw();
}

// 只点不拖时，设目标的朝向取车指向目标的方向，重定位沿用车现在的朝向。
function pickYaw(t) {
  if (t.yaw !== null) return t.yaw;
  const p = st.pose;
  if (pickMode === 'reloc') return p ? p.yaw : 0;
  return p ? Math.atan2(t.y - p.y, t.x - p.x) : 0;
}

function finishPick() {
  const t = picking, mode = pickMode;
  const yaw = pickYaw(t);
  if (mode === 'reloc') {
    // 先建好 reloc 再退出拖动模式，激光订阅不会被断开。
    relocPreview({ x: t.x, y: t.y, yaw });
    return setPickMode(null);
  }
  setPickMode(null);
  preview({ kind: 'goal', x: t.x, y: t.y, yaw,
            title: `去 (${t.x.toFixed(2)}, ${t.y.toFixed(2)})，朝向 ${deg(yaw)}°` });
}

// ----- 规划预览和碰撞检查 -----
async function preview(t) {
  if (embedded && navBusy()) return toast('控制被占用，请先核对当前导航状态');
  t.session = ugv.session;
  const p = st.pose;
  if (!p) return toast('还没有车的位姿');
  pending = t;
  t.start = { x: p.x, y: p.y, yaw: p.yaw };
  $('cf-title').textContent = t.title;
  setConfirmInfo('规划中…');
  setGoButton(true, '出发', false);
  $('confirm').classList.add('open');
  redraw();
  let r;
  try {
    r = await ros.call('/get_plan_movebase', { start: poseMsg(p.x, p.y, p.yaw), goal: poseMsg(t.x, t.y, t.yaw) }, 8000);
  } catch (e) {
    if (pending === t) setConfirmInfo('规划失败：' + e.message, 'bad');
    return;
  }
  if (pending !== t) return;
  t.pts = (r.path || []).map((q) => [q.pose.position.x, q.pose.position.y]);
  if (t.pts.length < 2) {
    const v = gridValue(st.gcost, t.x, t.y);
    return setConfirmInfo(v !== 0 && v !== -1 && v !== undefined
      ? '规划失败：目标离障碍太近，在禁行区里（紫色区域）' : '规划失败：没有路径', 'bad');
  }
  t.check = checkPlan(t.pts, t.yaw);

  const parts = [`路径 ${pathLength(t.pts).toFixed(2)} m`];
  let level = 'ok';
  const c = t.check;
  const cm = (v) => (v > c.limit ? `> ${Math.floor(c.limit * 100)}` : (v * 100).toFixed(0)) + ' cm';
  if (!c) {
    parts.push('还没收到地图，没做碰撞检查');
    level = 'warn';
  } else {
    parts.push(`间隙：路上 ${cm(c.minPath)}，起步 ${cm(c.minStart)}（现在 ${cm(c.now)}）`);
    // 起步段只要不比现在更贴近障碍（容差半个 5 cm 栅格）就不算碰撞：停在充电桩上时车尾本来就贴着桩。
    const startBad = c.minStart < CLEAR_BAD && c.minStart < c.now - 0.025;
    if (c.minPath < CLEAR_BAD || startBad) level = 'bad';
    else if (c.minPath < CLEAR_WARN || c.minStart < CLEAR_WARN) level = 'warn';
    if (c.now < CLEAR_BAD) parts.push('车现在就贴着障碍（可能在充电桩上）');
    if (!c.withScan) parts.push('激光图层关着，只查了地图');
  }
  const end = t.pts[t.pts.length - 1];
  const off = Math.hypot(end[0] - t.x, end[1] - t.y);
  if (off > 0.1) {
    parts.push(`路径终点离目标 ${off.toFixed(2)} m`);
    if (level === 'ok') level = 'warn';
  }
  if (t.note) parts.push(t.note);
  setConfirmInfo(parts.join('，'), level);
  t.danger = level !== 'ok';
  const verb = t.kind === 'charge' ? '回充' : '出发';
  setGoButton(false, level === 'bad' ? '可能碰撞，仍要' + verb : t.danger ? '仍要' + verb : verb, t.danger);
  redraw();
}

function gridValue(g, x, y) {
  if (!g) return undefined;
  const i = g.info, c = Math.floor((x - i.origin.position.x) / i.resolution);
  const r = Math.floor((y - i.origin.position.y) / i.resolution);
  return c < 0 || r < 0 || c >= i.width || r >= i.height ? undefined : g.data[r * i.width + c];
}

function pathLength(pts) {
  let len = 0;
  for (let i = 1; i < pts.length; i++) len += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return len;
}

// 沿路径取车的位姿：路径点去重后用前后 3 个点算切向（规划结果不带朝向），
// 起点和终点的原地转向按最短方向每 10° 取一个。
function poseSamples(pts, p, goalYaw) {
  // 规划器把起点吸附到 5 cm 栅格，开头几个点可能比车的真实位置更靠近障碍，换成真实位姿。
  let k = 0;
  while (k < pts.length - 1 && Math.hypot(pts[k][0] - p.x, pts[k][1] - p.y) <= 0.05) k++;
  const raw = [[p.x, p.y], ...pts.slice(k)];
  const q = raw.filter((a, i) => i === 0 || a[0] !== raw[i - 1][0] || a[1] !== raw[i - 1][1]);
  const yawAt = (i) => {
    const a = q[Math.max(0, i - 3)], b = q[Math.min(q.length - 1, i + 3)];
    return Math.atan2(b[1] - a[1], b[0] - a[0]);
  };
  const out = [];
  const turn = (x, y, from, to) => {
    const d = wrapAngle(to - from), n = Math.max(1, Math.ceil(Math.abs(d) / (Math.PI / 18)));
    for (let k = 0; k <= n; k++) out.push({ x, y, yaw: from + d * k / n });
  };
  if (q.length < 2) return [{ x: p.x, y: p.y, yaw: p.yaw }];
  turn(p.x, p.y, p.yaw, yawAt(0));
  for (let i = 0; i < q.length; i++) out.push({ x: q[i][0], y: q[i][1], yaw: yawAt(i) });
  const last = q[q.length - 1];
  turn(last[0], last[1], yawAt(q.length - 1), goalYaw);
  return out;
}

// 车体系点 (bx, by) 到车身圆角矩形边缘的距离，在车身内为负。
function bodyDist(bx, by) {
  const qx = Math.abs(bx) - (BODY_L / 2 - BODY_R), qy = Math.abs(by) - (BODY_W / 2 - BODY_R);
  return Math.hypot(Math.max(qx, 0), Math.max(qy, 0)) + Math.min(Math.max(qx, qy), 0) - BODY_R;
}

// 车身取圆角矩形（BODY_*），障碍取地图占据栅格（≥50）加当前激光端点，
// 每个位姿算车身到最近障碍的间隙。返回现在、起步段、路上三个最小间隙和对应位姿，没有地图时返回 null。
function checkPlan(pts, goalYaw) {
  const g = st.map, p = st.pose;
  if (!g || !p) return null;
  const { width: w, height: h, resolution: res } = g.info;
  const ox = g.info.origin.position.x, oy = g.info.origin.position.y;
  const occ = new Uint8Array(w * h);
  for (let i = 0; i < w * h; i++) if (g.data[i] >= 50) occ[i] = 1;
  forEachScanPoint((x, y) => {
    const c = Math.floor((x - ox) / res), r = Math.floor((y - oy) / res);
    if (c >= 0 && r >= 0 && c < w && r < h) occ[r * w + c] = 1;
  });
  // 搜索窗口取车身外接圆再往外 SEARCH，窗口外的障碍离车身一定超过 SEARCH。
  const R = Math.ceil((Math.hypot(BODY_L / 2, BODY_W / 2) + SEARCH) / res);
  const clearAt = (s) => {
    let best = Infinity;
    const c = Math.cos(s.yaw), sn = Math.sin(s.yaw);
    const ci = Math.floor((s.x - ox) / res), ri = Math.floor((s.y - oy) / res);
    for (let dr = -R; dr <= R; dr++) {
      const rr = ri + dr;
      if (rr < 0 || rr >= h) continue;
      for (let dc = -R; dc <= R; dc++) {
        const cc = ci + dc;
        if (cc < 0 || cc >= w || !occ[rr * w + cc]) continue;
        const dx = ox + (cc + 0.5) * res - s.x, dy = oy + (rr + 0.5) * res - s.y;
        const d = bodyDist(dx * c + dy * sn, -dx * sn + dy * c) - res / 2;
        if (d < best) best = d;
      }
    }
    return best;
  };
  const r = { now: clearAt(p), minStart: Infinity, minPath: Infinity, worstStart: null, worstPath: null,
              limit: SEARCH - res / 2, withScan: !!st.scan };
  for (const s of poseSamples(pts, p, goalYaw)) {
    const d = clearAt(s);
    if (Math.hypot(s.x - p.x, s.y - p.y) < START_SEG) {
      if (d < r.minStart) [r.minStart, r.worstStart] = [d, s];
    } else if (d < r.minPath) {
      [r.minPath, r.worstPath] = [d, s];
    }
  }
  return r;
}

function setConfirmInfo(text, level = '') {
  setInfo('cf-info', text, level);
}

function setInfo(id, text, level = '') {
  $(id).textContent = text;
  $(id).className = level ? level + '-t' : '';
}

function setGoButton(disabled, text, danger) {
  const b = $('cf-go');
  b.disabled = disabled;
  b.textContent = text;
  b.className = 'go' + (danger ? ' danger' : '');
}

function closeConfirm() {
  pending = null;
  $('confirm').classList.remove('open');
  redraw();
}

function go() {
  const t = pending, p = st.pose;
  if (!t || !t.pts || !p) return;
  // 规划之后车动过，旧路径的碰撞检查不算数，重新规划。
  if (Math.hypot(p.x - t.start.x, p.y - t.start.y) > 0.1 || Math.abs(wrapAngle(p.yaw - t.start.yaw)) > 0.2) {
    toast('车动过了，重新规划', true);
    return preview({ ...t, pts: null, check: null, armed: false });
  }
  if (t.danger && !t.armed) {
    t.armed = true;
    setGoButton(false, '再点一次确认', true);
    return;
  }
  if (embedded && (locked || navBusy() || ugv.session !== t.session)) return closeConfirm();
  if (embedded && t.kind !== 'charge') {
    if (!ugvFresh() || !['IDLE','ARRIVED'].includes(ugvState) ||
        performance.now() - ugvPoseAt >= POSE_STALE_MS || !ugv.localized()) {
      return toast('等待 UGV 空闲及车图定位，请检查车载底座');
    }
    const poses = t.pts.map(([x,y],i) => {
      const next = t.pts[i+1];
      return poseMsg(x, y, next ? Math.atan2(next[1]-y,next[0]-x) : t.yaw);
    });
    if (!sendOrWarn('/ugv/path', {header:{frame_id:'map'}, poses})) return;
    st.path = t.pts;
  } else if (t.kind === 'goal') {
    if (!sendOrWarn('/move_base_simple/goal', poseMsg(t.x, t.y, t.yaw))) return;
  } else if (t.kind === 'charge') {
    // manager 收到后清空任务队列，把充电桩点排进去：导航到充电桩点，再让驱动自己对桩。
    if (!sendOrWarn('/autocharge', { data: 1 })) return;
    st.charging = { before: st.task, moved: false };
    toast('已发回充', true);
  } else {
    if (!st.floor) return toast('还没收到 /current_floormap，不知道地图 ID');
    // 返回 status −1 不代表失败（10.16 实测），只把原始结果显示出来。
    ros.call('/navi_targegoalplan', { type: 0, floor_id: st.floor.floorId, map_id: st.floor.mapId,
                                      point_id: Number(t.point.id) }, 10000)
      .then((r) => toast(`按点位导航已下发（status ${r.status}${r.msg ? '，' + r.msg : ''}）`, true))
      .catch((e) => toast('按点位导航调用失败：' + e.message));
  }
  st.stopped = false;
  st.active = t;
  pending = null;
  $('confirm').classList.remove('open');
  updateNavChip();
  redraw();
}

// ----- 手动重定位 -----
// 在地图上拖出车的实际位姿当初值，网页里用当前这帧激光和地图做局部匹配微调，
// 确认后调 /set_relocation：manager 原样转发 /initialpose 给 cartographer，cartographer 还会在附近再匹配一次。
// 车端收到后约 2.3 s 不发 /tracked_pose，3.5 s 后恢复（10.18 实测），复核只看这之后的位姿。导航时绝不能重定位。
const RELOC_RAW = '#a371f7', RELOC_FIT = '#39c5cf';
const RELOC_SETTLE = 3500;
// 吻合度：激光端点 1.5 格内有占据栅格的比例。10.21 室内地图上位姿对的时候约 0.67（杂物多，有些点打在图外）。
const MATCH_OK = 0.55, MATCH_WARN = 0.4;
// RViz 2D Pose Estimate 的默认协方差，cartographer 不看它。
const RELOC_COV = Array.from({ length: 36 }, (_, i) => (i === 0 || i === 7 ? 0.25 : i === 35 ? 0.0685 : 0));

function relocating() {
  return pickMode === 'reloc' || !!reloc;
}

function relocBlocked() {
  if (navBusy()) return '导航进行中，先按停止再重定位';
  if (joyTimer) return '摇杆在用，松手再重定位';
  if (st.vel && (Math.abs(st.vel.v) > 0.02 || Math.abs(st.vel.w) > 0.05)) return '车在动，停稳再重定位';
  if (!st.map) return '还没收到地图';
  return '';
}

// 当前这帧激光的有效端点（车体系）。
function scanPoints() {
  const sc = st.scan, out = [];
  if (!sc) return out;
  for (let i = 0; i < sc.ranges.length; i++) {
    const r = sc.ranges[i];
    if (!(r >= sc.range_min && r <= sc.range_max)) continue;
    const a = sc.angle_min + i * sc.angle_increment;
    out.push([r * Math.cos(a), r * Math.sin(a)]);
  }
  return out;
}

// 每格到最近占据栅格（≥50）的距离，单位是格。两遍倒角距离变换，结果挂在地图对象上缓存。
function distField(g) {
  if (g.dist) return g.dist;
  const { width: w, height: h } = g.info, D = new Float32Array(w * h), s2 = Math.SQRT2;
  for (let i = 0; i < w * h; i++) D[i] = g.data[i] >= 50 ? 0 : 1e9;
  const relax = (i, j, d) => {
    if (D[j] + d < D[i]) D[i] = D[j] + d;
  };
  for (let r = 0; r < h; r++) {
    for (let c = 0; c < w; c++) {
      const i = r * w + c;
      if (c > 0) relax(i, i - 1, 1);
      if (r === 0) continue;
      relax(i, i - w, 1);
      if (c > 0) relax(i, i - w - 1, s2);
      if (c < w - 1) relax(i, i - w + 1, s2);
    }
  }
  for (let r = h - 1; r >= 0; r--) {
    for (let c = w - 1; c >= 0; c--) {
      const i = r * w + c;
      if (c < w - 1) relax(i, i + 1, 1);
      if (r === h - 1) continue;
      relax(i, i + w, 1);
      if (c < w - 1) relax(i, i + w + 1, s2);
      if (c > 0) relax(i, i + w - 1, s2);
    }
  }
  g.dist = D;
  return D;
}

// 激光端点 pts 摆到位姿 p 上和地图比。hard 为真时返回吻合度；
// 否则返回按距离线性衰减（4 格外为 0）的平均分，给搜索用，比 0/1 计数平滑。
function matchScore(pts, p, hard) {
  const g = st.map, D = distField(g);
  const { width: w, height: h, resolution: res } = g.info;
  const ox = g.info.origin.position.x, oy = g.info.origin.position.y;
  const c = Math.cos(p.yaw), s = Math.sin(p.yaw);
  let sum = 0;
  for (const [bx, by] of pts) {
    const ci = Math.floor((p.x + bx * c - by * s - ox) / res), ri = Math.floor((p.y + bx * s + by * c - oy) / res);
    if (ci < 0 || ri < 0 || ci >= w || ri >= h) continue;
    const d = D[ri * w + ci];
    sum += hard ? (d <= 1.5 ? 1 : 0) : Math.max(0, 1 - d / 4);
  }
  return pts.length ? sum / pts.length : 0;
}

// 在 p 附近 ±r（步长 step）、±a（步长 astep）网格搜索得分最高的位姿。
function searchPose(pts, p, r, step, a, astep) {
  let best = p, bestV = -1;
  const n = Math.round(r / step), m = Math.round(a / astep);
  for (let i = -n; i <= n; i++) {
    for (let j = -n; j <= n; j++) {
      for (let k = -m; k <= m; k++) {
        const q = { x: p.x + i * step, y: p.y + j * step, yaw: p.yaw + k * astep };
        const v = matchScore(pts, q, false);
        if (v > bestV) [best, bestV] = [q, v];
      }
    }
  }
  return best;
}

// 粗搜 ±0.5 m / ±30°（激光每 4 个点取 1 个），再在结果附近 ±5 cm / ±2.5° 细搜。
// 10.21 室内实测：初值偏 0.5 m、30° 以内都能拉回到 1 cm、0.2° 以内，约 60 ms；偏 40° 就拉不回来。
function refinePose(pts, p) {
  const coarse = searchPose(pts.filter((_, i) => i % 4 === 0), p, 0.5, 0.05, Math.PI / 6, Math.PI / 72);
  const fine = searchPose(pts, coarse, 0.05, 0.0125, Math.PI / 72, Math.PI / 360);
  return { ...fine, yaw: wrapAngle(fine.yaw) };
}

function pct(v) {
  return (v * 100).toFixed(0) + '%';
}

function poseText(p) {
  return `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${deg(p.yaw)}°)`;
}

function matchLevel(v) {
  return v >= MATCH_OK ? 'ok' : v >= MATCH_WARN ? 'warn' : 'bad';
}

function relocPreview(raw) {
  const why = relocBlocked();
  if (why) return toast(why);
  const pts = scanPoints();
  if (!pts.length) return toast('还没收到激光，稍等再拖');
  const fit = refinePose(pts, raw);
  raw.score = matchScore(pts, raw, true);
  fit.score = matchScore(pts, fit, true);
  const now = st.pose ? matchScore(pts, st.pose, true) : null;
  reloc = { raw, fit, now, pts, sent: null };
  const moved = Math.hypot(fit.x - raw.x, fit.y - raw.y), turned = Math.abs(wrapAngle(fit.yaw - raw.yaw));
  const lines = [
    `拖的位姿 ${poseText(raw)}：吻合度 ${pct(raw.score)}`,
    `微调后 ${poseText(fit)}：吻合度 ${pct(fit.score)}（挪了 ${(moved * 100).toFixed(0)} cm、转了 ${deg(turned)}°）`,
  ];
  if (now !== null) lines.push(`车端现在的位姿：吻合度 ${pct(now)}`);
  if (fit.score < MATCH_WARN) lines.push('微调后也对不上，初值可能偏太多（超过 0.5 m 或 30°），重新拖一次');
  else if (now !== null && now >= fit.score - 0.03) lines.push('车端现在的位姿已经和地图吻合，可能不用重定位');
  setInfo('rl-info', lines.join('\n'), matchLevel(fit.score));
  setRelocButtons(true);
  $('reloc').classList.add('open');
  applyLayerSubs();
  redraw();
}

function setRelocButtons(choosing) {
  $('rl-raw').hidden = $('rl-go').hidden = !choosing;
  $('rl-cancel').textContent = choosing ? '取消' : '关闭';
}

function closeReloc() {
  reloc = null;
  $('reloc').classList.remove('open');
  applyLayerSubs();
  redraw();
}

async function sendReloc(p) {
  const r0 = reloc;
  if (!r0 || r0.sent) return;
  const why = relocBlocked();
  if (why) return setInfo('rl-info', why, 'bad');
  setRelocButtons(false);
  setInfo('rl-info', `已发 ${poseText(p)}，等车端定位刷新（约 4 s）…`);
  const point = { header: { frame_id: 'map' }, pose: { pose: poseMsg(p.x, p.y, p.yaw).pose, covariance: RELOC_COV } };
  let r;
  try {
    r = await ros.call('/set_relocation', { point });
  } catch (e) {
    if (reloc === r0) setInfo('rl-info', '/set_relocation 调用失败：' + e.message, 'bad');
    return;
  }
  if (reloc !== r0) return;
  // result 1 是 manager 还没拿到地图 TF；0 只说明转发出去了，对不对看下面的复核。
  if (r.result !== 0) return setInfo('rl-info', `车端没接受（result ${r.result}，地图还没就绪）`, 'bad');
  r0.sent = { ...p, t: performance.now() };
  st.trail = [];
  redraw();
  setTimeout(() => checkReloc(r0), RELOC_SETTLE);
}

// 复核：车端位姿和发出的差多少，新位姿下激光和地图的吻合度。
function checkReloc(r0) {
  if (reloc !== r0) return;
  const s = r0.sent, p = st.pose;
  if (!p || p.t < s.t + RELOC_SETTLE) {
    if (performance.now() - s.t > 10000) {
      return setInfo('rl-info', '10 s 内没收到新的 /tracked_pose，车端可能没处理，看一下车的状态', 'bad');
    }
    return setTimeout(() => checkReloc(r0), 500);
  }
  const score = matchScore(scanPoints(), p, true);
  const d = Math.hypot(p.x - s.x, p.y - s.y), a = Math.abs(wrapAngle(p.yaw - s.yaw));
  const level = st.loc === 1 ? 'bad' : matchLevel(score);
  setInfo('rl-info', [
    `车端位姿 ${poseText(p)}，和发出的差 ${(d * 100).toFixed(1)} cm、${(a * 180 / Math.PI).toFixed(1)}°`,
    `激光和地图吻合度 ${pct(score)}，定位状态 ${st.loc === null ? '—' : locText(st.loc)}`,
    level === 'ok' ? '重定位完成' : '吻合度偏低，看一下红色激光和地图是不是对齐了，不对就重新拖',
  ].join('\n'), level);
}

// ----- 摇杆：按住才发，10 Hz；松手、切后台都会发零 -----
function joyMove(e) {
  const r = $('joy').getBoundingClientRect(), R = r.width / 2;
  let dx = (e.clientX - r.left - R) / R, dy = (e.clientY - r.top - R) / R;
  const n = Math.hypot(dx, dy);
  if (n > 1) {
    dx /= n;
    dy /= n;
  }
  joyVec = [dx, dy];
  $('knob').style.transform = `translate(${dx * R * 0.7}px, ${dy * R * 0.7}px)`;
}

function joySend() {
  if (!joyVec) return;
  const s = JOY_SPEEDS[joySpeed];
  const dz = (a) => (Math.abs(a) < 0.15 ? 0 : a);
  ros.publish('/cmd_vel', twist(-dz(joyVec[1]) * s.v, -dz(joyVec[0]) * s.w));
}

function joyRelease() {
  if (!joyTimer) return;
  clearInterval(joyTimer);
  joyTimer = 0;
  joyVec = null;
  $('knob').style.transform = '';
  ros.publish('/cmd_vel', twist(0, 0));
}

$('joy').addEventListener('pointerdown', (e) => {
  if (e.button !== 0 || !e.isPrimary || !visible || !ros.isOpen() || document.hidden) return;
  if (e.target.id === 'joy-speed' || joyTimer || maps.changing) return;
  if (navBusy()) return toast('导航进行中，先按停止再用摇杆');
  $('joy').setPointerCapture(e.pointerId);
  joyMove(e);
  joySend();
  joyTimer = setInterval(joySend, 100);
});
$('joy').addEventListener('pointermove', (e) => {
  if (joyTimer) joyMove(e);
});
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) $('joy').addEventListener(type, joyRelease);
addEventListener('blur', joyRelease);
addEventListener('pagehide', joyRelease);
document.addEventListener('visibilitychange', () => {
  if (document.hidden) joyRelease();
  applyLayerSubs();
  if (!document.hidden) resize();
});
$('joy-speed').textContent = JOY_SPEEDS[0].label;
$('joy-speed').onclick = () => {
  joySpeed = (joySpeed + 1) % JOY_SPEEDS.length;
  $('joy-speed').textContent = JOY_SPEEDS[joySpeed].label;
};

// ----- 按钮 -----
// 停止用 pointerdown，比 click 早一个松手的时间。
$('b-stop').addEventListener('pointerdown', stopAll);
$('b-stop').addEventListener('click', e => { if (e.detail === 0) stopAll(); });
$('b-pause').onclick = () => {
  if (sendOrWarn('/task_op', { data: 1 })) toast('已发暂停', true);
};
$('b-resume').onclick = () => {
  if (sendOrWarn('/task_op', { data: 2 })) toast('已发继续', true);
};
$('b-goal').onclick = () => {
  closeConfirm();
  closeReloc();
  $('points').classList.remove('open');
  setPickMode(pickMode === 'goal' ? null : 'goal');
};
$('b-nav').onclick = () => {
  closeConfirm();
  closeReloc();
  setPickMode(null);
  const list = $('point-list');
  list.textContent = '';
  // 系统点（充电桩、初始点、桩位置）贴着充电桩，导航过去可能撞桩，不列出来。
  const pts = st.points.filter((p) => !p.sys);
  if (!pts.length) list.textContent = '没有点位';
  for (const p of pts) {
    const b = document.createElement('button');
    b.textContent = `${p.name}　(${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${deg(p.yaw)}°)`;
    b.onclick = () => {
      $('points').classList.remove('open');
      preview({ kind: 'point', point: p, x: p.x, y: p.y, yaw: p.yaw, title: `去点位 ${p.name}` });
    };
    list.append(b);
  }
  $('points').classList.toggle('open');
};
$('pt-close').onclick = () => $('points').classList.remove('open');
$('cf-cancel').onclick = closeConfirm;
$('cf-go').onclick = go;
$('b-reloc').onclick = () => {
  closeConfirm();
  closeReloc();
  $('points').classList.remove('open');
  if (pickMode === 'reloc') return setPickMode(null);
  const why = relocBlocked();
  if (why) return toast(why);
  setPickMode('reloc');
};
$('rl-cancel').onclick = closeReloc;
$('rl-raw').onclick = () => reloc && sendReloc(reloc.raw);
$('rl-go').onclick = () => reloc && sendReloc(reloc.fit);
$('b-charge').onclick = () => {
  closeReloc();
  setPickMode(null);
  $('points').classList.remove('open');
  if (CHARGING.has(st.charge)) return toast(`车已经在充电（${CHARGE_TEXT[st.charge]}）`, true);
  const dock = st.points.find((p) => p.sys && p.name === '充电桩');
  if (!dock) return toast('地图里没有充电桩点，先在 App 里设好');
  const home = st.points.find((p) => p.sys && p.name === '初始点');
  preview({ kind: 'charge', x: dock.x, y: dock.y, yaw: dock.yaw, dock: home,
            title: '回充：先去充电桩点，再由车自己对桩',
            note: '对桩段由车自己完成，不在检查里' + (home ? '（绿色虚框是初始点，即充电时车的位置）' : '') });
};
$('b-joy').onclick = () => {
  const open = !$('joy').classList.contains('open');
  if (!open) joyRelease();
  $('joy').classList.toggle('open', open);
  setPressed('b-joy', open);
  if (open) showViewport();
};
addEventListener('keydown', (e) => {
  if (!visible || e.key !== 'Escape' || (embedded && document.activeElement !== host)) return;
  if ($('maps').classList.contains('open')) return maps.closeMapPanel();
  setPickMode(null);
  closeConfirm();
  closeReloc();
  $('points').classList.remove('open');
});

// ---------- 状态栏 ----------
function setChip(id, text, level = '') {
  const el = $(id);
  el.lastChild.textContent = text;
  el.dataset.level = level || 'muted';
  if (id === 'c-nav') $('phase').textContent = text === '—' ? '' : '导航 · ' + text;
}

function updatePoseChip() {
  const p = st.pose;
  if (!p || performance.now() - p.t > POSE_STALE_MS) {
    for (const id of ['m-x', 'm-y', 'm-yaw']) $(id).textContent = '—';
    return setChip('c-pose', p ? '位姿超时' : '—', p ? 'bad' : '');
  }
  $('m-x').textContent = p.x.toFixed(2);
  $('m-y').textContent = p.y.toFixed(2);
  $('m-yaw').textContent = deg(p.yaw);
  setChip('c-pose', `${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${(p.yaw * 180 / Math.PI).toFixed(0)}°`, 'ok');
}

let toastTimer = 0;
function toast(text, info = false) {
  $('toast').textContent = text;
  $('toast').className = info ? 'info' : '';
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $('toast').textContent = ''; }, 6000);
}

// 位姿超时要靠定时检查：车端重定位后约 2.3 s 不发 /tracked_pose。
setInterval(() => {
  if (!visible) return;
  updatePoseChip();
  if ($('maps').classList.contains('open')) maps.updateMapPanel();
  if (st.pose && performance.now() - st.pose.t > POSE_STALE_MS) redraw();
}, 500);

// 放到最后：applyLayerSubs 要读上面才声明的拖动和重定位状态。
applyLayerSubs();
new ResizeObserver(resize).observe($('viewport'));
addEventListener('resize', resize);
resize();
if (urls.length) queueMicrotask(() => ros.connect());
else onConnState('closed');

function setVisible(value) {
  if (value === visible) return;
  visible = value;
  if (!visible) {
    joyRelease();
    ptrs.clear();
    pinch = null;
    closeConfirm();
    closeReloc();
    setPickMode(null);
    $('points').classList.remove('open');
    $('joy').classList.remove('open');
    setPressed('b-joy', false);
    maps.closeMapPanel();
  } else {
    resize();
  }
  applyLayerSubs();
}
function setLocked(value) {
  if (!embedded) return;
  if (value && !locked) {
    joyRelease();
    closeConfirm();
    closeReloc();
    setPickMode(null);
  }
  locked = value;
  maps.updateMapPanel();
  for (const b of $('ctl').querySelectorAll('button:not(#b-stop)')) b.disabled = locked || !ugv.online || maps.changing;
}
function setMapLocked(value) {
  mapLocked = value;
  maps.updateMapPanel();
}
function setSiteTrack(track) {
  if (trackSpecs.transfer === track) return;
  trackSpecs.transfer = track;
  verifyTrackGrid();
  redraw();
}
return { setVisible, stop: stopAll, release: joyRelease, setLocked, setMapLocked, setSiteTrack };
};

if (!document.getElementById('ugv-view')) {
  const explicit = new URLSearchParams(location.search).get('ws');
  const configured = window.UGV_ROSBRIDGE_URLS;
  const defaults = Array.isArray(configured) && configured.length ? configured : ['ws://spirit.local:9090'];
  window.mountUgv(document, explicit ? [explicit] : defaults);
}
