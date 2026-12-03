import { startDroneStatus } from './drone-status.js';
import { decodeMap, asFloats } from './map_layers.js';
import { connectCar } from './tether_car.js';
import { tetherScene } from './tether_scene.js';
import { poseMatrix, mulMat4, invertRigid, matrixToSe2, carPoseToDroneMap, solveCoLocatedAlignment, computeRelativeTether, boardTetherGeometry, RadialVelocityEstimator } from './tether_math.js';
const $ = id => document.getElementById(id);
const scene = tetherScene(),
  estimator = new RadialVelocityEstimator();
const num = (value, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) : '—';
const put = (id, v) => {
  const e = $(id);
  if (e.textContent !== v) e.textContent = v;
};
const trendLabel = {
  paying_out: '放线中 ↑',
  reeling_in: '收线中 ↓',
  steady: '持平'
};
let config,
  car,
  catalog = [],
  selected = null,
  loaded = null,
  mapLoad = 0,
  mapError = '';
let result = null,
  received = 0,
  trail = [],
  cursors = {},
  rendered = {},
  epoch = null,
  plan = [],
  cloud = [],
  geometryKey = '',
  sample = '';
let offline = false,
  request = null,
  pollTimer = null,
  formPair = null;
let mapRequest = null,
  mapRetry = null;
const pair = () => selected && car?.floor ? selected.id + '::' + car.floor.mapId : null;
const recent = () => !document.hidden && result && performance.now() - received < 1500;
const current = () => recent() && loaded && result.aligned && result.mapKey === loaded.key;
function dronePose() {
  const p = current() && result.pose;
  if (!Array.isArray(p) || p.length !== 8 || !p.every(Number.isFinite)) return null;
  const [stamp, x, y, z, i, j, k, w] = p;
  return {
    stamp,
    x,
    y,
    z,
    yawDeg: Math.atan2(2 * (w * k + i * j), 1 - 2 * (j * j + k * k)) * 180 / Math.PI,
    quaternion: [i, j, k, w]
  };
}

function alignment() {
  if (!pair() || !config) return null;
  const site = config.siteCalibrations[pair()],
    local = config.localAlignments[pair()];
  const bridge = result?.carBridge,
    s = bridge?.status;
  let transform, source, height;
  if (current() && s?.valid && s.map_ok && s.drone_map_ok && s.drone_map === selected.id && String(s.map_id) === String(car.floor.mapId) && [bridge.mapFromDroneMap, bridge.mapFromCarMap].every(t => t && ['x', 'y', 'z', 'yawDeg'].every(k => Number.isFinite(t[k])))) {
    transform = matrixToSe2(mulMat4(invertRigid(poseMatrix(bridge.mapFromDroneMap)), poseMatrix(bridge.mapFromCarMap)));
    source = '板端 TF';
    height = s.car_base_height;
  } else if (site) {
    transform = site.droneFromCar;
    source = '离线标定';
    height = site.carBaseHeight;
  } else if (local) {
    transform = local.droneFromCar;
    source = '本地校准';
    height = local.carBaseHeight;
  }
  if (!transform) return null;
  return {
    ...config.defaults,
    ...local,
    droneFromCar: transform,
    source,
    carBaseHeight: height ?? config.defaults.carBaseHeight
  };
}

function render() {
  const drone = dronePose(),
    calibration = alignment(),
    native = car?.fresh() ? car.pose : null;
  const vehicle = loaded && calibration && native && !car.locLost() ? carPoseToDroneMap(calibration.droneFromCar, native, calibration.carBaseHeight) : null;
  const auto = recent() ? result.winch : null;
  const moving = auto?.anchorMode === 'car' && auto.frame === 'map';
  const bridge = result?.carBridge;
  const boardReady = current() && bridge?.status?.valid && bridge.status.drone_map_ok &&
    bridge.status.map_ok && bridge.status.drone_map === selected?.id && auto?.inputValid &&
    (!car?.floor || String(bridge.status.map_id) === String(car.floor.mapId));
  const geometry = moving
    ? (boardReady ? boardTetherGeometry(result.tetherEndpoints, bridge.mapFromDroneMap,
        vehicle?.yawDeg, drone?.yawDeg) : null)
    : vehicle && drone ? computeRelativeTether(drone, vehicle, calibration.droneAttachOffset, calibration.carAnchorOffset) : null;
  const key = JSON.stringify([selected?.key, epoch, car?.session, calibration]);
  if (key !== geometryKey || !geometry) {
    estimator.reset();
    sample = '';
    geometryKey = key;
  }
  if (!moving && geometry && sample !== drone.stamp + '/' + native.at) {
    sample = drone.stamp + '/' + native.at;
    estimator.update(performance.now() / 1000, geometry.dist3dM);
  }
  const dynamic = current();
  if (!dynamic && rendered.active) {
    scene?.droneData([], [], []);
    rendered = {};
  }
  if (dynamic) {
    scene?.droneData(rendered.trail === cursors.trail ? null : trail, rendered.plan === cursors.plan ? null : plan, rendered.cloud === cursors.cloud ? null : cloud);
    rendered = {
      ...cursors,
      active: true
    };
  }
  scene?.update(drone, vehicle, geometry, calibration, car?.points || [], key);
  const state = auto ? {
    LOW: '放线 · LOW',
    MID: '慢收 · MID',
    HIGH: '中收 · HIGH',
    FAULT: '故障',
    DISABLED: '已停用'
  }[auto.mode] || auto.mode : geometry && estimator.vr !== null ? '几何估计 · ' + trendLabel[estimator.trend] : '等待数据';
  put('trend', state);
  put('tether-state', '系留 · ' + state + (auto?.commandValid ? ' · DUTY ' + num(auto.targetDuty, 0) : ''));
  put('connection', offline ? '无人机 · 离线预览' : recent() ? '无人机遥测 · 已连接' : '无人机 · 等待连接');
  $('connection').dataset.online = String(!!recent());
  put('drone-loc', '定位 · ' + (recent() && result.aligned ? '已对齐' : '等待'));
  put('car-status', car?.online ? '小车 · 已连接' + (car.battery != null ? ' ' + car.battery + '%' : '') : '小车 · 等待连接');
  $('car-status').dataset.level = car?.online ? 'ok' : 'warn';
  put('align-open', '坐标对齐 · ' + (calibration?.source || '未标定') + ' ▾');
  put('notice', mapError || (!loaded ? '等待本机地图' : !calibration ? '当前地图未标定车图外参' : !drone ? '等待所选地图的无人机位姿' : !vehicle ? '等待小车定位' : ''));
  $('notice').hidden = !$('notice').textContent;
  const autoValues = [];
  if (Number.isFinite(auto?.lastSentDuty)) autoValues.push('最近 TCP 写出 ' + num(auto.lastSentDuty, 0));
  if (auto?.commandValid) autoValues.push('目标 DUTY ' + num(auto.targetDuty, 0));
  if (Number.isFinite(auto?.radialVelocityMps)) autoValues.push('节点径向速度 ' + num(auto.radialVelocityMps) + ' m/s');
  put('auto-state', autoValues.join(' · '));
  const autoProblem = auto?.mode === 'FAULT' || auto?.inputValid === false;
  put('auto-detail', auto?.communicationError || (autoProblem && auto.reason) || '');
  $('auto-warning').hidden = !auto?.enabled;
  for (const [id, value] of Object.entries({
    dx: drone?.x,
    dy: drone?.y,
    dz: drone?.z,
    dyaw: drone?.yawDeg,
    cx: vehicle?.x,
    cy: vehicle?.y,
    cyaw: vehicle?.yawDeg,
    cspeed: car?.speed,
    dist: moving ? (boardReady ? auto.distanceM : null) : geometry?.dist3dM,
    horiz: geometry?.horizM,
    height: geometry?.dz,
    vr: moving ? (boardReady ? auto.radialVelocityMps : null) : geometry ? estimator.vr : null
  })) put(id, num(value, id.endsWith('yaw') ? 1 : 2));
  put('deltas', geometry ? 'ΔX ' + num(geometry.dx) + ' m　ΔY ' + num(geometry.dy) + ' m　ΔYaw ' + num(geometry.relYawDeg, 1) + '°' : '');
  put('car-frame', geometry ? '车体前向 ' + num(geometry.carForward) + ' m　左向 ' + num(geometry.carLeft) + ' m' : '');
  put('car-native', '车图 ' + (car?.floor?.mapName || '—') + ' · 原生 X ' + num(native?.x) + ' / Y ' + num(native?.y) + ' m · ' + num(native?.yawDeg, 1) + '°');
  if ($('align').open) {
    $('solve').disabled = !drone || !car?.localized() || pair() !== formPair;
    $('save').disabled = !formPair || pair() !== formPair;
    $('restore').disabled = $('save').disabled || !config.localAlignments[formPair];
  }
}

async function loadMap() {
  const version = ++mapLoad;
  clearTimeout(mapRetry);
  mapRequest?.abort();
  selected = catalog.find(m => m.id === $('display-map').value);
  loaded = null;
  mapError = '';
  rendered = {};
  scene?.droneData([], [], []);
  scene?.setMap(null);
  render();
  if (!selected) {
    mapError = '本机没有缓存所选地图';
    render();
    return;
  }
  const ctrl = new AbortController();
  mapRequest = ctrl;
  const deadline = setTimeout(() => ctrl.abort(), 20000);
  try {
    const response = await fetch('/map?key=' + encodeURIComponent(selected.key), {
      signal: ctrl.signal
    });
    if (!response.ok) throw Error('本机地图读取失败');
    const buffer = await response.arrayBuffer();
    if (version !== mapLoad) return;
    loaded = {
      ...decodeMap(buffer, selected.id),
      ...selected
    };
    scene?.setMap(loaded);
    render();
  } catch (e) {
    if (version === mapLoad) {
      mapError = '地图读取失败，正在重试';
      render();
      mapRetry = setTimeout(loadMap, 3000);
    }
  } finally {
    clearTimeout(deadline);
    if (mapRequest === ctrl) mapRequest = null;
  }
}

async function poll() {
  if (document.hidden || request || offline) return;
  const ctrl = new AbortController();
  request = ctrl;
  const timer = setTimeout(() => ctrl.abort(), 1300);
  try {
    const response = await fetch('/telemetry?' + new URLSearchParams({
      epoch: epoch || '',
      ...cursors
    }), {
      signal: ctrl.signal
    });
    if (!response.ok) throw Error();
    const r = await response.json();
    if (request !== ctrl) return;
    if (r.offline) {
      offline = true;
      result = null;
      return;
    }
    if (epoch !== r.epoch) {
      epoch = r.epoch;
      trail = [];
      plan = [];
      cloud = [];
      cursors = {};
      rendered = {};
    }
    if (cursors.trail !== r.trailId) {
      if (r.trailReset) trail = [];
      trail = trail.concat(r.trail || []).slice(-4800);
    }
    if (cursors.plan !== r.planId) plan = r.plan ? asFloats(r.plan) : [];
    if (cursors.cloud !== r.cloudId) cloud = r.cloud ? asFloats(r.cloud) : [];
    cursors = {
      trail: r.trailId,
      plan: r.planId,
      cloud: r.cloudId
    };
    result = r;
    received = performance.now();
  } catch {
    if (request === ctrl && !recent()) result = null;
  } finally {
    clearTimeout(timer);
    if (request === ctrl) {
      request = null;
      render();
      if (!document.hidden && !offline) pollTimer = setTimeout(poll, result ? 100 : 700);
    }
  }
}

function transfer(id, value) {
  $(id).value = Number(value.toFixed(6));
}
const axes = ['x', 'y', 'z'],
  fields = [...axes, 'yawDeg'];
function formOffset(prefix) {
  return axes.map(k => $(prefix + '-' + k).valueAsNumber);
}
$('align-open').onclick = () => {
  if (!config) return;
  formPair = pair();
  const a = alignment(),
    v = config.localAlignments[formPair] || a || config.defaults;
  put('align-pair', (selected?.id || '未选择无人机地图') + ' / ' + (car?.floor?.mapName || '车图未知'));
  put('align-source', '当前来源 · ' + (a?.source || '未标定'));
  fields.forEach(k => transfer('a-' + k, v.droneFromCar?.[k] || 0));
  transfer('a-height', v.carBaseHeight);
  for (const [prefix, values] of [['anchor', v.carAnchorOffset || config.defaults.carAnchorOffset], ['attach', v.droneAttachOffset || config.defaults.droneAttachOffset], ['co', config.defaults.droneInCarOffset]]) axes.forEach((k, i) => transfer(prefix + '-' + k, values[i]));
  transfer('co-yaw', 0);
  put('align-msg', '');
  $('align').showModal();
  render();
};
$('align-close').onclick = () => $('align').close();
$('solve').onclick = () => {
  if (pair() !== formPair || !dronePose() || !car?.localized() || !$('align-form').reportValidity()) return;
  const tf = solveCoLocatedAlignment(dronePose(), car.pose, formOffset('co'), $('a-height').valueAsNumber, $('co-yaw').valueAsNumber);
  fields.forEach(k => transfer('a-' + k, tf[k]));
  $('align-form').dataset.solved = 'yes';
  void save(false);
};
$('align-form').oninput = () => delete $('align-form').dataset.solved;
async function save(remove) {
  if (!formPair || pair() !== formPair || $('align-form').dataset.saving) return;
  $('align-form').dataset.saving = 'yes';
  const [droneMapId, carMapId] = formPair.split('::');
  const args = remove ? {
    method: 'DELETE'
  } : {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json'
    },
    body: JSON.stringify({
      droneMapId,
      carMapId,
      source: $('align-form').dataset.solved ? 'colocated' : 'manual',
      droneFromCar: Object.fromEntries(fields.map(k => [k, $('a-' + k).valueAsNumber])),
      carBaseHeight: $('a-height').valueAsNumber,
      carAnchorOffset: formOffset('anchor'),
      droneAttachOffset: formOffset('attach')
    })
  };
  try {
    const url = '/api/tether/alignment' + (remove ? '?' + new URLSearchParams({
      droneMap: droneMapId,
      carMap: carMapId
    }) : '');
    const r = await fetch(url, args),
      data = await r.json();
    if (!r.ok) throw Error(data.error || '保存失败');
    config.localAlignments = data;
    $('align').close();
    render();
  } catch (e) {
    put('align-msg', e.message);
  } finally {
    delete $('align-form').dataset.saving;
  }
}
$('align-form').onsubmit = e => {
  e.preventDefault();
  void save(false);
};
$('restore').onclick = () => save(true);
$('align').onclose = () => {
  delete $('align-form').dataset.solved;
};
$('display-map').onchange = loadMap;
async function init() {
  try {
    const r = await fetch('/api/tether/config');
    if (!r.ok) throw Error('配置读取失败');
    config = await r.json();
    if (!car) car = connectCar(config.carWsUrls);
    const maps = await fetch('/maps');
    if (!maps.ok) throw Error('地图列表读取失败');
    catalog = await maps.json();
    for (const o of $('display-map').options) o.disabled = !catalog.some(m => m.id === o.value);
    if ($('display-map').selectedOptions[0]?.disabled) $('display-map').value = [...$('display-map').options].find(o => !o.disabled)?.value || '';
    await loadMap();
  } catch (e) {
    mapError = e.message;
    render();
    setTimeout(init, 3000);
  }
}
document.addEventListener('visibilitychange', () => {
  clearTimeout(pollTimer);
  request?.abort();
  request = null;
  if (document.hidden) {
    result = null;
    render();
  } else void poll();
});
startDroneStatus();
void init();
void poll();
setInterval(() => {
  if (!document.hidden) render();
}, 200);
