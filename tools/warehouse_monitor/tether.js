import { tetherScene } from './tether_scene.js';
import { poseMatrix, mulMat4, invertRigid, matrixToSe2, carPoseToDroneMap, solveCoLocatedAlignment, computeRelativeTether, boardTetherGeometry, RadialVelocityEstimator } from './tether_math.js';
const $ = id => document.getElementById(id);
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

export function createTether(rig, redraw, refresh) {
  const updateOverlay = tetherScene(rig, redraw);
  const estimator = new RadialVelocityEstimator();
  let result, selected, car, config, formPair;
  let geometryKey = '', sample = '';
  const pair = () => selected && car?.floor?.mapId != null ? selected.id + '::' + car.floor.mapId : null;
  const current = () => selected && result?.aligned && result.mapKey === selected.key;
  const validTransform = pose => pose && ['x', 'y', 'z', 'yawDeg'].every(k => Number.isFinite(pose[k]));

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
    if (current() && s?.valid && s.map_ok && s.drone_map_ok && s.drone_map === selected.id &&
        String(s.map_id) === String(car.floor.mapId) &&
        validTransform(bridge.mapFromDroneMap) && validTransform(bridge.mapFromCarMap)) {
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
    if (!validTransform(transform)) return null;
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
    let vehicle = selected && calibration && native && !car.locLost() ? carPoseToDroneMap(calibration.droneFromCar, native, calibration.carBaseHeight) : null;
    const auto = result?.winch;
    const moving = auto?.anchorMode === 'car';
    const bridge = result?.carBridge;
    if (current() && result?.car?.pose && bridge?.status?.valid &&
        (!car?.floor || String(bridge.status.map_id) === String(car.floor.mapId))) vehicle = result.car.pose;
    const boardReady = current() && auto?.frame === 'map' && bridge?.status?.valid && bridge.status.drone_map_ok &&
      bridge.status.map_ok && bridge.status.drone_map === selected?.id && auto?.inputValid &&
      validTransform(bridge.mapFromDroneMap) &&
      (!car?.floor || String(bridge.status.map_id) === String(car.floor.mapId));
    const geometry = auto && !moving ? null : moving
      ? (boardReady ? boardTetherGeometry(result.tetherEndpoints, bridge.mapFromDroneMap,
          vehicle?.yawDeg, drone?.yawDeg) : null)
      : vehicle && drone ? computeRelativeTether(drone, vehicle, calibration.droneAttachOffset, calibration.carAnchorOffset) : null;
    const key = JSON.stringify([selected?.key, result?.epoch, car?.session, pair(), calibration, moving]);
    if (key !== geometryKey || !geometry) {
      estimator.reset();
      sample = '';
      geometryKey = key;
    }
    if (!moving && geometry && sample !== drone.stamp + '/' + native.at) {
      sample = drone.stamp + '/' + native.at;
      estimator.update(performance.now() / 1000, geometry.dist3dM);
    }
    updateOverlay?.(vehicle, geometry, calibration, car?.points || [], key);
    document.querySelector('.legend .car-key').hidden = !vehicle;
    document.querySelector('.legend .line-key').hidden = !geometry;
    const state = auto ? {
      LOW: '放线 · LOW',
      MID: '慢收 · MID',
      HIGH: '中收 · HIGH',
      FAULT: '故障',
      DISABLED: '已停用'
    }[auto.mode] || auto.mode : geometry && estimator.vr !== null ? '几何估计 · ' + trendLabel[estimator.trend] : '等待数据';
    put('trend', state);
    $('align-open').disabled = !config || !pair();
    put('align-open', '坐标对齐 · ' + (calibration?.source || '未标定') + ' ▾');
    const autoValues = [];
    if (Number.isFinite(auto?.lastSentDuty) && auto.lastSentDuty >= 0) autoValues.push('最近 TCP 写出 ' + num(auto.lastSentDuty, 0));
    if (auto?.commandValid) autoValues.push('目标 DUTY ' + num(auto.targetDuty, 0));
    if (Number.isFinite(auto?.radialVelocityMps)) autoValues.push('节点径向速度 ' + num(auto.radialVelocityMps) + ' m/s');
    put('auto-state', autoValues.join(' · '));
    const autoProblem = auto?.mode === 'FAULT' || auto?.inputValid === false;
    put('auto-detail', auto?.communicationError || (autoProblem && auto.reason) || '');
    for (const [id, value] of Object.entries({
      dx: drone?.x,
      dy: drone?.y,
      dz: drone?.z,
      dyaw: drone?.yawDeg,
      cx: vehicle?.x,
      cy: vehicle?.y,
      cyaw: vehicle?.yawDeg,
      cspeed: result?.car?.speed ?? car?.speed,
      dist: auto ? auto.distanceM : geometry?.dist3dM,
      horiz: geometry?.horizM,
      height: geometry?.dz,
      vr: moving ? (boardReady ? auto.radialVelocityMps : null) : geometry ? estimator.vr : null
    })) put(id, num(value, id.endsWith('yaw') ? 1 : 2));
    put('deltas', geometry ? 'ΔX ' + num(geometry.dx) + ' m　ΔY ' + num(geometry.dy) + ' m　ΔYaw ' + num(geometry.relYawDeg, 1) + '°' : '');
    put('car-frame', geometry ? '车体前向 ' + num(geometry.carForward) + ' m　左向 ' + num(geometry.carLeft) + ' m' : '');
    const score = Number.isFinite(result?.car?.score) ? ' · 匹配度 ' + num(result.car.score) : '';
    put('car-native', '车图 ' + (car?.floor?.mapName || '—') + ' · 原生 X ' + num(native?.x) + ' / Y ' + num(native?.y) + ' m · ' + num(native?.yawDeg, 1) + '°' + score);
    if ($('align').open) {
      $('solve').disabled = !drone || !car?.localized() || pair() !== formPair;
      $('save').disabled = !formPair || pair() !== formPair;
      $('restore').disabled = $('save').disabled || !config.localAlignments[formPair];
    }
    return {drone, vehicle, uncalibrated: !!(pair() && config && !calibration)};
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
      refresh();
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

  return function update(map, telemetry, vehicle, options) {
    selected = map;
    result = telemetry;
    car = vehicle;
    config = options;
    return render();
  };
}
