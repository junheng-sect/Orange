import { tetherScene } from './tether_scene.js';
import { poseMatrix, mulMat4, invertRigid, matrixToSe2, ugvPoseToUavMap, solveCoLocatedAlignment, computeRelativeTether, boardTetherGeometry, RadialVelocityEstimator } from './tether_math.js';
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
  let result, selected, ugv, config, formPair, binding;
  let geometryKey = '', sample = '';
  const pair = () => selected && ugv?.floor?.mapId != null ? selected.id + '::' + ugv.floor.mapId : null;
  const current = () => selected && result?.aligned && result.mapKey === selected.key;
  const validTransform = pose => pose && ['x', 'y', 'z', 'yawDeg'].every(k => Number.isFinite(pose[k]));

  function uavPose() {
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

  function localAlignment() {
    const local = config?.localAlignments[pair()];
    if (local?.source === 'registered' && (local.uavSha256 !== selected.sha256 ||
        local.floorId !== String(ugv.floor.floorId))) return null;
    return local;
  }

  function alignment() {
    if (!pair() || !config) return null;
    const candidates = Object.entries(config.siteCalibrations).filter(([id, item]) =>
      item.mapKey === selected.key && item.ugvMapId === String(ugv.floor.mapId) &&
      item.floorId === String(ugv.floor.floorId) && (!binding ||
        (id === binding.siteId && item.signature === binding.siteSignature)));
    const site = candidates.length === 1 ? candidates[0][1] : null;
    const local = localAlignment();
    const bridge = result?.ugvBridge,
      s = bridge?.status;
    let transform, source, height;
    if (current() && s?.valid && s.map_ok && s.uav_map_ok && s.uav_map === selected.id &&
        String(s.map_id) === String(ugv.floor.mapId) &&
        validTransform(bridge.mapFromUavMap) && validTransform(bridge.mapFromUgvMap)) {
      transform = matrixToSe2(mulMat4(invertRigid(poseMatrix(bridge.mapFromUavMap)), poseMatrix(bridge.mapFromUgvMap)));
      source = '板端 TF';
      height = s.ugv_base_height;
    } else if (binding?.running) {
      return null;
    } else if (site) {
      transform = site.uavFromUgv;
      source = '离线标定';
      height = site.ugvBaseHeight;
    } else if (local && !candidates.length) {
      transform = local.uavFromUgv;
      source = local.source === 'registered' ? '地图配准' : '本地校准';
      height = local.ugvBaseHeight;
    }
    if (!validTransform(transform)) return null;
    return {
      ...config.defaults,
      ...local,
      uavFromUgv: transform,
      source,
      ugvBaseHeight: height ?? config.defaults.ugvBaseHeight
    };
  }

  function render() {
    const uav = uavPose(),
      calibration = alignment(),
      native = ugv?.fresh() ? ugv.pose : null;
    let vehicle = selected && calibration && native && !ugv.locLost() ? ugvPoseToUavMap(calibration.uavFromUgv, native, calibration.ugvBaseHeight) : null;
    const auto = result?.winch;
    const moving = auto?.anchorMode === 'ugv';
    const bridge = result?.ugvBridge;
    if (current() && result?.ugv?.pose && bridge?.status?.valid &&
        (!ugv?.floor || String(bridge.status.map_id) === String(ugv.floor.mapId))) vehicle = result.ugv.pose;
    const boardReady = current() && auto?.frame === 'map' && bridge?.status?.valid && bridge.status.uav_map_ok &&
      bridge.status.map_ok && bridge.status.uav_map === selected?.id && auto?.inputValid &&
      validTransform(bridge.mapFromUavMap) &&
      (!ugv?.floor || String(bridge.status.map_id) === String(ugv.floor.mapId));
    const geometry = auto && !moving ? null : moving
      ? (boardReady ? boardTetherGeometry(result.tetherEndpoints, bridge.mapFromUavMap,
          vehicle?.yawDeg, uav?.yawDeg) : null)
      : vehicle && uav && calibration ? computeRelativeTether(uav, vehicle, calibration.uavAttachOffset, calibration.ugvAnchorOffset) : null;
    const key = JSON.stringify([selected?.key, result?.epoch, ugv?.session, pair(), calibration, moving]);
    if (key !== geometryKey || !geometry) {
      estimator.reset();
      sample = '';
      geometryKey = key;
    }
    if (!moving && geometry && sample !== uav.stamp + '/' + native.at) {
      sample = uav.stamp + '/' + native.at;
      estimator.update(performance.now() / 1000, geometry.dist3dM);
    }
    updateOverlay?.(vehicle, geometry, calibration, ugv?.points || [], key, ugv?.floor?.mapId);
    document.querySelector('.legend .ugv-key').hidden = !vehicle;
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
      dx: uav?.x,
      dy: uav?.y,
      dz: uav?.z,
      dyaw: uav?.yawDeg,
      cx: vehicle?.x,
      cy: vehicle?.y,
      cyaw: vehicle?.yawDeg,
      cspeed: result?.ugv?.speed ?? ugv?.speed,
      dist: auto ? auto.distanceM : geometry?.dist3dM,
      horiz: geometry?.horizM,
      height: geometry?.dz,
      vr: moving ? (boardReady ? auto.radialVelocityMps : null) : geometry ? estimator.vr : null
    })) put(id, num(value, id.endsWith('yaw') ? 1 : 2));
    put('deltas', geometry ? 'ΔX ' + num(geometry.dx) + ' m　ΔY ' + num(geometry.dy) + ' m　ΔYaw ' + num(geometry.relYawDeg, 1) + '°' : '');
    put('ugv-frame', geometry ? '车体前向 ' + num(geometry.ugvForward) + ' m　左向 ' + num(geometry.ugvLeft) + ' m' : '');
    const score = Number.isFinite(result?.ugv?.score) ? ' · 匹配度 ' + num(result.ugv.score) : '';
    put('ugv-native', '车图 ' + (ugv?.floor?.mapName || '—') + ' · 原生 X ' + num(native?.x) + ' / Y ' + num(native?.y) + ' m · ' + num(native?.yawDeg, 1) + '°' + score);
    if ($('align').open) {
      $('solve').disabled = !uav || !ugv?.localized() || pair() !== formPair;
      $('save').disabled = !formPair || pair() !== formPair;
      $('restore').disabled = $('save').disabled || !config.localAlignments[formPair];
    }
    return {uav, vehicle, uncalibrated: !!(pair() && config && !calibration)};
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
      v = localAlignment() || a || config.defaults;
    put('align-pair', (selected?.id || '未选择无人机地图') + ' / ' + (ugv?.floor?.mapName || '车图未知'));
    put('align-source', '当前来源 · ' + (a?.source || '未标定'));
    fields.forEach(k => transfer('a-' + k, v.uavFromUgv?.[k] || 0));
    transfer('a-height', v.ugvBaseHeight);
    for (const [prefix, values] of [['anchor', v.ugvAnchorOffset || config.defaults.ugvAnchorOffset], ['attach', v.uavAttachOffset || config.defaults.uavAttachOffset], ['co', config.defaults.uavInUgvOffset]]) axes.forEach((k, i) => transfer(prefix + '-' + k, values[i]));
    transfer('co-yaw', 0);
    put('align-msg', '');
    $('align').showModal();
    render();
  };
  $('align-close').onclick = () => $('align').close();
  $('solve').onclick = () => {
    if (pair() !== formPair || !uavPose() || !ugv?.localized() || !$('align-form').reportValidity()) return;
    const tf = solveCoLocatedAlignment(uavPose(), ugv.pose, formOffset('co'), $('a-height').valueAsNumber, $('co-yaw').valueAsNumber);
    fields.forEach(k => transfer('a-' + k, tf[k]));
    $('align-form').dataset.solved = 'yes';
    void save(false);
  };
  $('align-form').oninput = () => delete $('align-form').dataset.solved;
  async function save(remove) {
    if (!formPair || pair() !== formPair || $('align-form').dataset.saving) return;
    $('align-form').dataset.saving = 'yes';
    const [uavMapId, ugvMapId] = formPair.split('::');
    const args = remove ? {
      method: 'DELETE'
    } : {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json'
      },
      body: JSON.stringify({
        uavMapId,
        ugvMapId,
        source: $('align-form').dataset.solved ? 'colocated' : 'manual',
        uavFromUgv: Object.fromEntries(fields.map(k => [k, $('a-' + k).valueAsNumber])),
        ugvBaseHeight: $('a-height').valueAsNumber,
        ugvAnchorOffset: formOffset('anchor'),
        uavAttachOffset: formOffset('attach')
      })
    };
    try {
      const url = '/api/tether/alignment' + (remove ? '?' + new URLSearchParams({
        uavMap: uavMapId,
        ugvMap: ugvMapId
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

  return function update(map, telemetry, vehicle, options, site) {
    binding = site;
    selected = map;
    result = telemetry;
    ugv = vehicle;
    config = options;
    return render();
  };
}
