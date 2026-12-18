'use strict';

window.UgvRosbridge.createMapControls = function ({
  $, st, ros, navBusy, relocating, driving, setChip, toast,
  clearMapContext, displayMap, loadPoints, applyLayerSubs, mapLocked, checkMapSwitch,
}) {

// /publish_map 没有业务返回值。用车端分别上报的地图身份、加载状态和栅格核对结果。
let mapChange = null;
let recentGrid = null; // App 切图时，新的 /map 可能先于 /current_floormap 到达
let lastMapLoad = null;
let recentLoad = null;
let catalog = [];
let catalogRequest = 0;
let catalogStatus = '';
let mapFeedback = '';
const MAP_WAIT_MS = 15000;
const ACTIVE_NAV_TASKS = new Set([1, 4, 5, 8, 72, 96, 98, 99]);
const DOCKING_TASKS = new Set([71, 85, 87]);

function mapKey(m) {
  return m ? m.floorId + '/' + m.mapId : '';
}

function mapLabel(m) {
  return m ? (m.floorName || m.floorId) + ' / ' + (m.mapName || m.mapId) : '—';
}

function switchBlocked() {
  if (mapLocked()) return '车载底座占用或板端状态待确认，禁止切图';
  if (!ros.isOpen()) return '小车未连接';
  if (!st.floor || !st.map || st.mapMode === null || st.task === null) return '等车端上报地图和任务状态';
  if (st.mapMode !== 0) return '请先结束建图或扩图';
  if (st.charging || DOCKING_TASKS.has(st.task)) return '正在回充对桩，结束后可切换';
  if (navBusy() || ACTIVE_NAV_TASKS.has(st.task)) return '正在导航，停止后可切换';
  if (relocating()) return '请先结束重定位';
  if (driving()) return '请先松开摇杆';
  if (!st.vel || performance.now() - st.vel.time > 2000) return '等待小车速度更新';
  if (Math.abs(st.vel.v) > 0.02 || Math.abs(st.vel.w) > 0.05) return '小车移动中，停稳后可切换';
  return '';
}

function renderMapChoices() {
  const select = $('map-choice');
  select.replaceChildren();
  const current = mapKey(st.floor);
  const groups = new Map();
  for (const m of catalog) {
    if (!groups.has(m.floorId)) {
      const group = document.createElement('optgroup');
      group.label = m.floorName || String(m.floorId);
      groups.set(m.floorId, group);
      select.append(group);
    }
    const key = mapKey(m);
    const option = new Option((m.mapName || m.mapId) + (key === current ? '（当前）' : ''), key);
    option.disabled = key === current;
    groups.get(m.floorId).append(option);
  }
  if (!catalog.some(m => mapKey(m) === current)) {
    select.prepend(new Option(catalog.length ? '请选择地图' : '—', ''));
    select.value = '';
  } else {
    select.value = current;
  }
  updateMapPanel();
}

async function loadMapCatalog() {
  const request = ++catalogRequest;
  catalog = [];
  catalogStatus = '正在读取地图列表…';
  renderMapChoices();
  try {
    const result = await ros.call('/get_maps');
    if (request !== catalogRequest) return;
    if (!result.success) throw new Error(result.message || '车端读取失败');
    const { floors } = JSON.parse(result.message);
    const entries = [];
    for (const floor of floors) {
      for (const map of floor.maps) {
        const floorId = Number(floor.floorId), mapId = Number(map.mapId ?? map.mapid);
        if (!Number.isSafeInteger(floorId) || !Number.isSafeInteger(mapId) || floorId <= 0 || mapId <= 0) continue;
        entries.push({ floorId, mapId, floorName: floor.floorName, mapName: map.mapName });
      }
    }
    catalog = entries;
    catalogStatus = catalog.length ? '' : '车上没有已保存的地图';
  } catch (e) {
    if (request !== catalogRequest) return;
    catalogStatus = '地图列表读取失败：' + e.message;
  }
  renderMapChoices();
}

function updateMapPanel() {
  const choice = $('map-choice');
  const target = catalog.find(m => mapKey(m) === choice.value && choice.value !== mapKey(st.floor));
  const reason = switchBlocked();
  choice.disabled = !!mapChange || !ros.isOpen() || !catalog.length;
  $('map-switch').disabled = !!mapChange || !target || !!reason;
  $('map-recheck').hidden = !mapChange?.uncertain || !ros.isOpen();
  let text;
  if (mapChange) {
    text = mapChange.uncertain || ('正在加载 ' + mapLabel(mapChange.target) + '…');
    if (!mapChange.uncertain && mapChange.load === 61) text += ' 等待车端重新报告加载结果。';
  } else if (target) {
    text = '从「' + mapLabel(st.floor) + '」切换到「' + mapLabel(target) + '」。目标将成为默认地图，小车会重新启动定位。';
    if (reason) text += '\n' + reason;
  } else {
    text = [catalogStatus, mapFeedback, reason].filter(Boolean).join('\n');
  }
  if ($('map-info').textContent !== text) $('map-info').textContent = text;
}

function closeMapPanel() {
  $('maps').classList.remove('open');
  $('c-map').setAttribute('aria-expanded', 'false');
}

function initMapControls() {
  $('c-map').onclick = () => {
    if ($('maps').classList.contains('open')) return closeMapPanel();
    $('maps').classList.add('open');
    $('c-map').setAttribute('aria-expanded', 'true');
    loadMapCatalog();
  };
  $('ctl').addEventListener('click', e => {
    if (e.target.id !== 'b-stop') closeMapPanel();
  }, true);
  $('map-choice').onchange = updateMapPanel;
  $('map-close').onclick = closeMapPanel;
  $('map-recheck').onclick = () => {
    if (!mapChange || !ros.isOpen()) return;
    mapChange.recheck = true;
    mapChange.grid = mapChange.load = st.floor = null;
    armMapTimeout(mapChange);
    refreshMapTopics(['/current_floormap', '/androidmsg_mapstatus', '/map']);
    updateMapPanel();
  };
  $('map-switch').onclick = async () => {
    const target = catalog.find(m => mapKey(m) === $('map-choice').value);
    if (mapChange || !target || mapKey(target) === mapKey(st.floor) || switchBlocked()) return updateMapPanel();
    if (checkMapSwitch) {
      const before = mapKey(st.floor);
      if (!await checkMapSwitch() || mapChange || switchBlocked() || before !== mapKey(st.floor) ||
          !catalog.includes(target) || $('map-choice').value !== mapKey(target)) {
        toast('底座或车图状态变化，未发送切图请求');
        return updateMapPanel();
      }
    }
    const change = beginMapChange(target);
    ros.call('/publish_map', { type: 0, floor_id: target.floorId, map_id: target.mapId }, MAP_WAIT_MS)
      .catch(e => { if (mapChange === change) markMapUncertain(e.message); });
  };
}

function armMapTimeout(change) {
  clearTimeout(change.timer);
  change.uncertain = '';
  change.timer = setTimeout(() => {
    if (mapChange === change) markMapUncertain('等待车端加载超时');
  }, MAP_WAIT_MS);
}

function markMapUncertain(reason) {
  clearTimeout(mapChange.timer);
  mapChange.uncertain = '切换结果待确认：' + reason;
  setChip('c-map', mapLabel(st.floor) + ' · 待确认', 'warn');
  updateMapPanel();
}

function beginMapChange(target) {
  if (mapChange) clearTimeout(mapChange.timer);
  mapChange = { target, grid: null, load: null, recheck: false };
  mapFeedback = '';
  recentGrid = recentLoad = null;
  clearMapContext();
  for (const b of $('ctl').querySelectorAll('button:not(#b-stop)')) b.disabled = true;
  setChip('c-map', mapLabel(st.floor) + ' · 加载中', 'warn');
  armMapTimeout(mapChange);
  updateMapPanel();
  return mapChange;
}

// 三个地图话题在 M65 上都会向新订阅者补发最后一帧。App 切图时，栅格可能早于 ID 到达。
function refreshMapTopics(topics) {
  for (const topic of topics) {
    const sub = ros.subs.get(topic);
    ros.unsubscribe(topic);
    ros.subscribe(topic, sub.type, sub.cb, sub.throttle);
  }
}

function onMap(m) {
  if (mapChange) {
    mapChange.grid = m;
    finishMapChange();
    return;
  }
  if (st.map) recentGrid = { msg: m, time: performance.now() };
  displayMap(m);
}

function onFloor(m) {
  const previous = st.floor;
  st.floor = m;
  if (previous && mapKey(previous) !== mapKey(m)) {
    st.stopped = false;
    st.charging = null;
  }
  if (previous && mapKey(previous) !== mapKey(m) &&
      (!mapChange || (!mapChange.recheck && mapKey(mapChange.target) !== mapKey(m)))) {
    // 在首次打开 2D 视图之前，只接收车图身份与原生位姿，不等待从未订阅的栅格。
    if (!st.map && !mapChange && !ros.subs.has('/map')) {
      clearMapContext();
      loadPoints();
    } else {
      const earlyGrid = recentGrid, earlyLoad = recentLoad;
      beginMapChange(m);
      const since = performance.now() - MAP_WAIT_MS;
      if (earlyGrid && earlyGrid.time >= since) mapChange.grid = earlyGrid.msg;
      if (earlyLoad && earlyLoad.time >= since) mapChange.load = earlyLoad.code;
    }
  }
  if (mapChange) finishMapChange();
  else if (!previous) loadPoints();
  if (mapKey(previous) !== mapKey(m) || mapLabel(previous) !== mapLabel(m)) {
    if (!mapChange) setChip('c-map', mapLabel(m), 'ok');
    else setChip('c-map', mapLabel(m) + (mapChange.uncertain ? ' · 待确认' : ' · 加载中'), 'warn');
    renderMapChoices();
  }
}

function onMapLoad(m) {
  if (mapChange) {
    mapChange.load = m.data;
    finishMapChange();
  } else if (lastMapLoad !== null) {
    recentLoad = { code: m.data, time: performance.now() };
  }
  lastMapLoad = m.data;
}

function finishMapChange() {
  const change = mapChange;
  if (!st.floor || !change.grid || change.load !== 60) return;
  const matched = mapKey(st.floor) === mapKey(change.target);
  if (!matched && !change.recheck) return;
  clearTimeout(change.timer);
  mapChange = null;
  displayMap(change.grid);
  applyLayerSubs();
  for (const b of $('ctl').querySelectorAll('button:not(#b-stop)')) b.disabled = false;
  setChip('c-map', mapLabel(st.floor), 'ok');
  mapFeedback = (matched ? '已切换至「' : '车端当前使用「') + mapLabel(st.floor) + '」。请核对定位，必要时点「重定位」。';
  renderMapChoices();
  toast(mapFeedback, true);
}

function onMapDisconnect() {
  ++catalogRequest;
  recentGrid = recentLoad = null;
  catalog = [];
  catalogStatus = '小车未连接';
  mapFeedback = '';
  st.floor = st.mapMode = st.vel = st.task = null;
  lastMapLoad = null;
  $('m-vel').textContent = '—';
  $('turn-rate').textContent = '';
  setChip('c-vel', '—');
  clearMapContext();
  setChip('c-map', '—');
  if (mapChange) {
    mapChange.grid = mapChange.load = null;
    mapChange.recheck = true;
    markMapUncertain('连接断开，重连后核对');
  }
  renderMapChoices();
}

initMapControls();
return {
  get changing() { return Boolean(mapChange); },
  onFloor, onMapLoad, onMap, onMapDisconnect, loadMapCatalog, closeMapPanel, updateMapPanel,
  forgetEarlyGrid() { recentGrid = recentLoad = null; },
};
};
