'use strict';
const assert = require('node:assert/strict');
const { before, after, test } = require('node:test');
const { pathToFileURL } = require('node:url');
const { join } = require('node:path');
const { chromium } = require('playwright');

let browser;
before(async () => {
  browser = await chromium.launch({ channel: 'chrome', chromiumSandbox: true });
});
after(async () => { await browser?.close(); });

// 替换页面的 WebSocket。测试中的每条指令都只会到这个模拟车端。
function mockCar() {
  const first = { floorId: 100, floorName: '一层', mapId: 10001, mapName: '室内' };
  const next = { floorId: 200, floorName: '二层', mapId: 20002, mapName: '室内' };
  const grid = value => ({
    info: { width: 2, height: 2, resolution: 0.05,
      origin: { position: { x: 0, y: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
    data: [value, 0, 0, 0],
  });
  const stopped = { twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } } };
  const latched = {
    '/current_floormap': first, '/androidmsg_mapstatus': { data: 60 }, '/map': grid(0),
    '/map_status': { data: 0 }, '/androidmsg_navigationstatus': { data: 2 }, '/raw_odom': stopped,
  };
  const car = window.car = {
    first, next, grid, stopped, log: [], heldPoints: [], holdPoints: false,
    emit(topic, msg) {
      latched[topic] = msg;
      if (this.socket.readyState === 1 && this.socket.topics.has(topic)) this.socket.deliver({ op: 'publish', topic, msg });
    },
  };
  window.WebSocket = class {
    static OPEN = 1;
    constructor(url) {
      this.url = url;
      this.topics = new Set();
      car.socket = this;
      setTimeout(() => { this.readyState = 1; this.onopen(); }, 0);
    }
    deliver(msg) { this.onmessage({ data: JSON.stringify(msg) }); }
    send(data) {
      const m = JSON.parse(data);
      car.log.push(m);
      if (m.op === 'unsubscribe') this.topics.delete(m.topic);
      if (m.op === 'subscribe') {
        this.topics.add(m.topic);
        if (latched[m.topic]) queueMicrotask(() => car.emit(m.topic, latched[m.topic]));
      }
      if (m.op !== 'call_service') return;
      const reply = values => this.deliver({ op: 'service_response', id: m.id, result: true, values });
      if (m.service === '/get_maps') {
        const floors = [first, next].map(f => ({ ...f, maps: [{ mapId: f.mapId, mapName: f.mapName }] }));
        queueMicrotask(() => reply({ success: true, message: JSON.stringify({ floors }) }));
      }
      if (m.service === '/publish_map') queueMicrotask(() => reply({}));
      if (m.service === '/get_plan_movebase') car.finishPlan = () => reply({ path: [] });
      if (m.service === '/list_navi_points') {
        const id = latched['/current_floormap'].mapId;
        const answer = () => reply({ list_navi_points: [{ point_name: '点' + id, point_id: id, x: 1, y: 0, z: 0 }] });
        if (car.holdPoints) car.heldPoints.push(answer);
        else queueMicrotask(answer);
      }
    }
    close() { this.readyState = 3; this.onclose?.(); }
  };
}

async function consolePage(t, viewport = { width: 1280, height: 800 }, configureHttp) {
  const page = await browser.newPage({ viewport });
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  t.after(async () => { await page.close(); assert.deepEqual(errors, []); });
  await page.addInitScript(mockCar);
  if (configureHttp) await configureHttp(page);
  const url = configureHttp ? 'http://console.test/' : pathToFileURL(join(__dirname, 'index.html')).href;
  await page.goto(url + '?ws=ws://mock.invalid');
  await page.waitForFunction(() => st.points.length && st.vel);
  return page;
}

async function selectMap(page) {
  await page.click('#c-map');
  await page.locator('#map-choice option[value="200/20002"]').waitFor({ state: 'attached' });
  await page.selectOption('#map-choice', '200/20002');
}

const switchCount = page => page.evaluate(() => car.log.filter(m => m.service === '/publish_map').length);

test('跨楼层同名同尺寸地图、瞬时 61、重复点击和旧点位响应', async t => {
  const page = await consolePage(t);
  await page.evaluate(() => { car.holdPoints = true; loadPoints(); car.holdPoints = false; });
  await selectMap(page);
  assert.equal(await page.locator('option[value="100/10001"]').isDisabled(), true);
  assert.match(await page.textContent('#map-info'), /一层.*二层.*默认地图/);
  await page.evaluate(() => { $('map-switch').click(); $('map-switch').click(); });
  assert.equal(await switchCount(page), 1);
  assert.deepEqual(await page.evaluate(() => car.log.find(m => m.service === '/publish_map').args),
    { type: 0, floor_id: 200, map_id: 20002 });
  assert.equal(await page.isDisabled('#b-nav'), true);
  assert.equal(await page.isEnabled('#b-stop'), true);
  await page.evaluate(() => {
    car.emit('/androidmsg_mapstatus', { data: 61 });
    car.emit('/map', car.grid(100));
    car.emit('/current_floormap', car.next);
  });
  assert.equal(await page.isDisabled('#b-nav'), true);
  await page.evaluate(() => { car.emit('/androidmsg_mapstatus', { data: 60 }); car.heldPoints[0](); });
  assert.match(await page.textContent('#map-info'), /已切换至「二层 \/ 室内」/);
  assert.deepEqual(await page.evaluate(() => [st.map.data[0], st.points.map(p => p.id), st.trail]), [100, [20002], []]);
});

test('App 切图能清除旧点位菜单，支持栅格先到和 ID 先到', async t => {
  const page = await consolePage(t);
  await page.click('#b-nav');
  assert.match(await page.textContent('#point-list'), /点10001/);
  await page.evaluate(() => {
    car.emit('/map', car.grid(100));
    car.emit('/androidmsg_mapstatus', { data: 60 });
    car.emit('/current_floormap', car.next);
  });
  assert.equal(await page.locator('#point-list button').count(), 0);
  assert.equal(await page.isVisible('#points'), false);
  assert.equal(await page.evaluate(() => st.map.data[0]), 100);
  await page.evaluate(() => {
    car.emit('/current_floormap', car.first);
    car.emit('/androidmsg_mapstatus', { data: 60 });
  });
  assert.equal(await page.isDisabled('#b-nav'), true);
  await page.evaluate(() => car.emit('/map', car.grid(0)));
  assert.equal(await page.isEnabled('#b-nav'), true);
  assert.equal(await switchCount(page), 0);
});

test('App 切图撤销未确认的导航，迟到的规划应答不能恢复旧目标', async t => {
  const page = await consolePage(t);
  await page.evaluate(() => car.emit('/tracked_pose', {
    pose: { position: { x: 0, y: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
  }));
  await page.click('#b-nav');
  await page.locator('#point-list button').click();
  assert.equal(await page.isVisible('#confirm'), true);
  await page.evaluate(() => {
    car.emit('/current_floormap', car.next);
    car.finishPlan();
    car.emit('/androidmsg_mapstatus', { data: 60 });
    car.emit('/map', car.grid(100));
    $('cf-go').click();
  });
  assert.equal(await page.isVisible('#confirm'), false);
  assert.equal(await page.evaluate(() => pending), null);
  assert.equal(await page.evaluate(() => car.log.some(m => m.service === '/navi_targegoalplan' || m.op === 'publish')), false);
});

test('窄屏操作、建图、运动、导航、回充和重定位互锁', async t => {
  const page = await consolePage(t, { width: 360, height: 640 });
  await selectMap(page);
  const stop = await page.locator('#b-stop').boundingBox(), panel = await page.locator('#maps').boundingBox();
  assert.ok(panel.x >= 0 && panel.x + panel.width <= 360 && panel.y >= 0 && panel.y + panel.height <= stop.y);
  for (const [topic, value, message, reset] of [
    ['/map_status', { data: 1 }, '建图', { data: 0 }],
    ['/androidmsg_navigationstatus', { data: 1 }, '导航', { data: 2 }],
    ['/androidmsg_navigationstatus', { data: 85 }, '回充', { data: 2 }],
    ['/raw_odom', { twist: { twist: { linear: { x: 0.1 }, angular: { z: 0 } } } }, '移动', null],
  ]) {
    await page.evaluate(([topic, value]) => { car.emit(topic, value); $('map-switch').click(); }, [topic, value]);
    await page.waitForFunction(text => $('map-info').textContent.includes(text), message);
    assert.equal(await page.isDisabled('#map-switch'), true);
    await page.evaluate(([topic, reset]) => car.emit(topic, reset || car.stopped), [topic, reset]);
  }
  await page.click('#map-close');
  await page.click('#b-reloc');
  await selectMap(page);
  assert.match(await page.textContent('#map-info'), /结束重定位/);
  assert.equal(await switchCount(page), 0);
});

test('断线后按重新订阅的地图核对，拒绝旧栅格且不重发切换', async t => {
  const page = await consolePage(t);
  await selectMap(page);
  await page.click('#map-switch');
  await page.evaluate(() => {
    car.emit('/map', car.grid(15));
    car.socket.close();
    car.emit('/current_floormap', car.next);
    car.emit('/map', car.grid(90));
  });
  await page.waitForFunction(() => !mapChange && st.map?.data[0] === 90);
  assert.equal(await switchCount(page), 1);
  assert.match(await page.textContent('#map-info'), /已切换至「二层/);
});

test('超时后只读重新核对，显示车端实际保留的地图', async t => {
  const page = await consolePage(t);
  await selectMap(page);
  await page.clock.install();
  await page.click('#map-switch');
  await page.clock.fastForward(16000);
  assert.match(await page.textContent('#map-info'), /结果待确认/);
  await page.click('#map-recheck');
  assert.match(await page.textContent('#map-info'), /车端当前使用「一层/);
  assert.equal(await page.isEnabled('#b-nav'), true);
  assert.equal(await switchCount(page), 1);
});

test('桌面工作区与视区坐标：图层、滚轮锚点、拖拽目标、遥测', async t => {
  const page = await consolePage(t);
  for (const [width, height] of [[1440, 900], [1280, 800]]) {
    await page.setViewportSize({ width, height });
    await page.waitForFunction(() => W === $('viewport').clientWidth && H === $('viewport').clientHeight);
    const bounds = await page.evaluate(() => {
      const rect = id => $(id).getBoundingClientRect().toJSON();
      return { map: rect('viewport'), pose: rect('pose-panel'), ctl: rect('ctl'), winch: rect('winch-panel') };
    });
    assert.ok(bounds.map.right < bounds.ctl.left && bounds.pose.top > bounds.map.bottom);
    assert.ok(bounds.winch.top > bounds.ctl.bottom && bounds.winch.bottom <= height);
    assert.ok(bounds.winch.right < width && bounds.pose.bottom <= height);
  }
  assert.match(await page.textContent('#winch-msg'), /serve.sh/);
  assert.equal(await page.isDisabled('#winch-send'), true);
  const oldHeight = await page.evaluate(() => H);
  await page.click('#b-layers');
  await page.waitForFunction(previous => H < previous && H === $('viewport').clientHeight, oldHeight);
  assert.equal(await page.getAttribute('#b-layers', 'aria-pressed'), 'true');
  await page.evaluate(() => {
    view.scale = 80;
    centerOn(0, 0);
    car.emit('/tracked_pose', { pose: { position: { x: 0.25, y: -0.5 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } });
  });
  assert.equal(await page.textContent('#m-y'), '-0.50');
  const box = await page.locator('#map').boundingBox();
  // Chrome 的滚轮事件使用整像素 clientX/clientY，面板边界可以是小数。
  const px = Math.round(box.x + 140) - box.x, py = Math.round(box.y + 120) - box.y;
  const world = await page.evaluate(([x, y]) => s2w(x, y), [px, py]);
  const scale = await page.evaluate(() => view.scale);
  await page.mouse.move(box.x + px, box.y + py);
  await page.mouse.wheel(0, -80);
  await page.waitForFunction(old => view.scale !== old, scale);
  const anchored = await page.evaluate(([x, y]) => w2s(x, y), world);
  assert.ok(Math.hypot(anchored[0] - px, anchored[1] - py) < 0.01, JSON.stringify({ anchored, px, py }));
  await page.click('#b-goal');
  await page.mouse.move(box.x + px, box.y + py);
  await page.mouse.down();
  await page.mouse.move(box.x + px + 30, box.y + py);
  await page.mouse.up();
  const goal = await page.evaluate(() => ({ x: pending.x, y: pending.y, yaw: pending.yaw }));
  assert.ok(Math.hypot(goal.x - world[0], goal.y - world[1]) < 0.01 && Math.abs(goal.yaw) < 0.01);
});

test('绕线器徽章、离线直连、点击档位/下发持续保持、回零、强制探测和切图互不影响', async t => {
  const posts = [], gets = [];
  let captured = false, boardOffline = true;
  const state = { available: true, configured: true, online: true, host: 'winch.test', port: 8080,
    rtt_ms: 8.4, last_sent_duty: null, last_send_time: null, control: 'board', owner_page: '',
    requested_duty: 0, zero_pending: false, board_offline: false, error: '' };
  const page = await consolePage(t, { width: 1440, height: 900 }, async page => {
    await page.route('http://console.test/**', async route => {
      const url = new URL(route.request().url());
      if (url.pathname === '/api/winch/status') {
        gets.push(url.search);
        return route.fulfill({ json: state });
      }
      if (url.pathname.startsWith('/api/winch/')) {
        const action = url.pathname.split('/').pop(), command = route.request().postDataJSON();
        if (action === 'take') {
          if (boardOffline && !command.offline) {
            state.board_offline = true;
            return route.fulfill({ status: 503, json: { ...state, control_error: '板端不在线，无法确认让权' } });
          }
          captured = true;
          Object.assign(state, { control: command.offline ? 'local' : 'manual', owner_page: '小车控制台', board_offline: false, requested_duty: 0, last_sent_duty: 0 });
          return route.fulfill({ json: { ...state, session: 'tab' } });
        }
        assert.ok(captured && command.session === 'tab');
        if (action === 'duty' || action === 'release') {
          state.requested_duty = state.last_sent_duty = action === 'duty' ? command.duty : 0;
          posts.push(state.last_sent_duty);
        } else if (action === 'restore' || action === 'leave') {
          captured = false;
          Object.assign(state, { control: 'board', owner_page: '', requested_duty: 0, last_sent_duty: 0 });
          posts.push(0);
        }
        return route.fulfill({ json: state });
      }
      const asset = url.pathname.slice(1) || 'index.html';
      if (asset === 'config.local.js') return route.fulfill({ body: '', contentType: 'text/javascript' });
      if (!['index.html', 'style.css', 'app.js', 'maps.js', 'rosbridge.js', 'winch.js'].includes(asset)) return route.fulfill({ status: 404 });
      return route.fulfill({ path: join(__dirname, asset) });
    });
  });
  await page.waitForFunction(() => $('winch-badge').textContent === '在线');
  assert.match(await page.textContent('#c-winch'), /在线 · 8.4 ms/);
  await selectMap(page);
  await page.click('#map-switch');
  assert.equal(await page.isDisabled('#b-nav'), true);
  // 板端离线时先提示并展示「离线直连」按钮，点击后进入独立直连模式
  await page.click('#winch-take');
  await page.waitForFunction(() => !$('winch-take-offline').hidden);
  await page.click('#winch-take-offline');
  await page.waitForFunction(() => $('winch-owner').textContent.includes('离线直连'));
  assert.equal(await page.textContent('#winch-restore'), '退出直连');
  // 点击快捷档位立即下发并持续保持
  await page.click('#winch-presets button[data-duty="220"]');
  await page.waitForFunction(() => $('winch-last-duty').textContent === '220');
  assert.equal(await page.getAttribute('[data-duty="220"]', 'aria-pressed'), 'true');
  await page.locator('#winch-slider').fill('156');
  assert.equal(await page.inputValue('#winch-input'), '156');
  for (const invalid of ['501', '-1', '12.5', '']) {
    await page.fill('#winch-input', invalid);
    assert.equal(await page.isDisabled('#winch-send'), true);
  }
  await page.fill('#winch-input', '321');
  await page.click('#winch-send');
  await page.waitForFunction(() => $('winch-last-duty').textContent === '321');
  // 切换标签页（hidden）不回零、保持输出
  await page.evaluate(() => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: true });
    document.dispatchEvent(new Event('visibilitychange'));
  });
  assert.equal(await page.textContent('#winch-last-duty'), '321');
  await page.evaluate(() => {
    delete document.hidden;
    document.dispatchEvent(new Event('visibilitychange'));
  });
  // 点击回零立即停机，点击退出直连回到待机状态
  await page.click('#winch-zero');
  await page.waitForFunction(() => $('winch-last-duty').textContent === '0');
  await page.click('#winch-restore');
  await page.waitForFunction(() => $('winch-owner').textContent.includes('板端'));
  assert.deepEqual(posts, [220, 321, 0, 0]);
  state.online = false; state.rtt_ms = null; state.error = '通信失败';
  await page.click('#winch-probe');
  await page.waitForFunction(() => $('winch-badge').textContent === '离线');
  assert.equal(gets.at(-1), '?probe=1');
  assert.equal(await page.getAttribute('#c-winch', 'data-level'), 'bad');
  await page.clock.install();
  const before = gets.length;
  await page.evaluate(() => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: true });
    document.dispatchEvent(new Event('visibilitychange'));
  });
  await page.clock.fastForward(6000);
  assert.equal(gets.length, before);
  const visiblePoll = page.waitForResponse(r => r.url().endsWith('/api/winch/status'));
  await page.evaluate(() => {
    delete document.hidden;
    document.dispatchEvent(new Event('visibilitychange'));
  });
  await visiblePoll;
  await page.waitForFunction(() => !$('winch-probe').disabled);
  const nextPoll = page.waitForResponse(r => r.url().endsWith('/api/winch/status'));
  await page.clock.fastForward(3100);
  await nextPoll;
});
