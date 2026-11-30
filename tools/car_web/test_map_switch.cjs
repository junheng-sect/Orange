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

async function consolePage(t, viewport = { width: 1280, height: 800 }) {
  const page = await browser.newPage({ viewport });
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  t.after(async () => { await page.close(); assert.deepEqual(errors, []); });
  await page.addInitScript(mockCar);
  await page.goto(pathToFileURL(join(__dirname, 'index.html')).href + '?ws=ws://mock.invalid');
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
