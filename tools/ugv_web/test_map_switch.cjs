'use strict';
const assert = require('node:assert/strict');
const { before, after, test } = require('node:test');
const { pathToFileURL } = require('node:url');
const { join } = require('node:path');
const { readFile } = require('node:fs/promises');
const { chromium } = require('playwright');

let browser;
before(async () => {
  browser = await chromium.launch({ channel: 'chrome', chromiumSandbox: true });
});
after(async () => { await browser?.close(); });

// 替换页面的 WebSocket。测试中的每条指令都只会到这个模拟车端。
function mockUgv() {
  const first = { floorId: 100, floorName: '一层', mapId: 10001, mapName: '室内' };
  const next = { floorId: 200, floorName: '二层', mapId: 20002, mapName: '室内' };
  const grid = value => ({
    info: { width: 2, height: 2, resolution: 0.05,
      origin: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
    data: [value, 0, 0, 0],
  });
  const stopped = { twist: { twist: { linear: { x: 0 }, angular: { z: 0 } } } };
  const latched = {
    '/current_floormap': first, '/androidmsg_mapstatus': { data: 60 }, '/map': grid(0),
    '/map_status': { data: 0 }, '/androidmsg_navigationstatus': { data: 2 }, '/raw_odom': stopped,
  };
  const ugv = window.ugv = {
    first, next, grid, stopped, log: [], heldPoints: [], holdPoints: false,
    emit(topic, msg) {
      latched[topic] = msg;
      if (this.socket.readyState === 1 && this.socket.topics.has(topic)) this.socket.deliver({ op: 'publish', topic, msg });
    },
  };
  // 从 2D 画布实际绘制的栅格读取地图和坐标变换，不依赖组件内部的局部变量。
  window.$ = id => (document.getElementById('ugv-view')?.shadowRoot || document).getElementById(id);
  const draw = CanvasRenderingContext2D.prototype.drawImage;
  CanvasRenderingContext2D.prototype.drawImage = function (source, ...args) {
    if (this.canvas.id === 'map' && source.width === 2) {
      ugv.gridColor = source.getContext('2d').getImageData(0, 0, 1, 1).data[0];
      ugv.transform = this.getTransform().scale(1 / 0.05);
    }
    return draw.call(this, source, ...args);
  };
  window.WebSocket = class {
    static OPEN = 1;
    constructor(url) {
      this.url = url;
      ugv.connections = (ugv.connections || 0) + 1;
      this.topics = new Set();
      ugv.socket = this;
      setTimeout(() => { this.readyState = 1; this.onopen(); }, 0);
    }
    deliver(msg) { this.onmessage({ data: JSON.stringify(msg) }); }
    send(data) {
      const m = JSON.parse(data);
      ugv.log.push(m);
      if (m.op === 'unsubscribe') this.topics.delete(m.topic);
      if (m.op === 'subscribe') {
        this.topics.add(m.topic);
        if (latched[m.topic]) queueMicrotask(() => ugv.emit(m.topic, latched[m.topic]));
      }
      if (m.op !== 'call_service') return;
      const reply = values => this.deliver({ op: 'service_response', id: m.id, result: true, values });
      if (m.service === '/get_maps') {
        const floors = [first, next].map(f => ({ ...f, maps: [{ mapId: f.mapId, mapName: f.mapName }] }));
        queueMicrotask(() => reply({ success: true, message: JSON.stringify({ floors }) }));
      }
      if (m.service === '/publish_map') queueMicrotask(() => reply({}));
      if (m.service === '/get_plan_movebase') ugv.finishPlan = (path = []) => reply({ path });
      if (m.service === '/navi_targegoalplan') queueMicrotask(() => reply({ status: 0 }));
      if (m.service === '/list_navi_points') {
        const id = latched['/current_floormap'].mapId;
        const answer = () => reply({ list_navi_points: [{ point_name: '点' + id, point_id: id, x: 1, y: 0, z: 0 }] });
        if (ugv.holdPoints) ugv.heldPoints.push(answer);
        else queueMicrotask(answer);
      }
    }
    close() { this.readyState = 3; this.onclose?.(); }
  };
}

async function consolePage(t, viewport = { width: 1280, height: 800 }, configureHttp) {
  const page = await browser.newPage({ viewport });
  page.setDefaultTimeout(7000);
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  t.after(async () => { await page.close(); assert.deepEqual(errors, []); });
  await page.addInitScript(mockUgv);
  if (configureHttp) await configureHttp(page);
  const url = configureHttp ? 'http://console.test/' : pathToFileURL(join(__dirname, 'index.html')).href;
  await page.goto(url + '?ws=ws://mock.invalid');
  await page.waitForFunction(() => ugv.gridColor === 245 && $('m-vel').textContent === '0.00');
  return page;
}

async function selectMap(page) {
  await page.click('#c-map');
  await page.locator('#map-choice option[value="200/20002"]').waitFor({ state: 'attached' });
  await page.selectOption('#map-choice', '200/20002');
}

const switchCount = page => page.evaluate(() => ugv.log.filter(m => m.service === '/publish_map').length);

test('跨楼层同名同尺寸地图、瞬时 61、重复点击和旧点位响应', async t => {
  const page = await consolePage(t);
  await page.evaluate(() => { ugv.holdPoints = true; $('b-points').click(); ugv.holdPoints = false; });
  await selectMap(page);
  assert.equal(await page.locator('option[value="100/10001"]').isDisabled(), true);
  assert.match(await page.textContent('#map-info'), /一层.*二层.*默认地图/);
  await page.evaluate(() => { $('map-switch').click(); $('map-switch').click(); });
  assert.equal(await switchCount(page), 1);
  assert.deepEqual(await page.evaluate(() => ugv.log.find(m => m.service === '/publish_map').args),
    { type: 0, floor_id: 200, map_id: 20002 });
  assert.equal(await page.isDisabled('#b-nav'), true);
  assert.equal(await page.isEnabled('#b-stop'), true);
  await page.evaluate(() => {
    ugv.emit('/androidmsg_mapstatus', { data: 61 });
    ugv.emit('/map', ugv.grid(100));
    ugv.emit('/current_floormap', ugv.next);
  });
  assert.equal(await page.isDisabled('#b-nav'), true);
  await page.evaluate(() => { ugv.emit('/androidmsg_mapstatus', { data: 60 }); ugv.heldPoints[0](); });
  assert.match(await page.textContent('#map-info'), /已切换至「二层 \/ 室内」/);
  await page.waitForFunction(() => ugv.gridColor === 30);
  await page.click('#b-nav');
  assert.deepEqual(await page.locator('#point-list button').allTextContents(), ['点20002　(1.00, 0.00, 0°)']);
});

test('App 切图能清除旧点位菜单，支持栅格先到和 ID 先到', async t => {
  const page = await consolePage(t);
  await page.click('#b-nav');
  assert.match(await page.textContent('#point-list'), /点10001/);
  await page.evaluate(() => {
    ugv.emit('/map', ugv.grid(100));
    ugv.emit('/androidmsg_mapstatus', { data: 60 });
    ugv.emit('/current_floormap', ugv.next);
  });
  assert.equal(await page.locator('#point-list button').count(), 0);
  assert.equal(await page.isVisible('#points'), false);
  await page.waitForFunction(() => ugv.gridColor === 30);
  await page.evaluate(() => {
    ugv.emit('/current_floormap', ugv.first);
    ugv.emit('/androidmsg_mapstatus', { data: 60 });
  });
  assert.equal(await page.isDisabled('#b-nav'), true);
  await page.evaluate(() => ugv.emit('/map', ugv.grid(0)));
  assert.equal(await page.isEnabled('#b-nav'), true);
  assert.equal(await switchCount(page), 0);
});

test('App 切图撤销未确认的导航，迟到的规划应答不能恢复旧目标', async t => {
  const page = await consolePage(t);
  await page.evaluate(() => ugv.emit('/tracked_pose', {
    pose: { position: { x: 0, y: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
  }));
  await page.click('#b-nav');
  await page.locator('#point-list button').click();
  assert.equal(await page.isVisible('#confirm'), true);
  await page.evaluate(() => {
    ugv.emit('/current_floormap', ugv.next);
    ugv.finishPlan();
    ugv.emit('/androidmsg_mapstatus', { data: 60 });
    ugv.emit('/map', ugv.grid(100));
    $('cf-go').click();
  });
  assert.equal(await page.isVisible('#confirm'), false);
  assert.equal(await page.isDisabled('#cf-go'), true);
  assert.equal(await page.evaluate(() => ugv.log.some(m => m.service === '/navi_targegoalplan' || m.op === 'publish')), false);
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
    await page.evaluate(([topic, value]) => { ugv.emit(topic, value); $('map-switch').click(); }, [topic, value]);
    await page.waitForFunction(text => $('map-info').textContent.includes(text), message);
    assert.equal(await page.isDisabled('#map-switch'), true);
    await page.evaluate(([topic, reset]) => ugv.emit(topic, reset || ugv.stopped), [topic, reset]);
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
    ugv.emit('/map', ugv.grid(15));
    ugv.socket.close();
    ugv.emit('/current_floormap', ugv.next);
    ugv.emit('/map', ugv.grid(90));
  });
  await page.waitForFunction(() => !$('b-nav').disabled && ugv.gridColor === 245 - Math.round(90 * 2.15));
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
    await page.waitForFunction(() => $('map').width === $('viewport').clientWidth && $('map').height === $('viewport').clientHeight);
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
  const oldHeight = await page.evaluate(() => $('map').height);
  await page.click('#b-layers');
  await page.waitForFunction(previous => $('map').height < previous && $('map').height === $('viewport').clientHeight, oldHeight);
  assert.equal(await page.getAttribute('#b-layers', 'aria-pressed'), 'true');
  await page.evaluate(() => {
    ugv.emit('/tracked_pose', { pose: { position: { x: 0.25, y: -0.5 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } });
  });
  assert.equal(await page.textContent('#m-y'), '-0.50');
  const box = await page.locator('#map').boundingBox();
  // Chrome 的滚轮事件使用整像素 clientX/clientY，面板边界可以是小数。
  const px = Math.round(box.x + 140) - box.x, py = Math.round(box.y + 120) - box.y;
  const world = await page.evaluate(([x, y]) => {
    const w = ugv.transform.inverse().transformPoint({ x, y });
    return [w.x, w.y];
  }, [px, py]);
  const scale = await page.evaluate(() => ugv.transform.a);
  await page.mouse.move(box.x + px, box.y + py);
  await page.mouse.wheel(0, -80);
  await page.waitForFunction(old => ugv.transform.a !== old, scale);
  const anchored = await page.evaluate(([x, y]) => {
    const a = ugv.transform.transformPoint({ x, y });
    return [a.x, a.y];
  }, world);
  assert.ok(Math.hypot(anchored[0] - px, anchored[1] - py) < 0.01, JSON.stringify({ anchored, px, py }));
  await page.click('#b-goal');
  await page.mouse.move(box.x + px, box.y + py);
  await page.mouse.down();
  await page.mouse.move(box.x + px + 30, box.y + py);
  await page.mouse.up();
  const goal = await page.evaluate(() => {
    const pose = ugv.log.find(m => m.service === '/get_plan_movebase').args.goal.pose;
    return { x: pose.position.x, y: pose.position.y, yaw: 2 * Math.atan2(pose.orientation.z, pose.orientation.w) };
  });
  assert.ok(Math.hypot(goal.x - world[0], goal.y - world[1]) < 0.01 && Math.abs(goal.yaw) < 0.01);
});

test('绕线器直连、按住续发、松手与急停归零、强制探测和切图互不影响', async t => {
  const posts = [], gets = [];
  const state = { configured: true, online: true, host: 'winch.test', port: 8080,
    rtt_ms: 8.4, last_sent_duty: null };
  const page = await consolePage(t, { width: 1440, height: 900 }, async page => {
    await page.route('http://console.test/**', async route => {
      const url = new URL(route.request().url());
      if (url.pathname === '/api/winch/status') {
        gets.push(url.search);
        return route.fulfill({ json: state });
      }
      if (url.pathname.startsWith('/api/winch/')) {
        assert.equal(url.pathname, '/api/winch/duty');
        const command = route.request().postDataJSON();
        assert.deepEqual(Object.keys(command), ['duty']);
        state.last_sent_duty = command.duty;
        posts.push(command.duty);
        return route.fulfill({json:state});
      }
      const asset = url.pathname.slice(1) || 'index.html';
      if (asset === 'config.local.js') return route.fulfill({ body: '', contentType: 'text/javascript' });
      if (!['index.html', 'style.css', 'app.js', 'maps.js', 'rosbridge.js', 'winch.js'].includes(asset)) return route.fulfill({ status: 404 });
      return route.fulfill({ path: join(__dirname, asset) });
    });
  });
  await page.waitForFunction(() => $('winch-badge').textContent === '在线');
  assert.match(await page.textContent('#c-winch'), /在线 · 8.4 ms/);
  assert.equal(gets[0], '');
  await selectMap(page);
  await page.click('#map-switch');
  assert.equal(await page.isDisabled('#b-nav'), true);
  assert.equal(await page.locator('#winch-take, #winch-restore').count(), 0);
  await page.click('#winch-presets button[data-duty="220"]');
  assert.deepEqual(posts, []);
  assert.equal(await page.getAttribute('[data-duty="220"]', 'aria-pressed'), 'true');
  await page.locator('#winch-slider').fill('156');
  assert.equal(await page.inputValue('#winch-input'), '156');
  for (const invalid of ['501', '-1', '12.5', '']) {
    await page.fill('#winch-input', invalid);
    assert.equal(await page.isDisabled('#winch-send'), true);
  }
  await page.fill('#winch-input','321');
  await page.locator('#winch-send').focus();
  await page.keyboard.down('Space');
  await page.waitForFunction(() => $('winch-last-duty').textContent === '321');
  await page.waitForTimeout(480);
  await page.keyboard.up('Space');
  await page.waitForFunction(() => $('winch-last-duty').textContent === '0');
  assert.ok(posts.length >= 4 && posts.slice(0, -1).every(x => x === 321));
  assert.equal(posts.at(-1), 0);
  await page.click('[data-duty="130"]');
  await page.hover('#winch-send');
  await page.mouse.down();
  await page.waitForFunction(() => $('winch-last-duty').textContent === '130');
  await page.mouse.up();
  await page.waitForFunction(() => $('winch-last-duty').textContent === '0');
  const count = posts.length;
  await page.click('#winch-zero');
  await page.waitForTimeout(250);
  assert.deepEqual(posts.slice(count), [0]);
  state.online=false; state.rtt_ms=null; state.error='通信失败';
  await page.click('#winch-probe');
  await page.waitForFunction(() => $('winch-badge').textContent === '离线');
  assert.equal(gets.at(-1),'?probe=1');
  assert.equal(await page.getAttribute('#c-winch','data-level'),'bad');
  await page.clock.install();
  const before = gets.length;
  await page.evaluate(() => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: true });
    document.dispatchEvent(new Event('visibilitychange'));
  });
  await page.clock.fastForward(6000);
  assert.equal(gets.length, before);
  const visiblePoll = page.waitForResponse(r => new URL(r.url()).pathname === '/api/winch/status');
  await page.evaluate(() => {
    delete document.hidden;
    document.dispatchEvent(new Event('visibilitychange'));
  });
  await visiblePoll;
  await page.waitForFunction(() => !$('winch-probe').disabled);
  const nextPoll = page.waitForResponse(r => new URL(r.url()).pathname === '/api/winch/status');
  await page.clock.fastForward(3100);
  await nextPoll;
});


async function embeddedPage(t, track) {
  const page = await browser.newPage({viewport: {width: 1280, height: 720}});
  page.setDefaultTimeout(5000);
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  t.after(async () => { await page.close(); assert.deepEqual(errors, []); });
  await page.addInitScript(mockUgv);
  const html = await readFile(join(__dirname, 'index.html'), 'utf8');
  const panel = html.split('<!-- UGV_BEGIN -->')[1].split('<!-- UGV_END -->')[0];
  await page.route('**/*', async route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === '/') return route.fulfill({contentType: 'text/html', body: `
      <!doctype html><meta charset="utf-8"><div id="viewport">主图</div>
      <section id="ugv-view" hidden><template>${panel}</template></section>
      <script src="/rosbridge.js"></script><script src="/maps.js"></script><script src="/app.js"></script>`});
    if (pathname === '/api/tether-test7' && track) return route.fulfill({json: {
      ...track, points: [[.08, .02], [.04, .02], [0, .02]], breaks: [0, 2],
    }});
    if (pathname === '/ugv.css') return route.fulfill({path: join(__dirname, 'style.css')});
    if (['/rosbridge.js', '/maps.js', '/app.js'].includes(pathname)) return route.fulfill({path: join(__dirname, pathname)});
    return route.fulfill({status: 404});
  });
  await page.goto('http://console.test/');
  assert.equal(await page.evaluate(() => ugv.connections || 0), 0);
  await page.evaluate(() => {
    const host = document.getElementById('ugv-view');
    host.style.height = '640px';
    host.style.overflow = 'auto';
    const ui = window.mountUgv(host, ['ws://mock.invalid'], state => { window.ugvStatus = state; });
    window.showUgv = value => { host.hidden = !value; ui.setVisible(value); };
    window.stopUgv = ui.stop;
    window.setLocked = ui.setLocked;
    window.setMapLocked = ui.setMapLocked;
    ui.setLocked(false);
  });
  await page.waitForFunction(() => window.ugvStatus?.points.length === 1);
  return page;
}

test('联合控制台共用 M65 连接，隐藏 2D 时只收轻量状态，首页可停止', async t => {
  const page = await embeddedPage(t);
  assert.equal(await page.textContent('#viewport'), '主图');
  assert.equal(await page.locator('#winch-panel').count(), 0);
  assert.equal(await page.evaluate(() => ugv.socket.topics.has('/map') || ugv.socket.topics.has('/scan')), false);
  const state = await page.evaluate(() => {
    ugv.emit('/tracked_pose', {pose: {position: {x: 2, y: 1}, orientation: {x: 0, y: 0, z: 1, w: 0}}});
    ugv.emit('/power_report', {data: 75});
    ugv.emit('/location_status', {data: 3});
    ugv.emit('/androidmsg_locationstatus', {data: 10});
    const { pose, battery, session, points, floor, fresh, localized, locLost } = ugvStatus;
    return [pose.yawDeg, battery, session, points[0].yawDeg, floor.mapId, fresh(), localized(), locLost()];
  });
  assert.deepEqual(state, [180, 75, 1, 0, 10001, true, true, false]);
  await page.evaluate(() => {
    ugv.emit('/current_floormap', ugv.next);
    showUgv(true);
  });
  await page.waitForFunction(() => ugv.gridColor === 245 && ugv.socket.topics.has('/scan'));
  assert.deepEqual(await page.evaluate(() => [ugvStatus.session, ugvStatus.fresh(), ugvStatus.points[0].id]), [2, false, 20002]);
  assert.equal(await page.isVisible('#c-batt'), false);
  assert.equal(await page.isVisible('#c-map'), true);
  await page.evaluate(() => { showUgv(false); showUgv(true); showUgv(false); });
  const result = await page.evaluate(() => [
    ugv.connections, ugv.socket.topics.has('/scan'), ugv.socket.topics.has('/map'),
    ugv.log.filter(m => m.op === 'subscribe' && m.topic === '/tracked_pose').length,
    ugv.log.some(m => m.op === 'publish' || m.service && m.service !== '/list_navi_points'),
  ]);
  assert.deepEqual(result, [1, false, false, 1, false]);
  assert.equal(await page.evaluate(() => stopUgv()), true);
  await page.waitForFunction(() => ugv.log.filter(m => m.topic === '/navi_stop' && m.msg?.data === 5).length === 3);
});

test('车载底座单独限制切图，绕过按钮仍不发请求，急停保留', async t => {
  const page = await embeddedPage(t);
  await page.evaluate(() => { showUgv(true); ugv.emit('/raw_odom', ugv.stopped); });
  await page.waitForFunction(() => ugv.gridColor === 245);
  await selectMap(page);
  await page.waitForSelector('#map-switch:enabled');
  await page.evaluate(() => setMapLocked(true));
  assert.ok(await page.isDisabled('#map-switch'));
  await page.evaluate(() => document.querySelector('#ugv-view').shadowRoot.getElementById('map-switch').onclick());
  assert.equal(await switchCount(page),0);
  assert.ok(await page.isEnabled('#b-stop'));
  assert.equal(await page.evaluate(() => stopUgv()), true);
  await page.evaluate(() => { setMapLocked(false); ugv.emit('/raw_odom', ugv.stopped); });
  await page.waitForSelector('#map-switch:enabled');
});

test('联合控制台离开小车页或失焦即释放摇杆，切图核对留到完成', async t => {
  const page = await embeddedPage(t);
  await page.evaluate(() => showUgv(true));
  await page.waitForFunction(() => ugv.gridColor === 245);
  await page.click('#b-joy');
  for (const leave of [false, true]) {
    const stick = await page.locator('#joy').boundingBox();
    await page.mouse.move(stick.x + stick.width / 2, stick.y + 10);
    await page.mouse.down();
    assert.ok(await page.evaluate(() => ugv.log.at(-1).msg.linear.x > 0));
    await page.evaluate(leave => leave ? showUgv(false) : window.dispatchEvent(new Event('blur')), leave);
    await page.mouse.up();
    assert.equal(await page.evaluate(() => ugv.log.filter(m => m.topic === '/cmd_vel').at(-1).msg.linear.x), 0);
  }
  await page.evaluate(() => { showUgv(true); ugv.emit('/raw_odom', ugv.stopped); });
  await selectMap(page);
  await page.click('#map-switch');
  await page.evaluate(() => showUgv(false));
  assert.equal(await page.evaluate(() => ugv.socket.topics.has('/map')), true);
  await page.evaluate(() => {
    ugv.emit('/current_floormap', ugv.next);
    ugv.emit('/androidmsg_mapstatus', {data: 60});
    ugv.emit('/map', ugv.grid(100));
  });
  assert.equal(await page.evaluate(() => ugv.socket.topics.has('/map')), false);
  await page.evaluate(() => showUgv(true));
  assert.equal(await page.isEnabled('#b-nav'), true);
  assert.equal(await switchCount(page), 1);
  assert.equal(await page.evaluate(() => ugv.log.some(m => m.topic === '/navi_stop' && m.op === 'publish')), false);
});

test('嵌入小车页的急停在桌面和窄屏中可见，断线清空旧状态且不重发控制', async t => {
  const page = await embeddedPage(t);
  await page.evaluate(() => showUgv(true));
  await page.waitForFunction(() => ugv.gridColor === 245);
  for (const [width, height] of [[1366, 768], [1024, 660], [380, 640]]) {
    await page.setViewportSize({ width, height });
    const stop = await page.locator('#b-stop').boundingBox();
    assert.ok(stop.x >= 0 && stop.y >= 0 && stop.x + stop.width <= width && stop.y + stop.height <= height);
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), width);
  }
  await page.evaluate(() => {
    ugv.emit('/power_report', {data: 37});
    ugv.socket.close();
  });
  assert.equal(await page.isDisabled('#b-stop'), true);
  assert.deepEqual(await page.evaluate(() => [ugvStatus.online, ugvStatus.battery, ugvStatus.points.length, stopUgv()]),
    [false, null, 0, false]);
  await page.waitForFunction(() => ugvStatus.online && ugv.connections === 2);
  assert.equal(await page.isEnabled('#b-stop'), true);
  assert.equal(await page.evaluate(() => ugv.log.some(m => m.op === 'publish')), false);
});

test('切换页签撤销待确认的点位预览，已发的导航既不取消也不重发', async t => {
  const page = await embeddedPage(t);
  await page.evaluate(() => {
    showUgv(true);
    ugv.emit('/ugv/state',{data:'IDLE'});
    ugv.emit('/location_status',{data:3});
    ugv.emit('/ugv/pose', {header:{frame_id:'map'},pose: {position: {x: 0, y: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}});
  });
  await page.waitForFunction(() => ugv.gridColor === 245);
  const previewPoint = async () => {
    await page.click('#b-nav');
    await page.click('#point-list button');
    await page.evaluate(() => ugv.finishPlan([0, 1].map(x => ({pose: {position: {x, y: 0}}}))));
    await page.waitForFunction(() => !$('cf-go').disabled);
  };
  await previewPoint();
  await page.evaluate(() => { showUgv(false); showUgv(true); });
  assert.equal(await page.isVisible('#confirm'), false);
  assert.equal(await page.evaluate(() => ugv.log.some(m => m.service === '/navi_targegoalplan')), false);
  await previewPoint();
  await page.click('#cf-go');
  await page.evaluate(() => { showUgv(false); showUgv(true); });
  assert.deepEqual(await page.evaluate(() => ugv.log.filter(m => m.op==='publish').map(m => m.topic)), ['/ugv/path']);
  assert.equal(await page.evaluate(() => ugv.log.some(m=>m.service==='/navi_targegoalplan')),false);
  await page.evaluate(() => setLocked(true));
  assert.ok(await page.isDisabled('#b-joy'));
  assert.ok(await page.isEnabled('#b-stop'));
});

test('统一版 M65 匹配地图时只读显示 test7，同尺寸错误栅格不显示', async t => {
  const track = {floor_id: '100', map_id: '10001',
    points: [[.03, 0], [.08, 0], [.08, .08], [.05, .08], [0, .08], [0, 0], [.03, 0]], breaks: [0, 1, 2, 3, 4, 5, 6],
    grid: {width: 2, height: 2, resolution: .05, origin: [0, 0], data: [0, 0, 0, 0]}};
  const page = await embeddedPage(t, track);
  await page.evaluate(() => {
    const text = CanvasRenderingContext2D.prototype.fillText;
    CanvasRenderingContext2D.prototype.fillText = function (name, ...args) {
      if (name === 'P 起终点') ugv.drewStart = true;
      if (name === 'Q 停车') ugv.drewQ = true;
      if (name === 'P1 左站') ugv.drewLeft = true;
      if (name === 'P2 右站') ugv.drewRight = true;
      return text.call(this, name, ...args);
    };
    showUgv(true);
  });
  await page.waitForFunction(() => ugv.gridColor === 245);
  await page.evaluate(() => ugv.emit('/map', {...ugv.grid(0), header: {frame_id: ''}}));
  await page.waitForFunction(() => ugv.drewLeft && ugv.drewRight);
  assert.equal(await page.evaluate(() => !!(ugv.drewStart || ugv.drewQ)),false);
  await page.evaluate(() => {
    ugv.drewStart = ugv.drewQ = ugv.drewLeft = ugv.drewRight = false;
    ugv.emit('/map', {...ugv.grid(100), header: {frame_id: 'map'}});
  });
  await page.waitForFunction(() => ugv.gridColor === 30);
  assert.equal(await page.evaluate(() => ugv.drewStart || ugv.drewQ || ugv.drewLeft || ugv.drewRight), false);
  assert.equal(await page.evaluate(() => ugv.log.some(m => m.op === 'publish')), false);
});
