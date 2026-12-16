'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {catalog, launch} = require('./stack_fixture.cjs');

async function setup(t) {
  const page = await launch(t);
  const [data, profiles] = catalog();
  const tether = data.tasks.find(task => task.id === 'tether_test1');
  const map = {id: tether.mapId, key: data.maps[tether.mapId].key};
  const mission = {...data.tasks.find(task => task.id === 'test_indoor3'), id: 'mission:shelf:123',
    mapKey: map.key + '0', mission: 'shelf.yaml', title: '巡检预设测试'};
  data.tasks.push(mission);
  const header = Buffer.from(JSON.stringify({bounds: [[0, 0, 0], [1, 1, 1]], counts: {}}));
  const size = Buffer.alloc(4);
  size.writeUInt32LE(header.length);
  const status = {enabled: true, online: false, board: {active: null}, logs: []};
  const stack = {enabled: true, online: false, readyProfiles: [], profiles, modules: {}, canOperate: false};
  const submits = [], controls = [], errors = [];
  let reads = 0;
  page.on('pageerror', err => errors.push(err.message));
  await page.route('**/*', route => {
    const url = new URL(route.request().url());
    switch (url.pathname) {
      case '/tasks':
        reads++;
        return route.fulfill({json: data});
      case '/api/stack': return route.fulfill({json: stack});
      case '/task': return route.fulfill({json: status});
      case '/task/submit':
        submits.push(route.request().postDataJSON());
        return route.fulfill({json: status});
      case '/task/cancel':
      case '/task/stop':
        controls.push({path: url.pathname, ...route.request().postDataJSON()});
        status.request = status.board.active = null;
        return route.fulfill({json: status});
      case '/maps': return route.fulfill({json: [map, {id: map.id, key: mission.mapKey}]});
      case '/viewer-map':
      case '/map': return route.fulfill({body: Buffer.concat([size, header])});
      default: return route.fallback();
    }
  });
  const choice = page.locator('#mission-choice');
  const dispatch = page.locator('#btn-mission-dispatch');
  const confirm = () => Promise.all([page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click()]);
  const submit = () => Promise.all([page.waitForResponse('**/task/submit'), dispatch.click()]);
  return {page, data, map, mission, stack, status, submits, controls, errors, choice, dispatch,
    confirm, submit, reads: () => reads};
}

test('任务旧链接只预选，附着与独立明确切换，起降参数和自动确认按本次选择生成', async t => {
  const {page, data, map, mission, submits, errors, choice, dispatch, confirm, submit, reads} = await setup(t);
  await page.goto('http://localhost/?task=tether_test2#task-panel');
  await choice.waitFor();
  assert.equal(new URL(page.url()).pathname, '/stack');
  const tabs = page.getByRole('navigation', {name: '控制台视图'});
  assert.deepEqual(await tabs.getByRole('link').allTextContents(), ['实时态势', '底座与任务', '小车控制台', '离线回放']);
  assert.equal(await tabs.locator('[aria-current="page"]').textContent(), '底座与任务');
  assert.equal(await choice.inputValue(), 'tether_test2');
  assert.equal(await dispatch.isDisabled(), true);
  assert.equal(submits.length, 0);
  const values = () => page.locator('#mission-params input').evaluateAll(inputs =>
    Object.fromEntries(inputs.map(input => [input.id, input.valueAsNumber])));
  const mode = page.locator('#mission-execution');
  await choice.selectOption('test_indoor_takeoff_land');
  assert.equal(Object.keys(await values()).length, 4);
  await page.fill('#mparam-height', '0.88');
  await choice.selectOption('tether_test1');
  assert.deepEqual(await values(), {'mparam-height': .7, 'mparam-land_vel': .1});
  await mode.selectOption('standalone');
  await page.fill('#mparam-land_vel', '0.15');
  await dispatch.click();
  const summary = await page.innerText('#mission-confirm-summary');
  for (const text of ['预收', '0.7 m', '3 s', '0.15 m/s']) assert.ok(summary.includes(text));
  await confirm();
  assert.equal(submits.length, 1);
  assert.equal(submits[0].taskId, 'tether_test1');
  assert.equal(submits[0].mapKey, map.key);
  assert.equal(submits[0].attachBase, undefined);
  assert.deepEqual(submits[0].vertical, {height: .7, land_vel: .15});
  await choice.selectOption('tether_test2');
  assert.equal(await mode.inputValue(), 'attached');
  assert.deepEqual(await values(), {'mparam-height': .7, 'mparam-distance': 1, 'mparam-land_vel': .1});
  await mode.selectOption('standalone');
  await page.fill('#mparam-height', '0.85');
  await page.fill('#mparam-distance', '1.4');
  await dispatch.click();
  const follow = await page.innerText('#mission-confirm-summary');
  for (const text of ['起飞高度 0.85 m', '飞机先飞 1.4 m', '小车跟进 1.4 m']) assert.ok(follow.includes(text));
  await confirm();
  assert.equal(submits.length, 2);
  assert.equal(submits[1].taskId, 'tether_test2');
  assert.deepEqual(submits[1].vertical, {height: .85, distance: 1.4, land_vel: .1});
  await choice.selectOption('test_indoor_takeoff_land');
  assert.deepEqual(await values(), {'mparam-height': .5, 'mparam-hover': 3, 'mparam-delay': 3, 'mparam-land_vel': .1});
  await page.fill('#mparam-delay', '4');
  await dispatch.click();
  assert.match(await page.innerText('#mission-confirm-safety'), /4 秒/);
  await page.locator('#mission-auto-dialog button[value="cancel"]').click();
  assert.equal(submits.length, 2);
  await choice.selectOption('manual_fastlio');
  await submit();
  assert.equal(submits.at(-1).mapKey, '');
  assert.equal(submits.at(-1).confirmAuto, false);
  assert.equal(submits.at(-1).vertical, undefined);

  // Historical options, route preview and exact YAML map overrides all survive tab changes.
  assert.equal(await choice.locator('option[value="test1"]').count(), 0);
  await page.check('#show-history');
  assert.equal(await choice.locator('option').count(), data.tasks.length);
  await choice.selectOption('test1');
  assert.equal(await dispatch.isDisabled(), true);
  assert.match(await page.innerText('#base-gate'), /同步/);
  await page.click('#mission-details-open');
  assert.equal(await page.isVisible('#mission-diagram'), true);
  await page.click('#mission-details [data-close]');
  await choice.selectOption(mission.id);
  await page.click('#mission-preview');
  await page.locator('#route-preview').waitFor();
  assert.equal(new URL(page.url()).searchParams.get('map'), mission.mapKey);
  assert.equal(await page.locator('#scene-view #btn-mission-dispatch').count(), 0);
  await tabs.getByRole('link', {name: '底座与任务'}).click();
  assert.equal(await choice.inputValue(), mission.id);
  assert.equal(reads(), 1);
  await submit();
  assert.equal(submits.at(-1).mapKey, mission.mapKey);
  assert.equal(new Set(submits.map(s => s.id)).size, submits.length);
  assert.deepEqual(errors, []);
});

test('退役任务链接不选中或派发其他任务', async t => {
  const {page, choice, dispatch, errors, submits} = await setup(t);
  for (const id of ['test_indoor3_2', 'test_indoor3_4', 'test_indoor3_5']) {
    await page.goto('http://localhost/stack?task=' + id);
    await page.waitForSelector('#mission-choice option:checked:disabled', {state: 'attached'});
    assert.equal(await choice.inputValue(), '');
    assert.equal(await dispatch.isDisabled(), true);
    assert.equal(await page.locator('#mission-damper').count(), 0);
    await page.check('#show-history');
    assert.equal(await choice.inputValue(), '');
    assert.equal(await dispatch.isDisabled(), true);
    assert.equal(await choice.locator('option[value="' + id + '"]').count(), 0);
    await choice.selectOption('test_indoor3_1');
    assert.equal(await choice.inputValue(), 'test_indoor3_1');
  }
  assert.deepEqual([submits, errors], [[], []]);
});

test('历史链接自动展开，本机排队可取消，态势页收尾遵循本趟 canStop', async t => {
  const {page, map, stack, status, submits, controls, choice, dispatch, errors} = await setup(t);
  status.request = {id: 'a'.repeat(32), taskId: 'test_indoor3_1', state: 'queued'};
  await page.goto('http://localhost/stack?task=test_indoor3_1');
  await page.locator('#btn-mission-cancel').waitFor();
  assert.equal(await choice.inputValue(), 'test_indoor3_1');
  assert.equal(await page.isChecked('#show-history'), true);
  assert.equal(await dispatch.isDisabled(), true);
  await page.click('#tabs a[href="/"]');
  await Promise.all([page.waitForResponse('**/task/cancel'), page.click('#trip-cancel')]);
  assert.deepEqual(controls[0], {path: '/task/cancel', id: 'a'.repeat(32)});
  stack.online = status.online = true;
  stack.hasActiveTask = true;
  status.board.active = {id: 'b'.repeat(32), taskId: 'tether_test2', seq: 2, state: 'action_done',
    mapKey: map.key, attachBase: true, canStop: false, checks: {recording: {state: 'pairing'}}};
  await page.waitForSelector('#trip-lamps [data-check="recording"][data-state="pairing"]');
  assert.equal(await page.isHidden('#trip-stop'), true);
  status.board.active.canStop = true;
  await Promise.all([page.waitForResponse('**/task/stop'), page.click('#trip-stop')]);
  assert.deepEqual(controls[1], {path: '/task/stop', id: 'b'.repeat(32)});
  assert.equal(submits.length, 0);
  assert.deepEqual(errors, []);
});

test('离线预览和窄屏可浏览任务，无权派发或变更底座', async t => {
  const {page, status, stack, choice, dispatch, submits, controls, errors} = await setup(t);
  const fs = require('node:fs');
  const path = require('node:path');
  const html = fs.readFileSync(path.join(__dirname, 'web/index.html'), 'utf8');
  await page.route('http://localhost/stack', route => route.fulfill({
    contentType: 'text/html', body: html.replace('data-mode="online"', 'data-mode="offline"'),
  }));
  // Even if an online reply is cached, the desktop offline flag takes precedence.
  stack.online = status.online = stack.canOperate = true;
  stack.readyProfiles = ['tether_test2_base'];
  await page.setViewportSize({width: 390, height: 760});
  await page.goto('http://localhost/stack');
  await page.locator('#module-grid .module-card').first().waitFor();
  await page.click('#jump-mission');
  assert.equal(await dispatch.isDisabled(), true);
  assert.equal(await page.isDisabled('#btn-profile-up'), true);
  await choice.selectOption('manual_fastlio');
  assert.equal(await dispatch.isDisabled(), true);
  await page.check('#show-history');
  await choice.selectOption('test_indoor3_1');
  assert.equal(await page.isEnabled('#mission-preview'), true);
  assert.equal(await dispatch.isDisabled(), true);
  assert.ok(await page.locator('#stack-view').evaluate(el => el.scrollTop === 0 && el.scrollHeight <= el.clientHeight && el.scrollWidth <= el.clientWidth));
  assert.deepEqual([submits, controls, errors], [[], [], []]);
});

test('跨页只开一个相机会话，设备分离，返回后保留读码和视角', async t => {
  const {page, submits, controls, errors} = await setup(t);
  const clients = new Set(), writes = [], streams = [], sockets = [];
  let closed = false;
  await page.routeWebSocket('ws://car.test:9090/**', socket => {
    sockets.push(socket);
    socket.onMessage(text => {
      const m = JSON.parse(text);
      if (m.op === 'publish' || m.op === 'call_service') writes.push(m);
    });
  });
  await page.route('**/*', route => {
    const req = route.request();
    const url = new URL(req.url());
    if (url.pathname === '/api/tether/config') {
      return route.fulfill({json: {carWsUrls: ['ws://car.test:9090'], localAlignments: {}, siteCalibrations: {}}});
    }
    if (url.pathname === '/camera/watch') {
      const {client,mode} = req.postDataJSON();
      clients.add(client);
      if (mode === 'close') closed = true;
      return route.fulfill({json: {live: true, fps: 15, mode: 'raw', events: [], source: '测试相机'}});
    }
    if (url.pathname === '/camera/stream') {
      streams.push(url.searchParams.get('client'));
      return route.fulfill({contentType: 'image/gif',
        body: Buffer.from('R0lGODlhAQABAIAAAAAAAP///ywAAAAAAQABAAACAUwAOw==', 'base64')});
    }
    if (url.pathname === '/scan-runs') return route.fulfill({json:{online:true,data:[]}});
    if (url.pathname === '/api/winch/status') return route.fulfill({json:{
      available:true, configured:true, online:true, control:'board', remote_manual:true
    }});
    return route.fallback();
  });
  await page.goto('http://localhost/');
  await page.waitForSelector('#car-stop:enabled');
  assert.equal(clients.size, 0);
  await page.click('[data-view="top"]');
  await page.click('[data-panel="camera"]');
  await page.waitForSelector('#camera-image:visible');
  await page.locator('#scan-panel summary').click();
  await page.click('#tabs [href="/stack"]');
  await page.click('#tabs [href="/car"]');
  await page.waitForSelector('#b-stop');
  await page.click('#c-winch');
  assert.equal(await page.isDisabled('#winch-take'),true);
  assert.match(await page.textContent('#winch-owner'), /其他电脑/);
  await page.click('#winch-close');
  await page.click('#tabs [href="/"]');
  assert.equal(await page.getAttribute('[data-view="top"]', 'aria-pressed'), 'true');
  assert.equal(await page.isVisible('#scan-run'), true);
  await page.waitForTimeout(1150);
  assert.equal(sockets.length, 1);
  assert.equal(clients.size, 1);
  assert.deepEqual(streams, [...clients]);
  assert.equal(closed, false);
  assert.deepEqual([...writes,...submits,...controls,...errors],[]);
});

test('test6 归位状态跨页可见，过期和离线立即撤回解锁提示', async t => {
  const {page, data, stack, status, submits, errors} = await setup(t);
  const track = data.tasks.find(t => t.id === 'tether_test6').carTrack;
  stack.online = status.online = true;
  stack.modules.car_motion = {ros:{pathBackend:'orange', mapId:track.map_id, pose:track.points[0], online:true,
    freshMs:1200, pnc:{track_id:track.track_id, owned:true, mode:'laser', ready:true, laser_only:true}}};
  status.board.active = {id: '6'.repeat(32), taskId: 'tether_test6', state: 'approach', message: '驶向 P',
    trackId: track.track_id, armed: false, landed: 1, mode: 'POSCTL', trackFreshMs: 1500};
  await page.goto('http://localhost/stack?task=tether_test6');
  const notice = page.locator('#track-notice');
  await notice.waitFor();
  await page.click('#tabs a[href="/"]');
  assert.equal(await notice.isVisible(), true);
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  status.board.active.state = 'wait_arm';
  await page.waitForSelector('#track-notice[data-level="ok"]');
  await page.click('#tabs a[href="/car"]');
  assert.match(await notice.innerText(), /小车已就位.*POSCTL 人工解锁/);
  status.board.active.trackFreshMs = 0;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  assert.equal(submits.length, 0);
  assert.deepEqual(errors, []);
});

test('test6 两次轮询之间分别到期，失效的任务回执不清空有效车姿', async t => {
  const {page, data, stack, status, errors} = await setup(t);
  const track = data.tasks.find(task => task.id === 'tether_test6').carTrack;
  const car = {pathBackend:'orange', mapId:track.map_id, online:true, pose:track.points[0], freshMs:1200,
    pnc:{track_id:track.track_id, owned:true, mode:'laser', ready:true, laser_only:true}};
  stack.online = status.online = true;
  stack.modules.car_motion = {running:true, ros:car};
  const active = status.board.active = {id:'6'.repeat(32), taskId:'tether_test6', state:'wait_arm',
    trackId:track.track_id, armed:false, landed:1, mode:'POSCTL', trackFreshMs:250,
    message:'小车已就位，可在 POSCTL 人工解锁'};
  await page.clock.install({time:new Date('2026-12-14T10:00:00Z')});
  await page.clock.pauseAt(new Date('2026-12-14T10:01:00Z'));
  await page.goto('http://localhost/stack?task=tether_test6');
  const notice = page.locator('#track-notice'), pose = page.locator('#track-pose');
  await page.waitForSelector('#track-notice[data-level="ok"]');
  await page.clock.fastForward(300);
  assert.match(await notice.textContent(), /本趟任务状态更新.*保持上锁/);
  assert.doesNotMatch(await page.locator('#mission-log').textContent(), /人工解锁/);
  assert.match(await pose.textContent(), /M65/);
  assert.match(await page.locator('#pnc-status').textContent(), /就绪/);
  active.trackFreshMs = 1600;
  car.freshMs = 250;
  await page.clock.fastForward(220);
  await page.waitForSelector('#track-notice[data-level="ok"]');
  await page.clock.fastForward(300);
  assert.match(await notice.textContent(), /M65 遥测更新.*保持上锁/);
  assert.match(await pose.textContent(), /等待小车实时定位/);
  assert.doesNotMatch(await notice.textContent(), /人工解锁/);
  assert.deepEqual(errors, []);
});
