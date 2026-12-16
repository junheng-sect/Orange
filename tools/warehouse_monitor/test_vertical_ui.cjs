'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {catalog, launch} = require('./stack_fixture.cjs');

async function setup(t) {
  const page = await launch(t);
  const [data, profiles] = catalog();
  const tether = data.tasks.find(task => task.id === 'uav_test4');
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
  assert.match(await page.textContent('#winch-owner'), /只读监看/);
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
