'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const {readFileSync} = require('node:fs');
const {chromium} = require('playwright');

function payload(metadata, coordinates) {
  const header = Buffer.from(JSON.stringify(metadata));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(header.length);
  return Buffer.concat([length, header, Buffer.from(new Float32Array(coordinates).buffer)]);
}

const room = payload({
  bounds: [[0, 0, 0], [3, 1, 2]], counts: {floor: 1, structure: 1, walls: 3, near: 2, roof: 1},
  wallNames: {left: '左墙', back: '后墙', front: '前墙'},
  wallRuns: {walls: [[1, 'left'], [3, 'back']], near: [[2, 'front']]},
}, [0,0,0, 1,1,1, 0,1,1, 1,0,1, 2,0,1, 0,1,2, 1,1,2, 2,1,2]);

const mixedId = '20261126_204546_indoor_outdoor_clean_air';
const mixed = payload({
  bounds: [[0, 0, 30], [8, 1, 31]], counts: {floor: 1, structure: 4},
  wallNames: {shelf: '货架后墙'},
  // Original order: outdoor, indoor, outdoor, indoor. The first two belong to the same wall.
  wallRuns: {structure: [[2, 'shelf'], [4, null]]},
}, [0,0,30, 7,0,31, 1,0,31, 8,0,31, 1,1,31]);
const maps = [
  {id: 'room', key: 'room-2-1', version: '2'},
  {id: 'room', key: 'room-1-8', version: '1'},
  {id: mixedId, key: mixedId + '-1-5', version: '1'},
];
const versions = new Map([
  [maps[0].key, payload({bounds: [[0,0,0],[1,1,1]], counts: {floor: 1}}, [0,0,0])],
  [maps[1].key, room],
  [maps[2].key, mixed],
]);

test('实时态势 · 离线只看图、逐墙和图层联动、完整版本与混合图切换', async t => {
  const browser = await chromium.launch({
    channel: 'chrome', chromiumSandbox: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage();
  page.setDefaultTimeout(8000);
  const errors = [], unexpected = [], loads = [], reads = [], edits = [];
  let record = {revision: 0, points: [], preview: null};
  page.on('pageerror', e => errors.push(e.message));
  await page.routeWebSocket(/.*/, socket => unexpected.push(socket.url()));

  // The desktop adds this flag in --offline mode. All HTTP and WS traffic stays intercepted.
  const html = readFileSync(path.join(__dirname, 'web/index.html'), 'utf8')
    .replace('data-mode="online"', 'data-mode="offline"');
  await page.route('**/*', route => {
    const req = route.request();
    const {origin, pathname, searchParams} = new URL(req.url());
    if (origin === 'http://localhost' && req.method() === 'GET') {
      if (pathname === '/') return route.fulfill({body: html, contentType: 'text/html'});
      if (pathname === '/view.css') return route.fulfill({path:path.join(__dirname, '../warehouse_common/view.css')});
      if (['/monitor.js', '/winch.js', '/monitor.css', '/console.css', '/stack.css', '/log_pages.css', '/scene.css'].includes(pathname)) {
        return route.fulfill({path: path.join(__dirname, 'web', pathname.slice(1))});
      }
      if (['/app.js', '/maps.js', '/rosbridge.js'].includes(pathname)) {
        return route.fulfill({path: path.join(__dirname, '../ugv_web', pathname.slice(1))});
      }
      if (pathname === '/maps') return route.fulfill({json: maps});
      if (pathname === '/viewer-map') {
        const key = searchParams.get('key');
        loads.push(key);
        if (versions.has(key)) return route.fulfill({body: versions.get(key), contentType: 'application/octet-stream'});
      }
      if (pathname === '/inspection') {
        reads.push(searchParams.get('key'));
        return route.fulfill({json: record});
      }
      if (pathname === '/api/sites') return route.fulfill({json: {protocol:'orange-console-3', defaultSite:'demo',sites:[]}});
      if (pathname === '/tasks') return route.fulfill({json: {protocol:'orange-console-3', tasks: [], maps: {}}});
      if (pathname === '/telemetry') return route.fulfill({json: {offline: true}});
      if (pathname === '/api/stack' || pathname === '/task') return route.fulfill({json: {profiles:{},enabled: false, online: false}});
    }
    if (origin === 'http://localhost' && req.method() === 'POST' && ['/inspection', '/preview'].includes(pathname)) {
      const body = req.postDataJSON();
      edits.push([pathname, body.key, body.revision]);
      const points = body.points ?? record.points;
      const preview = pathname === '/preview' ? {
        cruise: body.cruise, complete: true, errors: [], length: 2, dwell: 4,
        legs: [{positions: points.map(p => p.position)}],
      } : null;
      record = {revision: record.revision + 1, points, preview};
      return route.fulfill({json: record});
    }
    unexpected.push(req.method() + ' ' + req.url());
    return route.fulfill({status: 404});
  });
  await page.goto('http://localhost/?panel=layers&map=room-1-8');
  const box = name => page.getByRole('checkbox', {name, exact: true});
  const count = value => page.waitForFunction(n =>
    document.querySelector('#point-count').textContent === '地图 ' + n + ' 点', value);
  await box('顶棚').waitFor();
  assert.equal(await page.locator('#viewport canvas').count(), 1);
  assert.equal(await page.locator('#display-map option').count(), maps.length);
  assert.equal(await page.inputValue('#display-map'), 'room-1-8');
  assert.equal(await box('顶棚').isChecked(), false);
  assert.equal(await box('前墙').isChecked(), false);
  await count(5);
  await box('前墙').check();
  assert.equal(await box('近侧墙').isChecked(), true);
  await count(7);
  await box('顶棚').check();
  await count(8);
  await box('左墙').uncheck();
  assert.equal(await box('外侧墙').evaluate(input => input.indeterminate), true);
  await count(7);
  await box('近侧墙').uncheck();
  assert.equal(await box('前墙').isChecked(), false);
  await count(5);
  await page.click('#show-all');
  await count(8);
  assert.equal(await box('左墙').isChecked(), true);

  const canvas = await page.locator('#viewport canvas').elementHandle();
  await page.click('#tabs a[href="/stack"]');
  await page.click('#tabs a[href="/"]');
  await page.click('[data-panel="layers"]');
  assert.equal(await canvas.evaluate(node => node === document.querySelector('#viewport canvas')), true);
  await count(8);
  assert.deepEqual(loads, ['room-1-8']);

  await page.selectOption('#display-map', maps[0].key);
  await count(1);
  assert.match(await page.innerText('#wall-note'), /尚未标注/);
  assert.equal(new URL(page.url()).searchParams.get('map'), maps[0].key);
  assert.equal(await page.locator('#wall-list input').count(), 0);
  await page.selectOption('#display-map', maps[2].key);
  await count(5);
  await box('室外').uncheck();
  await count(3);
  await box('货架后墙').uncheck();
  await count(2);
  await box('室内').uncheck();
  await count(0);
  await box('室外').check();
  await count(1);
  await page.click('#show-all');
  await count(5);
  assert.deepEqual(loads, [maps[1].key, maps[0].key, maps[2].key]);
  assert.deepEqual(reads, []);
  assert.deepEqual(edits, []);

  // Opening the editor is the only trigger for reading locally saved points.
  await page.click('#manual-preview summary');
  for (const name of ['起点', '终点']) {
    await page.click('#new-point');
    await page.fill('#point-name', name);
    assert.equal(await page.isDisabled('#use-position'), true);
    if (name === '起点') {
      await page.click('#pick-point');
      await page.click('#viewport canvas');
      assert.equal(await page.isHidden('#pick-help'), true);
      assert.ok(await page.inputValue('#point-x'));
    } else {
      await page.fill('#point-x', '1');
      await page.fill('#point-y', '0');
    }
    await page.click('#point-editor button[type="submit"]');
    await page.locator('#point-editor').waitFor({state: 'hidden'});
  }
  await page.click('#generate-preview');
  await page.locator('.preview-key').waitFor();
  assert.match(await page.innerText('#inspection-status'), /路线已生成/);
  // CSS2DRenderer attaches the labels on the next animation frame.
  await page.locator('.waypoint-label').nth(1).waitFor({state: 'attached'});
  assert.equal(await page.locator('.waypoint-label').count(), 2);
  assert.deepEqual(reads, [maps[2].key]);
  assert.deepEqual(edits, [
    ['/inspection', maps[2].key, 0], ['/inspection', maps[2].key, 1], ['/preview', maps[2].key, 2],
  ]);
  await page.click('#manual-preview summary');
  await page.locator('.preview-key').waitFor({state: 'hidden'});
  assert.equal(await page.locator('.waypoint-label').count(), 0);
  assert.deepEqual(unexpected, []);
  assert.deepEqual(errors, []);
});
