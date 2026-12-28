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
const singleAisle = '1224_MN_single_aisle_leveled';
const doubleAisle = '20261220_170822_mnpq_clean_level';
const mixed = payload({
  bounds: [[0, 0, 30], [8, 1, 31]], counts: {floor: 1, structure: 4},
  wallNames: {shelf: '货架后墙'},
  // Original order: outdoor, indoor, outdoor, indoor. The first two belong to the same wall.
  wallRuns: {structure: [[2, 'shelf'], [4, null]]},
}, [0,0,30, 7,0,31, 1,0,31, 8,0,31, 1,1,31]);
const warehouseId = '20261219_105647_warehouse';
const warehouseSha = 'd2896fc8845da26b1e1ad096a16a3dc8350c0d67d01eb61c830f89f8d1402bc3';
const warehouse = sha256 => payload({
  sha256, bounds: [[-35,-34,-1],[8.3,14,10]], counts: {floor: 3, structure: 7},
}, [
  0,-1,-.7, -12,-9,-.7, 0,.7,.34, // 通道地面、其他地面及旧缓存中落在地面层的横梁
  -20,2,5.5, -22,-5,2, 0,-2.5,2.1, -10,-3.5,3.9, // 左排及旋转到货架轴内的右排
  0,2.3,4, 8.2,.8,4, 0,-1,8.9, // 背面隔墙、端墙和顶棚
]);
const maps = [
  {id: 'room', key: 'room-2-1', version: '2'},
  {id: 'room', key: 'room-1-8', version: '1'},
  {id: mixedId, key: mixedId + '-1-5', version: '1'},
  {id: warehouseId, key: warehouseId + '-2-10', version: '2'},
  {id: warehouseId, key: warehouseId + '-1-10', version: '1'},
  {id: warehouseId + '_m65', key: warehouseId + '_m65-1-6', version: '1'},
  {id: warehouseId + '_m65_2', key: warehouseId + '_m65_2-2-6', version: '2'},
  {id: warehouseId + '_m65_2', key: warehouseId + '_m65_2-1-6', version: '1'},
  {id: doubleAisle, key: doubleAisle + '-6-8', version: '6'},
  {id: singleAisle, key: singleAisle + '-5-8', version: '5'},
];
function registeredMap(ugvMapId, initialId, gridSha256) {
  return payload({
    bounds: [[-5,-5,0],[5,5,8]], counts: {floor: 1, structure: 2, uavSlice: 2, ugvGrid: 1},
    registration: {
      sourceSha256: warehouseSha, floorId: '1797649731878', ugvMapId, initialId, gridSha256,
      uavFromHome: {x: 1, y: 1, z: -.7, yaw_deg: -90},
      aisleBounds: [[-3,-3,0],[4,4,7]], compareBounds: [[-3,-3,0],[4,4,0]],
    },
  }, [2,0,0, 0,-1,1, 4,-1,2, 0,-1,0, 4,-1,0, 4,-1,0]);
}
const firstRegistration = registeredMap('1797649731878', '1797649700581',
  'b3cc6ff412dd48959c1701d265112474e4d8c0f9e750962b4d870ac1558f378b');
const versions = new Map([
  [maps[0].key, payload({bounds: [[0,0,0],[1,1,1]], counts: {floor: 1}}, [0,0,0])],
  [maps[1].key, room],
  [maps[2].key, mixed],
  [maps[3].key, warehouse(warehouseSha)],
  [maps[4].key, warehouse('a'.repeat(64))],
  [maps[5].key, firstRegistration],
  [maps[6].key, registeredMap('1797652541960', '1797652526441',
    '89a183f6180c06e19a42222b67b799c0d67e6ba8347448a01211d2c9c154978f')],
  [maps[7].key, firstRegistration], // 模拟同楼层串用了旧车图
  [maps[8].key, room],
  [maps[9].key, room],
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

  await page.selectOption('#display-map', maps[3].key);
  await box('左侧货架').waitFor();
  await count(5);
  assert.equal(await box('通道地面').isChecked(), false);
  await box('右侧货架').uncheck();
  await count(2);
  await box('左侧货架').uncheck();
  await count(0);
  await box('通道地面').check();
  await count(1);
  await box('周边货架与墙体').check();
  await count(3);
  await page.click('#show-all');
  await count(10);
  await page.click('#show-racks');
  await count(5);
  assert.equal(await box('右侧货架').isChecked(), true);
  assert.equal(await box('顶棚与高处结构').isChecked(), false);
  assert.equal(loads.filter(key => key === maps[3].key).length, 1);

  // 投影层不参与货架分割。货架在原图坐标分类，在车初始点坐标显示。
  await page.selectOption('#display-map', maps[5].key);
  await page.locator('.initial-origin').waitFor();
  await count(3);
  await box('无人机近地投影').uncheck();
  await count(1);
  await page.click('#focus-origin');
  await count(3);
  await page.click('#show-racks');
  await count(2);
  assert.equal(await box('M65 占据栅格').isChecked(), false);
  await box('右侧货架').uncheck();
  await count(1);
  await page.click('#show-all');
  await count(6);
  await page.click('#focus-registration');
  await count(3);
  await page.uncheck('#show-origin');
  await page.locator('.initial-origin').waitFor({state:'hidden'});
  await page.check('#show-origin');
  await page.locator('.initial-origin').waitFor();

  await page.selectOption('#display-map', maps[7].key);
  await page.locator('#map-status', {hasText: '仓库配准版本与点云或车图不符'}).waitFor();
  assert.equal(await page.isHidden('#registration-panel'), true);
  await page.selectOption('#display-map', maps[6].key);
  await page.locator('.initial-origin').waitFor();
  await count(3);
  await box('M65 占据栅格').uncheck();
  await count(2);

  // 同名重建图不能沿用原图的货架范围。
  await page.selectOption('#display-map', maps[4].key);
  await box('环境结构').waitFor();
  await page.locator('.initial-origin').waitFor({state:'hidden'});
  assert.equal(await page.isHidden('#registration-panel'), true);
  await count(10);
  assert.equal(await page.isHidden('#show-racks'), true);
  assert.equal(await box('左侧货架').count(), 0);
  assert.equal(await page.isVisible('#scene-walls'), true);

  // 未指定地图时，单走廊优先于列表第一项和版本号更大的双走廊。
  await page.goto('http://localhost/?panel=layers');
  await box('顶棚').waitFor();
  const selector = page.locator('#display-map');
  assert.equal(await selector.inputValue(), maps[9].key);
  assert.equal(await selector.locator('option:checked').textContent(), '单走廊');
  await selector.selectOption({label: '双走廊'});
  assert.equal(new URL(page.url()).searchParams.get('map'), maps[8].key);
  await page.reload();
  await box('顶棚').waitFor();
  assert.equal(await selector.inputValue(), maps[8].key);
  assert.equal(await selector.locator('option:checked').textContent(), '双走廊');
  assert.deepEqual(unexpected, []);
  assert.deepEqual(errors, []);
});
