'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const { chromium } = require('playwright');

test('地图查看 · 原图图层与逐面开关使用同一份可见点状态', async t => {
  const browser = await chromium.launch({
    channel: 'chrome', chromiumSandbox: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage();
  const metadata = {
    bounds: [[0, 0, 0], [3, 1, 2]], counts: { floor: 1, structure: 1, walls: 3, near: 2, roof: 1 },
    wallNames: { left: '左墙', back: '后墙', front: '前墙' },
    wallRuns: { walls: [[1, 'left'], [3, 'back']], near: [[2, 'front']] },
  };
  const header = Buffer.from(JSON.stringify(metadata));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(header.length);
  const points = new Float32Array([0,0,0, 1,1,1, 0,1,1, 1,0,1, 2,0,1, 0,1,2, 1,1,2, 2,1,2]);
  const data = Buffer.concat([length, header, Buffer.from(points.buffer)]);
  const files = {
    '/map-viewer': 'map_viewer.html', '/map-viewer.js': 'map_viewer.js',
    '/map-viewer.css': 'map_viewer.css', '/monitor.css': 'monitor.css',
  };
  await page.route('http://localhost/**', async route => {
    const url = new URL(route.request().url());
    if (url.pathname === '/maps') return route.fulfill({ json: [{ id: 'room', key: 'room-1-8' }] });
    if (url.pathname === '/viewer-map') return route.fulfill({ body: data, contentType: 'application/octet-stream' });
    const file = files[url.pathname];
    return file ? route.fulfill({ path: path.join(__dirname, 'web', file) }) : route.fulfill({ status: 404 });
  });
  await page.goto('http://localhost/map-viewer');
  const box = name => page.getByRole('checkbox', { name, exact: true });
  const count = async value => assert.equal(await page.locator('#point-count').innerText(), '地图 ' + value + ' 点');
  await box('顶棚').waitFor();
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
  await page.getByRole('button', { name: '全部显示' }).click();
  await count(8);
  assert.equal(await box('左墙').isChecked(), true);
});
