'use strict';
// Fulfil every browser request here. Never call a running console, board or archive.
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const {chromium} = require('playwright');

const url = 'http://archive.test:8765/archive';
const row = {
  id: 'a'.repeat(32), run: '2026-12-11/230435_tether_test5_000001', name: 'tether_test5_000001.bag',
  size: 18 * 1024 ** 2, raw: 2 * 1024 ** 3, state: 'done', bag: '已校验', ugv: '已配对', ulog: '已配对',
  quality: '通过', note: '文件校验通过', archived: true,
};
const second = {...row, id: 'b'.repeat(32), run: '2026-12-10/173641_室内试飞_000001',
  name: '室内试飞_000001.bag', raw: 0};
const job = {
  state: 'done', mode: 'start', job: '1'.repeat(32), message: '归档完成', progress: 100,
  done: 0, total: 0, root: 'KIOXIA / Log analysis', free: 202 * 1024 ** 3,
  board: '已连接', px4: '已连接', rows: [row, second],
};
const files = {
  '/archive': 'web/archive.html', '/archive.css': 'web/archive.css', '/archive.js': 'web/archive.js',
};

async function mockPage(t, resolve) {
  const browser = await chromium.launch({channel: 'chrome', chromiumSandbox: true});
  t.after(() => browser.close());
  const page = await browser.newPage({viewport: {width: 1360, height: 840}});
  page.setDefaultTimeout(8000);
  const requests = [], errors = [];
  page.on('pageerror', e => errors.push(e.message));
  await page.route('**/*', async route => {
    const req = route.request();
    const {pathname: endpoint, origin} = new URL(req.url());
    if (origin !== new URL(url).origin) {
      errors.push(req.url());
      return route.abort();
    }
    if (endpoint in files) {
      const file = path.resolve(__dirname, files[endpoint]);
      const headers = endpoint === '/archive' ? {'Content-Security-Policy':
        "default-src 'none'; style-src 'self'; script-src 'self'; connect-src 'self'"} : {};
      return route.fulfill({path: file, headers});
    }
    if (!endpoint.startsWith('/api/archive/')) {
      errors.push(endpoint);
      return route.abort();
    }
    const action = endpoint.split('/').pop();
    requests.push([action, req.method(), req.postDataJSON()]);
    return route.fulfill({json: resolve(action)});
  });
  t.after(() => assert.deepEqual(errors, []));
  return {page, requests};
}

test('手动开始，进度与取消，刷新不重复归档，部分成功可继续补取', async t => {
  let latest = {...job, state: 'running', progress: 28, done: 1024, total: 2048, ulog_transport: 'usb'};
  const {page, requests} = await mockPage(t, action => action === 'cancel' ? {...job, state: 'cancelled'} : latest);
  await page.goto(url + '#start');
  await page.waitForSelector('#cancel:enabled');
  assert.equal(page.url(), url);
  assert.match(await page.textContent('#bytes'), /1 KiB \/ 2 KiB/);
  assert.equal(await page.textContent('#transport'), '本机 USB');
  assert.equal(await page.textContent('#percent'), '28%');
  await page.reload();
  await page.click('#cancel');
  await page.waitForSelector('[data-state="cancelled"]');
  assert.deepEqual(requests.filter(r => r[1] === 'POST'), [['start', 'POST', {}], ['cancel', 'POST', {}]]);
  latest = {...job, state: 'partial', message: '已归档 1 趟，另有 1 趟待补齐',
    ulog_transport: 'mavros', usb_note: '未检测到 USB 飞控', rows: [{...row, ulog_transport: 'mavros'},
    {...second, state: 'partial', ulog: '待补取', note: '存在多个候选，未自动配对', archived: false}]};
  await page.click('#start');
  await page.waitForSelector('.summary[data-state="partial"]');
  assert.equal(await page.textContent('#transport'), '板端 MAVROS · 未检测到 USB 飞控');
  assert.deepEqual(await page.locator('.ulog-transport').allTextContents(), ['板端 MAVROS', '']);
  if (process.env.ARCHIVE_SCREENSHOTS) await page.screenshot({path: path.join(process.env.ARCHIVE_SCREENSHOTS, 'archive.png')});
  await page.setViewportSize({width: 360, height: 780});
  assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
  if (process.env.ARCHIVE_SCREENSHOTS) await page.screenshot({path: path.join(process.env.ARCHIVE_SCREENSHOTS, 'archive-mobile.png'), fullPage: true});
});

test('请求丢失后只恢复本机状态，异步返回不能触发跳转，错误清单仅显示纯文本', async t => {
  const {page, requests} = await mockPage(t, action => action === 'start' ? {error: '连接中断'} :
    {...job, rows: [{...row, run: '', archived: false, note: '未封包 <script>错误</script>'}]});
  await page.goto(url + '#start');
  await page.waitForSelector('#error');
  assert.match(await page.textContent('#error'), /连接中断/);
  await page.waitForSelector('.note');
  assert.equal(await page.locator('.note script').count(), 0);
  assert.match(await page.textContent('.note'), /<script>/);
  assert.equal(await page.isVisible('.retry'), false);
  assert.equal(await page.locator('main a').count(), 0);
  assert.deepEqual(requests.map(r => r[0]), ['start', 'status']);
});

test('扫描历史、日期与任务筛选、手动补取原包后停留在结果页', async t => {
  const {page, requests} = await mockPage(t, action => ({...job, mode: action}));
  await page.goto(url + '#history');
  await page.waitForSelector('tbody tr');
  assert.equal(await page.innerText('#list-title'), '历史实验');
  await page.fill('#date', '2026-12-10');
  assert.equal(await page.locator('.name').count(), 1);
  await page.click('#clear');
  await page.fill('#query', 'TeThEr');
  await page.check('.controls input');
  await page.click('.retry');
  await page.waitForFunction(() => document.querySelector('#list-title').textContent === '本批实验');
  assert.equal(await page.locator('main a').count(), 0);
  assert.deepEqual(requests, [['history', 'POST', {}], ['retry', 'POST', {id: row.id, raw: true}]]);
  assert.equal(page.url(), url);
});

test('完整归档停留在本批结果，无分析服务探测或跳转', async t => {
  const {page, requests} = await mockPage(t, () => job);
  await page.clock.install();
  await page.goto(url + '#start');
  await page.waitForSelector('.summary[data-state="done"]');
  await page.clock.fastForward(5000);
  assert.equal(page.url(), url);
  assert.deepEqual(requests.map(r => r[0]), ['start']);
  assert.equal(await page.innerText('#state'), '归档完成');
  assert.equal(await page.locator('tbody tr').count(), 2);
  assert.equal(await page.locator('main a').count(), 0);
  assert.equal(await page.getAttribute('a.push', 'href'), '/stack');
});
