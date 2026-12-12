'use strict';
// Fulfil every browser request here. Never call a running console, board or archive.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require('playwright');

const url = 'http://archive.test:8765/archive';
const row = {
  id: 'a'.repeat(32), run: '2026-12-11/230435_tether_test5_000001', name: 'tether_test5_000001.bag',
  size: 18 * 1024 ** 2, raw: 2 * 1024 ** 3, state: 'done', bag: '已校验', car: '已配对', ulog: '已配对',
  quality: '通过', note: '文件校验通过', archived: true,
};
const second = {...row, id: 'b'.repeat(32), run: '2026-12-10/173641_室内试飞_000001',
  name: '室内试飞_000001.bag', raw: 0};
const job = {
  state: 'done', mode: 'start', job: '1'.repeat(32), message: '归档完成', progress: 100,
  done: 0, total: 0, root: 'KIOXIA / Log analysis', free: 202 * 1024 ** 3,
  board: '已连接', px4: '已连接', rows: [row, second], review: true,
};
const files = {
  '/archive': 'web/archive.html', '/archive.css': 'web/archive.css', '/archive.js': 'web/archive.js',
  '/': '../bag_review/static/index.html', '/app.js': '../bag_review/static/app.js',
  '/charts.js': '../bag_review/static/charts.js', '/style.css': '../bag_review/static/style.css',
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
    const endpoint = new URL(req.url()).pathname;
    if (endpoint in files) {
      const file = path.resolve(__dirname, files[endpoint]);
      if (endpoint === '/') return route.fulfill({contentType: 'text/html; charset=utf-8',
        body: fs.readFileSync(file, 'utf8').replace('<!--SECTION_LABELS-->', '{"position":"位置","lambda":"退化"}')});
      const headers = endpoint === '/archive' ? {'Content-Security-Policy':
        "default-src 'none'; style-src 'self'; script-src 'self'; connect-src 'self'"} : {};
      return route.fulfill({path: file, headers});
    }
    if (endpoint === '/plotly.js') return route.fulfill({body: '', contentType: 'text/javascript'});
    if (endpoint === '/api/library') return route.fulfill({json: {online: true, items: [
      row, second, {...row, run: row.run + '_different'}
    ].map(r => ({run: r.run, name: r.name, size: r.size}))}});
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

test('手动开始，进度与取消，刷新不重复归档，部分成功保留复盘链接', async t => {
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
  await page.waitForSelector('#batch');
  assert.equal(await page.textContent('#transport'), '板端 MAVROS · 未检测到 USB 飞控');
  assert.deepEqual(await page.locator('.ulog-transport').allTextContents(), ['板端 MAVROS', '']);
  assert.equal(await page.locator('.open:visible').count(), 1);
  assert.equal(await page.isVisible('#stay'), false);
  assert.match(await page.getAttribute('#batch', 'href'), /#library\/2026-12-11%2F230435_tether_test5_000001$/);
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
  assert.equal(await page.isVisible('#stay'), false);
  assert.deepEqual(requests.map(r => r[0]), ['start', 'status']);
});

test('扫描历史、日期与任务筛选、手动补取原包、取消跳转、服务未启动', async t => {
  const {page, requests} = await mockPage(t, action => ({...job, mode: action, review: action !== 'start'}));
  await page.goto(url + '#history');
  await page.waitForSelector('tbody tr');
  assert.equal(await page.isVisible('#review'), false);
  await page.fill('#date', '2026-12-10');
  assert.equal(await page.locator('.name').count(), 1);
  await page.click('#clear');
  await page.fill('#query', 'TeThEr');
  await page.check('.controls input');
  await page.click('.retry');
  await page.click('#stay');
  assert.equal(await page.isVisible('#stay'), false);
  assert.deepEqual(requests, [['history', 'POST', {}], ['retry', 'POST', {id: row.id, raw: true}]]);
  await page.click('#start');
  await page.waitForSelector('#review');
  await page.waitForSelector('#batch', {state: 'hidden'});
  assert.match(await page.textContent('#review-note'), /暂不可用/);
});

test('仅本页发起的完整归档倒计时进入本批实验，过滤完整编号并可清除，不发起分析', async t => {
  const {page, requests} = await mockPage(t, () => job);
  await page.goto(url);
  await page.waitForSelector('#batch');
  assert.equal(await page.isVisible('#stay'), false);
  assert.deepEqual(requests.map(r => r[0]), ['status']);
  await page.click('#start');
  await page.waitForSelector('#stay');
  await page.waitForSelector('#archive-filter');
  assert.equal(page.url(), 'http://archive.test:8769/#library/' + job.rows.map(r => encodeURIComponent(r.run)).join(','));
  assert.equal(await page.locator('[data-run]').count(), 2);
  await page.click('#archive-filter a');
  await page.waitForSelector('#archive-filter', {state: 'detached'});
  assert.equal(await page.locator('[data-run]').count(), 3);
});
