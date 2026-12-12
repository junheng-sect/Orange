const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const { chromium } = require('playwright');

test('系留联合使用统一顶栏，巡检页可按链接打开 test2 并切换起降预设', async t => {
  const data = JSON.parse(execFileSync('python3', ['-B', '-c',
    'import json, board_tasks as b; print(json.dumps(b.catalog(b.ROOT)))'], { cwd: __dirname }));
  const tether = data.tasks.find(task => task.id === 'tether_test1');
  const key = data.maps[tether.mapId].key;
  const header = Buffer.from(JSON.stringify({ bounds: [[0, 0, 0], [1, 1, 1]], counts: {} }));
  const size = Buffer.alloc(4);
  size.writeUInt32LE(header.length);
  const browser = await chromium.launch({ channel: 'chrome', chromiumSandbox: true });
  t.after(() => browser.close());
  const page = await browser.newPage();
  const status = { enabled: true, online: true, board: { active: null }, logs: [] };
  const submits = [];
  let stack = null;
  await page.route('**/*', route => {
    const url = new URL(route.request().url());
    switch (url.pathname) {
      case '/': return route.fulfill({ path: path.join(__dirname, 'web/index.html') });
      case '/tether': return route.fulfill({ path: path.join(__dirname, 'web/tether.html') });
      case '/monitor.js':
      case '/monitor.css': return route.fulfill({ path: path.join(__dirname, 'web', url.pathname.slice(1)) });
      case '/tasks': return route.fulfill({ json: data });
      case '/task': return route.fulfill({ json: status });
      case '/api/stack': return route.fulfill({ json: stack });
      case '/task/submit':
        submits.push(route.request().postDataJSON());
        return route.fulfill({ json: status });
      case '/maps': return route.fulfill({ json: [{ id: tether.mapId, key }] });
      case '/map': return route.fulfill({ body: Buffer.concat([size, header]) });
      case '/telemetry': return route.fulfill({ json: { offline: true } });
      default: return route.fulfill({ status: 404 });
    }
  });
  await page.goto('http://localhost/');
  const tabs = page.getByRole('navigation', { name: '控制台视图' });
  const tabLabels = await tabs.getByRole('link').allTextContents();
  await tabs.getByRole('link', { name: '系留联合' }).click();
  assert.deepEqual(await tabs.getByRole('link').allTextContents(), tabLabels);
  assert.equal(await tabs.locator('[aria-current="page"]').textContent(), '系留联合');
  await page.goto('http://localhost/?task=tether_test2#task-panel');
  const choice = page.locator('#task-choice');
  const values = () => page.locator('#task-vertical input').evaluateAll(inputs =>
    Object.fromEntries(inputs.map(input => [input.id, input.valueAsNumber])));
  await page.getByLabel('车机共用前进距离（m）').waitFor();
  assert.equal(await choice.inputValue(), 'tether_test2');
  assert.equal(submits.length, 0);
  await choice.selectOption('test_indoor_takeoff_land');
  assert.equal(Object.keys(await values()).length, 4);
  await page.locator('#vertical-height').fill('0.88');
  await choice.selectOption(tether.id);
  assert.deepEqual(await values(), { 'vertical-height': .7, 'vertical-land_vel': .1 });
  await page.locator('#vertical-land_vel').fill('0.15');
  await page.locator('#task-confirm').click();
  const summary = await page.locator('#task-vertical-confirm').innerText();
  for (const text of ['预收', '0.7 m', '3 s', '0.15 m/s']) assert.ok(summary.includes(text));
  await Promise.all([page.waitForResponse('**/task/submit'), page.locator('button[value="confirm"]').click()]);
  assert.equal(submits.length, 1);
  assert.equal(submits[0].taskId, tether.id);
  assert.deepEqual(submits[0].vertical, { height: .7, land_vel: .15 });
  await choice.selectOption('tether_test2');
  assert.deepEqual(await values(), { 'vertical-height': .7, 'vertical-distance': 1, 'vertical-land_vel': .1 });
  await page.locator('#vertical-height').fill('0.85');
  await page.locator('#vertical-distance').fill('1.4');
  await page.locator('#task-confirm').click();
  const follow = await page.locator('#task-vertical-confirm').innerText();
  for (const text of ['起飞高度 0.85 m', '飞机先飞 1.4 m', '小车跟进 1.4 m']) assert.ok(follow.includes(text));
  await Promise.all([page.waitForResponse('**/task/submit'), page.locator('button[value="confirm"]').click()]);
  assert.equal(submits.length, 2);
  assert.equal(submits[1].taskId, 'tether_test2');
  assert.deepEqual(submits[1].vertical, { height: .85, distance: 1.4, land_vel: .1 });
  await choice.selectOption('test_indoor_takeoff_land');
  assert.deepEqual(await values(), { 'vertical-height': .5, 'vertical-hover': 3, 'vertical-delay': 3, 'vertical-land_vel': .1 });
  stack = { online: true, canOperate: true, readyProfiles: ['tether_test2_base'] };
  await choice.selectOption('tether_test6');
  await page.locator('#task-confirm').click();
  assert.match(await page.locator('#task-vertical-confirm').innerText(), /可能立即驶向固定起点 A/);
  await Promise.all([page.waitForResponse('**/task/submit'), page.locator('button[value="confirm"]').click()]);
  assert.equal(submits[2].trackId, data.tasks.find(t => t.id === 'tether_test6').carTrack.track_id);
  status.board.active = { ...submits[2], state: 'wait_arm', landed: 1, mode: 'POSCTL', armed: false, trackFreshMs: 1800 };
  await page.waitForSelector('#track-notice[data-level="ok"]');
  status.board.active.state = 'running';
  await page.waitForSelector('#track-notice[data-level="live"]');
  assert.doesNotMatch(await page.locator('#track-notice').innerText(), /可在 POSCTL/);
});
