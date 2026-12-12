'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const {execFileSync} = require('node:child_process');
const {chromium} = require('playwright');

test('录包详情区分连接、写入、状态中断和封包检查，不发送任何控制请求', async t => {
  const [data, profiles] = JSON.parse(execFileSync('python3', ['-B', '-c',
    'import json,board_tasks as b,board_stack as s;print(json.dumps([b.catalog(b.ROOT),s.profile_catalog()]))'],
    {cwd: __dirname}));
  const browser = await chromium.launch({channel: 'chrome', chromiumSandbox: true});
  t.after(() => browser.close());
  const page = await browser.newPage({viewport:{width:1440,height:920}});
  page.setDefaultTimeout(7000);
  const posts = [], errors = [];
  page.on('pageerror', e => errors.push(e.message));
  await page.routeWebSocket(/.*/, () => {});
  const modules = Object.fromEntries(profiles.flatMap(p => p.modules).map(m => [m, {
    name:m, state:'RUNNING', lamp:'ready', lampText:'就绪', detail:'模拟数据', pids:[1234],
  }]));
  const stack = {enabled:true, online:true, profiles, readyProfiles:[], modules, hasActiveTask:true};
  const topics = [
    ['飞控位置','/mavros/local_position/pose', 30, 15],
    ['飞控速度','/mavros/local_position/velocity_local', 29.9, 15],
    ['导航网关','/drone_nav/gateway_status', 50, 10],
    ['几何退化 λ','/fastlio/degeneracy', 3.4, 5],
    ['雷达 IMU','/livox/imu', 200, 100],
    ['实际下发目标','/mavros/setpoint_raw/local', 49.9, 10],
    ['小车速度','/car/twist', 10, 10],
    ['绞盘状态','/tether_winch_control/status', 20, 10],
    ['原始雷达','/livox/lidar', null, 5],
  ].map(([label, topic, hz, expected_hz]) => ({
    label, topic, hz, expected_hz, connected:!!hz, required:!!hz,
    state:!hz ? 'pending' : hz < expected_hz ? 'warn' : 'ok',
    detail:!hz ? '未订阅' : hz < expected_hz ? '接收频率偏低' : '正在写入',
    received: Math.round(hz*10), written: Math.round(hz*10),
  }));
  const recording = {state:'warn', detail:'录包中 · 几何退化 λ 接收异常', recording:true, expectCarBag:true,
    droneBag:'tether_test5_000001.bag', quality:{duration_s:10, size_bytes:3*2**20, free_bytes:26*2**30,
      state:'warn', audit:'writing', topics}};
  const active = {id:'trip', taskId:'tether_test5', seq:3, state:'running', checks:{recording}, attachBase:true};
  modules.recorder.ros = {state:'REC',recordingQuality:{...recording.quality, live:true, path:recording.droneBag}};
  const status = {enabled:true, online:true, board:{active,recent:[]}, logs:[]};
  const task = data.tasks.find(x => x.id === active.taskId);
  const endpoints = {'/tasks': data, '/task':status, '/api/stack':stack, '/telemetry':{offline:true},
    '/maps':[{id:task.mapId,key:data.maps[task.mapId].key}], '/api/tether/config':{carWsUrls:[]}};
  const mapHeader = Buffer.from(JSON.stringify({bounds:[[0,0,0],[1,1,1]],counts:{}}));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(mapHeader.length);
  await page.route('**/*', route => {
    const url = new URL(route.request().url()).pathname;
    if (route.request().method() !== 'GET') posts.push(url);
    if (url in endpoints) return route.fulfill({json:endpoints[url]});
    if (url === '/map') return route.fulfill({body:Buffer.concat([length,mapHeader])});
    if (['/','/stack','/monitor.css','/monitor.js','/stack.js','/stack.css'].includes(url)) {
      const file = url === '/' ? 'index.html' : url === '/stack' ? 'stack.html' : url.slice(1);
      return route.fulfill({path:path.join(__dirname,'web',file)});
    }
    return route.fulfill({status:404});
  });
  await page.goto('http://localhost/stack');
  const panel = page.getByRole('dialog',{name:'录包质量'});
  await page.locator('#recorder-module').click();
  await panel.getByText('接收频率偏低').waitFor();
  await panel.getByRole('button', {name:'关闭'}).click();
  await page.locator('#check-recording[data-state=warn]').click();
  await panel.getByText('接收频率偏低').waitFor();
  assert.match(await panel.innerText(), /3.4 \/ 5/);
  assert.match(await panel.innerText(), /300 \/ 300/);
  assert.match(await panel.innerText(), /26 GiB/);
  assert.match(await panel.innerText(), /未连接/);
  assert.match(await panel.innerText(), /ULog 留待归档核验/);
  if (process.env.RECORDING_SHOTS_DIR) await page.screenshot({path:path.join(process.env.RECORDING_SHOTS_DIR, 'recording-live.png')});
  status.online = false;
  await panel.getByText('板端连接中断', {exact:false}).waitFor();
  assert.equal(await panel.locator('tbody tr').count(),0);
  status.online = true;
  Object.assign(recording,{state:'ok',recording:false,sealed:true,paired:true,sha256Ok:true,
    detail:'双包已配对 · car_m65_000001.bag（回传 SHA-256 ✓）'});
  Object.assign(recording.quality, {audit:'ok', state:'ok', detail:'索引与读回计数一致',
    topics:topics.map(row => {
      const hz = row.topic === '/fastlio/degeneracy' ? 10 : row.hz;
      return {...row, state:'ok', hz, count:Math.round(hz*10), written:Math.round(hz*10),
        gap_s:hz ? 1.1/hz : 0, detail:hz ? '已录制' : '可选，未录制'};
    })});
  await panel.getByText('检查通过').waitFor();
  assert.match(await panel.innerText(), /M65 已配对/);
  assert.match(await panel.innerText(), /已解锁 OFFBOARD/);
  if (process.env.RECORDING_SHOTS_DIR) await page.screenshot({path:path.join(process.env.RECORDING_SHOTS_DIR, 'recording-closed.png')});
  await page.keyboard.press('Escape');
  await panel.waitFor({state:'hidden'});
  await page.goto('http://localhost/?task=tether_test5#task-panel');
  await page.locator('#tcheck-recording[data-state=ok]').click();
  await panel.getByText('检查通过').waitFor();
  await page.setViewportSize({width:390,height:720});
  assert.ok((await panel.boundingBox()).width < 390);
  assert.ok(await panel.locator('.rec-scroll').evaluate(node => node.scrollWidth <= node.clientWidth + 1));
  await panel.getByRole('button', {name:'关闭'}).click();
  assert.deepEqual(posts, []);
  assert.deepEqual(errors, []);
});
