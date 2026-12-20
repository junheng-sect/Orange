'use strict';

const test = require('node:test'),
  assert = require('node:assert/strict');
const fs = require('node:fs/promises'),
  os = require('node:os'),
  path = require('node:path'),
  net = require('node:net');
const {
  spawn
} = require('node:child_process');
const {
  once
} = require('node:events');
const {
  chromium
} = require('playwright');
const indoor = '20261114_101654_indoor_fly_raw_000001',
  old = '20261021_110311_indoor';
const key = id => id + '-123-456';
async function listen(server) {
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  return server.address().port;
}

async function fixture(cache, id) {
  const header = Buffer.from(JSON.stringify({
    bounds: [[-3, -3, 0], [3, 3, 2]],
    counts: {
      floor: 625,
      structure: 25
    }
  }));
  const a = [];
  for (let i = -12; i <= 12; i++) for (let j = -12; j <= 12; j++) a.push(i / 4, j / 4, 0);
  for (let i = -12; i <= 12; i++) a.push(i / 4, 2, 1);
  const size = Buffer.alloc(4);
  size.writeUInt32LE(header.length);
  await fs.writeFile(path.join(cache, 'display', key(id) + '.bin'), Buffer.concat([size, header, Buffer.from(new Float32Array(a).buffer)]));
}
test('真实桌面后端与模拟设备 · 校准、地图隔离、3D、回执及操作', {
  timeout: 60000
}, async t => {
  const cache = await fs.mkdtemp(path.join(os.tmpdir(), 'wm-tether-'));
  t.after(() => fs.rm(cache, {
    recursive: true,
    force: true
  }));
  await fs.mkdir(path.join(cache, 'display'));
  await fixture(cache, indoor);
  await fixture(cache, old);
  const frames = [],
    commands = [];
  const device = net.createServer(sock => {
    const data = [];
    sock.on('data', buf => data.push(buf));
    sock.on('end', () => frames.push(Buffer.concat(data).toString()));
  });
  const winchPort = await listen(device);
  t.after(() => device.close());
  const temp = net.createServer();
  const port = await listen(temp);
  await new Promise(resolve => temp.close(resolve));
  const base = 'http://127.0.0.1:' + port;
  const env = {...process.env, HOME:cache, TMPDIR:cache};
  const child = spawn('python3', ['-B', path.join(__dirname, 'desktop.py'), '--offline', '--port', String(port), '--cache', cache, '--ugv-ws', 'ws://127.0.0.1:19090', '--winch-host', '127.0.0.1', '--winch-port', String(winchPort)], {
    stdio: ['ignore', 'pipe', 'pipe'],env
  });
  t.after(async () => {
    if (child.exitCode === null) {
      const end = once(child, 'exit');
      child.kill();
      await end;
    }
  });
  await Promise.race([once(child.stdout, 'data'), once(child, 'exit').then(() => {
    throw Error('desktop.py 启动失败');
  })]);
  const browser = await chromium.launch({
    channel: 'chrome',
    chromiumSandbox: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader']
  });
  t.after(() => browser.close());
  const page = await browser.newPage({
    viewport: {
      width: 1440,
      height: 900
    }
  });
  const errors = [];
  page.on('pageerror', e => {errors.push(e.message); console.error(e.message);});
  page.setDefaultTimeout(7000);
  let boardPoints = null;
  let bridge = null,
    automatic = false,
    ugvMap = 1797652541960,
    activeMap = indoor,
    valid = true,
    floor,
    ws;
  const pose = {
    position: {
      x: 1,
      y: 1,
      z: 0
    },
    orientation: {
      x: 0,
      y: 0,
      z: 0,
      w: 1
    }
  };
  const publish = (topic, msg) => ws.send(JSON.stringify({
    op: 'publish',
    topic,
    msg
  }));
  const ugvPose = () => {
    publish('/ugv/state', {data:'IDLE'});
    publish('/ugv/pose', {header:{frame_id:'map'},pose});
  };
  await page.routeWebSocket('ws://127.0.0.1:19090/**', socket => {
    ws = socket;
    socket.onMessage(raw => {
      const m = JSON.parse(raw);
      if (m.op === 'publish' || m.op === 'call_service') commands.push(m);
      if (m.op === 'subscribe') {
        floor = {
          mapId: ugvMap,
          floorId: 12,
          mapName: '测试车图'
        };
        const values = {
          '/current_floormap': floor,
          '/tracked_pose': {
            pose
          },
          '/power_report': {
            data: 90
          },
          '/location_status': {
            data: 3
          },
          '/raw_odom': {
            twist: {
              twist: {
                linear: {
                  x: 0
                }
              }
            }
          },
          '/navigation_status': {
            status: 2
          }
        };
        if (values[m.topic]) publish(m.topic, values[m.topic]);
      }
      if (m.op === 'call_service') {
        let values = {
          status: 0
        };
        if (m.service === '/list_navi_points') values = {
          list_navi_points: [{
            point_id: 7,
            point_name: '库位 A',
            x: 2,
            y: 1,
            z: 0
          }, {
            point_id: '1797652500302',
            point_name: '点1',
            x: 1,
            y: 1,
            z: 0
          }],
          list_system_points: [{
            point_name: '充电桩'
          }]
        };
        if (m.service === '/get_plan_movebase') values = {
          path: [m.args.start, m.args.goal]
        };
        socket.send(JSON.stringify({
          op: 'service_response',
          id: m.id,
          result: true,
          values
        }));
      }
    });
  });
  const plan = Buffer.from(new Float32Array([1, 1, 1, 2, 1, 1.3]).buffer).toString('base64');
  let dllComparison = {valid:true, horizontal_m:.023, dz_m:-.04, yaw_deg:1.5};
  await page.route('**/telemetry?**', r => r.fulfill({
    json: {
      dllComparison,
      epoch: 'test',
      aligned: valid,
      mapKey: key(activeMap),
      mapId: activeMap,
      pose: [Date.now() / 1000, 1, 2, 1.55, 0, 0, 0, 1],
      trailId: 1,
      trail: [[1, 1, 1], [1, 2, 1.55]],
      planId: 1,
      plan,
      cloudId: 1,
      cloud: plan,
      ugvBridge: bridge,
      tetherEndpoints: boardPoints,
      winch: automatic ? {
        anchorMode: boardPoints ? 'ugv' : 'fixed',
        frame: boardPoints ? 'map' : 'uav_odom',
        distanceM: boardPoints ? .27 : null,
        inputValid: true,
        mode: 'LOW',
        enabled: true,
        commandValid: true,
        targetDuty: 10,
        radialVelocityMps: .2
      } : null
    }
  }));
  await page.route('**/camera/watch', r => r.fulfill({
    json: {
      live: false,
      events: []
    }
  }));
  await page.route('**/uav-status', r => r.fulfill({
    status: 503,
    body: ''
  }));
  const loads = [];
  page.on('request', req => {
    if (new URL(req.url()).pathname === '/viewer-map') loads.push(req.url());
  });
  await page.route('**/api/stack', r=>r.fulfill({json:{online:true, profiles:{ugv:'车载系留'},readyProfiles:[],state:'stopped'}}));
  await page.route('**/task', r=>r.fulfill({json:{online:true,board:{}}}));
  await page.goto(base + '/tether');
  assert.equal(new URL(page.url()).pathname, '/');
  assert.deepEqual(await page.locator('#tabs a').allTextContents(), ['实时态势', '底座与任务', '小车控制台']);
  assert.equal(ws, undefined);
  assert.deepEqual(frames, []);
  await page.click('#connect-devices');
  await page.waitForFunction(() => document.querySelector('#dx').textContent === '1.00');
  await page.waitForSelector('#dll-comparison:visible');
  assert.equal(await page.textContent('#dll-state'), 'TRACKING');
  assert.equal(await page.textContent('#dll-xy'), '2.30');
  assert.equal(await page.textContent('#dll-z'), '-4.00');
  assert.equal(await page.textContent('#dll-yaw'), '+1.50');
  dllComparison = {valid:false, state:'LOST', reason:'失去跟踪'};
  await page.waitForFunction(() => document.querySelector('#dll-state').textContent.includes('LOST'));
  for (const id of ['xy', 'z', 'yaw']) assert.equal(await page.textContent('#dll-' + id), '—');
  dllComparison = null;
  await page.waitForSelector('#dll-comparison', {state:'hidden'});
  const ticks = setInterval(() => {
    if (ws) ugvPose();
  }, 160);
  t.after(() => clearInterval(ticks));
  await page.waitForFunction(() => document.querySelector('#ugv-native').textContent.includes('1.00'));
  assert.equal(await page.textContent('#cx'), '—');
  assert.match(await page.textContent('#notice'), /未标定/);
  assert.equal(await page.locator('#scene-view #viewport canvas').count(), 1);
  assert.ok(await page.isHidden('#render-error'));
  await page.click('#align-open');
  await page.click('#solve');
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('本地校准'));
  assert.equal(await page.textContent('#dist'), '0.27');
  const stored = JSON.parse(await fs.readFile(path.join(cache, 'tether_alignment.json')));
  assert.equal(stored[indoor + '::' + ugvMap].source, 'colocated');
  const tags = page.locator('#scene-view .world-tag');
  await tags.filter({hasText: '库位 A'}).waitFor({state: 'attached'});
  assert.equal(await tags.filter({hasText: '点1'}).count(), 0);
  assert.equal(commands.filter(c => c.op === 'publish').length, 0);
  await page.click('#c-winch');
  assert.equal(await page.isVisible('#auto-warning'), false);
  assert.equal(await page.isDisabled('#winch-send'),true);
  assert.deepEqual(frames,[]);
  await page.click('#winch-close');
  await page.click('#tabs [href="/ugv"]');
  await page.click('#b-nav');
  assert.ok(await page.locator('#point-list button', {hasText: '点1'}).isVisible());
  await page.locator('#point-list button', {hasText: '库位 A'}).click();
  assert.match(await page.textContent('#cf-info'), /1.00 m/);
  assert.equal(commands.filter(m => m.service === '/navi_targegoalplan').length, 0);
  // The synthetic fixture supplies no 2D grid. Confirm the missing-grid warning.
  await page.click('#cf-go');
  await page.click('#cf-go');
  await page.click('#tabs [href="/"]');
  assert.equal(commands.filter(m => m.topic === '/navi_stop').length, 0);
  await page.click('#ugv-stop');
  await new Promise(resolve => setTimeout(resolve, 260));
  assert.equal(commands.filter(m => m.topic === '/navi_stop' && m.msg.data === 5).length, 3);
  assert.ok(commands.some(m=>m.topic==='/ugv/stop'));
  assert.deepEqual(commands.find(m=>m.topic==='/ugv/path').msg.poses.map(p=>p.pose.position.x),[1,2]);
  assert.ok(!commands.some(m=>m.service==='/navi_targegoalplan'));
  await page.click('#tabs [href="/ugv"]');
  await page.click('#b-joy');
  const stick = await page.locator('#joy').boundingBox();
  await page.mouse.move(stick.x + stick.width / 2, stick.y + 10);
  await page.mouse.down();
  await new Promise(resolve => setTimeout(resolve, 180));
  await page.locator('#tabs [href="/"]').evaluate(link => link.click());
  await page.mouse.up();
  const velocities = commands.filter(m => m.topic === '/cmd_vel').map(m => m.msg.linear.x);
  assert.ok(velocities.some(v => v > 0));
  assert.equal(velocities.at(-1), 0);
  assert.equal(loads.length, 1, 'returning to scene should reuse the same point cloud');
  await page.click('[data-view="dual"]');
  if (process.env.TETHER_SCREENSHOT) await page.screenshot({ path: process.env.TETHER_SCREENSHOT });
  for (const [width, height] of [[1440, 900], [1366, 768], [1280, 720], [1280, 640], [1024, 680], [390, 844]]) {
    await page.setViewportSize({width, height});
    const bounds = await page.evaluate(() => {
      const rect = id => document.getElementById(id).getBoundingClientRect().toJSON();
      return { pageWidth: document.documentElement.scrollWidth, pageHeight: document.documentElement.scrollHeight,
        map: rect('viewport'), pose: rect('pose-panel'), stop: rect('ugv-stop') };
    });
    const message = JSON.stringify({width, height, bounds});
    assert.ok(bounds.pageWidth <= width && bounds.pageHeight <= height + 1, message);
    assert.ok(bounds.map.height >= 200 && bounds.stop.bottom <= height, message);
    if (width >= 960) assert.ok(bounds.map.right < bounds.pose.left, message);
  }
  await page.setViewportSize({width: 1024, height: 460});
  await page.click('#c-winch');
  await page.locator('#winch-zero').scrollIntoViewIfNeeded();
  const probe = await page.locator('#winch-zero').boundingBox();
  assert.ok(probe.y >= 0 && probe.y + probe.height <= 461);
  await page.keyboard.press('Escape');
  await page.setViewportSize({width: 1440, height: 900});
  automatic = false;
  bridge = {
    status: {
      valid: true,
      map_ok: true,
      uav_map_ok: true,
      uav_map: indoor,
      map_id: ugvMap
    },
    mapFromUavMap: {
      x: 0,
      y: 0,
      z: 0,
      yawDeg: 0
    },
    mapFromUgvMap: {
      x: 4,
      y: 0,
      z: 0,
      yawDeg: 0
    }
  };
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('板端 TF'));
  assert.equal(await page.textContent('#cx'), '5.00');
  automatic = true;
  boardPoints = [[1,2,.23],[1,2,.50]];
  await page.waitForFunction(() => document.querySelector('#dist').textContent === '0.27' && document.querySelector('#height').textContent === '0.27' && document.querySelector('#vr').textContent === '0.20');
  automatic = false;
  boardPoints = null;
  bridge.status.uav_map = old;
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('本地校准'));
  await page.selectOption('#display-map', key(old));
  await page.waitForFunction(() => document.querySelector('#cx').textContent === '—' && document.querySelector('#dist').textContent === '—');
  ugvMap = 1792549441088;
  publish('/current_floormap', {
    ...floor,
    mapId: ugvMap
  });
  publish('/location_status', {
    data: 3
  });
  ugvPose();
  // 旧 10 月地图已下线，不能套用 indoor_fly 的离线标定。
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('未标定'));
  assert.equal(await page.textContent('#dist'), '—');
  await page.selectOption('#display-map', key(indoor));
  publish('/current_floormap', floor);
  publish('/location_status', {
    data: 3
  });
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('本地校准'));
  valid = false;
  await page.click('#align-open');
  await page.waitForFunction(() => document.querySelector('#solve').disabled);
  await page.click('#restore');
  await page.waitForFunction(() => document.querySelector('#notice').textContent.includes('未标定'));
  assert.equal(await page.textContent('#dist'), '—');
  for (const id of ['auto-state', 'auto-detail', 'deltas', 'ugv-frame']) assert.ok(await page.isHidden('#' + id));
  assert.deepEqual(errors, []);
});
