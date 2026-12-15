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
  // Only the monitor still uses the old ownership RPC. Simulate its board locally.
  const driver = path.resolve(__dirname, '../../src/drivers/tether_winch_control/src');
  await fs.writeFile(path.join(cache,'ssh'), `#!/usr/bin/env python3
import json,sys
sys.path.insert(0, ${JSON.stringify(driver)})
from tether_winch_control.ownership import Authority
req=json.load(sys.stdin)
assert req['endpoint']==['127.0.0.1',${winchPort}]
print(json.dumps(Authority().command(req['action'],req['token'],req['revision'])))
`, {mode:0o700});
  const env = {...process.env, PATH:cache+':'+process.env.PATH, HOME:cache, TMPDIR:cache,
    ORANGE_WINCH_STATE_DIR:path.join(cache,'board')};
  const extra=net.createServer(), carPort=await listen(extra);
  await new Promise(resolve=>extra.close(resolve));
  const carServer=spawn('python3',['-B',path.resolve(__dirname,'../car_web/server.py'),String(carPort),
    '--host','127.0.0.1','--winch-host','127.0.0.1','--winch-port',String(winchPort)],{env});
  t.after(()=>carServer.kill());
  const child = spawn('python3', ['-B', path.join(__dirname, 'desktop.py'), '--offline', '--port', String(port), '--cache', cache, '--car-ws', 'ws://127.0.0.1:19090', '--winch-host', '127.0.0.1', '--winch-port', String(winchPort)], {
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
    automatic = true,
    carMap = 88,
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
  const carPose = () => publish('/tracked_pose', {
    pose
  });
  await page.routeWebSocket('ws://127.0.0.1:19090/**', socket => {
    ws = socket;
    socket.onMessage(raw => {
      const m = JSON.parse(raw);
      if (m.op === 'publish' || m.op === 'call_service') commands.push(m);
      if (m.op === 'subscribe') {
        floor = {
          mapId: carMap,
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
  await page.route('**/telemetry?**', r => r.fulfill({
    json: {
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
      carBridge: bridge,
      tetherEndpoints: boardPoints,
      winch: automatic ? {
        anchorMode: boardPoints ? 'car' : 'fixed',
        frame: boardPoints ? 'map' : 'drone_odom',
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
  await page.route('**/drone-status', r => r.fulfill({
    status: 503,
    body: ''
  }));
  const loads = [];
  page.on('request', req => {
    if (new URL(req.url()).pathname === '/viewer-map') loads.push(req.url());
  });
  await page.goto(base + '/tether');
  assert.equal(new URL(page.url()).pathname, '/');
  assert.equal(await page.locator('#tabs a').count(), 4);
  assert.equal(ws, undefined);
  assert.deepEqual(frames, []);
  await page.click('#connect-devices');
  await page.waitForFunction(() => document.querySelector('#dx').textContent === '1.00');
  const ticks = setInterval(() => {
    if (ws) carPose();
  }, 160);
  t.after(() => clearInterval(ticks));
  await page.waitForFunction(() => document.querySelector('#car-native').textContent.includes('1.00'));
  assert.equal(await page.textContent('#cx'), '—');
  assert.match(await page.textContent('#notice'), /未标定/);
  assert.equal(await page.locator('#scene-view #viewport canvas').count(), 1);
  assert.ok(await page.isHidden('#render-error'));
  await page.click('#align-open');
  await page.click('#solve');
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('本地校准'));
  assert.equal(await page.textContent('#dist'), '0.27');
  const stored = JSON.parse(await fs.readFile(path.join(cache, 'tether_alignment.json')));
  assert.equal(stored[indoor + '::88'].source, 'colocated');
  assert.equal(commands.filter(c => c.op === 'publish').length, 0);
  await page.click('#c-winch');
  assert.equal(await page.isVisible('#auto-warning'), true);
  const controls = await browser.newPage();
  await controls.routeWebSocket('**', () => {});
  await controls.goto('http://127.0.0.1:'+carPort+'/');
  await page.bringToFront();
  await page.click('#winch-take');
  await page.click('[data-duty="220"]');
  assert.ok(!frames.includes('DUTY=220#'));
  await controls.locator('#winch-probe').evaluate(b=>b.click());
  await controls.waitForSelector('#winch-send:enabled');
  assert.equal(await controls.locator('#winch-owner, #winch-take').count(),0);
  assert.equal(await controls.textContent('#winch-last-duty'),'—');
  const send=page.locator('#winch-send');
  await send.focus(); await page.keyboard.down('Space');
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '220');
  await new Promise(resolve=>setTimeout(resolve,850));
  assert.equal(frames.filter(Boolean).at(-1),'DUTY=220#');
  await page.keyboard.up('Space');
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '0');
  assert.ok(frames.includes('DUTY=220#'));
  await send.focus(); await page.keyboard.down('Space');
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '220');
  await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '0');
  await page.keyboard.up('Space');
  // A route change must release the hold without surrendering the desktop session.
  await send.focus(); await page.keyboard.down('Space');
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '220');
  await page.locator('#tabs [href="/stack"]').evaluate(link => link.click());
  await page.keyboard.up('Space');
  await page.waitForFunction(() => document.querySelector('#winch-last-duty').textContent === '0');
  assert.equal(await page.isHidden('#winch-drawer'), true);
  await page.goBack();
  await page.click('#c-winch');
  assert.equal(await page.isEnabled('#winch-restore'), true);
  await page.evaluate(()=>window.dispatchEvent(new Event('pagehide')));
  await controls.bringToFront();
  await controls.click('#winch-probe');
  await controls.click('[data-duty="100"]');
  await controls.locator('#winch-send').focus(); await controls.keyboard.down('Space');
  await controls.waitForFunction(()=>document.querySelector('#winch-last-duty').textContent==='100');
  assert.equal(await page.textContent('#winch-last-duty'),'0');
  await controls.close();
  await page.waitForFunction(()=>document.querySelector('#winch-last-duty').textContent==='0');
  await new Promise(resolve=>setTimeout(resolve,750));
  assert.equal(frames.filter(Boolean).at(-1),'DUTY=0#');
  await page.click('#winch-take');
  await page.getByRole('button', {name:'归还板端', exact:true}).click();
  await page.waitForFunction(()=>document.querySelector('#winch-msg').textContent.includes('控制权已归还板端'));
  assert.equal(await page.isDisabled('#winch-send'),true);
  assert.equal(JSON.parse(await fs.readFile(path.join(cache,'board/authority.json'))).mode,'auto');
  assert.equal(frames.filter(Boolean).at(-1),'DUTY=0#');
  assert.ok(frames.includes(''));
  await page.click('#winch-close');
  await page.click('#tabs [href="/car"]');
  await page.click('#b-nav');
  await page.click('#point-list button');
  assert.match(await page.textContent('#cf-info'), /1.00 m/);
  assert.equal(commands.filter(m => m.service === '/navi_targegoalplan').length, 0);
  // The synthetic fixture supplies no 2D grid. Confirm the missing-grid warning.
  await page.click('#cf-go');
  await page.click('#cf-go');
  await page.click('#tabs [href="/"]');
  assert.equal(commands.filter(m => m.topic === '/navi_stop').length, 0);
  await page.click('#car-stop');
  await new Promise(resolve => setTimeout(resolve, 260));
  assert.equal(commands.filter(m => m.topic === '/navi_stop' && m.msg.data === 5).length, 3);
  assert.deepEqual(commands.find(m => m.service === '/navi_targegoalplan').args, {
    type: 0, floor_id: 12, map_id: 88, point_id: 7
  });
  await page.click('#tabs [href="/car"]');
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
        map: rect('viewport'), pose: rect('pose-panel'), stop: rect('car-stop') };
    });
    const message = JSON.stringify({width, height, bounds});
    assert.ok(bounds.pageWidth <= width && bounds.pageHeight <= height + 1, message);
    assert.ok(bounds.map.height >= 200 && bounds.stop.bottom <= height, message);
    if (width >= 960) assert.ok(bounds.map.right < bounds.pose.left, message);
  }
  await page.setViewportSize({width: 1024, height: 460});
  await page.click('#c-winch');
  await page.locator('#winch-probe').scrollIntoViewIfNeeded();
  const probe = await page.locator('#winch-probe').boundingBox();
  assert.ok(probe.y >= 0 && probe.y + probe.height <= 461);
  await page.keyboard.press('Escape');
  await page.setViewportSize({width: 1440, height: 900});
  automatic = false;
  bridge = {
    status: {
      valid: true,
      map_ok: true,
      drone_map_ok: true,
      drone_map: indoor,
      map_id: 88
    },
    mapFromDroneMap: {
      x: 0,
      y: 0,
      z: 0,
      yawDeg: 0
    },
    mapFromCarMap: {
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
  bridge.status.drone_map = old;
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('本地校准'));
  await page.selectOption('#display-map', key(old));
  await page.waitForFunction(() => document.querySelector('#cx').textContent === '—' && document.querySelector('#dist').textContent === '—');
  carMap = 1792549441088;
  publish('/current_floormap', {
    ...floor,
    mapId: carMap
  });
  publish('/location_status', {
    data: 3
  });
  carPose();
  await page.waitForFunction(() => document.querySelector('#align-open').textContent.includes('离线标定'));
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
  for (const id of ['auto-state', 'auto-detail', 'deltas', 'car-frame']) assert.ok(await page.isHidden('#' + id));
  assert.deepEqual(errors, []);
});
