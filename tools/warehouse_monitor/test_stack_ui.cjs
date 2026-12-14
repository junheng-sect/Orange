'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const { pathToFileURL } = require('node:url');
const {catalog, launch} = require('./stack_fixture.cjs');

test('底座 + 任务双栏控制台：一键启停、逐模块灯、单独重启 ego_planner/reloc、多趟不同参数派发与四项闭环状态', async t => {
  const [data, profiles] = catalog();
  const page = await launch(t);
  const pageErrors = [];
  page.on('pageerror', err => pageErrors.push(err.message));

  const MODULE_ORDER = ['fusion', 'reloc', 'car_bridge', 'recorder', 'winch', 'car_motion', 'drone_gateway', 'ego_planner', 'camera_scan'];
  const MODULE_LABELS = {
    fusion: '定位融合', reloc: '重定位', car_bridge: '小车坐标桥', recorder: '同步录包',
    winch: '系留绞盘', car_motion: 'M65 运动控制', drone_gateway: '飞行网关', ego_planner: 'EGO 规划执行',
    camera_scan: '相机与扫码',
  };
  const RESTARTABLE = new Set(['ego_planner', 'reloc', 'car_bridge', 'car_motion', 'recorder', 'camera_scan']);
  const QUICK = new Set(['ego_planner', 'reloc']);
  const GUARDED = new Set(['fusion', 'drone_gateway', 'winch']);

  let baseRunning = false;
  let scanRunning = false;
  let online = true;
  let stackJob = null;
  let activeTask = null;
  const track = data.tasks.find(t => t.id === 'tether_test6').carTrack;
  const transfer = data.tasks.find(t => t.id === 'tether_test7').carTrack;
  const car = { pose: track.points[0], mapId: track.map_id, online:true, freshMs:1200, stopped: true, stopConfirmed: true,
    pnc: {track_id:'', supported_track_ids:[track.track_id,transfer.track_id], state:'OFF', ready:false, owned:false} };
  const recentTrips = [];
  const stackCalls = [];
  const taskSubmits = [];
  let releaseSecondTrip;
  const secondTripResponse = new Promise(resolve => { releaseSecondTrip = resolve; });

  function buildStackSnapshot() {
    const modules = {};
    for (const mod of MODULE_ORDER) {
      const running = mod === 'camera_scan' ? scanRunning : baseRunning;
      modules[mod] = {
        name: mod,
        label: MODULE_LABELS[mod],
        running,
        state: running ? 'RUNNING' : 'STOPPED',
        pids: running ? [2000 + MODULE_ORDER.indexOf(mod)] : [],
        lamp: running ? 'ready' : 'stopped',
        lampText: running ? (mod === 'car_motion' ? '停稳就绪' : '已就绪') : '已停止',
        detail: running ? (mod === 'drone_gateway' ? 'PREPARED · seq=2' : '运行就绪') : '未启动',
        restartable: RESTARTABLE.has(mod),
        quickRestart: QUICK.has(mod),
        fcuGuarded: GUARDED.has(mod),
      };
    }
    modules.car_motion.ros = car;
    const profileStates = {};
    const readyProfiles = [];
    for (const p of profiles) {
      const ready = (baseRunning && p.id === 'tether_test2_base') || (scanRunning && p.id === 'tether_scan_base');
      if (ready) readyProfiles.push(p.id);
      profileStates[p.id] = {
        state: ready ? 'ready' : 'stopped',
        runningCount: ready ? p.modules.length : 0,
        totalCount: p.modules.length,
        detail: ready ? `全部 ${p.modules.length} 个模块运行中` : '未启动',
      };
    }
    return {
      enabled: true,
      online,
      boot: 'test-boot',
      profiles,
      profileStates,
      readyProfiles,
      modules,
      job: stackJob,
      hasActiveTask: Boolean(activeTask),
      canOperate: !activeTask && stackJob?.state !== 'running',
      error: '',
    };
  }

  function buildTaskSnapshot() {
    return {
      enabled: true,
      online: true,
      request: null,
      board: {
        boot: 'test-boot',
        active: activeTask,
        request: recentTrips[0] || null,
        recent: recentTrips,
      },
      logs: recentTrips[0]?.logs || [],
    };
  }

  await page.route('**/*', async route => {
    const url = new URL(route.request().url());
    switch (url.pathname) {
      case '/maps': return route.fulfill({json: Object.entries(data.maps).map(([id, map]) => ({id, key: map.key}))});
      case '/tasks': return route.fulfill({ json: data });
      case '/api/stack': return route.fulfill({ json: buildStackSnapshot() });
      case '/task': return route.fulfill({ json: buildTaskSnapshot() });

      case '/api/stack/pnc': {
        const body = route.request().postDataJSON();
        assert.equal(body.expected, car.pnc.mode || car.pnc.backend || 'off');
        assert.equal(body.confirmed, true);
        const owned = !['release', 'vendor'].includes(body.operation);
        Object.assign(car.pnc, {owned, ready:body.operation !== 'release', mode:owned?body.operation:null,
          backend:owned?'orange':body.operation === 'vendor' ? 'vendor' : null,
          laser_only: ['laser', 'car'].includes(body.operation), state:owned?'IDLE':'OFF'});
        return route.fulfill({json:buildStackSnapshot()});
      }
      case '/api/stack/up': {
        const body = route.request().postDataJSON();
        stackCalls.push({ action: 'up', body });
        assert.equal(body.options.pncConfirmed,true);
        Object.assign(car.pnc, {owned:true, backend:'orange', mode:body.options.pncMode,
          laser_only:false, state:'IDLE', ready:true});
        baseRunning = true;
        if (body.profile === 'tether_scan_base') scanRunning = true;
        stackJob = {
          action: 'up', target: body.profile, state: 'done',
          message: `底座 ${body.profile} 已就绪`,
          logs: [{ time: '14:00:01', text: `启动底座 Profile：${body.profile}`, level: 'ok' }],
        };
        return route.fulfill({ status: 202, json: buildStackSnapshot() });
      }
      case '/api/stack/restart': {
        const body = route.request().postDataJSON();
        stackCalls.push({ action: 'restart', body });
        stackJob = {
          action: 'restart', target: body.module, state: 'done',
          message: `模块 ${body.module} 重启完成并已就绪`,
          logs: [{ time: '14:00:05', text: `[READY] ${body.module}`, level: 'ok' }],
        };
        return route.fulfill({ status: 202, json: buildStackSnapshot() });
      }
      case '/api/stack/down': {
        const body = route.request().postDataJSON();
        stackCalls.push({ action: 'down', body });
        stackJob = {
          action: 'down', target: body.target, state: 'blocked',
          message: '安全守卫拦截：飞控已解锁（mode=OFFBOARD），禁止停止底座 tether_scan_base',
          logs: [{ time: '14:05:00', text: '[BLOCK] 飞控已解锁，禁止停止 drone_gateway', level: 'error' }],
        };
        return route.fulfill({ status: 202, json: buildStackSnapshot() });
      }
      case '/task/submit': {
        const body = route.request().postDataJSON();
        taskSubmits.push(body);
        const seq = recentTrips.length + 1;
        if (seq === 2) await secondTripResponse;
        const fixed = data.tasks.find(task => task.id === body.taskId)?.fixedParameters;
        const params = { ...fixed, ...body.vertical, ...body.follow, scanSaveFrames: body.scanSaveFrames, carMode: body.carMode };
        const rec = {
          id: body.id,
          seq,
          taskId: body.taskId,
          attachBase: body.attachBase,
          params,
          state: 'done',
          message: '本趟已完成，底座保持运行，可直接派发下一趟',
          checks: {
            configureRun: {
              state: 'ok', runSeq: seq, height: params.height, landVel: params.land_vel,
              detail: `run_seq=#${seq} · 高度 ${params.height.toFixed(2)} m · 降速 ${params.land_vel.toFixed(2)} m/s`,
            },
            prewind: { state: 'ok', writes: 24 + seq, detail: `串行预收通过（writes=${24 + seq}）` },
            carStop: seq === 2
              ? { state: 'bad', carState: 'STOP_UNCONFIRMED', stopConfirmed: false, allowLanding: false, detail: '停车未确认，禁止自动下降' }
              : { state: 'ok', carState: 'STOPPED', stopConfirmed: true, allowLanding: true, detail: '已停稳复核 · 允许下降' },
            recording: {
              state: 'ok', sessionSwitched: true, deferred: false, paired: true, sha256Ok: true,
              droneBag: `${body.taskId}_00000${seq}.bag`,
              carBag: `car_m65_00000${seq}.bag`,
              detail: `双包已配对：${body.taskId}_00000${seq}.bag ↔ car_m65_00000${seq}.bag（SHA-256 ✓）`,
            },
          },
          logs: [
            { time: '14:01:01', text: `[ OK ] 网关地面装参与回读通过（run_seq=${seq}）`, level: 'ok' },
            { time: '14:01:04', text: `[ OK ] 绞盘串行预收通过（writes=${24 + seq}）`, level: 'ok' },
            { time: '14:02:10', text: '本趟已完成，底座保持运行，可直接派发下一趟', level: 'ok' },
          ],
        };
        recentTrips.unshift(rec);
        activeTask = null;
        return route.fulfill({ status: 202, json: buildTaskSnapshot() });
      }
      default: return route.fallback();
    }
  });

  await page.goto('http://localhost/stack');
  await page.locator('#module-grid .module-card').first().waitFor();
  assert.equal(await page.locator('#stack-startup').isHidden(), true);
  assert.equal(await page.locator('.stack-workspace').evaluate(node => getComputedStyle(node).display), 'grid');
  assert.equal(await page.locator('#module-grid .module-card').count(), 9);
  assert.deepEqual(await page.locator('#profile-select option').evaluateAll(options =>
    options.map(option => option.value)), ['tether_scan_base',
    ...profiles.filter(profile => profile.id !== 'tether_scan_base').map(profile => profile.id)]);
  assert.equal(await page.locator('#profile-select').inputValue(), 'tether_scan_base');
  assert.deepEqual(await page.locator('#profile-select option').allTextContents(), [
    '车机协同（扫码）', '车机协同（标准）', '固定系留（自动）', '固定系留（手飞）', '小车与绞盘调试', '手持雷达调试',
  ]);
  await page.click('#advanced-open');
  assert.match(await page.innerText('#profile-options-title'), /车机协同（扫码）/);
  assert.match(await page.innerText('#profile-modules-list'), /相机与扫码/);
  await page.click('#profile-options [data-close]');
  const firstChoices = await page.locator('#mission-choice option').evaluateAll(options =>
    options.slice(0, 6).map(option => option.value));
  assert.deepEqual(firstChoices, ['tether_test6', 'tether_test7', 'tether_test5', 'tether_test4', 'tether_test3', 'tether_test2']);
  assert.equal(await page.locator('#mission-choice').inputValue(), 'tether_test6');
  await page.locator('#mission-choice').selectOption('tether_test7');
  assert.equal(await page.locator('#track-map').isVisible(), true);
  assert.match(await page.locator('#track-title').innerText(), /P1 → P2/);
  assert.match(await page.locator('#track-start').innerText(), /P1.*1.32, 0.64/);
  assert.match(await page.locator('#track-geometry').innerText(), /P2.*0.42, 0.66.*0.90 m/s);
  assert.match(await page.locator('#mission-brief').innerText(), /左下、左上.*P2.*右上、右下/);
  assert.equal(await page.locator('#opt-scan-save-frames').inputValue(), 'off');
  await page.locator('#mission-choice').selectOption('tether_test6');
  assert.equal(await page.locator('#track-map').isVisible(), true);
  assert.match(await page.locator('#track-title').innerText(), /P → B → C → Q → D → A → P/);
  assert.match(await page.locator('#track-start').innerText(), /P 起终点.*1\.15, 0\.71.*35°/);
  assert.match(await page.locator('#track-geometry').innerText(), /Q 停车.*0\.69, 1\.37.*215°.*0\.40.*3\.11/s);
  assert.match(await page.locator('#track-pose').innerText(), /M65/);
  assert.equal(await page.locator('#mission-car-opts').isHidden(), true);
  await page.locator('#mission-choice').selectOption('tether_test5');
  assert.equal(await page.locator('#track-map').isHidden(), true);
  assert.equal(await page.locator('#opt-car-mode').inputValue(), 'path');
  await page.locator('#mission-choice').selectOption('tether_test4');
  assert.equal(await page.locator('#opt-scan-save-frames').inputValue(), 'off');
  assert.equal(await page.locator('#mparam-hold').getAttribute('min'), '3');
  // Before base up: dispatch button is disabled
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);

  assert.match(await page.innerText('#base-gate-text'), /车机协同（扫码）/);

  // 1. Start tether_test2_base Profile
  assert.equal(await page.locator('#base-panel #pnc-orange').getAttribute('aria-pressed'), 'true');
  assert.equal(await page.locator('#mission-panel #pnc-panel').count(), 0);
  assert.equal(await page.locator('#pnc-mode').inputValue(), 'lower');
  await page.selectOption('#profile-select', 'debug_car_winch');
  assert.equal(await page.locator('#pnc-role').inputValue(), 'car');
  await page.selectOption('#profile-select', 'debug_lidar');
  assert.equal(await page.locator('#pnc-panel').isHidden(), true);
  await page.locator('#profile-select').selectOption('tether_test2_base');
  page.once('dialog', dialog => dialog.accept());
  await Promise.all([
    page.waitForResponse('**/api/stack/up'),
    page.locator('#btn-profile-up').click(),
  ]);
  assert.equal(stackCalls[0].action, 'up');
  assert.equal(stackCalls[0].body.options.pncBackend, 'orange');
  assert.equal(stackCalls[0].body.options.pncMode, 'lower');
  assert.equal(stackCalls[0].body.profile, 'tether_test2_base');
  assert.match(await page.innerText('#stack-job-badge'), /车机协同（标准）/);
  assert.match(await page.innerText('#stack-term-label'), /启动车机协同（标准）/);
  assert.match(await page.innerText('#stack-log'), /启动底座：车机协同（标准）/);
  assert.equal(await page.getAttribute('#base-chip', 'title'), '车机协同（标准）');
  assert.equal(await page.locator('#profile-select').inputValue(), 'tether_test2_base');
  assert.equal(await page.locator('#module-grid .module-card[data-lamp="ready"]').count(), 8);
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  await page.locator('#mission-choice').selectOption('tether_test2');
  assert.equal(await page.locator('#base-gate').getAttribute('data-ready'), 'true');
  assert.match(await page.innerText('#base-gate-text'), /车机协同（标准）.*已就绪/);
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), false);

  await page.locator('#mission-execution').selectOption('standalone');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  assert.match(await page.innerText('#base-gate'), /先停止常驻底座/);
  await page.locator('#mission-execution').selectOption('attached');

  // 2. Restart ego_planner & reloc individually
  await Promise.all([
    page.waitForResponse('**/api/stack/restart'),
    page.locator('#btn-restart-ego').click(),
  ]);
  await Promise.all([
    page.waitForResponse('**/api/stack/restart'),
    page.locator('#btn-restart-reloc').click(),
  ]);
  assert.deepEqual(stackCalls.slice(1, 3).map(c => c.body.module), ['ego_planner', 'reloc']);

  // 3. Dispatch Trip #1: tether_test2 (H=0.70, D=1.0, V=0.10)
  await page.locator('#mission-choice').selectOption('tether_test2');
  await page.locator('#btn-mission-dispatch').click();
  assert.match(await page.innerText('#mission-confirm-mode'), /车机协同（标准）/);
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  assert.equal(taskSubmits.length, 1);
  assert.equal(taskSubmits[0].attachBase, true);
  assert.equal(taskSubmits[0].confirmAuto, true);
  assert.equal(taskSubmits[0].mapKey, data.maps[data.tasks.find(t => t.id === 'tether_test2').mapId].key);
  assert.deepEqual(taskSubmits[0].vertical, { height: 0.7, distance: 1, land_vel: 0.1 });
  assert.equal(await page.locator('#check-configure').getAttribute('data-state'), 'ok');
  assert.equal(await page.locator('#check-prewind').getAttribute('data-state'), 'ok');
  assert.equal(await page.locator('#check-carstop').getAttribute('data-state'), 'ok');
  assert.equal(await page.locator('#check-recording').getAttribute('data-state'), 'ok');
  assert.match(await page.locator('#check-recording .check-detail').innerText(), /双包已配对.*SHA-256/);

  if (process.env.STACK_SCREENSHOT) {
    await page.screenshot({ path: process.env.STACK_SCREENSHOT, fullPage: true });
  }

  // 4. Consecutively dispatch Trip #2 with different parameters (continuous_follow)
  await page.locator('#mission-choice').selectOption('continuous_follow');
  await page.locator('#mparam-height').fill('0.85');
  await page.locator('#mparam-step_distance').fill('0.55');
  await page.locator('#mparam-steps').fill('3');
  await page.locator('#mparam-land_vel').fill('0.15');
  await page.locator('#btn-mission-dispatch').click();
  const secondResponse = page.waitForResponse('**/task/submit');
  try {
    await Promise.all([
      page.waitForRequest('**/task/submit'),
      page.locator('#mission-auto-dialog button[value="confirm"]').click(),
    ]);
    assert.equal(await page.locator('#check-carstop').getAttribute('data-state'), 'pending');
    assert.equal(await page.locator('#check-recording').getAttribute('data-state'), 'pending');
  } finally {
    releaseSecondTrip();
  }
  await secondResponse;
  await page.waitForSelector('#check-carstop[data-state="bad"]');
  assert.equal(taskSubmits.length, 2);
  assert.equal(taskSubmits[1].taskId, 'continuous_follow');
  assert.equal(taskSubmits[1].attachBase, true);
  assert.equal(taskSubmits[1].follow.steps, 3);
  assert.equal(await page.locator('#check-carstop').getAttribute('data-state'), 'bad');
  assert.match(await page.locator('#check-carstop .check-detail').innerText(), /停车未确认/);
  assert.equal(await page.locator('#trip-history-body tr').count(), 2);

  await page.locator('#mission-choice').selectOption('tether_test3');
  assert.equal(await page.locator('#mparam-low_z').inputValue(), '0.95');
  assert.equal(await page.locator('#mparam-hold').inputValue(), '3');
  await page.click('#mission-details-open');
  assert.equal(await page.isVisible('#mission-diagram'), true);
  await page.keyboard.press('Escape');
  assert.equal(await page.isVisible('#mission-execution'), false);
  await page.locator('#mparam-height').fill('0.55');
  await page.locator('#mparam-low_z').fill('0.90');
  await page.locator('#mparam-hold').fill('2.5');
  await page.click('#mission-details-open');
  assert.match(await page.innerText('#mission-stops'), /左下 · 2.5 s/);
  await page.click('#mission-details [data-close]');
  await page.locator('#mparam-land_vel').fill('0.12');
  await page.locator('#btn-mission-dispatch').click();
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  await page.click('#history-open');
  await page.waitForSelector('#trip-history-body tr:nth-child(3)');
  await page.click('#trip-history [data-close]');
  assert.equal(taskSubmits[2].taskId, 'tether_test3');
  assert.equal(taskSubmits[2].attachBase, true);
  assert.deepEqual(taskSubmits[2].vertical, { height: 0.55, low_z: 0.9, hold: 2.5, land_vel: 0.12 });
  await page.click('#history-open');
  assert.match(await page.locator('#trip-history-body tr').first().innerText(), /底Z=0.9m.*点停=2.5s/);
  await page.click('#trip-history [data-close]');
  for (const card of ['configure', 'prewind', 'carstop', 'recording']) {
    assert.equal(await page.locator('#check-' + card).getAttribute('data-state'), 'ok');
  }

  // Add the scan module to the running base and dispatch with a per-trip image policy.
  await page.locator('#mission-choice').selectOption('tether_test4');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  await page.locator('#btn-select-profile').click();
  assert.equal(await page.locator('#profile-select').inputValue(), 'tether_scan_base');
  page.once('dialog', dialog => dialog.accept());
  await Promise.all([page.waitForResponse('**/api/stack/up'), page.locator('#btn-profile-up').click()]);
  assert.equal(await page.locator('#module-grid .module-card[data-lamp="ready"]').count(), 9);
  await page.locator('#opt-scan-save-frames').selectOption('failed');
  await page.locator('#btn-mission-dispatch').click();
  assert.match(await page.locator('#mission-confirm-summary').innerText(), /存图=failed/);
  assert.match(await page.innerText('#mission-confirm-mode'), /车机协同（扫码）/);
  assert.equal(await page.getAttribute('#base-chip', 'title'), '车机协同（标准） / 车机协同（扫码）');
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  await page.click('#history-open');
  await page.waitForSelector('#trip-history-body tr:nth-child(4)');
  await page.click('#trip-history [data-close]');
  assert.equal(taskSubmits[3].taskId, 'tether_test4');
  assert.equal(taskSubmits[3].scanSaveFrames, 'failed');
  await page.click('#history-open');
  assert.match(await page.locator('#trip-history-body tr').first().innerText(), /存图=failed/);
  await page.click('#trip-history [data-close]');

  await page.locator('#mission-choice').selectOption('tether_test5');
  assert.equal(await page.locator('#opt-car-mode').inputValue(), 'path');
  await page.locator('#opt-car-mode').selectOption('goal');
  await page.locator('#btn-mission-dispatch').click();
  assert.match(await page.locator('#mission-confirm-summary').innerText(), /单点导航 厂家自动速度/);
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  await page.click('#history-open');
  await page.waitForSelector('#trip-history-body tr:nth-child(5)');
  await page.click('#trip-history [data-close]');
  assert.equal(taskSubmits[4].taskId, 'tether_test5');
  assert.equal(taskSubmits[4].carMode, 'goal');

  await page.locator('#mission-choice').selectOption('tether_test6');
  assert.equal(await page.locator('#btn-mission-dispatch').isEnabled(), true);
  async function pncClick(id) {
    page.once('dialog', dialog => dialog.accept());
    await Promise.all([page.waitForResponse('**/api/stack/pnc'), page.locator(id).click()]);
    await page.waitForFunction(() => !document.querySelector('#pnc-orange').disabled);
  }
  await page.click('#pnc-vendor');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  assert.equal(await page.locator('#pnc-mode').isHidden(), true);
  await pncClick('#pnc-prepare');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  assert.match(await page.innerText('#base-gate'), /OrangePNC/);
  await page.selectOption('#mission-choice', 'tether_test7');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  await page.selectOption('#mission-choice', 'tether_test6');
  await page.click('#pnc-orange');
  await page.selectOption('#pnc-role', 'car');
  await pncClick('#pnc-prepare');
  assert.equal(car.pnc.mode, 'car_lower');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  await pncClick('#pnc-release');
  await page.selectOption('#pnc-role', 'flight');
  await page.selectOption('#pnc-mode', 'lower');
  await pncClick('#pnc-prepare');
  assert.equal(await page.locator('#btn-mission-dispatch').isEnabled(), true);
  await page.selectOption('#pnc-mode', 'laser');
  await pncClick('#pnc-prepare');
  assert.match(await page.locator('#pnc-status').innerText(), /载机监护纯激光/);
  assert.equal(taskSubmits.length, 5);
  await page.locator('#btn-mission-dispatch').click();
  assert.match(await page.locator('#mission-confirm-summary').innerText(), /可能立即驶向固定起点 P.*随车到 Q 停稳/s);
  assert.match(await page.locator('#mission-confirm-summary').innerText(), /载机监护纯激光/);
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  assert.equal(taskSubmits[5].taskId, 'tether_test6');
  assert.equal(taskSubmits[5].trackId, track.track_id);
  assert.equal(taskSubmits[5].pncMode, 'laser');
  assert.equal(taskSubmits[5].carMode, undefined);
  assert.equal(taskSubmits[5].vertical, undefined);
  await page.locator('#mission-choice').selectOption('tether_test7');
  assert.match(await page.locator('#pnc-status').innerText(), /载机监护纯激光/);
  assert.equal(await page.locator('#btn-mission-dispatch').isEnabled(), true);
  await pncClick('#pnc-release');
  assert.equal(await page.locator('#btn-mission-dispatch').isDisabled(), true);
  await page.selectOption('#pnc-mode', 'laser');
  await pncClick('#pnc-prepare');
  await page.locator('#opt-scan-save-frames').selectOption('all');
  await page.locator('#btn-mission-dispatch').click();
  assert.match(await page.innerText('#mission-confirm-mode'), /车机协同（扫码）/);
  const confirm7 = await page.locator('#mission-confirm-summary').innerText();
  assert.match(confirm7, /立即驶向左站 P1.*P2 车顶降落.*存图=all/);
  assert.doesNotMatch(confirm7, /跑一圈/);
  await Promise.all([
    page.waitForResponse('**/task/submit'),
    page.locator('#mission-auto-dialog button[value="confirm"]').click(),
  ]);
  assert.equal(taskSubmits[6].taskId, 'tether_test7');
  assert.equal(taskSubmits[6].trackId, transfer.track_id);
  assert.equal(taskSubmits[6].pncMode, 'laser');
  assert.equal(taskSubmits[6].scanSaveFrames, 'all');
  assert.equal(taskSubmits[6].vertical, undefined);
  // Stop guard block banner renders clearly
  await Promise.all([
    page.waitForResponse('**/api/stack/down'),
    page.locator('#btn-profile-down').click(),
  ]);
  assert.equal(await page.locator('#stack-alert').isVisible(), true);
  assert.match(await page.locator('#stack-alert').innerText(), /安全守卫拦截.*车机协同（扫码）/);
  assert.equal(stackCalls.at(-1).body.target, 'tether_scan_base');
  // A cached ready profile is not an authorization to dispatch after SSH drops.
  await page.locator('#btn-mission-dispatch').click();
  online = false;
  await page.waitForFunction(() => document.getElementById('btn-mission-dispatch').disabled);
  await page.locator('#mission-auto-dialog button[value="confirm"]').click();
  assert.equal(taskSubmits.length, 7);

  online = true;
  car.pathBackend = 'orange';
  car.pnc.track_id = track.track_id;
  activeTask = { ...taskSubmits[5], state: 'approach', message: '小车正驶向 P',
    armed: false, mode: 'POSCTL', landed: 1, trackFreshMs: 1700 };
  const notice = page.locator('#track-notice');
  await notice.waitFor();
  assert.equal(await notice.getAttribute('data-level'), 'warn');
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  activeTask.state = 'wait_arm';
  await page.waitForSelector('#track-notice[data-level="ok"]');
  assert.match(await notice.innerText(), /小车已就位.*通道 6.*POSCTL 人工解锁/);
  activeTask.trackFreshMs = 0;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  assert.match(await notice.innerText(), /本趟任务状态更新/);
  assert.match(await page.locator('#track-pose').textContent(), /M65/);
  assert.match(await page.locator('#pnc-status').textContent(), /就绪/);
  activeTask.trackFreshMs = 1700;
  await page.waitForSelector('#track-notice[data-level="ok"]');
  car.pose = null;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.match(await notice.innerText(), /M65 实时定位/);
  assert.match(await page.locator('#track-pose').textContent(), /等待小车实时定位/);
  car.pose = track.points[0];
  await page.waitForSelector('#track-notice[data-level="ok"]');
  car.freshMs = 0;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.match(await notice.innerText(), /M65 遥测更新/);
  assert.match(await page.locator('#pnc-status').textContent(), /等待 M65/);
  car.freshMs = 1200;
  await page.waitForSelector('#track-notice[data-level="ok"]');
  online = false;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  online = true;
  activeTask = { ...taskSubmits[6], state: 'wait_arm', armed: false, mode: 'POSCTL', landed: 1, trackFreshMs: 1700 };
  car.pnc.track_id = transfer.track_id;
  Object.assign(car, { trackId: transfer.track_id, trackPhase: 'scan_transfer', stopped: true,
    stopConfirmed: true, state: 'READY', driveModeOk: true, online: true });
  await page.waitForSelector('#track-notice[data-level="ok"]');
  assert.match(await page.locator('#track-title').innerText(), /P1 → P2/);
  car.stopped = false;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.doesNotMatch(await notice.innerText(), /可在 POSCTL/);
  car.stopped = true;
  car.mapId = 'wrong';
  await page.waitForSelector('#track-map', {state: 'hidden'});
  assert.equal(await notice.getAttribute('data-level'), 'warn');
  car.mapId = transfer.map_id;
  await page.waitForSelector('#track-notice[data-level="ok"]');
  activeTask.trackFreshMs = 0;
  await page.waitForSelector('#track-notice[data-level="warn"]');
  assert.match(await page.locator('#track-pose').textContent(), /M65/);
  Object.assign(activeTask, { trackFreshMs: 1700, state: 'running', message: 'P1 → P2 车机同步转场' });
  Object.assign(car, { stopped: false, segment: 'P1P2', progress: .55 });
  await page.waitForSelector('#track-notice[data-level="live"]');
  assert.match(await page.locator('#track-pose').innerText(), /55%/);
  assert.match(await notice.innerText(), /同步转场/);
  assert.deepEqual(pageErrors, []);
});

test('控制台从文件直接打开或任务接口不可用时显示服务入口', async t => {
  const page = await launch(t);
  await page.goto(pathToFileURL(path.join(__dirname, 'web/index.html')).href);
  assert.equal(await page.locator('#stack-console').isHidden(), true);
  assert.equal(await page.locator('#stack-startup').isVisible(), true);
  assert.equal(await page.locator('#stack-startup a').getAttribute('href'), 'http://127.0.0.1:8765/stack');

  await page.route('**/task', route => route.fulfill({json: {
    enabled: true, online: true, board: {active: {id: 'c'.repeat(32),
      taskId: 'tether_test1', state: 'action_done', canStop: true}},
  }}));
  await page.goto('http://localhost/stack');
  await page.waitForFunction(() => document.getElementById('stack-startup-detail').textContent.includes('HTTP 404'));
  assert.equal(await page.locator('#stack-console').isHidden(), true);
  assert.equal(await page.locator('#stack-startup a').isVisible(), true);
  await page.click('#tabs a[href="/"]');
  await page.locator('#trip-stop').waitFor();
  assert.match(await page.innerText('#current-trip'), /tether_test1/);
});
