'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {execFileSync} = require('node:child_process');
const {join, basename} = require('node:path');
const {chromium} = require('playwright');

// 读取真实任务目录。所有页面和设备反馈均由本测试拦截，不打开设备连接。
test('多场地预览、显式错图确认、多页会话锁、历史地图与恢复跟随', async t => {
  const browser = await chromium.launch({channel:'chrome', chromiumSandbox:true,
    args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  t.after(() => browser.close());
  const ctx = await browser.newContext({viewport:{width:1440,height:900}});
  const catalogs = JSON.parse(execFileSync('python3',['-B','-c',
    'import json, console_protocol as c; print(json.dumps({k:c.catalog(site_id=k) for k in ("indoor_fly","outdoor","mn_point1","mn_follow","mn_four")}))'],
    {cwd:__dirname}));
  const sites = Object.values(catalogs).map(c => Object.assign(c.site,{cacheOk:true}));
  const [site,outdoor] = sites, protocol = catalogs.indoor_fly.protocol;
  const maps = sites.map(s => ({key:s.mapKey,id:s.mapId,version:'1'}));
  const header = Buffer.from(JSON.stringify({bounds:[[0,0,0],[3,3,2]],counts:{floor:1}}));
  const size = Buffer.alloc(4);
  size.writeUInt32LE(header.length);
  const point = Buffer.concat([size,header,Buffer.alloc(12)]);
  let stack = {enabled:true, online:true, state:'stopped', canOperate:true, session:'a'.repeat(32),
    profiles:{ugv:'车载系留',fixed:'固定系留'}, readyProfiles:[], freshMs:5000};
  const posts = [], errors = [];
  ctx.on('page', page => page.on('pageerror', e => errors.push(e.message)));
  await ctx.routeWebSocket(/.*/, socket => errors.push(socket.url()));
  await ctx.route('**/*', r => {
    const req = r.request(), {pathname,searchParams} = new URL(req.url());
    const json = data => r.fulfill({json:data});
    if (req.method() === 'POST') {
      posts.push([pathname,req.postDataJSON()]);
      return json({});
    }
    if (['/', '/stack'].includes(pathname)) return r.fulfill({path:join(__dirname,'web/index.html')});
    if (pathname === '/view.css') return r.fulfill({path:join(__dirname,'../warehouse_common/view.css')});
    if (pathname === '/monitor.js' || pathname.endsWith('.css'))
      return r.fulfill({path:join(__dirname,'web',basename(pathname))});
    if (pathname.endsWith('.js')) return r.fulfill({body:'',contentType:'text/javascript'});
    if (pathname === '/api/sites') return json({protocol,defaultSite:'indoor_fly',sites});
    if (pathname === '/tasks') return json(catalogs[searchParams.get('siteId')]);
    if (pathname === '/api/stack') return json(stack);
    if (pathname === '/task') return json({online:stack.online,board: stack});
    if (pathname === '/maps') return json(maps);
    if (pathname === '/viewer-map') return r.fulfill({body:point});
    if (pathname === '/telemetry') return json({epoch:'mock', mapKey:site.mapKey, mapId:site.mapId,
      aligned:true, pose:[1,1,2,3,0,0,0,1], ugvBridge:{status:{valid:true,map_ok:true,uav_map_ok:true,
        session_id:stack.session,site_signature:site.siteSignature,site_id:site.siteId,actual_uav_map:site.mapId}}});
    return r.fulfill({status:503});
  });
  const page = await ctx.newPage();
  page.setDefaultTimeout(7000);
  await page.goto('http://localhost/stack');
  await page.waitForSelector('#site-select');
  assert.equal(await page.isDisabled('#btn-profile-up'),true);
  await page.selectOption('#site-select','mn_point1');
  await page.waitForFunction(() => document.querySelector('#site-map').textContent.includes('20261219_105647_warehouse'));
  assert.match(await page.innerText('#site-ugv'),/1797652541960.*1797649731878/);
  assert.equal(await page.inputValue('#profile-select'),'ugv');
  assert.equal(await page.inputValue('#mission-choice'),'uav_manual_ugv');
  assert.equal(await page.locator('#mission-choice option[value=uav_test7]').count(),0);
  assert.equal(await page.isHidden('#site-preview'),true);
  assert.deepEqual(posts,[]);
  await page.selectOption('#site-select','mn_four');
  await page.waitForFunction(() => document.querySelector('#mission-choice').value==='uav_mn_four');
  assert.equal(await page.locator('#mission-choice option[value=uav_mn_four_70]').count(),0);
  assert.match(await page.innerText('#mission-outcome'),/1.33 \/ 2.09 m.*3.06 m/);
  assert.match(await page.textContent('#track-geometry'),/2.09 → 1.33 → 2.09 m/);
  await page.selectOption('#mission-choice','uav_mn_four_28');
  assert.match(await page.innerText('#site-pair'),/四站 28 点/);
  assert.match(await page.innerText('#mission-outcome'),/1.33–5.89 m.*每点 1 s.*3.06 m/);
  assert.match(await page.textContent('#track-geometry'),/5.89 → 1.33 → 5.89 m/);
  assert.match(await page.innerText('#mission-brief'),/不拍照、不扫码/);
  await page.selectOption('#mission-choice','uav_mn_four_20');
  assert.match(await page.innerText('#mission-brief'),/每点拍一张全分辨率灰度图，缺拍继续/);
  assert.match(await page.innerText('#site-pair'),/S29 → S20 · 十站 20 点/);
  assert.match(await page.innerText('#mission-outcome'),/1.33 \/ 2.09 m.*每点 1 s.*9.18 m/);
  assert.match(await page.textContent('#track-title'),/S29.*S20 回收/);
  assert.match(await page.textContent('#track-geometry'),/随车 9 段.*S20 返顶.*\n换列离地 2.09 \/ 1.33 m 交替/);
  assert.equal(await page.isDisabled('#btn-mission-dispatch'),true);
  await page.selectOption('#mission-choice','uav_mn_four_40');
  assert.match(await page.innerText('#site-pair'),/S29 → S10 · 20 站 40 点/);
  assert.match(await page.innerText('#mission-outcome'),/1.33 \/ 2.09 m.*每点 1 s.*19.38 m/);
  assert.match(await page.textContent('#track-geometry'),/随车 19 段.*S10 返顶/);
  assert.match(await page.innerText('#mission-outcome'),/首末站 5 cm.*中间站 8 cm.*航向 3°.*连续 3 帧/);
  assert.match(await page.innerText('#mission-brief'),/快速与深度兜底.*不拍照、不扫码/);
  await page.selectOption('#mission-choice','uav_mn_roundtrip');
  assert.match(await page.innerText('#mission-outcome'),/27.76 m.*55.52 m.*5 段 × 5 s/);
  assert.match(await page.innerText('#site-pair'),/地面往返/);
  assert.match(await page.textContent('#mission-trigger'),/CH6.*自动出发/);
  assert.match(await page.textContent('#track-title'),/点 1.*第 1 列/);
  assert.match(await page.textContent('#track-geometry'),/折返点.*\n.*恢复出发朝向/);
  assert.equal(await page.isVisible('#mission-preview'),true);
  await page.selectOption('#mission-choice','uav_mn_four');
  assert.match(await page.textContent('#track-geometry'),/2.09 → 1.33 → 2.09 m/);
  assert.match(await page.textContent('#track-start'),/点 1 参考距离 0.85 m.*S29 停稳后切 AUTO/);
  assert.match(await page.textContent('#mission-brief'),/从实测车位/);
  assert.match(await page.textContent('#track-title'),/S29.*S28.*S27.*S26/);
  assert.equal(await page.locator('#mission-choice option[value=uav_test7]').count(),0);
  assert.equal(await page.isDisabled('#btn-mission-dispatch'),true);
  assert.deepEqual(posts,[]);
  const four = catalogs.mn_four.site;
  assert.equal(four.mapId, '20261219_175804_warehouse');
  assert.notEqual(four.mapKey, catalogs.mn_follow.site.mapKey);
  assert.match(await page.innerText('#site-map'), /20261219_175804_warehouse/);
  const [,s29] = catalogs.mn_four.tasks.find(t=>t.id==='uav_mn_four').ugvTrack.points;
  const idle = {...stack};
  Object.assign(stack,{profile:'ugv',siteId:four.siteId,site:four,siteSignature:four.siteSignature,
    siteRevision:four.revision,readyProfiles:['ugv'],state:'ready',canOperate:false,
    ugv:{state:'IDLE',mapId:four.ugvMapId,floorId:four.floorId,pose:[s29[0]+.72,s29[1],Math.PI]},
    active:{id:'c'.repeat(32),taskId:'uav_mn_four',state:'prepared',phase:'PREPARED'}});
  await page.waitForSelector('#btn-mission-dispatch:enabled');
  assert.match(await page.textContent('#track-start'),/实测车位至 S29 0.72 m/);
  for (const status of ['绞盘 AUTO · LOW · DUTY 0', '定位保护，已写零', '绞盘写出失败，输出待核实', '绞盘 OFF，已写零']) {
    stack.active.winchStatus = status;
    await page.waitForFunction(s => document.querySelector('#check-prewind .check-detail').textContent === s, status);
  }
  delete stack.active.winchStatus;
  await page.click('#btn-mission-dispatch');
  assert.match(await page.innerText('#mission-confirm-safety'),/点 1 仅供参考/);
  assert.match(await page.innerText('#mission-confirm-safety'),/激光连续命中 3 帧才停车取消，确认前继续行驶/);
  assert.match(await page.innerText('#mission-confirm-safety'),/自动转向.*S29.*AUTO.*人工解锁/);
  assert.doesNotMatch(await page.innerText('#mission-confirm-safety'),/归位 P1/);
  await page.keyboard.press('Escape');
  assert.deepEqual(posts,[]);
  stack.active = {...stack.active,taskId:'uav_mn_roundtrip'};
  await page.waitForFunction(() => document.querySelector('#mission-choice').value==='uav_mn_roundtrip');
  await page.click('#btn-mission-dispatch');
  assert.match(await page.innerText('#mission-confirm-safety'),/上锁.*OFF.*CH6.*自动发车/);
  assert.doesNotMatch(await page.innerText('#mission-confirm-safety'),/起飞|解锁|预紧/);
  await page.keyboard.press('Escape');
  assert.deepEqual(posts,[]);
  stack = idle;
  await page.waitForSelector('#site-select:enabled');
  await page.selectOption('#site-select','mn_follow');
  await page.waitForFunction(() => document.querySelector('#mission-choice').value==='uav_mn_follow');
  assert.match(await page.innerText('#mission-outcome'),/离地 2.50 m/);
  assert.match(await page.textContent('#track-geometry'),/从实测车位直行 2.00 m/);
  assert.match(await page.textContent('#track-title'),/点 1/);
  stack.recent = [{id:'d336462f'+'0'.repeat(24),taskId:'uav_mn_follow',
    state:'failed',message:'/ugv/roof_state缺少反馈'}];
  await page.waitForFunction(() => document.querySelector('#mission-finish-hint').textContent
    === '上一趟 d336462f · /ugv/roof_state缺少反馈');
  stack.recent = [];
  const direct = await ctx.newPage();
  await direct.goto('http://localhost/stack?siteId=mn_follow');
  await direct.waitForFunction(() => document.querySelector('#mission-choice').value==='uav_mn_follow');
  assert.equal(await direct.inputValue('#site-select'),'mn_follow');
  assert.equal(await direct.inputValue('#profile-select'),'ugv');
  assert.equal(await direct.isHidden('#site-preview'),false);
  await direct.close();
  assert.deepEqual(posts,[]);
  await page.selectOption('#site-select','outdoor');
  await page.waitForFunction(() => document.querySelector('#site-pair').textContent.includes('仅无人机定位'));
  assert.equal(await page.locator('#mission-choice option').count(),1);
  assert.equal(await page.inputValue('#profile-select'),'fixed');
  assert.equal(await page.isHidden('#site-preview'),true);
  await page.reload();
  await page.waitForSelector('#site-select');
  assert.equal(await page.inputValue('#site-select'),'outdoor');
  await page.click('#site-view');
  await page.waitForFunction(k => document.querySelector('#display-map').value === k,outdoor.mapKey);
  assert.equal(await page.isChecked('#follow-site'),false);
  assert.deepEqual(posts,[]);
  const other = await ctx.newPage();
  other.setDefaultTimeout(7000);
  const seen = {mapId:site.ugvMapId, floorId:site.floorId, generation:3};
  stack.actualMap = seen;
  await other.goto('http://localhost/stack');
  await other.waitForSelector('#btn-profile-up:enabled');
  assert.match(await other.innerText('#site-pair'),/31 点/);
  assert.equal(await other.innerText('#btn-profile-up'),'启动底座');
  if (process.env.SITE_SCREENSHOT) await other.screenshot({path:process.env.SITE_SCREENSHOT});
  await other.click('#site-preview');
  await other.waitForSelector('#route-preview');
  await other.click('#tabs [href="/stack"]');
  stack.actualMap = {...seen,floorId:'777'};
  await other.waitForFunction(() => document.querySelector('#btn-profile-up').textContent.includes('切换车图'));
  const prompts = [];
  other.on('dialog', d => { prompts.push(d.message()); return prompts.length === 1 ? d.dismiss() : d.accept(); });
  await other.click('#btn-profile-up');
  assert.match(prompts[0],/777/);
  assert.ok(prompts[0].includes(site.floorId) && prompts[0].includes('自动收线'));
  assert.deepEqual(posts,[]);
  await other.click('#btn-profile-up');
  await other.waitForSelector('#btn-profile-up:enabled');
  assert.equal(posts.length,1);
  assert.equal(posts[0][0],'/api/stack/up');
  assert.equal(posts[0][1].switchMap,true);
  assert.deepEqual(posts[0][1].observedMap,stack.actualMap);
  Object.assign(stack,{state:'starting',session:'b'.repeat(32), profile:'ugv', site,
    siteId:site.siteId,siteSignature:site.siteSignature,siteRevision:site.revision,canOperate:false});
  await other.waitForSelector('#site-select:disabled');
  await page.waitForFunction(() => document.querySelector('#site-select').value === 'indoor_fly');
  Object.assign(stack,{state:'ready',actualMap:seen,canOperate:true,readyProfiles:['ugv']});
  await page.waitForSelector('#return-site');
  assert.equal(await page.inputValue('#display-map'),outdoor.mapKey);
  assert.match(await page.innerText('#notice'),/隐藏实时叠加/);
  assert.equal(await page.innerText('#dx'),'—');
  await page.click('#return-site');
  await page.waitForFunction(() => document.querySelector('#dx').textContent === '1.00');
  assert.equal(await page.inputValue('#display-map'),site.mapKey);
  assert.equal(await page.isChecked('#follow-site'),true);
  await page.reload();
  await page.waitForFunction(() => document.querySelector('#dx').textContent === '1.00');
  await page.click('#tabs [href="/stack"]');
  assert.equal(await page.isDisabled('#site-select'),true);
  assert.equal(await page.inputValue('#site-select'),'indoor_fly');
  Object.assign(stack,{state:'stopping',canOperate:false});
  await page.waitForFunction(() => document.querySelector('#profile-state-badge').textContent.includes('停止'));
  assert.equal(await page.isDisabled('#site-select'),true);
  Object.assign(stack,{profile:null,state:'stopped',site:null,siteId:null,siteRevision:null,
    siteSignature:null,canOperate:true,readyProfiles:[],message:'启动失败 · 联合定位超时'});
  await page.waitForSelector('#site-select:enabled');
  assert.match(await page.innerText('#stack-alert'),/联合定位超时/);
  assert.ok((await page.innerText('#site-actual')).includes(seen.mapId));
  assert.equal(posts.length,1);
  assert.deepEqual(errors,[]);
});
