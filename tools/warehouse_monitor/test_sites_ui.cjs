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
    'import json, console_protocol as c; print(json.dumps({k:c.catalog(site_id=k) for k in ("indoor_fly","outdoor")}))'],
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
