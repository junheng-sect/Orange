'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const {catalog, launch} = require('./stack_fixture.cjs');

test('底座与任务在可用高度内显示，长日志和趟次记录通过按钮翻页', async t => {
  const page = await launch(t);
  const [data, profiles] = catalog();
  const logs = Array.from({length: 86}, (_, i) => ({
    time: '11:08:30', text: '第' + i + '条 · ' + (i === 42 ? '中文记录'.repeat(100) : '模拟回执'),
  }));
  const modules = Object.fromEntries(profiles.flatMap(p => p.modules).map(m => [m, {
    name: m, running:true, state: 'RUNNING', lamp: 'ready', lampText: '就绪', detail: '实时状态正常', pids:[1234],
  }]));
  const stack = {enabled: true, online: true, readyProfiles: [], profiles, modules, hasActiveTask:true,
    job: {state: 'done', action:'up', target:'tether_scan_base', logs}};
  const checks = Object.fromEntries(['configureRun','prewind','carStop','recording'].map(k =>
    [k, {state:'ok', detail:'已核对本趟回执 · ' + k + ' · ' + 'a'.repeat(64)}]));
  const active = {id:'trip', taskId:'uav_test4', seq:13, state:'action_done', attachBase:true, checks, canStop:true};
  stack.logs = active.logs = logs;
  const recent = Array.from({length:12}, (_,i) => ({...active, id:String(i), seq:12-i,
    params:{height:.55,low_z:.95,hold:3,land_vel:.12,scanSaveFrames:'failed'}}));
  const task = {enabled:true, online:true, board:{active,recent}, logs};
  const maps = Object.entries(data.maps).map(([id,m])=>({id,key:m.key}));
  for (const [url,json] of Object.entries({'/tasks':data,'/maps':maps,'/api/stack':stack,'/task':task,
    '/api/tether/config':{carWsUrls:[]}})) await page.route('**'+url,r=>r.fulfill({json}));

  async function verify(width, height, pane) {
    await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
    const failures = await page.evaluate(() => {
      const els = document.querySelectorAll('#console,#stack-view,#stack-console,.stack-workspace,.stack-col,.term-box,.log-stream,.stack-sheet[open]');
      return [...els].filter(e=>e.offsetWidth).flatMap(e=>{
        const r = e.getBoundingClientRect();
        const excess = [e.scrollWidth - e.clientWidth, e.scrollHeight - e.clientHeight];
        if (r.bottom > innerHeight + 1 || r.right > innerWidth + 1 || excess.some(n=>n>1) ||
            (e.classList.contains('log-stream') && e.clientHeight < 19)) {
          return [[e.id || e.className, excess, e.clientHeight]];
        }
        return [];
      });
    });
    assert.deepEqual(failures, [], [width,height,pane,JSON.stringify(failures)].join(' '));
  }

  await page.goto('http://localhost/stack');
  await page.waitForSelector('#module-grid .module-card');
  assert.equal(await page.inputValue('#mission-choice'), 'uav_test4');
  for (const [width,height] of [[1664,727],[1366,768],[1280,640],[1024,680],[390,760],[340,670]]) {
    await page.setViewportSize({width,height});
    if (await page.isVisible('#jump-base')) {
      for (const pane of ['base','mission','logs']) {
        await page.click('#jump-'+pane);
        await verify(width,height,pane);
      }
      await page.click('#jump-mission');
    } else {
      await verify(width,height,'both');
      for (const id of ['stack-log','mission-log','btn-mission-stop','btn-mission-dispatch','module-grid','trip-checks']) {
        assert.ok(await page.isVisible('#'+id),id);
      }
    }
    await page.click('#history-open');
    await verify(width,height,'history');
    await page.click('#history-next');
    assert.match(await page.innerText('#history-page'),/^2 /);
    await page.click('#trip-history [data-close]');
  }

  await page.setViewportSize({width:1664,height:727});
  await verify(1664,727,'after-resize');
  await page.waitForSelector('#mission-log-latest');
  await page.waitForFunction(()=>document.getElementById('mission-log').innerText.includes('第85条'));
  for (const id of ['stack-log','mission-log']) {
    const parts = [];
    while (true) {
      parts.unshift(await page.locator('#'+id+' .log-text').allTextContents());
      if (await page.isDisabled('#'+id+'-prev')) break;
      await page.click('#'+id+'-prev');
      assert.ok(parts.length<100);
    }
    const actual=parts.flat().join(''), expected=logs.map(item=>item.text).join('');
    const diff=Array.from(expected).findIndex((c,i)=>c!==actual[i]);
    assert.ok(actual===expected, JSON.stringify({id,diff,lengths:[actual.length,expected.length],pages:parts.map(a=>a[0]?.slice(0,8)),actual:actual.slice(Math.max(diff-10,0),diff+50),expected:expected.slice(Math.max(diff-10,0),diff+50)}));
    await page.click('#'+id+'-latest');
    assert.match(await page.innerText('#'+id),/第85条/);
    await page.click('#'+id+'-clear');
    assert.match(await page.innerText('#'+id),/清空/);
  }
});

for (const taskId of ['uav_test6','uav_test7']) test(taskId + ' 单屏显示、缩略图自适应、窄屏可放大查看路线', async t => {
  const page = await launch(t);
  const [data, profiles] = catalog();
  const {carTrack: track, attachProfile} = data.tasks.find(t => t.id === taskId);
  const modules = Object.fromEntries(profiles.flatMap(p => p.modules).map(m => [m, {
    name: m, running:true, state: 'RUNNING', lamp: 'ready', lampText: '就绪', detail: '实时状态正常', pids:[1234],
  }]));
  modules.car_motion.ros = {pose:track.points[0],mapId:track.map_id,freshMs:1200,
    pathBackend:'orange', pnc:{owned:true, ready:true, state:'IDLE', mode:'lower', laser_only:false, track_id:track.track_id},
    trackId:track.track_id, trackPhase:taskId === 'tether_test7' ? 'scan_transfer' : 'track_lap',
    stopped:true, stopConfirmed:true, state:'READY', driveModeOk:true, online:true};
  const stack = {enabled:true, online:true, readyProfiles:[attachProfile], profiles, modules, hasActiveTask:true};
  const active = {id:'trip', taskId, seq:13, state:'running', phase:'WAIT_ARM', attachBase:true, canStop:true,
    armed:false, landed:1, mode:'POSCTL', trackId:track.track_id, trackFreshMs:1800};
  const task = {enabled:true, online:true, board:{active}, logs:[]};
  const maps = Object.entries(data.maps).map(([id,m])=>({id,key:m.key}));
  for (const [url,json] of Object.entries({'/tasks':data,'/maps':maps,'/api/stack':stack,'/task':task,
    '/api/tether/config':{carWsUrls:[]}})) await page.route('**'+url,r=>r.fulfill({json}));
  await page.goto('http://localhost/stack?task='+taskId);
  await page.waitForSelector('#stack-console');
  for (const [width,height] of [[1440,920],[1664,727],[1366,768],[1280,640],[1024,680],[390,760],[340,670]]) {
    await page.setViewportSize({width,height});
    await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
    const failures = await page.evaluate(() => {
      const nodes=document.querySelectorAll('#console,#stack-view,#stack-console,.stack-workspace,.stack-col,.term-box,.log-stream');
      return [...nodes].filter(n=>n.offsetWidth).flatMap(n=>{
        const box=n.getBoundingClientRect();
        const overflow=[n.scrollWidth-n.clientWidth,n.scrollHeight-n.clientHeight];
        return box.bottom>innerHeight+1 || box.right>innerWidth+1 || overflow.some(v=>v>1)
          || (n.classList.contains('log-stream') && n.clientHeight<19) ? [[n.id || n.className,overflow,n.clientHeight]] : [];
      });
    });
    assert.deepEqual(failures,[],[width,height,JSON.stringify(failures)].join(' '));
    await page.click('#mission-details-open');
    await page.waitForSelector('#mission-details #track-canvas');
    assert.ok(await page.isVisible('#track-start'));
    assert.equal(await page.locator('#mission-details').evaluate(n=>n.scrollWidth-n.clientWidth),0);
    await page.click('#mission-details [data-close]');
    await page.waitForSelector('#track-inline #track-map',{state:'attached'});
  }
});
