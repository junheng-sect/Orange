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
    name: m, state: 'RUNNING', lamp: 'ready', lampText: '就绪', detail: '实时状态正常', pids:[1234],
  }]));
  const stack = {enabled: true, online: true, readyProfiles: [], profiles, modules, hasActiveTask:true,
    job: {state: 'done', action:'up', target:'tether_scan_base', logs}};
  const checks = Object.fromEntries(['configureRun','prewind','carStop','recording'].map(k =>
    [k, {state:'ok', detail:'已核对本趟回执 · ' + k + ' · ' + 'a'.repeat(64)}]));
  const active = {id:'trip', taskId:'tether_test4', seq:13, state:'action_done', attachBase:true, checks, canStop:true};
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
  await page.selectOption('#mission-choice', 'tether_test4');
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
