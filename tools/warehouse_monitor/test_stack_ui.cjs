'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const { pathToFileURL } = require('node:url');
const {catalog, launch} = require('./stack_fixture.cjs');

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
});

test('六入口白名单、分步准备与派发、双击去重、页面恢复及中止', async t => {
  const [data] = catalog();
  const page = await launch(t);
  const errors = [], writes = [];
  page.on('pageerror',e=>errors.push(e.message));
  const stack = {online:true,session:'a'.repeat(32),profiles:{car:'车载系留',fixed:'固定系留'},
    profile:'car',state:'ready',readyProfiles:['car'],canOperate:true,manualAllowed:true,
    stackHealth:{winch:{mode:'OFF',ok:true,lastSentDuty:0}}};
  const board = {active:null,session:stack.session};
  await page.route('**/*',async r=>{
    const url = new URL(r.request().url()).pathname;
    if (url==='/api/stack') return r.fulfill({json:stack});
    if (url==='/tasks') return r.fulfill({json:data});
    if (url==='/task') return r.fulfill({json:{online:true,board}});
    if (url.startsWith('/task/') || url.startsWith('/api/winch/')) {
      const body=r.request().postDataJSON();
      writes.push({url,...body});
      if (url==='/task/prepare') board.active={...body,state:'prepared',canCancel:true};
      if (url==='/task/submit') board.active.state='running';
      if (url==='/task/cancel') board.active=null;
      return r.fulfill({json:{accepted:true}});
    }
    return r.fallback();
  });
  await page.goto('http://localhost/stack?task=tether_test7');
  await page.waitForSelector('#mission-error:visible');
  assert.ok(await page.isDisabled('#btn-mission-prepare'));
  assert.deepEqual(await page.locator('#mission-choice option').evaluateAll(a=>a.map(x=>x.value)),
    ['uav_test4','uav_test5','uav_test6','uav_test7','uav_manual_fixed','uav_manual_car']);
  assert.equal(await page.locator('#pnc-panel,#mission-params,#show-history').count(),0);
  for (const t of data.tasks.slice(0,4)) {
    await page.selectOption('#mission-choice',t.id);
    await page.click('#btn-mission-prepare');
    await page.click('#btn-mission-dispatch');
    if (t.returnBeforeArm) {
      assert.match(await page.innerText('#mission-confirm-safety'), /人工解锁前小车将自动发车归位/);
      assert.ok(await page.isVisible('#mission-auto-dialog #track-canvas'));
    }
    await page.click('#mission-auto-dialog [value=confirm]');
    await page.waitForFunction(()=>document.querySelector('#mission-phase').textContent==='执行中');
    await page.reload();
    await page.waitForSelector('#btn-mission-cancel:visible');
    page.once('dialog',d=>d.accept());
    await page.click('#btn-mission-cancel');
    await page.waitForSelector('#btn-mission-prepare:enabled');
  }
  assert.equal(writes.filter(x=>x.url==='/task/submit').length,4);
  await page.click('#c-winch');
  await page.click('#winch-take');
  await page.waitForSelector('#winch-send:enabled');
  await page.hover('#winch-send');
  await page.mouse.down();
  await page.waitForTimeout(350);
  await page.mouse.up();
  await page.waitForTimeout(150);
  assert.ok(writes.some(x=>x.url==='/api/winch/hold'));
  assert.equal(writes.at(-1).url,'/api/winch/zero');
  assert.deepEqual(errors,[]);
});
