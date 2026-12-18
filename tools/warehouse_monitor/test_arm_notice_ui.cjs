'use strict';

const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs/promises');
const path = require('node:path');
const {chromium} = require('playwright');

test('解锁提示随回执到期，test6、test7 保持等待标题与底色，test4、test5 保留原提示', async t => {
  const browser = await chromium.launch({channel:'chrome', chromiumSandbox:true});
  t.after(() => browser.close());
  const page = await browser.newPage();
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  const web = path.join(__dirname, 'web');
  const html = (await fs.readFile(path.join(web,'index.html'),'utf8')).replace('data-mode="online"', 'data-mode="offline"');
  await page.route('**/*', route => {
    const name = path.basename(new URL(route.request().url()).pathname);
    if (name === 'stack') return route.fulfill({contentType:'text/html', body:html});
    if (name === 'monitor.js' || name.endsWith('.css')) return route.fulfill({path:path.join(web,name)});
    return route.fulfill({contentType:'text/javascript', body:''});
  });
  const go = '请拨高 CH6 录包，在 POSCTL 人工解锁', hold = '状态待核对，请保持上锁';
  await page.clock.install({time: new Date('2026-01-01T00:00:00Z')});
  await page.clock.pauseAt(new Date('2026-01-01T00:00:10Z'));
  await page.addInitScript(message => {
    const tasks = [4,5,6,7].map(n => ({id:'uav_test'+n, returnBeforeArm:n >= 6, recordBeforeHome:n === 7, points:[], attachProfile:'car'}));
    const active = {id:'mock', taskId:tasks[2].id, phase:'WAIT_ARM', state:'running', message};
    window.reply = {online:true, board:{session:'one', active, armPrompt:true, armFreshMs:650}};
    const data = {
      '/tasks':{protocol:'orange-console-1', tasks},
      '/api/stack':{online:true, session:'one', profiles:{car:'车载系留'}, readyProfiles:['car']},
      '/task':window.reply,
    };
    window.fetch = async url => ({ok:true, json:async () => structuredClone(data[url])});
  }, go);
  await page.goto('http://localhost/stack?task=uav_test6');
  const notice = page.locator('#track-notice'), gate = page.locator('#base-gate');
  const appearance = () => page.evaluate(() => ['track-notice','base-gate'].map(id => {
    const el = document.getElementById(id), css = getComputedStyle(el);
    return [css.backgroundColor, css.color, css.borderColor, el.offsetHeight];
  }));
  const poll = async (n, budget, {online=true, phase='WAIT_ARM', advance=500, message=go}={}) => {
    await page.evaluate(({n,budget,online,phase,message}) => {
      const {board} = window.reply;
      window.reply.online = online;
      board.armFreshMs = budget;
      board.armPrompt = budget > 0;
      Object.assign(board.active, {taskId:'uav_test'+n, phase, message});
    }, {n,budget,online,phase,message});
    await page.clock.runFor(advance);
  };
  for (const n of [6,7]) {
    if (n === 7) {
      await page.setViewportSize({width:390, height:844});
      for (const [phase, message] of [['PREWIND','系留线预紧，请保持上锁和 CH6 低位'],
                                      ['WAIT_RECORD','请保持上锁，确认净空后拨高 CH6']]) {
        await poll(n,0,{phase, message});
        assert.equal(await notice.innerText(),message);
      }
      await poll(n,650);
    }
    const initial = await appearance();
    const check = async text => {
      assert.equal(await notice.locator('strong').innerText(), '等待人工解锁');
      assert.equal(await notice.locator('span').innerText(), text);
      assert.equal(await gate.innerText(), '等待人工解锁');
      assert.ok(await page.isHidden('#mission-finish-hint'));
      assert.deepEqual(await appearance(), initial);
    };
    await check(go);
    await poll(n,150);
    await page.clock.runFor(149);
    await check(go);
    await page.clock.runFor(1);
    await check(hold);
    await poll(n,650,{advance:350});
    await check(go);
    await poll(n,650,{online:false});
    await check(hold);
    await poll(n,0,{phase:'COUNTDOWN', message:'人工解锁，起飞倒计时'});
    assert.ok(await notice.isHidden());
    assert.equal(await gate.innerText(), '人工解锁，起飞倒计时');
    assert.ok(await page.isVisible('#mission-finish-hint'));
  }
  for (const n of [4,5]) {
    const message = n === 5 ? '走廊通过 | CH6 拨高录包 | POSCTL 人工解锁' : go;
    for (const [budget,level,text] of [[650,'ok',message],[0,'warn',hold]]) {
      await poll(n,budget,{message});
      assert.equal(await notice.getAttribute('data-level'), level);
      assert.equal(await notice.innerText(), text);
      assert.equal(await gate.innerText(), text);
      assert.equal(await page.innerText('#mission-finish-hint'), text);
    }
  }
  assert.deepEqual(errors, []);
});
