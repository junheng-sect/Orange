'use strict';

const path = require('node:path');
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {chromium} = require('playwright');

test('回放只访问本机历史接口，切包、拖动、倍速、分页和小屏布局', async t => {
  const browser = await chromium.launch({
    channel:'chrome', chromiumSandbox:true, args:['--use-angle=swiftshader','--enable-unsafe-swiftshader'],
  });
  t.after(() => browser.close());
  const page = await browser.newPage({viewport:{width:1664,height:726}});
  const errors = [];
  page.setDefaultTimeout(6000);
  page.on('pageerror', error => errors.push(error.message));
  await page.routeWebSocket(/.*/, socket => errors.push(socket.url()));
  const runs = Array.from({length:29}, (_,i) => ({
    run:'2026-12-11/2304' + String(i).padStart(2,'0') + '_tether', task:'tether_test' + i,
    name:'test.bag', size:102400, duration:20,
  }));
  const points = Array.from({length:201}, (_,i)=>[i/10,i/100,0,1,0,0,0,1,0]);
  const events = runs.map((_,i)=>({t:i/2,label:'任务阶段 · ' + i,kind:'phase'}));
  let selected = runs[0], solo = false;
  await page.route('**/*', route => {
    const req = route.request();
    const url = new URL(req.url());
    const p = url.pathname;
    if (url.origin !== 'http://localhost') {
      errors.push(req.url());
      return route.abort();
    }
    if (p === '/view.css') return route.fulfill({path:path.join(__dirname,'../warehouse_common/view.css')});
    if (['/','/replay.js','/replay.css'].includes(p)) {
      return route.fulfill({path:path.join(__dirname,'web', p === '/' ? 'index.html' : p.slice(1))});
    }
    if (p === '/api/replay/catalog') return route.fulfill({json:{runs}});
    if (p === '/api/replay/open') {
      selected = runs.find(r => r.run === req.postDataJSON().run);
      solo = false;
      return route.fulfill({json:{job:'test'}});
    }
    if (p === '/api/replay/upload') {
      solo = true;
      return route.fulfill({json:{job:'upload'}});
    }
    if (p === '/api/replay/status') return route.fulfill({json:{state:'ready'}});
    if (p === '/api/replay/data') return route.fulfill({json:{
      ...selected, name:solo ? 'single.bag' : selected.name, mapId:'room', frame:'uav_map',
      mapKey:'', maps:[{key:'room-1-2', title:'room', id:'room', verified:false, conflict:false}],
      uav:points, ugv:solo ? [] : points.map(r=>[r[0],0,0,0,...r.slice(4)]),
      ends:[],target:[],events,goals:[],warnings:[],sources:{uav:'/uav_nav/odom',ugv:'/ugv/pose_map'},
    }});
    if (p === '/api/replay/map') {
      const header = Buffer.from(JSON.stringify({bounds:[[-1,-1,-1],[3,3,3]],counts:{floor:1}}));
      const length = Buffer.alloc(4);
      length.writeUInt32LE(header.length);
      return route.fulfill({body:Buffer.concat([length,header,Buffer.alloc(12)])});
    }
    errors.push(p);
    return route.abort();
  });
  await page.goto('http://localhost/');
  await page.click('#drop [data-catalog]');
  await page.click('#library [data-next]');
  await page.fill('#search','test17');
  await page.click('#runs .run');
  await page.waitForSelector('#player');
  assert.equal(await page.locator('nav, a').count(), 0);
  assert.match(await page.innerText('#source'),/23:04:17/);
  assert.equal(await page.isVisible('#render-error'),false);
  await page.selectOption('#map','room-1-2');
  await page.waitForFunction(()=>document.querySelector('#verification').textContent==='地图版本未核验');
  const seek = t => page.locator('#seek').evaluate((slider,t)=>{
    slider.value=t;
    slider.dispatchEvent(new Event('input'));
  },t);
  await seek(7.2);
  const xyz = await page.innerText('#air-values');
  await page.click('#next');
  assert.equal(await page.innerText('#elapsed'),'00:07.300');
  await page.keyboard.press('ArrowLeft');
  assert.equal(await page.innerText('#air-values'),xyz);
  await page.selectOption('#speed','8');
  await page.click('#play');
  await page.waitForFunction(()=>Number(document.querySelector('#seek').value)>8);
  await page.keyboard.press('Space');
  const paused = await page.inputValue('#seek');
  await page.waitForTimeout(100);
  assert.equal(await page.inputValue('#seek'),paused);
  await page.check('#loop');
  await seek(19.99);
  await page.click('#play');
  await page.waitForFunction(()=>Number(document.querySelector('#seek').value)<15);
  await seek(7.2);
  assert.equal(await page.innerText('#air-values'),xyz);
  await page.click('[data-panel=events]');
  await page.click('#events [data-next]');
  const time = await page.locator('#event-list time').first().textContent();
  await page.locator('#event-list button').first().click();
  assert.equal(await page.innerText('#elapsed'),time);
  for (const [width,height] of [[1664,726],[1366,768],[1920,1080],[910,625],[390,760],[340,670],[900,400]]) {
    await page.setViewportSize({width,height});
    const drawer = await page.isVisible('#panel-open');
    if (drawer) await page.click('#panel-open');
    for (const tab of ['info','layers','events']) {
      await page.click('[data-panel='+tab+']');
      await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve))));
      const overflow = await page.evaluate(()=>[...document.querySelectorAll(
        'html,body,#console,#player,#stage,#inspector,#info,#layers,#events,#event-list,#transport,.masthead',
      )].filter(e=>e.offsetWidth && (e.scrollHeight-e.clientHeight > 1 || e.scrollWidth-e.clientWidth > 1 ||
        e.getBoundingClientRect().bottom > innerHeight+1)).map(e=>e.id || e.tagName));
      assert.deepEqual(overflow, [], [width,height,tab,overflow].join(' '));
    }
    if (drawer) await page.click('#panel-close');
  }
  await page.evaluate(()=>{
    const dt = new DataTransfer();
    dt.items.add(new File(['dummy'], 'single.bag'));
    window.dispatchEvent(new DragEvent('drop',{dataTransfer:dt}));
  });
  await page.waitForFunction(()=>document.querySelector('#source').textContent.includes('single'));
  assert.equal(await page.locator('#ground-state').textContent(),'本包无位姿');
  assert.equal(await page.inputValue('#map'),'');
  assert.deepEqual(errors, []);
});
