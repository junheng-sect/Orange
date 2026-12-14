'use strict';
// Run without the archive or a service. Every request is intercepted.
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const test=require('node:test');
const asset=name=>fs.readFileSync(path.join(__dirname,'../static',name),'utf8');

test('预检晚到、待核验和缺失项不覆盖人工选择，兼容旧报告',async t=>{
  const browser=await chromium.launch({channel:'chrome',chromiumSandbox:true});
  t.after(()=>browser.close());
  const page=await browser.newPage({viewport:{width:1366,height:870}});
  page.setDefaultTimeout(6000);
  const errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  const labels={position:'位置',velocity:'速度',lambda:'λ 退化与方向',power:'电机与电池'};
  const specs=Object.fromEntries(Object.entries(labels).map(([id,name])=>[id,{
    name,description:name+'曲线',required:['/position'],optional:['/alternate'],hint:'检查采集设置'
  }]));
  const html=asset('index.html').replace('<!--SECTION_LABELS-->',JSON.stringify(labels))
    .replace('<!--SECTION_SPECS-->',JSON.stringify(specs));
  const items=['first','second'].map(run=>({run,name:run+'.bag',size:10,title:run}));
  const states=['ready','partial','missing','unknown'];
  const sections=Object.fromEntries(Object.keys(labels).map((id,i)=>[id,{
    state:states[i],detail:'<b>示例</b>',missing:i===1?['/velocity']:[],optional_missing:['/alternate']
  }]));
  let resume, started;
  const first=new Promise(resolve=>{resume=resolve;});
  const pending=new Promise(resolve=>{started=resolve;});
  const reportId='a'.repeat(64);
  await page.route('**/*',async route=>{
    const u=new URL(route.request().url());
    if(u.pathname==='/')return route.fulfill({contentType:'text/html',body:html});
    if(u.pathname==='/plotly.js')return route.fulfill({body:''});
    if(['/app.js','/charts.js','/style.css'].includes(u.pathname))
      return route.fulfill({contentType:u.pathname.endsWith('css')?'text/css':'application/javascript',body:asset(u.pathname.slice(1))});
    if(u.pathname==='/api/library')return route.fulfill({json:{online:true,items}});
    if(u.pathname==='/api/coverage'){
      const run=u.searchParams.get('run');
      if(run==='first'){started();await first;}
      return route.fulfill({json:{run,sections}});
    }
    if(u.pathname==='/api/report/'+reportId)return route.fulfill({json:{
      fault_report:{error_policy_version:3,errors:[{code:'0101',name:'定位断流'}],
        warnings:[{code:'0304',name:'控制指令更新间隔异常',count:2,duration_s:.215}],info_events:[]},
      meta:{run:'first',files:[],name:'old.bag',start:'2026-12-11',choices:[],params:{}},
      ranges:[],charts:[],metrics:[],series:{},topics:[],events:[],info:{},warnings:[],arrays:{},duration:10,
    }});
    return route.fulfill({status:404});
  });
  await page.goto('http://localhost/#library');
  const selected=()=>page.locator('#library-scope input:checked').evaluateAll(boxes=>boxes.map(x=>x.value));
  await page.click('[data-inspect=first]');
  await pending;
  await page.click('[data-preset=none]');
  await page.check('input[value=power]');
  await page.click('[data-inspect=second]');
  await page.waitForSelector('[data-available]');
  const resolved=page.waitForResponse(res=>res.url().includes('run=first'));
  resume();await resolved;
  await page.evaluate(()=>new Promise(ok=>requestAnimationFrame(ok)));
  assert.equal(await page.textContent('.scope-check strong'),'second');
  assert.deepEqual(await selected(),['power']);
  await page.click('[data-require=velocity]');
  assert.match(await page.innerText('.requirements'),/\/velocity/);
  assert.match(await page.innerText('.requirements'),/可选项缺失/);
  assert.equal(await page.locator('.requirements b').count(),0);
  await page.click('[data-available]');
  assert.deepEqual(await selected(),['position','velocity']);
  await page.click('[data-undo]');
  assert.deepEqual(await selected(),['power']);
  await page.goto('http://localhost/#review/'+reportId);
  await page.waitForSelector('#edit-scope');
  assert.equal(await page.locator('.coverage-report').count(),0);
  assert.equal(await page.locator('.faults td .badge.cov-missing').textContent(),'0101');
  assert.equal(await page.locator('.faults td .badge.warn').textContent(),'0304');
  assert.match(await page.locator('.faults').textContent(),/累计 0.215 s/);
  await page.click('#edit-scope');
  assert.equal(await page.locator('#report-scope input:checked').count(),Object.keys(labels).length);
  assert.deepEqual(errors,[]);
});
