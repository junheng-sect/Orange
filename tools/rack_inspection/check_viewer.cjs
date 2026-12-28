// 离线验收。node check_viewer.cjs <产物根目录> [Chrome 可执行文件]
const { chromium } = require('playwright-core')
const path = require('node:path')
const { pathToFileURL } = require('node:url')
const assert = require('node:assert/strict')
const { readFileSync } = require('node:fs')

async function check(browser, folder, root, width) {
  const data = JSON.parse(readFileSync(path.join(folder, 'data.json')))
  const page = await browser.newPage({ viewport: { width, height: width > 500 ? 960 : 800 } })
  const errors = []
  page.on('pageerror', e => errors.push(e.message))
  await page.route(/https?:.*/, route => {errors.push('请求外部资源'); return route.abort()})
  await page.goto(pathToFileURL(path.resolve(folder,'巡检覆盖.html')).href)
  await page.waitForSelector('#view')
  assert.deepEqual(await page.locator('[data-mode]').evaluateAll(nodes=>nodes.map(n=>n.dataset.mode)),['all','old'])
  let slots=0, checked=0
  for (const face of data.faces) {
    await page.selectOption('#face',face.id)
    await page.waitForFunction(() => cloud.naturalWidth > 0)
    await page.click('[data-mode=all]')
    assert.equal(await page.locator('#count').innerText(),String(face.points.length))
    const total=face.slots.reduce((a,s)=>a+s.area,0)
    const gaps=face.slots.reduce((a,s)=>a+s.coverage_missing_m2,0)
    assert.equal(await page.locator('#rate').innerText(),data.simplified ? (100*(1-gaps/total)).toFixed(2)+'%' : '100.00%')
    assert.doesNotMatch(await page.locator('body').innerText(),/仅通过|待核实|仅供预览|离线预检|下一待核点/)
    if (width>500) await page.screenshot({path:path.join(root,face.id+'-overview.png')})
    const result=await page.evaluate(()=>{
      let n=0
      if (document.documentElement.scrollWidth>innerWidth) throw Error('页面超宽')
      for (const s of face.slots) {
        $('slot').value=s.id
        $('slot').onchange()
        $('focus').click()
        if (slot.id!==s.id || !candidates.length || !Number.isFinite(scale)) throw Error(s.id)
        if (candidates.length!==s.rows*s.cols) throw Error(s.id+' 点数不符')
        for (const [i,p] of candidates.entries()) {
          if (hit(x(p.u),y(p.h)).p?.id!==p.id) throw Error(p.id+' 点击坐标未匹配')
          if (kind(p)!=='design' || symbols[kind(p)][1]!=='#1864C8') throw Error(p.id+' 颜色不符')
          choosePoint(i)
          const info=$('pointInfo').textContent
          const labels=[p.id,'机体 map','画幅高度','光轴距立柱 / 横梁','光心至架面',
            ...[p.x,p.y,p.z,p.yaw_deg,p.agl,p.ground,p.distance,p.post_gap,p.beam_gap,...p.box].map(fmt)]
          if (point!==p || labels.some(t=>!info.includes(t)) || /null|undefined|NaN|—/.test(info)) throw Error(p.id+' 航点详情异常')
          if (p.is_bottom && !$('pointReason').textContent.includes('停车拍摄')) throw Error(p.id+' 底层提示缺失')
          n++
        }
      }
      return [face.slots.length,n]
    })
    slots+=result[0]
    checked+=result[1]
    assert.equal(result[1],face.points.length)
    await page.click('#fit')
    const targetSlot=data.simplified ? face.points.find(q=>q.is_top && q.slot.includes('-B08-')).slot : face.id+'-B08-L01'
    await page.selectOption('#slot',targetSlot)
    await page.click('#focus')
    const target=await page.evaluate(()=>{
      const p=candidates[0]
      return {id:p.id,position:{x:x(p.u),y:y(p.h)}}
    })
    await page.locator('#view').click({position:target.position})
    assert.equal(await page.evaluate(()=>point?.id),target.id)
    assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true)
    assert.match(await page.locator('#pointReason').innerText(),data.simplified ? /较低一行/ : /停车拍摄/)
    await page.click('#fitPoint')
    await page.evaluate(()=>{
      for (const p of [point, ...face.points.filter(q=>q.is_bottom || q.is_top)]) {
        const [a,b,c,d]=p.box
        fit(p.box)
        if (x(b)<left-1e-6 || x(a)>right+1e-6 || y(d)<topY-1e-6 || y(c)>bottom+1e-6)
          throw Error(p.id+' 完整画幅越出视窗')
      }
      $('fitPoint').click()
    })
    if (width>500) {
      if (face.excluded.length) {
        assert.equal(await page.evaluate(()=>face.excluded.some(e=>face.points.some(p=>inside(e.box,p.u,p.h)))),false)
        assert.equal(await page.evaluate(()=>face.slots.some(s=>s.id===face.id+'-B10-L01')),false)
        await page.evaluate(()=>{ select(null);fit(face.excluded[0].box) })
        await page.screenshot({path:path.join(root,face.id+'-excluded.png')})
      }
      await page.click('#fit')
      await page.selectOption('#slot',face.id+'-B08-L02')
      await page.click('#focus')
      await page.click('#next')
      await page.screenshot({path:path.join(root,face.id+'-slot.png'),fullPage:true})
    } else if (face.id.endsWith('1L')) await page.screenshot({path:path.join(root,face.id+'-mobile.png'),fullPage:true})
    await page.click('#fit')
    assert.equal(await page.locator('#fitPoint').isDisabled(),true)
    if (data.simplified) {
      await page.check('#cover')
      assert.ok(face.gaps.all.length>0)
      await page.uncheck('#cover')
    }
    await page.check('#frames')
    await page.check('#misses')
    await page.uncheck('#frames')
    await page.uncheck('#misses')
    await page.click('[data-mode=old]')
    assert.equal(await page.locator('#count').innerText(),String(face.old.length))
    assert.equal(await page.locator('#misses').isDisabled(),true)
    await page.click('#next')
    assert.doesNotMatch(await page.locator('#pointInfo').innerText(),/undefined|null|NaN/)
    await page.click('[data-mode=all]')
    assert.equal(await page.locator('#pointInfo').innerText(),'')
    assert.equal(await page.locator('#misses').isEnabled(),true)
  }
  if (width>500) {
    for (const [i,file] of ['航点与梁柱.png','设计画幅与重叠.png'].entries()) {
      const url=pathToFileURL(path.resolve(folder,file)).href
      await page.goto(url)
      await page.evaluate(()=>document.querySelector('img').decode())
      await page.screenshot({path:path.join(root,path.basename(folder)+'-chart-'+i+'.png')})
    }
  }
  console.log(path.basename(folder), width, 'px', data.faces.length,'架面',slots,'库位',checked,'航点逐格缩放及命中检查',errors)
  assert.deepEqual(errors,[])
  await page.close()
}
async function main(){
  const root=path.resolve(process.argv[2])
  const browser=await chromium.launch({executablePath:process.argv[3],headless:true})
  try {
    for (const width of [1480,390]) {
      for (const name of ['single_aisle','double_aisle']) {
        await check(browser, path.join(root,name),root,width)
      }
    }
  } finally {await browser.close()}
}
main().catch(e=>{console.error(e);process.exitCode=1})
