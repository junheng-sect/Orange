// node check_v4_viewer.cjs <V4 目录或成品 HTML> [Chrome 可执行文件] [截图目录]
// 只检查 HTML 的内嵌数据，不依赖同目录 JSON 或网络。
'use strict'
const { chromium } = require('playwright-core')
const path = require('node:path')
const { pathToFileURL } = require('node:url')
const assert = require('node:assert/strict')
const { existsSync, mkdirSync } = require('node:fs')

const input = path.resolve(process.argv[2] || 'dist/rack-v4')
const html = input.endsWith('.html') ? input
  : path.join(input, existsSync(path.join(input, 'double_aisle')) ? 'double_aisle' : '', '巡检覆盖.html')
const screenshots = path.resolve(process.argv[4] || 'dist/rack-v4/viewer-checks')
const faces = { D1L: 215, D1R: 231, D2L: 231, D2R: 231 }

async function check(browser, width) {
  const mobile = width < 500
  const page = await browser.newPage({
    viewport: { width, height: mobile ? 844 : 960 },
    isMobile: mobile, hasTouch: mobile, offline: true,
  })
  const errors = []
  page.on('pageerror', e => errors.push(e.message))
  page.on('request', req => {
    if (!req.url().startsWith('data:') && req.url() !== pathToFileURL(html).href) errors.push(req.url())
  })
  await page.goto(pathToFileURL(html).href)
  assert.deepEqual(errors, [])
  assert.equal(await page.locator('#total').innerText(), '908')
  assert.deepEqual(await page.locator('#faces button').evaluateAll(nodes => nodes.map(b => b.dataset.face)), Object.keys(faces))
  assert.equal(await page.locator('[data-mode]').count(), 0)
  const search = async value => {
    await page.fill('#query', value)
    await page.press('#query', 'Enter')
  }
  const screenshot = name => page.screenshot({ path: path.join(screenshots, width+'-'+name+'.png'), fullPage: true })
  const fitsScreen = () => page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)
  let count = 0, hits = 0, slots = 0
  for (const [id, n] of Object.entries(faces)) {
    await page.click('[data-face="'+id+'"]')
    await page.waitForFunction(key => face.id === key && cloud.naturalWidth > 0, id)
    assert.equal(await page.locator('#point option').count(), n+1)
    assert.equal(await page.locator('#scale').innerText(), '100%')
    assert.ok(await fitsScreen(), id+' 全排超宽')
    if (id === 'D1L' || !mobile) await screenshot(id+'-overview')
    const result = await page.evaluate(() => {
      const ensure = (yes, name) => { if (!yes) throw Error(face.id+' '+name) }
      const gaps = face.gaps.all.reduce((s,[a,b,c,d]) => s+(b-a)*(d-c),0)
      const total = face.slots.reduce((s,q) => s+q.area,0)
      ensure(Math.abs(gaps-face.summary.all.missing_m2)<1e-7, '未覆盖矩形面积')
      ensure($('rate').textContent===(100*(1-gaps/total)).toFixed(2)+'%', '面积加权覆盖率')
      ensure(warnings.length===face.summary.axis_hits && warnings.every(p => ['立柱','横梁'].includes(p.axis_hit)), '光轴告警')
      ensure(face.misses.length===face.summary.outside+face.summary.blocked, '未入镜回波')
      ensure(face.slots.every(s => s.level>1), '排除底层')
      ensure(face.excluded.length===(face.id==='D1L'?1:0), '排除开口')
      for(const e of face.excluded){
        ensure(e.bay===10 && !points.some(p => inside(e.box,p.u,p.h)), 'B10 排除区')
      }
      let checked=0
      for(const n of bays){
        chooseBay(n)
        for(const p of points.filter(q=>q.bay===n)){
          ensure(hit(x(p.u),y(p.h)).p===p, p.id+' 点击定位')
          ensure(p.x===p.car_x && p.y===p.car_y && p.distance===1 && p.car_distance===1.196, p.id+' 车机位置')
          ensure($('point').options[p.order]?.value===p.id && points[p.order-1]===p, p.id+' 编号')
          checked++
        }
      }
      for(const s of face.slots){
        chooseSlot(s)
        ensure($('rate').textContent===percent(s.coverage),s.id+' 覆盖率')
        ensure($('scope').textContent===s.id, s.id+' 库位')
      }
      reset()
      return { checked, warnings:warnings.length, slots:face.slots.length }
    })
    assert.equal(result.checked, n)
    count += result.checked
    hits += result.warnings
    slots += result.slots
    await search('B10')
    assert.equal(await page.locator('#bay').inputValue(), '10')
    const target = await page.evaluate(() => {
      const p = points.find(p=>p.bay===10 && p.slot)
      return {id:p.id, pos:{x:x(p.u), y:y(p.h)}}
    })
    await page.locator('#view')[mobile?'tap':'click']({position:target.pos})
    assert.equal(await page.locator('#point').inputValue(), target.id)
    await page.click('#fitPoint')
    assert.ok(await page.evaluate(() => {
      const [a,b,c,d]=point.box
      return x(b)>=left-.01 && x(a)<=right+.01 && y(d)>=topY-.01 && y(c)<=bottom+.01
    }))
    await search(String(n))
    assert.equal(await page.evaluate(()=>point.order), n)
    assert.equal(await page.locator('#next').isDisabled(), true)
    await page.click('#prev')
    assert.equal(await page.evaluate(()=>point.order), n-1)
    assert.equal(await page.locator('#query').inputValue(), String(n-1))
    await search('1')
    assert.equal(await page.evaluate(()=>point.order), 1)
    assert.match(await page.locator('#pointInfo').innerText(), /1\.000 \/ 1\.196 m/)
    assert.doesNotMatch(await page.locator('body').innerText(), /NaN|undefined|null|固定间距对照/)
    assert.ok(await fitsScreen(), id+' 选点后超宽')
    if (result.warnings) {
      await page.click('#warning')
      assert.match(await page.locator('#notice').innerText(), /光轴落在(横梁|立柱)/)
    } else {
      assert.match(await page.locator('#notice').innerText(), /底层范围/)
      assert.equal(await page.locator('#warning').isDisabled(), true)
    }
    if (id === 'D1L') await screenshot(id+'-point')
    await page.uncheck('#cover')
    await page.click('#gap')
    assert.ok(await page.evaluate(()=>slot.coverage_missing_m2>0 && $('cover').checked))
    await page.check('#misses')
    assert.ok(await page.locator('#echo').isVisible())
    await page.uncheck('#misses')
    await page.check('#frames')
    await page.uncheck('#frames')
    await page.click('#fit')
    await page.click('#plus')
    assert.equal(await page.locator('#scale').innerText(),'150%')
    await page.click('#minus')
    assert.equal(await page.locator('#scale').innerText(),'100%')
  }
  await search('D1L-B01-C02-02')
  assert.equal(await page.locator('#point').inputValue(),'D1L-B01-C02-02')
  await search('999')
  assert.match(await page.locator('#message').innerText(), /未找到/)
  assert.deepEqual(errors, [])
  assert.deepEqual([count,hits,slots],[908,95,179])
  console.log(width+' px，4 架面，'+count+' 航点，'+slots+' 个净开口，'+hits+' 处梁柱告警，离线验收通过')
  await page.close()
}

async function main() {
  assert.ok(existsSync(html), '未找到 '+html)
  mkdirSync(screenshots, {recursive:true})
  const browser=await chromium.launch({executablePath:process.argv[3],headless:true})
  try {
    for(const width of [1480,390]) await check(browser,width)
  } finally {await browser.close()}
}
main().catch(e=>{console.error(e);process.exitCode=1})
