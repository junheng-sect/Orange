'use strict';
const offline=!!window.SNAPSHOT;
let viewer, uploadScope, locationSeq=0, toastTimer, selected=new Set();
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const val=(x,d=3)=>typeof x==='number'?fmt(x,d):esc(x);
const badge=(x,cls='')=>'<span class="badge '+cls+'">'+esc(x)+'</span>';
const table=(head,rows)=>'<div class="tablebox"><table><thead><tr>'+head.map(h=>'<th>'+h+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(col=>'<td>'+col+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>';
const size=n=>n>=2**30?fmt(n/2**30,2)+' GiB':fmt(n/2**20,1)+' MiB';
const tag=(r,i)=>i===undefined?'':('AB'[i]+' · ');
const sectionLabels=JSON.parse($('#section-labels').textContent);
const allSections=Object.keys(sectionLabels);
const scopeKey='orange.bag-review.sections.v1';
function lastSelection(){
  try {
    const saved=JSON.parse(localStorage.getItem(scopeKey));
    if(Array.isArray(saved)){
      const valid=allSections.filter(k=>saved.includes(k));
      if(valid.length)return valid;
    }
  } catch { /* Local storage is optional. */ }
  return allSections;
}
let chosen=offline?allSections:lastSelection();
const summarySections=keys=>!keys||keys.length===allSections.length?'全部项目':
  keys.map(key=>sectionLabels[key]||key).join('、');

const specsText=$('#section-specs')?.textContent.trim();
const sectionSpecs=specsText?.startsWith('{')?JSON.parse(specsText):{};
const coverageLabels={ready:'支持',partial:'部分支持',missing:'缺少数据',unknown:'待核验'};
const coveragePriority={missing:0,partial:1,unknown:2,ready:3};
const usable=item=>item?.state==='ready'||item?.state==='partial';
const stateOf=item=>Object.hasOwn(coverageLabels,item?.state)?item.state:'unknown';
const stateBadge=item=>badge(coverageLabels[stateOf(item)],'cov-'+stateOf(item));
function coverageCounts(coverage){
  return Object.entries(coverageLabels).map(([state,label])=>{
    const count=Object.values(coverage).filter(item=>stateOf(item)===state).length;
    return count?badge(label+' '+count,'cov-'+state):'';
  }).join('');
}
function requirements(key, item){
  const spec=sectionSpecs[key];
  const rows=[
    ['缺少',item?.missing,'missing'],
    ['可选项缺失',item?.optional_missing,'optional'],
    ['所需数据',spec?.required,''],
    ['可选数据',spec?.optional,''],
    ['如何补齐',spec?.hint?[spec.hint]:[],'hint']
  ];
  return (spec?.description?'<p>'+esc(spec.description)+'</p>':'')+
    (item?.detail?'<p>'+stateBadge(item)+' '+esc(item.detail)+'</p>':'')+
    '<dl>'+rows.filter(([,list])=>list?.length).map(([name,list,cls])=>
      '<dt class="'+cls+'">'+name+'</dt><dd>'+list.map(x=>'<span>'+esc(x)+'</span>').join('')+'</dd>'
    ).join('')+'</dl>';
}
function reportCoverage(r,i){
  const coverage=r.meta.coverage;
  if(!coverage||!Object.keys(coverage).length)return '';
  const entries=Object.entries(coverage).sort((a,b)=>coveragePriority[stateOf(a[1])]-coveragePriority[stateOf(b[1])]);
  const name=tag(r,i)+'专题可用性';
  const missing=[...new Set(entries.flatMap(([,item])=>item.missing||[]))];
  return '<details class="box coverage-report"><summary>'+esc(name)+'　'+coverageCounts(coverage)+
    (missing.length?'<small>缺项 · '+esc(missing.slice(0,2).join('、'))+(missing.length>2?' 等 '+missing.length+' 项':'')+'</small>':'')+
    '</summary>'+entries.map(([key,item])=>
      '<details class="coverage-item"><summary>'+stateBadge(item)+' <b>'+esc(sectionLabels[key]||key)+'</b> '+
      '<span>'+esc(item.detail)+'</span></summary><div class="requirements">'+requirements(key,{...item,detail:''})+'</div></details>'
    ).join('')+'</details>';
}

function recordingPlan(container,selection){
  const trigger=$('[data-plan]',container), panel=$('.recording-plan',container);
  let version=0, timer;
  function refresh(reveal=false){
    clearTimeout(timer);
    const turn=++version, routeId=locationSeq;
    const keys=selection();
    trigger.disabled=!keys.length;
    if(!keys.length)panel.hidden=true;
    trigger.setAttribute('aria-expanded',String(!panel.hidden));
    if(panel.hidden)return;
    const current=()=>turn===version&&routeId===locationSeq;
    panel.textContent='正在读取录包清单…';
    timer=setTimeout(async()=>{
      if(!current())return;
      try{
        const plan=await api('recording-plan?'+new URLSearchParams({sections:keys.join(',')}));
        if(!current())return;
        const rows=plan.topics.map(t=>[esc(t.topic),esc(t.type),t.latched?'是':'—']);
        const manual=plan.manual.length?plan.manual.map(esc).join('、'):'无';
        const external=plan.external.length?plan.external.map(esc).join('、'):'无';
        panel.innerHTML='<div class="row"><h4>录包清单 · '+plan.sections.length+' 个专题</h4>'+
          '<small>仅预览，不会修改设备。未设变量时沿用完整的默认清单。</small>'+
          '<button class="iconbtn push" title="关闭录包清单" aria-label="关闭录包清单" type="button">'+icon('cross')+'</button></div>'+
          '<div class="plan-variable"><code>'+esc(plan.variable).replaceAll(',',',<wbr>')+'</code><button type="button" data-copy>复制变量</button></div>'+
          '<dl><dt>未自动订阅</dt><dd>'+manual+'</dd><dt>配套文件</dt><dd>'+external+'</dd></dl>'+
          '<h4>订阅话题 · '+rows.length+'</h4>'+
          table(['话题','消息类型','开包补写'],rows);
        if(reveal)panel.scrollIntoView({block:'nearest'});
        $('.iconbtn',panel).onclick=()=>{trigger.click();trigger.focus();};
        $('[data-copy]',panel).onclick=async()=>{
          try{
            await navigator.clipboard.writeText(plan.variable);
            if(current())toast('录包变量已复制');
          }catch{
            if(!current())return;
            const range=document.createRange();
            range.selectNodeContents($('code',panel));
            const selection=window.getSelection();
            selection.removeAllRanges();selection.addRange(range);
            toast('浏览器未允许自动复制。已选中变量，请手动复制。');
          }
        };
      }catch(e){if(current())panel.textContent='无法读取录包清单 · '+e.message;}
    },150);
  }
  trigger.onclick=()=>{
    panel.hidden=!panel.hidden;
    refresh(true);
  };
  return refresh;
}

function scopePanel(container,initial,onChange,report=null){
  const rerun=!!report;
  let checked=null, expanded='', sequence=0, undo=null;
  const panelId=container.id+'-requirements';
  container.innerHTML='<div class="scope-box"><div class="row"><h3>分析范围</h3><span class="count" aria-live="polite"></span>'+
    '<div class="row push"><button type="button" data-preset="common">位置 + 速度 + λ</button>'+
    '<button type="button" data-preset="all">全选</button><button type="button" data-preset="none">清空</button></div></div>'+
    '<div class="scope-check" role="status" hidden></div>'+
    '<div class="scope-grid">'+Object.entries(sectionLabels).map(([key,label])=>
      '<div class="scope-item"><label><input type="checkbox" value="'+esc(key)+'">'+esc(label)+'</label>'+
      '<button type="button" data-require="'+esc(key)+'" aria-expanded="false" aria-controls="'+panelId+'" '+
      'aria-label="查看'+esc(label)+'的数据要求" title="查看所需数据和补齐方法">'+
      '<span></span><svg aria-hidden="true" viewBox="0 0 16 16"><path d="M4 6l4 4 4-4"/></svg></button></div>').join('')+'</div>'+
    '<div class="requirements" id="'+panelId+'" hidden></div>'+
    '<div class="row"><small class="scope-note"></small><div class="row push">'+
    '<button type="button" data-plan aria-controls="'+container.id+'-plan">'+icon('list')+'录包清单</button>'+
    (rerun?'<button type="button" data-preflight>检查可分析项</button>'+
      '<button class="primary">按所选范围重新分析</button>':'')+'</div></div>'+
      '<div id="'+container.id+'-plan" class="recording-plan" hidden></div></div>';
  const boxes=$$('input',container);
  const keys=()=>boxes.filter(b=>b.checked).map(b=>b.value);
  const refreshPlan=recordingPlan(container,keys);
  const buttons=$$('[data-require]',container);
  const info=$('.requirements',container), check=$('.scope-check',container);
  function show(fire){
    const values=keys();
    $('.count',container).textContent=values.length+' / '+boxes.length;
    const note=$('.scope-note',container);
    note.classList.toggle('warntext',!values.length);
    note.textContent=values.length?(rerun?'原报告保留在分析历史中。':
      '点开专题旁的箭头查看所需数据。上传和实验库共用勾选范围。'):'请至少勾选一个项目';
    if(rerun){
      const submit=$('.primary',container);
      submit.disabled=!values.length;
      submit.onclick=()=>onChange(values);
    }else if(fire)onChange(values);
    const analyze=$('[data-checked-run]',check);
    if(analyze)analyze.disabled=!values.length;
    refreshPlan();
  }
  function apply(values,fire=true){
    for(const box of boxes)box.checked=values.includes(box.value);
    show(fire);
  }
  function updateRequirements(){
    for(const b of buttons){
      const key=b.dataset.require, item=checked?.sections[key];
      b.hidden=!item&&!sectionSpecs[key];
      b.setAttribute('aria-expanded',String(key===expanded));
      b.parentElement.dataset.state=item?stateOf(item):'';
      $('span',b).textContent=item?coverageLabels[stateOf(item)]:'';
    }
    info.hidden=!expanded;
    info.innerHTML=expanded?'<h4>'+esc(sectionLabels[expanded])+'</h4>'+requirements(expanded,checked?.sections[expanded]):'';
  }
  for(const b of buttons)b.onclick=()=>{
    expanded=expanded===b.dataset.require?'':b.dataset.require;
    updateRequirements();
    if(expanded)info.scrollIntoView({block:'nearest'});
  };
  function clearCheck(){
    ++sequence;checked=null;undo=null;
    check.hidden=true;check.replaceChildren();
    updateRequirements();
  }
  async function inspect(run,solo=false){
    clearCheck();
    const turn=sequence, routeId=locationSeq;
    check.hidden=false;
    check.textContent='正在读取索引 · '+run;
    container.scrollIntoView({block:'start'});
    try{
      const result=await api('coverage?'+new URLSearchParams({run,solo:solo?'1':'0'}));
      if(turn!==sequence||routeId!==locationSeq)return;
      if(result.run!==run||!result.sections)throw Error('检查结果与当前实验不符，请刷新重试');
      checked=result;
      const available=allSections.filter(k=>usable(checked.sections[k]));
      check.innerHTML='<div class="row"><strong>'+esc(run)+'</strong>'+
        '<button class="iconbtn push" type="button" title="关闭检查结果" aria-label="关闭检查结果">'+icon('cross')+'</button></div>'+
        '<div class="row"><div>'+coverageCounts(result.sections)+'</div><div class="row push">'+
        '<button data-available type="button" title="仅勾选支持和部分支持的项目">只选可用项 · '+available.length+'</button>'+
        '<button data-undo type="button" hidden>撤销</button>'+
        (rerun?'':'<button class="primary" data-checked-run>分析此实验 '+icon('arrow')+'</button>')+'</div></div>'+
        '<p>'+(solo?'仅检查当前 bag。':'根据 bag 索引和归档配对记录预检，未解析 ULog。')+
        (report?.replay?'本次检查不含另选的 λ 回放。':'')+'点击状态查看具体缺项。只选可用项会保留部分支持的专题。</p>';
      $('.iconbtn',check).onclick=clearCheck;
      const use=$('[data-available]',check), restore=$('[data-undo]',check);
      use.disabled=!available.length;
      use.onclick=()=>{if(restore.hidden)undo=keys();apply(available);restore.hidden=false;};
      restore.onclick=()=>{apply(undo);restore.hidden=true;};
      if(!rerun)$('[data-checked-run]',check).onclick=()=>openRun(run,solo,'',keys());
      updateRequirements();show(false);
    }catch(e){
      if(turn===sequence&&routeId===locationSeq){clearCheck();toast(e.message);}
    }
  }
  function manual(){
    const restore=$('[data-undo]',check);
    if(restore)restore.hidden=true;
  }
  boxes.forEach(box=>box.onchange=()=>{manual();show(true);});
  for(const button of $$('[data-preset]',container)){
    button.onclick=()=>{manual();apply({all:allSections,none:[],common:['position','velocity','lambda']}[button.dataset.preset]);};
  }
  if(rerun)$('[data-preflight]',container).onclick=()=>inspect(report.run,report.solo);
  apply(initial,false);
  updateRequirements();
  return {inspect,clearCheck};
}
function remember(keys){
  chosen=keys;
  try{
    if(keys.length===allSections.length)localStorage.removeItem(scopeKey);
    else if(keys.length)localStorage.setItem(scopeKey,JSON.stringify(keys));
  }catch { /* Keep using the selection for this page. */ }
  $('#pick').disabled=!keys.length;
  for(const button of $$('[data-run]'))button.disabled=!keys.length;
}
function toast(msg){
  clearTimeout(toastTimer);$('#toast').hidden=false;$('#toast').textContent=msg;
  toastTimer=setTimeout(()=>$('#toast').hidden=true,5400);
}
function busy(status,progress=0,name=''){
  $('#busy').hidden=!status;$('#status').textContent=status||'';
  $('#percent').textContent=Math.round(progress)+'%';$('progress').value=progress;
  $('#filename').textContent=name;
}
async function api(url,method='GET',data){
  const res=await fetch('/api/'+url,{method,headers:{'X-Bag-Review':'1'},body:data&&JSON.stringify(data)});
  const obj=await res.json();if(!res.ok)throw Error(obj.error||res.statusText);return obj;
}
async function analyze(name,create){
  try{
    busy('准备分析',0,name);
    const {job}=await create();
    for(;;){
      const j=await api('job/'+job);
      if(j.error)throw Error(j.error);
      busy(j.status,j.progress,name);
      if(j.done&&j.id){
        if(j.cached)toast('已载入相同数据的历史分析');
        const hash='#review/'+j.id;
        if(location.hash===hash)await route();else location.hash=hash;
        return;
      }
      await pause(380);
    }
  }catch(e){busy();toast(e.message);}
}
function openRun(run,solo=false,replay='',sections=chosen){
  if(!sections.length)return toast('请至少勾选一个分析项目');
  return analyze(run,()=>api('analyze','POST',{run,solo,replay,sections}));
}
function upload(file){
  if(!chosen.length)return toast('请至少勾选一个分析项目');
  if(!file||!file.name.toLowerCase().endsWith('.bag'))return toast('请选择单个 ROS1 .bag');
  return analyze(file.name,()=>new Promise((resolve,reject)=>{
    const req=new XMLHttpRequest();
    req.open('POST','/api/upload?'+new URLSearchParams({name:file.name,sections:chosen.join(','),solo:$('#solo').checked?'1':'0'}));
    req.setRequestHeader('X-Bag-Review','1');
    req.upload.onprogress=e=>busy('上传到本机',100*e.loaded/e.total,file.name);
    req.responseType='json';
    req.onload=()=>req.status===200?resolve(req.response):reject(Error(req.response?.error||'上传失败'));
    req.onerror=()=>reject(Error('本机连接中断，请检查服务和文件格式'));
    req.send(file);
  }));
}
$('#pick').onclick=()=>$('#input').click();
$('#input').onchange=e=>{if(e.target.files.length)upload(e.target.files[0]);e.target.value='';};
$('#drop').ondragover=e=>{e.preventDefault();$('#drop').classList.add('over');};
$('#drop').ondragleave=()=>$('#drop').classList.remove('over');
$('#drop').ondrop=e=>{
  e.preventDefault();$('#drop').classList.remove('over');
  if(e.dataTransfer.files.length===1)upload(e.dataTransfer.files[0]);else toast('请每次选择一个 bag');
};

function catalogView(page,items,online,batch){
  const home=page==='home',library=page==='library'||home,comparing=page==='compare';
  const div=$('#records');
  const title=home?'最近实验':library?'实验库':comparing?'实验对比':'分析历史';
  const caption=library?(online?'直接打开已归档的实验，无需重新上传。':'实验库未连接，仍可在首页上传 bag。'):
    comparing?'从已完成的分析中选择两次实验。':'结果保存在本机，删除记录不会修改原始实验。';
  const label=x=>x.replay?'离线回放':x.task||x.mission||x.name;
  if(batch)items=items.filter(x=>batch.has(x.run));
  const tasks=[...new Set(items.map(label))].sort();
  div.innerHTML=(home?'':'<div class="intro"><h1>'+title+'</h1><p>'+caption+'</p></div>')+
    (batch?'<div class="box row" id="archive-filter"><strong>本批归档 · '+items.length+' / '+batch.size+
      ' 趟</strong><span class="muted">勾选分析范围后，点击对应实验的「分析」。</span>'+
      '<a class="button ghost push" href="#library">清除本批筛选</a></div>':'')+
    (library&&!home?'<div id="library-scope"></div>':'')+
    '<div class="tools">'+(home?'<h2>'+title+'</h2><span>'+items.length+'</span><a class="push ghost button" href="#library">查看全部 '+icon('arrow')+'</a>':
      '<label class="search">'+icon('search')+'<input id="query" type="search" placeholder="搜索实验、文件或日期"></label>'+
      '<select id="task">'+opt('','所有任务')+tasks.map(t=>opt(t,t)).join('')+'</select>'+
      '<input id="date" type="date" aria-label="实验日期"><span id="count" class="count"></span>'+
      (!library?'<button id="doCompare" class="primary push">'+icon('compare')+'对比</button>':'<button class="push" id="refresh">'+icon('refresh')+'刷新</button>'))+'</div><div id="listing"></div>';
  const scope=home?uploadScope:library?scopePanel($('#library-scope'),chosen,remember):null;
  if(!library){
    selected=new Set([...selected].filter(k=>items.some(x=>x.id===k)));
    $('#doCompare').onclick=()=>location.hash='#review/'+[...selected].join(',');
  }
  function draw(){
    const q=$('#query')?.value.toLowerCase(), filter=$('#task')?.value, date=$('#date')?.value;
    const found=items.filter(x=>(!q||[x.run,x.title,x.name,x.start].join(' ').toLowerCase().includes(q))&&
        (!filter||label(x)===filter)&&(!date||(x.start||x.run).startsWith(date)));
    if(!home)$('#count').textContent=found.length+' 条';
    if(!library){
      $('#doCompare').disabled=selected.size!==2;
      $('#doCompare').innerHTML=icon('compare')+'开始对比 · '+selected.size+'/2';
    }
    const cols=library?['日志文件','实验时间 · 北京','配套数据','文件大小','操作']:['对比','日志文件','实验时间 · 北京','时长','图表','操作'];
    const rows=(home?found.slice(0,6):found).map(x=>{
      const time=x.start||x.run.replace(/^(\d+-\d+-\d+)\/(\d\d)(\d\d)(\d\d).*/, '$1 $2:$3:$4');
      const name='<div class="name">'+icon('file')+'<strong>'+esc(x.name)+'</strong></div>';
      const status=x.replay?badge('离线回放'):x.status==='paired'?badge('ULog','good')+(x.ugv?badge('M65'):''):badge('仅 bag');
      if(library)return [name,esc(x.run.startsWith('raw/')||x.replay?x.title:time),status,size(x.size),
        '<button class="inspect-run" data-inspect="'+esc(x.run)+'">检查可分析项</button> '+
        '<button class="ghost" data-run="'+esc(x.run)+'">分析 '+icon('arrow')+'</button>'];
      const partial=x.sections&&x.sections.length<allSections.length;
      const scope=partial?'<br><small class="saved-scope">'+esc(summarySections(x.sections))+'</small>':'';
      return ['<input aria-label="选择对比" type="checkbox" data-id="'+x.id+'" '+(selected.has(x.id)?'checked':'')+'>',
        name+(x.solo?badge('单包'):x.replay?badge('含回放'):'')+scope,esc(x.start),fmt(x.duration,1)+' s',x.charts,
        '<a class="button ghost" href="#review/'+x.id+'">打开 '+icon('arrow')+'</a> <button class="iconbtn" title="删除本机缓存" data-remove="'+x.id+'">'+icon('trash')+'</button>'];
    });
    $('#listing').innerHTML=rows.length?table(cols,rows):'<div class="box empty"><h3>'+(items.length?'没有匹配的记录':library?'未找到实验':'暂无分析记录')+'</h3><p>'+caption+'</p><a href="#home" class="button">'+icon('upload')+'上传日志</a></div>';
    for(const el of $$('[data-inspect]',div))el.onclick=()=>scope.inspect(el.dataset.inspect,home&&$('#solo').checked);
    for(const el of $$('[data-run]',div)){
      el.disabled=!chosen.length;
      el.onclick=()=>openRun(el.dataset.run,home&&$('#solo').checked);
    }
    for(const el of $$('[data-id]'))el.onchange=()=>{
      const key=el.dataset.id;
      if(!el.checked)selected.delete(key);
      else if(selected.size<2)selected.add(key);
      else {el.checked=false;toast('已选两条，请先取消其中一条');}
      $('#doCompare').disabled=selected.size!==2;
      $('#doCompare').innerHTML=icon('compare')+'开始对比 · '+selected.size+'/2';
    };
    for(const el of $$('[data-remove]'))el.onclick=async()=>{
      if(!confirm('删除本机分析缓存？原始实验将保留。'))return;
      try{await api('report/'+el.dataset.remove,'DELETE');route();}catch(e){toast(e.message);}
    };
  }
  for(const el of $$('.tools input,.tools select',div))el.oninput=()=>{scope?.clearCheck();draw();};
  if($('#refresh'))$('#refresh').onclick=route;
  draw();
}

function auditView(a){
  if(!a)return '';
  const rows=a.topics.map(t=>[esc(t.label||t.topic),fmt(t.written,0),fmt(t.count,0),
    fmt(t.hz,2),fmt(t.expected_hz,2),fmt(t.gap_s==null?null:t.gap_s*1000,1),esc(t.detail)]);
  return '<details class="box"><summary>封包检查 · '+esc(a.detail)+'</summary>'+
    '<p>写入、读回按整包计数。频率和间隔按话题时间戳统计，目标指令只检查连续已解锁的 OFFBOARD 时段。</p>'+
    table(['必录或异常话题','写入','读回','平均 Hz','下限 Hz','最大间隔 ms','结果'],rows)+'</details>';
}
function details(r,i){
  const m=r.meta,s=m.sync;
  const role=m.solo?'单包':m.replay?'含离线回放':m.files.length>1?'归档配对':'单包';
  const files=m.files.map(f=>'<p>'+badge(f.role)+' '+esc(f.name)+' · '+esc(f.status)+'<br><span class="mono">'+esc(f.sha)+'</span></p>').join('');
  const topics=r.topics.map(t=>[esc(t.role),esc(t.topic),esc(t.type),t.count,fmt(t.hz,1),fmt(t.p95_ms,2),fmt(t.gap_ms,2),t.gaps??'—',t.back??'—',t.duplicate??'—']);
  const diff=s?'<p>'+esc(s.method)+' · ULog 起止偏差 '+fmt(s.start_delta_s,5)+' / '+fmt(s.end_delta_s,5)+' s · '+s.samples+' 个对时样本</p>':'';
  const summary=tag(r,i)+role+' · '+m.files.length+' 个文件 · '+r.topics.length+' 条话题 · '+r.charts.length+' 张图';
  return '<details class="box"><summary>'+esc(summary)+'　'+esc(m.name)+'</summary>'+
    '<p>分析范围 · '+esc(summarySections(m.sections))+'</p>'+
    '<p>实验 '+esc(m.run||'未匹配')+' · 分析版本 '+esc(m.version)+' · UTC 起点 '+esc(r.start_ns)+' ns</p>'+
    '<p>地图 '+esc(m.map||'未记录')+' · 板端版本 '+esc(m.commit||'未记录')+
    (m.dirty===true?'（含未提交改动）':m.dirty===false?'（工作区干净）':'')+
    (r.firmware?' · PX4 固件 '+esc(r.firmware):'')+'</p>'+
    (m.map_sha?'<p>先验地图 SHA-256 · <span class="mono">'+esc(m.map_sha)+'</span></p>':'')+
    (m.registry?'<p>专题配置 · 分析 '+esc(m.registry.slice(0,12))+' · 录制 '+esc(m.recorded_registry?.slice?.(0,12)||'未记录')+'</p>':'')+
    diff+auditView(r.recording_quality)+
    (m.ugv_offset!=null?'<p>板端减车端时钟偏移 '+fmt(m.ugv_offset,6)+' s</p>':'')+files+
    '<p>话题频率按正间隔中位数计算。间隔超过三个典型周期记为断档，不能直接判断丢帧或传输延迟。未解码的话题仅列索引。</p>'+
    table(['来源','Topic','消息类型','消息数','Hz','P95 ms','最大 ms','断档','回退','重复'],topics)+'</details>'+
    (r.warnings.length?'<div class="box warntext">'+r.warnings.map(x=>'<div>'+esc(tag(r,i)+x)+'</div>').join('')+'</div>':'');
}
const faultMetrics={
  leg_elapsed:'航段用时',waypoint_elapsed:'航点用时',route_elapsed:'航线用时',hold_elapsed:'停留用时',
  alignment_elapsed:'对准停稳等待',departure_speed:'起步速度',takeoff_elapsed:'起飞等待',landing_elapsed:'着地上锁等待',
  posctl_elapsed:'切回 POSCTL 等待',liftoff_elapsed:'离地等待',wait_elapsed:'阶段等待',startup_elapsed:'启动等待',
  start_elapsed:'起步复验等待',candidate_elapsed:'候选轨迹等待',validation_age:'轨迹复验龄期',
  clearance_lease:'净空复验龄期',clearance_rpc:'净空查询耗时',clearance_elapsed:'净空等待',permit_age:'监护心跳龄期',
  owner_age:'发布权复核龄期',ugv_status_age:'车况龄期',relocation_age:'重定位龄期',relocation_state:'重定位状态',
  map_id:'地图 ID',map_rotation_norm:'旋转矩阵差范数',map_translation_m:'地图平移差',transform_status:'地图变换',
  follow_telemetry:'随动遥测',pose_twist_skew:'位姿与速度时间差',head_skew_duration:'时间偏差持续时间',
  motion_elapsed:'小车行驶与停车用时',correction_elapsed:'小车补位用时',activation_elapsed:'导航激活等待',
  xy_error:'水平偏差',departure_m:'起点位置偏差',departure_deg:'起点航向偏差',
  winch_controller:'绞盘控制器',winch_status_gap:'绞盘状态间隔',sample_elapsed:'采样用时',decode_elapsed:'读码用时',
  takeoff_request:'起飞请求',landing_request:'降落请求',prepare_attempt:'起飞准备次数',recorder_health:'录包状态'
};

function faultReport(r,i,both){
  const f=r.fault_report, title=esc(tag(r,both?i:undefined))+'运行期故障与告警报告';
  if(!f)return '<details class="box faults"><summary>'+title+' '+badge('缺少单趟记录')+
    '</summary><p>未加载任务故障数据。可选择包含 flight 记录的归档重新分析。</p></details>';
  const rows=[...f.errors,...f.warnings,...f.info_events], alerts=f.errors.length||f.warnings.length;
  const heading=[f.end?badge(f.end):'',f.clean?badge('无运行期故障','good'):'',
    f.errors.length?badge('故障 '+f.errors.length+' 项','cov-missing'):'',
    f.warnings.length?badge('告警 '+f.warnings.length+' 项','warn'):'',
    !alerts&&!f.clean?badge('需核对','warn'):'',
    f.manual_events?.length?badge('接管或取消 '+f.manual_events.length+' 次'):'',
    f.handover?.code?badge('请求接管 · '+f.handover.code,'warn'):'',
    f.retry_count?badge('车顶慢降重试 '+f.retry_count+' 次'):''].filter(Boolean).join(' ');
  const summary='<summary>'+title+' '+heading+'</summary>';
  const reason=f.first_reason||f.reason;
  const notes=[reason?'首因 · '+[f.first_phase,reason].filter(Boolean).map(esc).join(' · '):'', f.reason&&f.reason!==reason?'终止说明 · '+esc(f.reason):'',
    f.handover?.reason&&f.handover.reason!==reason?'请求接管 · '+esc(f.handover.reason):'',
    esc(f.conclusion)].filter(Boolean).map(x=>'<p>'+x+'</p>').join('');
  const body=rows.map(e=>{
    const kind=f.errors.includes(e)?'E':f.warnings.includes(e)?'W':'I';
    const metrics=Array.isArray(e.metrics)&&e.metrics.length?e.metrics:[e];
    const evidence=metrics.map(m=>{
      const unit=esc(m.unit);
      const display=x=>x==null||x===''?'—':val(x,6)+(unit?' '+unit:'');
      const primary=m.peak??m.actual;
      const name=m.label||(Object.hasOwn(faultMetrics,m.metric)?faultMetrics[m.metric]:m.metric)||'';
      const excess=m.excess>0?'<small class="over">'+(m.minimum?'低于下限 ':'超出 ')+display(m.excess)+'</small>':
        m.at_limit?'<small class="over">达到触发边界</small>':'';
      const last=m.actual!=null&&m.actual!==primary?'<small>最近 '+display(m.actual)+'</small>':'';
      const limit=m.limit!=null?' / '+(m.minimum?'下限 ':'')+display(m.limit):'';
      return '<div class="reading"><span title="'+esc(m.metric||'')+'">'+esc(name)+'</span>'+
        '<div>'+display(primary)+limit+excess+last+'</div></div>';
    }).join('');
    const where=[e.phase,e.node].filter(Boolean).map(esc).join('<br>')||'—';
    const text=esc(e.first_message||e.last_message)+(e.last_message&&e.first_message&&e.last_message!==e.first_message?
      '<small>末次 · '+esc(e.last_message)+'</small>':'');
    const jump=Number.isFinite(e.t)?'<button type="button" class="fault-jump" data-report="'+i+
      '" data-time="'+e.t+'" title="定位到对应曲线">'+fmt(e.t,2)+' s ↗</button>':'';
    return [badge([e.code,e.source].filter(Boolean).join('/'),kind==='E'?'cov-missing':kind==='W'?'warn':'')+
      '<small>'+esc(e.name)+'</small>',where+jump,evidence,esc(e.count??1)+
      (e.duration_s>0?'<small>累计 '+fmt(e.duration_s,3)+' s</small>':''),text];
  });
  return '<details class="box faults" '+(alerts||!f.clean?'open':'')+'>'+summary+notes+
    (body.length?table(['等级 / 码','阶段 · 首次','指标 · 实测值或峰值 / 门限','次数','首次 / 末次说明'],body):'')+'</details>';
}

function metrics(reports){
  const map=new Map();
  reports.forEach((r,i)=>{
    const add=m=>{
      const key=JSON.stringify([m.group,m.label,m.unit]);
      if(!map.has(key))map.set(key,{...m,values:[]});
      map.get(key).values[i]=m.value;
    };
    r.metrics.forEach(add);
    for(const [k,value] of Object.entries(r.ulog_params||{})){
      if(reports.length===2&&reports.every(x=>k in (x.ulog_params||{}))&&reports[0].ulog_params[k]!==reports[1].ulog_params[k])
        add({group:'PX4 参数差异',label:k,value,unit:''});
    }
    for(const [label,value] of Object.entries(r.meta.params||{}))add({group:'任务参数',label,value,unit:''});
  });
  return [...map.values()].map(m=>{
    const [a,b]=m.values;
    return {...m,delta:Number.isFinite(a)&&Number.isFinite(b)?b-a:null};
  });
}
function metricView(list,both){
  if(!list.length)return '';
  const rows=list.map(m=>[esc(m.label),val(m.values[0]??'—',5),val(m.values[1]??'—',5),val(m.delta??'—',5),esc(m.unit)]);
  const body=both?table(['全程指标','A','B','B − A','单位'],rows):
    '<div class="metric-grid">'+rows.map(a=>'<div><span>'+a[0]+'</span><b>'+a[1]+' '+a[4]+'</b></div>').join('')+'</div>';
  return '<details class="box metrics" '+(rows.length<=8||both?'open':'')+'><summary>全程指标 · '+rows.length+'</summary>'+body+'</details>';
}
function timeline(v){
  const canvas=$('#timeline'),ctx=canvas.getContext('2d');
  let drag;
  function draw(){
    const w=canvas.clientWidth,h=42,dpr=window.devicePixelRatio||1;
    canvas.width=w*dpr;canvas.height=h*dpr;ctx.scale(dpr,dpr);
    const scale=x=>(x-v.full[0])*w/(v.full[1]-v.full[0]);
    ctx.fillStyle='#edf2f6';ctx.fillRect(0,1,w,24);
    const line=24/v.reports.length;
    v.reports.forEach((r,i)=>{
      for(const s of r.ranges.filter(s=>s.kind==='mode'||s.kind==='low')){
        const x=scale(s.start-r.offset),dx=scale(s.end-r.offset)-x;
        ctx.fillStyle=modeColor(s);ctx.globalAlpha=.22;ctx.fillRect(x,1+i*line,dx,line);
        ctx.globalAlpha=1;ctx.fillStyle='#344b5d';ctx.font='10px system-ui';
        if(dx>ctx.measureText(s.label).width+12)ctx.fillText(s.label,x+6,5+(i+.5)*line);
      }
      for(const e of r.events.filter(e=>e.level!=='info')){
        ctx.fillStyle='#ed6824';ctx.fillRect(scale(e.t-r.offset),1+i*line,2,line*.45);
      }
    });
    const [a,b]=v.range.map(scale);
    ctx.fillStyle='#ffffffaa';ctx.fillRect(0,0,a,26);ctx.fillRect(b,0,w-b,26);
    ctx.strokeStyle='#e3642c';ctx.strokeRect(a+.5,1,b-a-1,24);
    ctx.fillStyle='#718092';ctx.font='10px monospace';
    for(let i=0;i<=4;i++){
      const t=v.full[0]+i/4*(v.full[1]-v.full[0]);
      ctx.textAlign=i===0?'left':i===4?'right':'center';ctx.fillText(fmt(t,1)+'s',scale(t),39);
    }
  }
  const position=e=>v.full[0]+clamp(e.offsetX/canvas.clientWidth,0,1)*(v.full[1]-v.full[0]);
  canvas.onpointerdown=e=>{drag=position(e);canvas.setPointerCapture(e.pointerId);};
  canvas.onpointermove=e=>{
    const t=position(e);
    const labels=v.reports.flatMap(r=>r.ranges.filter(s=>s.start<=t+r.offset&&s.end>t+r.offset).map(s=>s.label));
    canvas.title=fmt(t)+' s · '+labels.join(' / ');
    if(drag!=null){draw();ctx.fillStyle='#ee64274d';ctx.fillRect((drag-v.full[0])/(v.full[1]-v.full[0])*canvas.clientWidth,1,(t-drag)/(v.full[1]-v.full[0])*canvas.clientWidth,24);}
    else v.cursor(t);
  };
  canvas.onpointerleave=()=>v.cursor(null);
  canvas.onpointerup=e=>{
    const cur=position(e);
    if(Math.abs(cur-drag)>.005*(v.full[1]-v.full[0]))v.setRange([drag,cur].sort((a,b)=>a-b));else v.focus(cur);
    drag=null;
  };
  canvas.ondblclick=()=>v.reset();
  return draw;
}
function alignment(v){
  const [a,b]=v.reports,controls=$('#align');
  if(!b)return;
  const pairs=[['录制起点',0,0]];
  for(const s of a.ranges){
    const p=b.ranges.find(z=>s.kind===z.kind&&z.label===s.label);
    if(p && ['phase','airborne','mode','armed'].includes(s.kind)&&!pairs.some(row=>row[0]===s.label)){
      pairs.push([s.label,s.start,p.start]);
    }
  }
  controls.innerHTML='<label>时间对齐 <select>'+pairs.map((x,i)=>opt(i,x[0])).join('')+opt('custom','手动对齐')+'</select></label>'+
    '<span class="row" hidden>A <input type="number" step="0.1" value="0" style="width:90px">B <input type="number" step="0.1" value="0" style="width:90px"> s</span>'+
    '<label><input type="checkbox">左右并排</label><small>默认实线 A、虚线 B。空间图与时频图独立并排，注意地图、坐标系和采样配置差异。</small>';
  const selector=$('select',controls), fields=$$('input[type=number]',controls);
  controls.onchange=()=>{
    const manual=selector.value==='custom';
    $('span',controls).hidden=!manual;
    [a.offset,b.offset]=manual?fields.map(x=>+x.value):pairs[+selector.value].slice(1);
    v.split=$('input[type=checkbox]',controls).checked;
    v.reset();
  };
}
function custom(v){
  const div=$('#custom'),keys=new Map(),pick=new Set();
  for(const r of v.reports)for(const [k,m] of Object.entries(r.info)){
    if(!r.nonTime.has(k)&&!k.startsWith('hold.ellipse.'))keys.set(k,m);
  }
  div.innerHTML='<div class="box"><div class="row"><label class="search">'+icon('search')+'<input type="search" placeholder="搜索信号、话题或字段"></label><button class="primary">绘制曲线</button><button class="clear">清空选择</button><small>最多 10 条曲线、2 种单位</small></div><div id="signals"></div></div><div class="cards"></div>';
  const input=$('input',div);
  function refresh(){
    const q=input.value.toLowerCase();
    $('#signals').innerHTML=[...keys].filter(([k,m])=>[k,m.label,m.source,m.frame].join(' ').toLowerCase().includes(q)).map(([k,m])=>
      '<label><input type="checkbox" value="'+esc(k)+'" '+(pick.has(k)?'checked':'')+'><span>'+esc(m.label+' · '+m.unit+' '+m.frame)+'<small>'+esc(k+' · '+m.source)+'</small></span></label>').join('');
    $('.primary',div).textContent='绘制曲线 ('+pick.size+')';
  }
  input.oninput=refresh;
  $('#signals').onchange=e=>{
    if(e.target.checked)pick.add(e.target.value);else pick.delete(e.target.value);
    $('.primary',div).textContent='绘制曲线 ('+pick.size+')';
  };
  $('.clear',div).onclick=()=>{pick.clear();input.value='';refresh();};
  $('.primary',div).onclick=()=>{
    const units=[...new Set([...pick].map(k=>keys.get(k).unit))];
    if(!pick.size||pick.size>10||units.length>2)return toast('请勾选 1 至 10 条曲线，最多两种单位');
    const charts=v.reports.map(r=>{
      const selected=[...pick].filter(k=>r.series[k]);
      return selected.length?{title:'自定义叠图',kind:'time',keys:selected,unit:units[0],note:'不同来源的信号按各自坐标系显示。'}:null;
    });
    const card=v.add($('.cards',div),charts);
    const del=document.createElement('button');del.className='iconbtn';del.innerHTML=icon('trash');del.title='移除此图';
    del.onclick=()=>{v.observer.unobserve(card);v.visible.delete(card);v.cards.delete(card);v.purge(card);card.remove();};
    $('.card-head .row',card).append(del);card.scrollIntoView({block:'center'});
  };
  refresh();
}
function minimumVoltage(r,range){
  const seq=r.series['ulog.voltage'];if(!seq)return '—';
  const [a,b]=extent(seq[0],range,r.offset);
  let min=Infinity;for(const n of seq[1].subarray(a,b))if(n>0)min=Math.min(min,n);
  return fmt(min,2);
}
function reportView(reports,ids){
  const both=reports.length>1, first=reports[0], m=first.meta;
  const v=viewer=new Charts(reports);
  const allMetrics=metrics(reports);
  const groups=new Set(reports.flatMap(r=>[...r.charts,...r.metrics].map(x=>x.group)));
  for(const m of allMetrics)groups.add(m.group);
  const order=['飞行轨迹','位置与速度','姿态与航向','导航跟踪','PX4 内部目标','姿态与角速度','飞行状态','任务过程','FAST-LIO 退化','方向约束','定位对比','EKF 融合','惯性传感器','悬停与摆动','控制响应','频谱与峰值','时频图','系留与绞盘','M65 小车','车顶跟随','降落','动力与分配'];
  const sections=[...new Set([...order.filter(g=>groups.has(g)),...groups])];
  const names=['实验概览',...sections,'自定义绘图'];
  const headings=reports.map((r,i)=>{
    const meta=r.meta;
    return '<div><h1>'+esc(tag(r,both?i:undefined)+meta.name.replace(/\.bag$/i,''))+'</h1><p>'+esc(meta.start)+' · 北京时间　'+fmt(r.duration,2)+' s　'+
      (meta.sections&&meta.sections.length<allSections.length?badge(summarySections(meta.sections)):'')+
      (meta.result?badge(meta.result,meta.result==='SUCCEEDED'?'good':'warn'):'')+(meta.replay||meta.run.startsWith('replay/')?badge('离线回放','warn'):'')+'</p></div>';
  }).join('');
  const zooms=reports.flatMap((r,i)=>r.ranges.filter(s=>['phase','mode','airborne','armed','hold','low'].includes(s.kind)).map(s=>({r,s,label:tag(r,both?i:undefined)+s.label+' · '+fmt(s.start,1)+' s'})));
  const events=reports.flatMap((r,i)=>r.events.map(e=>({r,e,label:tag(r,both?i:undefined)+e.label})));
  $('#report').innerHTML='<div class="toolbar"><button id="menu" class="iconbtn">'+icon('list')+'</button>'+
    '<div class="row"><select id="zoom" title="选择时间范围">'+opt('all','全程')+zooms.map((s,i)=>opt(i,s.label)).join('')+opt('manual','当前选区')+'</select>'+
    '<button class="iconbtn" id="reset" title="重置时间轴">'+icon('refresh')+'</button></div>'+
    '<div class="timeline"><canvas id="timeline" title="拖动框选时间"></canvas></div><div id="range"></div></div>'+
    '<div class="workspace"><aside>'+names.map((name,i)=>'<a href="#s'+i+'"><small>'+String(i).padStart(2,'0')+'</small>'+esc(name)+'</a>').join('')+'</aside>'+
    '<div id="doc"><section id="s0"><div class="heading"><div>'+headings+'</div><div class="actions">'+
    (!offline&&!both&&m.run?'<button id="edit-scope">'+icon('list')+'调整范围</button>':'')+
    (!offline&&!both&&m.run&&!m.run.startsWith('replay/')?'<button id="toggle">'+(m.solo?'自动补齐归档':'仅看 bag')+'</button>':'')+
    (!offline&&!both?'<button id="pair">'+icon('compare')+'对比</button>':'')+
    '<button id="metrics">'+icon('download')+'指标 CSV</button>'+
    (!offline?'<a class="button primary" download href="/api/export?ids='+ids.join(',')+'">'+icon('download')+'离线 HTML</a>':'')+
    '</div></div><div id="report-scope" hidden></div><div id="align" class="row"></div><div id="summary"></div>'+
    reports.map((r,i)=>faultReport(r,i,both)).join('')+
    reports.map((r,i)=>reportCoverage(r,both?i:undefined)+details(r,both?i:undefined)).join('')+
    (!offline&&!both&&m.choices.length?'<div class="box row"><strong>已匹配的 λ 回放</strong>'+m.choices.map(x=>'<button data-replay="'+esc(x.run)+'">'+esc(x.title)+'</button>').join('')+'</div>':'')+
    '<div class="box"><div class="row"><h3>事件时间轴</h3><span class="count">'+events.length+'</span><label class="push"><input type="checkbox" id="alerts">仅异常</label></div><div class="events"></div></div>'+
    '<details class="box" open><summary>跟踪误差 · 当前选区</summary><div id="tracking"></div></details></section>'+
    sections.map((name,i)=>'<section id="s'+(i+1)+'"><h2><span>'+String(i+1).padStart(2,'0')+'</span>'+esc(name)+'</h2>'+
      metricView(allMetrics.filter(x=>x.group===name),both)+'<div class="cards"></div></section>').join('')+
    '<section id="s'+(names.length-1)+'"><h2>自定义绘图</h2><div id="custom"></div></section></div></div>';
  const toc=$$('aside>a');
  function go(i){
    $('#s'+i).scrollIntoView({block:'start'});$('aside').classList.remove('open');
  }
  $('#menu').onclick=()=>$('aside').classList.toggle('open');
  toc.forEach((a,i)=>a.onclick=e=>{e.preventDefault();go(i);});
  const entries=$$('#doc section');
  let current=-1;
  window.onscroll=()=>{
    const top=$('.toolbar').getBoundingClientRect().bottom+42;
    const i=Math.max(0,entries.findLastIndex(e=>e.getBoundingClientRect().top<=top));
    if(i!==current){
      toc[current]?.classList.remove('active');toc[i].classList.add('active');current=i;
      if(toc[i].offsetTop<$('aside').scrollTop || toc[i].offsetTop>$('aside').scrollTop+$('aside').clientHeight-50)
        $('aside').scrollTop=Math.max(0,toc[i].offsetTop-140);
    }
  };
  $$('.fault-jump').forEach(btn=>btn.onclick=()=>{
    const r=reports[Number(btn.dataset.report)];
    v.focus(Number(btn.dataset.time)-r.offset);
    if(sections.length)go(Math.max(0,sections.indexOf('位置与速度'))+1);
  });
  const updateEvents=()=>{
    const container=$('.events');
    const filtered=events.filter(x=>!$('#alerts').checked||x.e.level!=='info').sort((a,b)=>a.e.t-a.r.offset-(b.e.t-b.r.offset));
    container.innerHTML=filtered.map(({label,r,e})=>'<button class="'+esc(e.level)+'"><time>'+fmt(e.t-r.offset)+' s</time>'+esc(label)+'</button>').join('')||'<p>没有对应事件</p>';
    $$('button',container).forEach((btn,i)=>btn.onclick=()=>{
      const {e,r}=filtered[i];v.focus(e.t-r.offset);
      const panel=sections.findIndex(x=>x===(/退化|低值/.test(e.label)?'FAST-LIO 退化':'位置与速度'));
      if(sections.length)go(Math.max(panel,0)+1);
    });
  };
  $('#alerts').onchange=updateEvents;updateEvents();
  if($('#edit-scope')){
    const box=$('#report-scope');
    $('#edit-scope').onclick=()=>{
      box.hidden=!box.hidden;
      if(!box.children.length)scopePanel(box,m.sections||allSections,keys=>{
        openRun(m.run,m.solo,keys.includes('lambda')?m.replay:'',keys);
      },m);
    };
  }
  if($('#toggle'))$('#toggle').onclick=()=>openRun(m.run,!m.solo,'',m.sections||allSections);
  if($('#pair'))$('#pair').onclick=()=>{selected=new Set([ids[0]]);location.hash='compare';};
  for(const b of $$('[data-replay]'))b.onclick=()=>openRun(m.run,false,b.dataset.replay,m.sections||allSections);
  $('#metrics').onclick=()=>{
    const rows=[['全程指标','名称','单位','A','B','B-A'],...allMetrics.map(x=>[x.group,x.label,x.unit,x.values[0],x.values[1],x.delta])];
    rows.push([],['选区统计','信号','单位','开始 s','结束 s','N','Mean','RMS','MAE','P95 abs','Max abs']);
    reports.forEach((r,i)=>{
      for(const [k,seq] of Object.entries(r.series)){
        if(r.nonTime.has(k)||k.startsWith('hold.ellipse.'))continue;
        rows.push([r.meta.run||r.meta.name,k,r.info[k].unit,...v.range,...stats(seq,v.range,r.offset)]);
      }
    });
    csv(rows,'Orange-metrics');
  };
  $('#reset').onclick=()=>v.reset();
  $('#zoom').onchange=e=>{
    const z=zooms[+e.target.value];
    if(z)v.setRange([z.s.start-z.r.offset,z.s.end-z.r.offset]);else v.reset();
  };
  alignment(v);
  const drawTimeline=timeline(v);
  function update(){
    const [start,end]=v.range;
    $('#range').textContent=fmt(start,2)+' – '+fmt(end,2)+' s';
    const k=zooms.findIndex(z=>Math.abs(z.s.start-z.r.offset-start)<1e-5&&Math.abs(z.s.end-z.r.offset-end)<1e-5);
    $('#zoom').value=start===v.full[0]&&end===v.full[1]?'all':k<0?'manual':String(k);
    drawTimeline();
    const tracking=[],refStats=new Map();
    $('#summary').innerHTML=reports.map((r,i)=>{
      const sample=k=>r.series[k]?stats(r.series[k],v.range,r.offset):[];
      const prefix=tag(r,both?i:undefined);
      const err=sample('err.xy');
      const lambda=r.series['lio.pose1'];
      let min=Infinity;
      if(lambda){
        const [a,b]=extent(lambda[0],v.range,r.offset);
        for(const y of lambda[1].subarray(a,b))if(Number.isFinite(y))min=Math.min(min,y);
      }
      const air=r.ranges.filter(s=>s.kind==='airborne');
      const airtime=air.reduce((s,x)=>s+Math.max(0,Math.min(end,x.end-r.offset)-Math.max(start,x.start-r.offset)),0);
      const data=[['选区时长',fmt(Math.max(0,Math.min(end,r.duration-r.offset)-Math.max(start,-r.offset)),2),'s'],['空中时长',air.length?fmt(airtime,2):'—','s'],...[
          ['最高速度',fmt(sample('px4.speed')[5],2),'m/s','velocity'],
          ['指令 XY 误差 P95',fmt(err[4]*1000,1),'mm','position'],
          ['联合 λ 最小值',fmt(min,2),'','lambda'],['最低电压',minimumVoltage(r,v.range),'V','power']
        ].filter(col=>!r.meta.sections||r.meta.sections.includes(col[3])),
        ['异常事件',r.events.filter(e=>e.level!=='info'&&e.t-r.offset>=start&&e.t-r.offset<=end).length,'条']];
      for(const suffix of ['x','y','z','vx','vy','vz','yaw','xy','xyz']){
        const key='err.'+suffix;if(!r.series[key])continue;
        const numbers=sample(key),unit=esc(r.info[key].unit);
        tracking.push([prefix+suffix.toUpperCase(),unit,...numbers.map(n=>fmt(n,5))]);
        if(!i)refStats.set(key,numbers);
        else if(refStats.has(key)&&reports[0].info[key].frame===r.info[key].frame&&numbers[0]&&refStats.get(key)[0]){
          const a=refStats.get(key);
          tracking.push(['Δ B − A · '+suffix.toUpperCase(),unit,'—',...numbers.slice(1).map((n,j)=>fmt(n-a[j+1],5))]);
        }
      }
      return '<div class="summary">'+data.map(([label,value,unit])=>'<div><small>'+prefix+label+'</small><strong>'+value+' <small>'+unit+'</small></strong></div>').join('')+'</div>';
    }).join('');
    $('#tracking').parentElement.hidden=!tracking.length&&reports.every(r=>
      r.meta.sections&&!r.meta.sections.some(k=>['position','velocity','attitude'].includes(k)));
    $('#tracking').innerHTML=tracking.length?table(['方向','单位','N','Mean','RMSE','MAE','P95 |e|','Max |e|'],tracking)+
      '<p>估计值减下发指令，按有效位逐轴统计。位置同时启用时速度指令含前馈，配对 ULog 中另列控制器目标。</p>':'<p>缺少可比较的下发目标与测量，保留已有曲线。</p>';
  }
  v.onrange=update;
  window.onresize=()=>{
    $('#report').style.setProperty('--bar',$('.toolbar').offsetHeight+'px');drawTimeline();
  };
  window.onresize();update();window.onscroll();
  $('#align').addEventListener('change',updateEvents);
  sections.forEach((g,i)=>{
    const maps=reports.map(r=>new Map(r.charts.filter(c=>c.group===g).map(c=>[c.title+'|'+c.kind,c])));
    const keys=new Set(maps.flatMap(map=>[...map.keys()]));
    for(const k of keys)v.add($('.cards',entries[i+1]),maps.map(map=>map.get(k)));
  });
  custom(v);
}
async function route(){
  const turn=++locationSeq;
  viewer?.destroy();viewer=null;
  window.onresize=window.onscroll=null;window.scrollTo(0,0);
  let [page,query]=(location.hash.slice(1)||'home').split('/');
  if(offline)page='review';
  const review=page==='review';
  $('#home').hidden=review;$('#report').hidden=!review;$('#welcome').hidden=page!=='home';
  $('#report').replaceChildren();
  $('#upload-scope').replaceChildren();
  uploadScope=page==='home'?scopePanel($('#upload-scope'),chosen,remember):null;
  $('#solo').onchange=()=>uploadScope?.clearCheck();
  for(const a of $$('nav a'))a.classList.toggle('active',a.hash==='#'+page);
  try{
    if(review){
      busy('读取分析结果',100);
      const ids=offline?[]:(query||'').split(',').filter(k=>/^[0-9a-f]{64}$/.test(k)).slice(0,2);
      const data=offline?await Promise.all(window.SNAPSHOT.map(async s=>{
        const stream=new Blob([bytes(s)]).stream().pipeThrough(new DecompressionStream('gzip'));
        return new Response(stream).json();
      })):await Promise.all(ids.map(id=>api('report/'+id)));
      if(turn!==locationSeq)return;
      if(!data.length)throw Error('没有可用的分析结果');
      reportView(data.map(decode),ids);
      document.title=data[0].meta.name+' · Orange Bag Review';
    }else{
      document.title='Orange Bag Review · 飞行日志分析';
      $('#records').innerHTML='<p>正在读取本机记录…</p>';
      const library=page==='home'||page==='library';
      const data=await api(library?'library':'history');
      const batch=page==='library'&&query?new Set(query.split(',').map(decodeURIComponent)):null;
      if(turn===locationSeq)catalogView(page,library?data.items:data,data.online,batch);
    }
  }catch(e){
    console.error(e);toast(e.message);
    if(review)$('#report').innerHTML='<div class="wrap box"><h2>未能打开分析</h2><p>'+esc(e.message)+'</p></div>';
    else $('#records').textContent=e.message;
  }finally{if(turn===locationSeq)busy();}
}
document.addEventListener('fullscreenchange',()=>setTimeout(()=>window.dispatchEvent(new Event('resize')),50));
if(offline){
  $('nav').hidden=true;$('.online span').textContent='离线报告';$('.brand').removeAttribute('href');
}else window.addEventListener('hashchange',route);
route();
