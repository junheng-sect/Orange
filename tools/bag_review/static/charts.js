'use strict';
const $ = (s, parent=document) => parent.querySelector(s);
const $$ = (s, parent=document) => [...parent.querySelectorAll(s)];
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const icon = name => '<svg aria-hidden="true"><use href="#'+name+'"/></svg>';
const fmt = (v, d=3) => !Number.isFinite(v) ? '—' : (v && Math.abs(v)<.001 ? v.toExponential(2) : String(+v.toFixed(d)));
const clamp = (v, a, b) => Math.max(a, Math.min(b,v));
const opt = (key, text) => '<option value="'+esc(key)+'">'+esc(text)+'</option>';
const palette = ['#2374c4','#ed6824','#078b75','#8c5ec7','#ce4277','#88742b','#5888a0','#cb3e3e','#46883d'];
const isTime = c => c.kind==='time'||c.kind==='heatmap';
const isSpace = c => c.kind==='xy'||c.kind==='xyz';
const modeColor = s => s.kind==='low'?'#e04839':s.label==='OFFBOARD'?'#279ac7':s.label==='POSCTL'?'#27a981':'#9074c6';
function bytes(s) {
  const raw=atob(s), buf=new Uint8Array(raw.length);
  for(let i=0;i<raw.length;i++) buf[i]=raw.charCodeAt(i);
  return buf;
}
function decode(r){
  const store={};
  for(const [k,s] of Object.entries(r.arrays)) store[k]=new Float64Array(bytes(s).buffer);
  delete r.arrays;
  for(const [k,refs] of Object.entries(r.series)) r.series[k]=refs.map(id=>store[id]);
  r.offset=0;
  r.nonTime=new Set(r.charts.filter(c=>['spectrum','response'].includes(c.kind)).flatMap(c=>c.keys));
  return r;
}
function lower(arr,x,right=false){
  let i=0,j=arr.length;
  while(i<j){const m=(i+j)>>>1;if(arr[m]<x||(right&&arr[m]===x))i=m+1;else j=m;}
  return i;
}
const periods=new WeakMap();
function period(t){
  if(!periods.has(t)){
    const dt=[];
    for(let i=1;i<t.length;i++) if(t[i]>t[i-1]) dt.push(t[i]-t[i-1]);
    dt.sort((a,b)=>a-b);
    periods.set(t,dt[dt.length>>1]||Infinity);
  }
  return periods.get(t);
}
function near([t,y],x){
  let i=lower(t,x);
  if(i>0 && (i===t.length || x-t[i-1]<t[i]-x))i--;
  return Math.abs(t[i]-x)<=period(t)*1.5 ? y[i] : NaN;
}
function extent(t,range,shift=0){
  return [lower(t,range[0]+shift),lower(t,range[1]+shift,true)];
}
function stats([t,y],range,offset){
  const [a,b]=extent(t,range,offset);
  let sum=0,sq=0,abs=0,vals=[];
  for(let i=a;i<b;i++){
    const v=y[i];if(!Number.isFinite(v))continue;
    sum+=v;sq+=v*v;abs+=Math.abs(v);vals.push(Math.abs(v));
  }
  const n=vals.length;if(!n)return [0,NaN,NaN,NaN,NaN,NaN];
  vals.sort((a,b)=>a-b);
  const pos=(n-1)*.95, lo=Math.floor(pos);
  return [n,sum/n,Math.sqrt(sq/n),abs/n,vals[lo]+(vals[Math.ceil(pos)]-vals[lo])*(pos-lo),vals[n-1]];
}
// First/min/max/last in each bucket, preserving NaNs, state transitions and large gaps.
function points([t,y],range,offset,step){
  const [a,b]=extent(t,range,offset);
  const x=[],v=[], gap=3*period(t);
  const size=Math.max(1,Math.ceil((b-a)/600));
  const add=i=>{x.push(t[i]-offset);v.push(Number.isFinite(y[i])?y[i]:null);};
  for(let i=a;i<b;){
    if(i>a && t[i]-t[i-1]>gap){x.push(t[i]-offset);v.push(null);}
    if(!Number.isFinite(y[i])){add(i++);continue;}
    let j=i+1,min=i,max=i;
    while(j<b && j<i+size && Number.isFinite(y[j]) && t[j]-t[j-1]<=gap && (!step||y[j]===y[i])){
      if(y[j]<y[min])min=j;if(y[j]>y[max])max=j;j++;
    }
    if(j-i===1)add(i);
    else [...new Set([i,min,max,j-1])].sort((a,b)=>a-b).forEach(add);
    i=j;
  }
  return {x,y:v};
}
function saveFile(name,content,type){
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob(content,{type}));a.download=name;a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),10000);
}
function csv(rows,name){
  function cell(v){
    if(typeof v==='number')return Number.isFinite(v)?String(v):'';
    const text=String(v??'');
    return '"'+(/^[\s]*[+=@-]/.test(text)?"'":"")+text.replaceAll('"','""')+'"';
  }
  saveFile(name+'.csv',['\uFEFF',...rows.map(row=>row.map(cell).join(',')+'\r\n')],'text/csv');
}
function seriesKeys(r,c){
  const keys=[...new Set(c.keys.flat())];
  if(c.kind==='time'){
    for(const k of keys.slice()){
      if(k.startsWith('sp.')){
        const err='err.'+k.slice(3);
        if(r.series[err]&&!keys.includes(err))keys.push(err);
      }
    }
  }
  return keys.filter(k=>!k.startsWith('hold.ellipse.'));
}
function axisTitle(text){return {text:esc(text),font:{color:'#607184',size:11}};}
function trajectory(r,c,range,color,prefix){
  const traces=[],xyz=c.kind==='xyz';
  c.keys.forEach((keys,idx)=>{
    const [t]=r.series[keys[0]], ellipse=keys[0].startsWith('hold.ellipse.');
    let [a,b]=extent(t,range,r.offset);
    if(ellipse && a<b){a=0;b=t.length;}
    const dim=keys.map(k=>r.series[k][1]);
    const useColor=idx===0 && color!=='plain';
    const label=prefix+r.info[keys[0]].label.replace(/\s*X$/i,'');
    const zkey=color==='time'?null:r.series[color];
    const axes=dim.map(()=>[]),colors=[],times=[];
    const stride=Math.max(1,Math.ceil((b-a)/6000));
    let last=null;
    for(let i=a;i<b;i+=stride){
      if(!dim.every(v=>Number.isFinite(v[i])) || (last!==null&&t[i]-last>3*stride*period(t))){
        axes.forEach(arr=>arr.push(null));times.push(null);colors.push(null);
        if(!dim.every(v=>Number.isFinite(v[i])))continue;
      }
      dim.forEach((v,j)=>axes[j].push(v[i]));
      last=t[i];times.push(t[i]-r.offset);
      const w=zkey?near(zkey,t[i]):t[i]-r.offset;colors.push(Number.isFinite(w)?w:null);
    }
    const trace={type:xyz?'scatter3d':'scatter',x:axes[0],y:axes[1],customdata:times,name:esc(label),
      mode:useColor?'lines+markers':(axes[0].length===1?'markers':'lines'),
      line:{width:xyz?4:2,color:palette[idx],dash:idx%2?'dash':'solid'},
      hovertemplate:'%{customdata:.3f} s<br>X %{x:.3f} · Y %{y:.3f}'+(xyz?' · Z %{z:.3f}':'')+'<extra>%{fullData.name}</extra>'};
    if(keys[0].startsWith('goal.')){
      trace.mode='markers';trace.marker={symbol:'diamond',size:xyz?5:10,color:'#f56b22'};
    }
    if(ellipse){delete trace.customdata;trace.hovertemplate='95% 椭圆 · X %{x:.2f} · Y %{y:.2f} mm<extra></extra>';}
    if(xyz)trace.z=axes[2];
    if(useColor) trace.marker={size:xyz?2.8:4,color:colors,colorscale:'Viridis',showscale:true,
      colorbar:{thickness:10,len:.8,title:{text:esc(r.info[color]?.unit|| (color==='time'?'s':'λ'))}}};
    traces.push(trace);
    if(idx===0 && !keys[0].startsWith('hold.')){
      const first=times.findIndex(Number.isFinite), lastIndex=times.findLastIndex(Number.isFinite);
      for(const [n,name,shade] of [[first,'起点','#119376'],[lastIndex,'终点','#df5421']]){
        if(n<0)continue;
        traces.push({type:trace.type,mode:'markers',name:prefix+name,x:[trace.x[n]],y:[trace.y[n]],
          ...(xyz?{z:[trace.z[n]]}:{}),customdata:[times[n]],marker:{color:shade,size:xyz?6:10,line:{color:'white',width:1.5}}});
      }
    }
  });
  return traces;
}

class Charts {
  constructor(reports){
    this.reports=reports;
    this.visible=new Set();
    this.cards=new Map();
    this.observer=new IntersectionObserver(entries=>{
      for(const entry of entries){
        const el=entry.target;
        if(entry.isIntersecting){this.visible.add(el);this.draw(el);}
        else if(this.visible.delete(el))this.purge(el);
      }
    },{rootMargin:'500px 0px'});
    this.split=false;
    this.reset();
  }
  reset(){
    this.full=[Math.min(...this.reports.map(r=>-r.offset)),Math.max(.01,...this.reports.map(r=>r.duration-r.offset))];
    this.setRange(this.full);
  }
  setRange(range){
    const lo=Math.max(this.full[0],range[0]), hi=Math.min(this.full[1],range[1]);
    if(!(hi-lo>.0001))return;
    this.range=[lo,hi];
    this.onrange?.();
    for(const el of this.visible)this.draw(el);
  }
  focus(time){
    const w=Math.min(5,(this.full[1]-this.full[0])/8);
    this.setRange([time-w,time+w]);
  }
  purge(el){
    for(const plot of $$('.plot',el))if(plot.data)Plotly.purge(plot);
    $('.plotarea',el).replaceChildren();
  }
  destroy(){
    this.observer.disconnect();
    for(const el of this.visible)this.purge(el);
    this.cards.clear();this.visible.clear();
  }
  add(parent,charts){
    const c=charts.find(Boolean),space=isSpace(c);
    const el=document.createElement('article');
    el.className='card'+(space?' spatial':'');
    const canColor=space&&!c.keys[0][0].startsWith('hold.');
    const colors=[['plain','轨迹线'],['time','时间'],['px4.speed','飞行速度'],['err.xy','XY 误差'],['lio.pose1','联合 λmin']]
      .filter(([k])=>['time','plain'].includes(k)||this.reports.every(r=>r.series[k]));
    const title=c.title;
    el.innerHTML='<div class="card-head"><h3>'+esc(title)+'</h3><div class="row">'+
      (canColor?'<select class="paint" title="轨迹着色">'+colors.map(x=>opt(...x)).join('')+'</select>':'')+
      (c.title.includes('联合特征谱')?'<input type="number" class="threshold" placeholder="参考线" style="width:93px" title="联合 λ 参考线">':'')+
      '<button class="iconbtn export-csv">CSV</button><button class="iconbtn png">PNG</button><button class="iconbtn expand" title="全屏">'+icon('expand')+'</button></div></div>'+
      [...new Set(charts.map(v=>v?.note).filter(Boolean))].map(x=>'<p>'+esc(x)+'</p>').join('')+
      '<div class="plotarea"></div><div class="readout"></div><details class="stat"><summary>信号来源与区间统计</summary><div></div></details>';
    if($('.paint',el))$('.paint',el).value=c.colors?.[0]&&colors.some(x=>x[0]===c.colors[0])?c.colors[0]:'plain';
    for(const inp of $$('select,input',el))inp.onchange=()=>this.draw(el);
    $('.expand',el).onclick=async()=>{
      if(document.fullscreenElement)await document.exitFullscreen();else await el.requestFullscreen();
    };
    $('.png',el).onclick=async()=>{
      for(const [i,plot] of $$('.plot',el).entries()){
        if(plot.data)await Plotly.downloadImage(plot,{format:'png',scale:2,filename:title+(i?'_B':'')});
      }
    };
    $('.export-csv',el).onclick=()=>this.exportCSV(charts,title);
    $('.stat',el).ontoggle=()=>this.table(el);
    parent.append(el);
    this.cards.set(el,charts);
    this.observer.observe(el);
    return el;
  }
  exportCSV(charts,title){
    const rows=[['实验','信号','来源','单位','横轴','对齐后横坐标','原始横坐标','值','频率 Hz']];
    charts.forEach((c,i)=>{
      if(!c)return;
      const r=this.reports[i],id=r.meta.run||r.meta.name;
      if(c.kind==='heatmap'){
        c.t.forEach((x,j)=>{
          if(x-r.offset<this.range[0]||x-r.offset>this.range[1])return;
          c.f.forEach((f,k)=>rows.push([id,c.title,'',c.unit,'s',x-r.offset,x,c.z[k][j],f]));
        });
      }
      for(const key of seriesKeys(r,c)){
        const meta=r.info[key],[t,y]=r.series[key],raw=r.nonTime.has(key);
        const [a,b]=raw?[0,t.length]:extent(t,this.range,r.offset);
        for(let j=a;j<b;j++)rows.push([id,key,meta.source,meta.unit,c.xlabel||'s',raw?t[j]:t[j]-r.offset,t[j],y[j],'']);
      }
    });
    csv(rows,title);
  }
  table(el){
    if(!$('.stat',el).open)return;
    let rows='';
    this.cards.get(el)?.forEach((c,i)=>{
      if(!c)return;
      const r=this.reports[i];
      for(const k of seriesKeys(r,c)){
        const m=r.info[k],prefix=this.reports.length>1?'AB'[i]+' · ':'';
        const numbers=r.nonTime.has(k)?[]:stats(r.series[k],this.range,r.offset);
        rows+='<tr><td>'+esc(prefix+m.label+' '+m.unit)+'<br><small>'+esc(m.frame+' '+m.source)+'</small></td>'+
          numbers.map(x=>'<td>'+fmt(x,5)+'</td>').join('')+'</tr>';
      }
    });
    $('.stat div',el).innerHTML=rows?'<div class="tablebox"><table><thead><tr><th>信号 / 来源</th><th>N</th><th>均值</th><th>RMS</th><th>绝对均值</th><th>绝对 P95</th><th>最大绝对值</th></tr></thead><tbody>'+rows+'</tbody></table></div>':'时频数据可通过 CSV 查看';
  }
  cursor(x){
    for(const el of this.visible){
      const text=[];
      this.cards.get(el).forEach((c,i)=>{
        if(c?.kind!=='time'||x===null)return;
        const r=this.reports[i];
        for(const k of c.keys)text.push((this.reports.length===2?'AB'[i]+' ':'')+r.info[k].label+' '+fmt(near(r.series[k],x+r.offset),4));
      });
      $('.readout',el).textContent=text.length?fmt(x)+' s  ·  '+text.join('   /   '):'';
      for(const plot of $$('.plot',el)){
        const line=$('.cursor',plot);
        if(line){
          line.style.display=x===null?'none':'block';
          const a=plot._fullLayout?.xaxis;
          if(a && x!==null)line.style.left=a._offset+a.l2p(x)+'px';
        }
      }
    }
  }
  draw(el){
    const charts=this.cards.get(el);if(!charts)return;
    const c=charts.find(Boolean), area=$('.plotarea',el);
    const split=charts.length>1&&(this.split||c.kind==='heatmap'||isSpace(c));
    this.purge(el);
    area.classList.toggle('split',split);
    const batches=split?charts.map((_,i)=>[i]):[charts.map((_,i)=>i)];
    for(const indices of batches){
      const plot=document.createElement('div');plot.className='plot';area.append(plot);
      if(!indices.some(i=>charts[i])){plot.textContent='本次实验缺少该图数据';continue;}
      this.render(el,plot,charts,indices).catch(e=>{plot.textContent='绘图失败 · '+e.message;console.error(e);});
    }
    this.table(el);
  }
  async render(el,plot,charts,indices){
    const c=charts[indices.find(i=>charts[i])],space=isSpace(c),timed=isTime(c);
    const traces=[],shapes=[],units=[];
    const range=[...this.range];
    const axis={gridcolor:'#eaf0f4',zerolinecolor:'#c8d4df',tickfont:{size:11},automargin:true};
    const layout={font:{family:'system-ui, sans-serif',size:12,color:'#445767'},margin:{t:28,b:44,l:57,r:23},
      showlegend:true,legend:{orientation:'h',x:0,y:1.03,yanchor:'bottom',font:{size:11}},
      xaxis:{...axis,title:axisTitle(c.xlabel||(space?'X ('+c.unit+')':'相对时间 (s)'))},
      yaxis:{...axis,title:axisTitle(space?'Y ('+c.unit+')':c.unit)},
      shapes,hovermode:timed?'x unified':'closest',dragmode:timed?'zoom':space?'pan':'zoom'};
    if(c.kind==='xy')Object.assign(layout.yaxis,{scaleanchor:'x',scaleratio:1});
    if(c.kind==='xyz')layout.dragmode='orbit';
    if(c.kind==='xyz')layout.scene={aspectmode:'data',xaxis:{title:axisTitle('X (m)')},yaxis:{title:axisTitle('Y (m)')},zaxis:{title:axisTitle('Z (m)')}};
    if(timed)layout.xaxis.range=range;
    for(const i of indices){
      const r=this.reports[i],d=charts[i];if(!d)continue;
      const prefix=charts.length>1?'AB'[i]+' · ':'';
      if(space){
        traces.push(...trajectory(r,d,range,$('.paint',el)?.value||'plain',prefix));
      }else if(d.kind==='heatmap'){
        traces.push({type:'heatmap',x:d.t.map(x=>x-r.offset),y:d.f,z:d.z,colorscale:'Viridis',name:prefix+d.title,
          colorbar:{thickness:10,title:axisTitle(d.unit)}});
        layout.yaxis.title=axisTitle('频率 (Hz)');
        if(prefix)layout.title=axisTitle(prefix+d.title);
      }else{
        d.keys.forEach((key,j)=>{
          const m=r.info[key],seq=r.series[key];
          if(!units.includes(m.unit))units.push(m.unit);
          const unitIdx=units.indexOf(m.unit);
          const xy=timed?points(seq,range,r.offset,m.step):{x:seq[0],y:seq[1]};
          const hidden=el.hiddenKeys?.has(i+'|'+key);
          traces.push({...xy,name:esc(prefix+m.label),type:'scatter',mode:xy.x.length<3||key.startsWith('phase.')?'lines+markers':'lines',meta:i+'|'+key,
            visible:hidden?'legendonly':true,yaxis:unitIdx===1?'y2':'y',
            line:{color:palette[j%palette.length],width:1.7,shape:m.step?'hv':'linear',dash:i?'dash':'solid'},
            hovertemplate:'%{y:.5g} '+esc(m.unit)+'<extra>%{fullData.name}</extra>'});
        });
      }
      if(timed){
        for(const s of r.ranges){
          if(!['mode','low'].includes(s.kind)||s.end-r.offset<range[0]||s.start-r.offset>range[1])continue;
          shapes.push({type:'rect',xref:'x',yref:'paper',x0:s.start-r.offset,x1:s.end-r.offset,y0:0,y1:1,
            fillcolor:modeColor(s),opacity:s.kind==='low'?.12:.055,layer:'below',line:{width:0}});
        }
        for(const s of r.ranges.filter(s=>s.kind==='phase').slice(0,40)){
          shapes.push({type:'line',xref:'x',yref:'paper',x0:s.start-r.offset,x1:s.start-r.offset,y0:0,y1:1,
            line:{width:1,dash:'dot',color:'#899bad77'},layer:'below'});
        }
      }
    }
    if(units.length>1)layout.yaxis2={...axis,side:'right',overlaying:'y',showgrid:false,title:axisTitle(units[1])};
    const threshold=$('.threshold',el)?.value;
    if(threshold)shapes.push({type:'line',xref:'paper',yref:'y',x0:0,x1:1,y0:+threshold,y1:+threshold,line:{color:'#bf461a',dash:'dash'}});
    await Plotly.newPlot(plot,traces,layout,{responsive:true,displaylogo:false,displayModeBar:false,doubleClick:false,scrollZoom:false});
    if(!plot.isConnected)return;
    if(timed){
      const line=document.createElement('div');line.className='cursor';plot.append(line);
      plot.on('plotly_hover',e=>this.cursor(e.points[0].x));
      plot.on('plotly_unhover',()=>this.cursor(null));
      plot.on('plotly_relayout',e=>{
        const next=e['xaxis.range']||[e['xaxis.range[0]'],e['xaxis.range[1]']];
        if(e['xaxis.autorange'])this.reset();
        else if(next.every(Number.isFinite))this.setRange(next);
      });
      plot.ondblclick=()=>this.reset();
    }
    if(space)plot.on('plotly_click',e=>{const t=e.points[0].customdata;if(Number.isFinite(t))this.focus(t);});
    plot.on('plotly_restyle',()=>{
      el.hiddenKeys=new Set($$('.plot',el).flatMap(p=>p.data?.filter(x=>x.visible==='legendonly').map(x=>x.meta)??[]));
    });
  }
}
