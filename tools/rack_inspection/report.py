"""无需网络的逐面图、坐标清单和覆盖表。"""
import base64
import csv
from functools import lru_cache
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BLUE = '#1864C8'
INK = '#132F46'
FOG = '#557086'
BASE = '#F2F6F8'
MISSING = '#C62A46'
BORDER = '#CAD7DD'
MEAS = '#39566D'
MARK = '#136BA2'
FONT = 'NotoSansCJK-Regular.ttc'
BOLD = 'NotoSansCJK-Bold.ttc'


@lru_cache(None)
def font(size, bold=False):
    return ImageFont.truetype(BOLD if bold else FONT, size, index=2)


def write(out, name, data, cols):
    with (out/name).open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(cols.values())
        for row in data:
            vals = [row.get(k, '') for k in cols]
            writer.writerow([round(v, 9) if isinstance(v, float) else v for v in vals])


def cloud(face, sample):
    a, b, c, d = face['extent']
    u, v, z = sample['u'], sample['v'], sample['z']
    w, h = 3600, round(3600*(d-c)/(b-a))
    x = np.clip(((b-u)*w/(b-a)).astype(int), 0, w-1)
    y = np.clip(((d-z)*h/(d-c)).astype(int), 0, h-1)
    # 可读范围内只取前排切片。小尺度反映单点分布，不对稀疏区域补点。
    depth = np.abs(v - sample['front'])
    img = np.zeros((h, w), 'uint8')
    keep = depth < .32
    img[y[keep], x[keep]] = 1
    keep = depth < .13
    img[y[keep], x[keep]] = 2
    from scipy.ndimage import maximum_filter
    raster = maximum_filter(img, 3)
    out = Image.fromarray(raster, mode='P')
    out.putpalette([251,253,254, 194,212,222, 139,169,189])
    return out


def totals(face, mode):
    points = face['old'] if mode=='baseline' else face['points']
    slots = face['slots']
    total = sum(s['area'] for s in slots)
    missed = sum(s[mode+'_missing_m2'] for s in slots)
    stations = len(set(p['station'] for p in points))
    return dict(face=face['id'], name=face['title'],
                mode={'coverage':'V3 简化版' if face.get('omitted') else '按库位设计 V3',
                      'baseline':'原间距外推'}[mode],
                bays=len(face['bays']),slots=len(slots),points=len(points),stations=stations,
                changes=sum(a['station'] != b['station'] for a,b in zip(points, points[1:])),
                blocked=sum(min(p['beam_gap'],p['post_gap'])==0 for p in points),
                minpost=min((p['post_gap'] for p in points), default=''),
                minbeam=min((p['beam_gap'] for p in points), default=''),
                area=total, missing=missed, rate=100*(1-missed/total),
                full=sum(1 for s in slots if s[mode+'_missing_m2']==0),
                grid=sum(s['grid_n'] for s in slots),
                gridmiss=sum(s[mode+'_grid_missing'] for s in slots),
                samples=sum(s['samples'] for s in slots), seen=sum(s[mode+'_seen'] for s in slots),
                outside=sum(s[mode+'_out'] for s in slots), obscured=sum(s[mode+'_blocked'] for s in slots))


def csvs(out, data, checks):
    faces = data['faces']
    rows, measurements, positions, old, inventory = [], [], [], [], []
    for face in faces:
        for mode in ['baseline','coverage']:
            rows.append(totals(face, mode))
        for i, bay in enumerate(face['bays'],1):
            for what, objects in [('柱',bay['posts']),('梁',bay['beams'])]:
                for j, bounds in enumerate(objects):
                    l,r,b,t = bounds
                    measurements.append(dict(face=face['id'],bay=i,what=what,
                        idx=('端墙侧','入口侧')[j] if what=='柱' else j+1,
                        a=l,b=r,c=b,d=t,w=r-l,h=t-b,ground=bay['floor'],v=bay['v'],top=bay['top'],
                        echo=bay['echo_top'], pitch=bay['top_pitch'],
                        confirm='与单图对应梁复核一致' if what=='梁' and any(
                            q['beam']==j+1 for q in bay.get('corroborated', [])) else '',
                        quality=bay['post_bands'][j] if what=='柱' else bay['beam_support'][j]))
        for key, target in [('points',positions),('old',old)]:
            for p in face[key]:
                a,b,c,d = p['box']
                target.append(dict(p, map_id=data['map_id'],face=face['id'],
                                   row='底层' if p.get('is_bottom') else '顶层' if p.get('is_top') else '中层',
                                   usage='停车拍摄，不用于换站' if p.get('is_bottom') or p.get('is_top') else '停车拍摄',
                                   a=a,b=b,c=c,d=d))
        for s in face['slots']:
            a,b,c,d=s['box']
            inventory.append(dict(s,face=face['id'],a=a,b=b,c=c,d=d,width=b-a,height=d-c))
    write(out,'新旧对比.csv', rows, dict(face='架面',name='位置',mode='方案',bays='跨',slots='开口数',
        points='航点',stations='车站',changes='架面内换站次数',blocked='光轴落在梁柱点数',
        minpost='光轴最小柱边距_m',minbeam='光轴最小梁边距_m',area='开口总面积_m2',missing='盲区_m2',
        rate='开口覆盖率_pct',full='完整覆盖开口数',grid='复核网格点数',gridmiss='漏拍网格点数',
        samples='前排回波数',seen='投影命中且未被梁柱挡住',outside='实际深度超画幅',obscured='经梁柱遮挡候选'))
    write(out,'梁柱测量.csv',measurements,dict(face='架面',bay='跨号',what='构件',idx='侧或梁序',
        a='u_min_m',b='u_max_m',c='z_min_m',d='z_max_m',w='宽度_m',h='高度_m',ground='地面Z_m',
        v='前架面v_m',top='顶格规划上界Z_m',echo='连续回波上沿Z_m',pitch='排内参考层距_m',confirm='配准复核',quality='柱有效高度带数或梁横向支持比例'))
    write(out, '排除区域.csv', [dict(face=f['id'], id=s['id'], reason=s['reason'],
          a=s['box'][0], b=s['box'][1], c=s['box'][2], d=s['box'][3])
          for f in faces for s in f['excluded'] + f.get('omitted', [])],
          dict(face='架面',id='原库位',a='u_min_m',b='u_max_m',c='Z_min_m',d='Z_max_m',reason='说明'))
    write(out, '换站明细.csv',
          [dict(link, face=f['id'], step=i) for f in faces for i,link in enumerate(f['transfers'], 1)],
          dict(face='架面', step='换站顺序', start='出发车站', end='到达车站', leave='离站前中层点',
               enter='进站后中层点', z_from='离站控制点map_Z_m', z_to='进站控制点map_Z_m'))
    col = dict(map_id='地图',face='架面',order='架面顺序',station='车站',id='航点',slot='库位',
        x='map_X_m',y='map_Y_m',z='map_Z_m',yaw_deg='yaw_deg',car_x='车map_X_m',car_y='车map_Y_m',
        car_yaw_deg='车yaw_deg',u='光轴u_m',h='光轴Z_m',lens_v='光心v_m',distance='光心架距_m',
        a='画幅u_min_m',b='画幅u_max_m',c='画幅Z_min_m',d='画幅Z_max_m',post_gap='柱边距_m',beam_gap='梁边距_m')
    write(out,'航点坐标.csv',positions,dict(col, row='所在层',ground='局部地面map_Z_m',agl='控制点离地_m',
                                        usage='设计用途'))
    write(out,'固定间距对照.csv',old,col)
    write(out,'库位明细.csv',inventory,dict(face='架面',id='库位',bay='入口起跨号',level='自下而上层号',
        a='u_min_m',b='u_max_m',c='Z_min_m',d='Z_max_m',width='净宽_m',height='净高_m',v='前架面v_m',
        area='面积_m2',cols='列数',rows='行数',coverage='设计覆盖率_pct',baseline='固定覆盖率_pct',
        coverage_overlap='重复覆盖面积_pct',coverage_missing_m2='设计盲区_m2',
        baseline_missing_m2='固定盲区_m2',grid_n='复核采样数',coverage_grid_missing='设计漏采样数',
        baseline_grid_missing='固定漏采样数',
        samples='前排回波',coverage_seen='设计命中',coverage_out='设计超画幅',coverage_blocked='梁柱遮挡候选',
        baseline_seen='固定命中',reason='边界备注'))
    write(out,'盲区明细.csv',checks['gaps'],dict(slot='库位',mode='all设计_old固定',u_min='u_min_m',
        u_max='u_max_m',z_min='Z_min_m',z_max='Z_max_m',width_m='宽_m',height_m='高_m',area_m2='面积_m2',reason='原因'))
    write(out,'未入镜回波.csv',checks['misses'],dict(slot='库位',u='u_m',v='v_m',z='Z_m',
        depth_offset_m='相对架面深度_m',reason='原因'))
    (out/'summary.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2), encoding='utf8')
    return rows


def figure(out, data, clouds, mode):
    # 一张图中始终使用相同的端墙方向和高度基准。
    W, H = 3600, 1140
    img = Image.new('RGB',(W, 232+H*len(data['faces'])+60),BASE)
    draw = ImageDraw.Draw(img)
    def label(x,y,s,size=26,color=INK,bold=False,anchor='lm'):
        draw.text((x,y),str(s),font=font(size,bold),fill=color,anchor=anchor)
    title = {'points':'航点与梁柱','coverage':'设计画幅与重叠'}[mode]
    simple = data.get('simplified', False)
    version = 'V3 简化版' if simple else 'V3'
    label(92,69,data['title'].split(' · ')[0]+'    /    '+title+'   '+version,55,INK,True)
    label(W-92,69,data['map_id']+'    ·    '+data['sha256'][:12],30,FOG,False,'rm')
    label(94,155,'入口在左，端墙在右    ·    跨号从入口起算    ·    纵轴为联合 map 高度（m）',32)
    if mode=='points':
        legend=[(BLUE,'拍摄点'),(MEAS,'实测梁柱'),('#DDE6ED','排除区')]
    else:
        legend=[('#99D9DF','单张覆盖'),('#319C9C','多张重叠'),('#FA9CA8','未覆盖'),
                (MARK,'画幅边界'),(MISSING,'未入镜回波')]
    x=1750
    for color, text in legend:
        draw.rounded_rectangle((x,139,x+32,171),7,fill=color)
        label(x+46,155,text,29)
        x+=len(text)*31+106
    for index, face in enumerate(data['faces']):
        y0=222+index*H
        draw.rounded_rectangle((55,y0,W-55,y0+H-34),28,fill='white',outline=BORDER,width=2)
        label(96,y0+60,face['id']+'     '+face['title'],37,INK,True)
        stats=totals(face,'coverage')
        note=f"{stats['bays']} 跨     {stats['slots']} 格     {stats['stations']} 站     {stats['points']} 点"
        if mode=='points':
            note += f"      最小柱边距 {stats['minpost']*100:.1f} cm      最小梁边距 {stats['minbeam']*100:.1f} cm"
        else:
            note+=f"      覆盖 {stats['rate']:.2f}%      缺口 {stats['missing']:.2f} m²"
        label(W-105,y0+60,note,29,INK,False,'rm')
        a,b,c,d=face['extent']
        w,h,ox,oy=W-290,873,164,y0+156
        def X(u): return int(round(ox+(b-u)*w/(b-a)))
        def Y(z): return int(round(oy+(d-z)*h/(d-c)))
        def rectangle(box):
            l,r,lo,hi=box
            return (X(r),Y(hi),X(l),Y(lo))
        if mode=='points':
            img.paste(clouds[index].convert('RGB').resize((w,h),Image.Resampling.LANCZOS),(ox,oy))
        else:
            plot=Image.new('RGB',(w,h),'#F2F6F8')
            for slot in face['slots']:
                l,r,lo,hi=slot['box']
                box=rectangle(slot['box'])
                width,height=box[2]-box[0],box[3]-box[1]
                yy,xx=np.ogrid[0:height,0:width]
                u=r-(xx+.5)*(r-l)/width
                z=hi-(yy+.5)*(hi-lo)/height
                count=np.zeros((height,width),dtype='uint8')
                for p in face['points']:
                    if p['slot']!=slot['id']:
                        continue
                    x0,x1,y1,y2=p['box']
                    count+=((u>=x0)&(u<=x1)&(z>=y1)&(z<=y2))
                colors=np.array([[255,203,210],[153,217,223],[49,156,156],[13,113,116]],'uint8')
                plot.paste(Image.fromarray(colors[np.minimum(count,3)]),(box[0]-ox,box[1]-oy))
            img.paste(plot,(ox,oy))
        for j in range(0, int(d)+1):
            label(ox-22,Y(j),j,22,FOG,False,'rm')
            for x in range(ox,ox+w,24):
                draw.line((x,Y(j),x+4,Y(j)),fill='#ABC2D0')
        for j,bay in enumerate(face['bays'],1):
            u=(bay['posts'][0][1]+bay['posts'][1][0])/2
            label(X(u),oy-27,f'B{j:02}',25,MEAS,True,'mm')
        for box in face['posts']+face['beams']:
            draw.rectangle(rectangle(box),fill=MEAS)
        if mode!='points':
            for p in face['points']:
                draw.rectangle(rectangle(p['box']),outline=MARK,width=1)
                x,y=X(p['u']),Y(p['h'])
                draw.ellipse((x-4,y-4,x+4,y+4),fill=BLUE,outline='white')
            for box in face['gaps']['all']:
                draw.rectangle(rectangle(box),outline=MISSING,width=2)
            if mode=='coverage':
                for u,z in face['misses']:
                    x,y=X(u),Y(z)
                    draw.ellipse((x-2,y-2,x+2,y+2),fill=MISSING)
        else:
            for p in face['points']:
                x,y=X(p['u']),Y(p['h'])
                draw.rounded_rectangle((x-25,y-16,x+25,y+16),10,fill=BLUE,outline='white',width=2)
                label(x,y-1,p['order'],18,'white',True,'mm')
        for item in face['excluded']:
            l,t,r,q=rectangle(item['box'])
            draw.rectangle((l,t,r,q),fill='#E4EBF0',outline=FOG,width=2)
            label((l+r)/2,(t+q)/2,'不设航点',30,FOG,True,'mm')
        for j in range(int(np.ceil(a)),int(np.floor(b))+1):
            label(X(j),oy+h+24,j,21,FOG,False,'mm')
        label(98,oy+h+24,'u / m',21,FOG)
    tail={'points':'数字为各架面拍摄顺序。蓝点表示光轴落点，底层仅停车拍摄。灰色开口不计入覆盖。此图仅用于设计，未作飞行放行。',
          'coverage':'底色统计每格自有画幅并集。红点表示真实深度超出画幅或射线受梁柱遮挡的回波候选。灰色开口不计入覆盖。'}[mode]
    if simple:
        tail = ('蓝色数字沿用 V3 原编号，跳号为已移除点。顶层只留较低一行，底层不设点。'
                if mode=='points' else '底层不计入覆盖。顶层保留原较低一行，粉色为本格画幅未覆盖区域。')
    label(90,img.height-48,tail,27,FOG)
    img.save(out/(title+'.png'))


def generate(out,data,checks, *, cloud_dir=None):
    csvs(out,data,checks)
    clouds=[]
    for face in data['faces']:
        with np.load((cloud_dir or out)/(face['id']+'.npz')) as sample:
            im=cloud(face,sample)
        clouds.append(im)
        buf=io.BytesIO()
        im.save(buf,format='PNG')
        face['cloud']='data:image/png;base64,'+base64.b64encode(buf.getvalue()).decode()
    template=Path(__file__).with_name('viewer.html').read_text(encoding='utf8')
    payload=json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<',r'\u003c')
    (out/'巡检覆盖.html').write_text(template.replace('__INSPECTION_DATA__',payload),encoding='utf8')
    for mode in ('points','coverage'):
        figure(out,data,clouds,mode)
