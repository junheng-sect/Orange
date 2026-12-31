"""巡检终端发行件。仅本机安装且摘要匹配的完整签名任务可执行。"""
from pathlib import Path

from . import archive, plan
from map_manager.site import BCLEAR, MN_LEVEL, MNPQ_MAP, SINGLE_MAP
from map_manager.validator import digest
from tools.uav.mn_pace import (D05P15, D05P16, D05P17, D05S2C3, D05S2C3_DIGEST,
                               D05S2C3T, D05S2C3T_DIGEST, D05S2C3TV, D07E19, D07P19,
                               EGO_DIGESTS, EXPERIMENT, LONG_RELEASES, OFFLINE_RELEASES,
                               S203E18, S203P18, TIMED)

# 对整个规范任务做摘要，含场地、地图、策略、每站航点和版本。旧预览件不能以同名替换。
RELEASES = {
    'D05': 'b189b3f19ed5bddf0148652cbb85f237f74c8ee029eff551cf64ecc8c247953b',
    D05S2C3: D05S2C3_DIGEST,
    D05S2C3T: D05S2C3T_DIGEST,
    **EGO_DIGESTS,
    'D06': '90274185ebe6275ef84e4c88f48da8e7a558aa3b3d5fefc6a24b15d7bd46a0d4',
    'D07': '2674d6b3299fbe1a0f44ca4a8e904c33a8f658746f69b8cf4b6e6c4c743e2f06',  # 1.3.3，K 点左进右出
}
EGO_FILE = 'D05EGO.orangetask'
EGO_TITLES = {'D05E14': '14 虚拟墙与柱状膨胀', 'D05E16': '16 滚动窗口与增量膨胀',
              'D05E17': '17 滚动窗口、增量膨胀与地图并发'}
POINT_D05 = {D05P15: '15 固定窗口增量', D05P16: '16 滚动窗口增量',
             D05P17: '17 滚动窗口增量与地图并发'}


def code_for(task):
    code = task['id'].split('-')[-1]
    if code in RELEASES and digest(task) == RELEASES[code]:
        return code
    return None


def d05_experiment(standard):
    """由已验签的 D05 生成独立实验件，站序、逐点时间及策略绑定保持一致。"""
    if code_for(standard) != 'D05':
        raise ValueError('须使用当前 D05 终端发行件')
    task = dict(standard, id='1228-D05S2C3', version='1.2.8',
                name='D05S2C3 双走廊 · V4 七层 · 终端 · 同列升降 S2 · 直行与随动 C3',
                pace=EXPERIMENT.as_dict())
    return plan.prepare(task, signed=True)


def _timed_stations(stations):
    if any(len(s['targets']) != 7 for s in stations):
        raise ValueError('计时巡检每站须为七层')
    return [dict(s, targets=[dict(p, hover_s=.5 if 1 <= j <= 5 else 1.)
                             for j, p in enumerate(s['targets'])]) for s in stations]


def d05_timed(experiment):
    """只从 1.2.8 签名源派生，显式修改每列第 2 至 6 点，保留原版供回退。"""
    if code_for(experiment) != D05S2C3:
        raise ValueError('D05S2C3T 须从当前 D05S2C3 终端发行件派生')
    stations = _timed_stations(experiment['stations'])
    task = dict(experiment, id='1228-D05S2C3T', version='1.2.9', stations=stations,
                name='D05S2C3T 双走廊 · V4 七层 · 终端 · S2+C3 · 中间点短停与换列优化', pace=TIMED.as_dict())
    return plan.prepare(task, signed=True)


def d05_virtual(timed):
    """由已验签的 1.2.9 派生。只更新任务身份和避障策略，旧签名仍可用。"""
    if code_for(timed) != D05S2C3T:
        raise ValueError('D05S2C3TV 须从当前 D05S2C3T 终端发行件派生')
    source = {k: v for k, v in timed.items() if k not in plan.META}
    source.update(id='1228-D05S2C3TV', version='1.2.11', profile=plan.D05V_PROFILE,
                  name='D05S2C3TV 双走廊 · S2+C3 计时 · 固定窗口增量与虚拟墙')
    return plan.prepare(source)


def single_source():
    """仅由原单廊右排 203 点生成。独立任务以本站 exit_via 表示原末站的回收行。"""
    from import_route import preset_stations
    site = plan.load_site(MN_LEVEL, validate_routes=False)
    cfg, track, _ = plan.load_four(site, plan.FOUR_203)
    stations = preset_stations(site, dict(ugvTrack=track, dwell=cfg['point_hover_s']))
    # 原车图位姿和机图航点各自舍入过一次。用同一列的原始联合图 XY，避免再投影引入末位差。
    for station in stations:
        station['x'], station['y'] = station['targets'][0]['xyz'][:2]
    stations[-1]['exit_via'] = [p['name'] for p in track['return_via']]
    return dict(id='1230-'+S203E18, version='1.0.0', name='18 单廊右排整面 203 点 · S2+C3 计时 · 不拍照',
                site=MN_LEVEL, frame='map', profile=plan.EGO_PROFILES[S203E18],
                stations=_timed_stations(stations), pace=TIMED.as_dict())


def double_source(original):
    """只从已验签的 D07 1.3.3 派生，保留 K 点起飞区与两次同列回收。"""
    if code_for(original) != 'D07':
        raise ValueError('19 号须使用当前入口 K 版 D07 签名原件')
    return dict(id='1230-'+D07E19, version='1.3.4', name='19 D07 左进右出 406 点 · S2+C3 计时 · 不拍照',
                site=BCLEAR, frame='map', profile=plan.EGO_PROFILES[D07E19],
                stations=_timed_stations(original['stations']), pace=TIMED.as_dict())


def point_source(code, original=None):
    """从实飞计时版或已签名 D07 派生，点云版统一使用双走廊图。"""
    if code == S203P18:
        if original is None or code_for(original) != 'D07':
            raise ValueError('18 号须从 D07 签名原件提取第一廊右排')
        right = [s for s in original['stations'] if s['id'].startswith('D1R-')]
        if len(right) != 29 or right != original['stations'][29:]:
            raise ValueError('D07 第一廊右排站序不符')
        source = dict(site=BCLEAR, frame='map', stations=_timed_stations(right), pace=TIMED.as_dict())
        version, title = '1.0.3', '18 双走廊第一廊右排 203 点 · S2+C3 计时 · 不拍照'
    elif code == D07P19 and original is not None:
        source = double_source(original)
        version, title = '1.3.6', source['name']
    elif code in POINT_D05 and original is not None and code_for(original) == D05S2C3T:
        source = {k: v for k, v in original.items() if k not in plan.META}
        version, title = '1.2.12', 'D05 · '+POINT_D05[code]
    else:
        raise ValueError('15～17 号须使用 D05S2C3T 原件，19 号须使用入口 K 版 D07 原件')
    return dict(source, id='1230-'+code, version=version, name=title+' · 点云先验',
                profile=plan.EGO_PROFILES[code])


def ego_suite(source):
    """原虚拟墙集合只从已验签的 D05S2C3TV 派生。"""
    if code_for(source) != D05S2C3TV:
        raise ValueError('D05 阶段测试须从当前固定增量虚拟墙版派生')
    base = {k: v for k, v in source.items() if k not in plan.META}
    tasks = {}
    for code, title in EGO_TITLES.items():
        item = dict(base, id='1230-'+code, name='D05 · '+title,
                    profile=plan.D05_EGO_PROFILES[code])
        tasks[code] = plan.prepare(item)
    return dict(format='d05-ego-v1', tasks=tasks)


def suite_release(doc, code):
    items = doc.get('tasks')
    if (set(doc) != {'format', 'tasks'} or doc['format'] != 'd05-ego-v1'
            or not isinstance(items, dict) or items.keys() != EGO_TITLES.keys()
            or code not in EGO_TITLES or any(not isinstance(v, dict) or digest(v) != RELEASES[k]
                                             for k, v in items.items())):
        raise ValueError('D05 阶段集合缺失或任务与阶段不符')
    return items[code]


def read_release(code):
    if code not in RELEASES:
        raise ValueError('未知巡检终端任务')
    path = Path.home()/'.config/orange-task/terminal'/(EGO_FILE if code in EGO_TITLES else code+'.orangetask')
    with path.open('rb') as stream:
        task = archive.verify(stream.read(archive.MAX_ARCHIVE+1))
    if code in EGO_TITLES:
        task = suite_release(task, code)
    if code_for(task) != code:
        raise ValueError(code+' 终端任务版本或内容不符，不可使用离线预览件')
    return task


def check_start(code, body, task):
    """只从进程内终端调用。JSON RPC 和 Monitor 仍执行原预览限制。"""
    from . import live_map
    if code in OFFLINE_RELEASES:
        raise ValueError('17 号已取消现场测试，仅保留预检和隔离模拟')
    signed = plan.prepare(read_release(code), signed=True)
    flight = body.get('levelFlight')
    if (signed != task or body.get('siteId') != signed['site'] or body.get('switchMap') is not False
            or not isinstance(flight, dict)
            or ((code in EGO_TITLES or code in POINT_D05) and flight.get('capturePhotos') is not True)
            or (code in LONG_RELEASES and 'capturePhotos' in flight)
            or body.get('levelEv') is not True or body.get('profile') != 'ugv'
            or flight.get('importDigest') != RELEASES[code] or flight.get('pace') != signed.get('pace')):
        raise ValueError('巡检终端任务与本趟绑定不符')
    site = plan.task_site(signed)
    if code == S203E18:
        # 车桥代次由公共启动检查和底座再次复核。不可套用双廊的原 ID 替换逻辑。
        observed = body.get('observedMap')
        if (site.site_id != MN_LEVEL or site.ugv['map_id'] != SINGLE_MAP
                or not isinstance(observed, dict) or observed.get('mapId') != SINGLE_MAP
                or observed.get('floorId') != site.ugv['floor_id']):
            raise ValueError('18 号须使用原单走廊车图及当前楼层')
        return
    if site.site_id != BCLEAR or site.ugv['map_id'] != MNPQ_MAP:
        raise ValueError('双廊终端须使用已核验的 B-clear 原 ID 绑定')
    if code == S203P18:
        observed = body.get('observedMap')
        if (not isinstance(observed, dict) or observed.get('mapId') != site.ugv['map_id']
                or observed.get('floorId') != site.ugv['floor_id']):
            raise ValueError('18 号须使用双走廊 B-clear 车图及当前楼层')
    live_map.verify_active()
