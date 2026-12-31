"""MN 车载终端。选择右排点数、左排或双面路线、全程上锁的地面往返，每次只派发一趟。"""
import argparse
import fcntl
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
from threading import Event, Lock, Timer

import console_rpc as board
from console_protocol import (FOUR_20, PROTOCOL, ROOT, ROUNDTRIP, binding_pace, binding_photos,
                              catalog, flight_binding, validate)
from map_manager.four_stations import CROSSING, LEVEL_ONLY_TASKS, POINT_TASKS, ROUTE_COUNTS, ROUTE_TASKS
from map_manager.roundtrip import check_route
from map_manager.site import BCLEAR, MONITOR_SITES

sys.path.insert(0, str(ROOT))
from scripts.flight_profile import LIMITS
from tools.uav.mn_pace import (D05S2C3, D05S2C3T, D05S2C3TV, D05_EGO_BACKENDS, EGO_BACKENDS,
                               LONG_RELEASES, MODES, OFFLINE_RELEASES, S203E18, S203P18, Pace, for_task)

SITE = 'mn_four'
SITES = (SITE, 'mn_four_level')
# 数字只指原右排任务。具名路线独立绑定，断线接回时也不能按点数猜测。
PATROL_TASKS = {**POINT_TASKS, **ROUTE_TASKS}


def probe_map():
    """只在已加载板端工作区的短时子进程内订阅常驻车桥，底座启动时再次核验代次。"""
    import rospy
    from tools.uav.missions.base_session import check_map_link
    from ugv_bridge.msg import UGVStatus

    rospy.init_node('mn_four_map_probe', anonymous=True, disable_signals=True)
    msg = rospy.wait_for_message('/ugv/status', UGVStatus, timeout=LIMITS['readiness']['connect_s'])
    check_map_link(msg)
    print(json.dumps(dict(mapId=msg.map_id, floorId=msg.floor_id, generation=msg.connection_gen)))


def observed_map():
    result = subprocess.run(['bash', '-c', """
        source /opt/ros/noetic/setup.bash && source devel/setup.bash && source scripts/ros_net.sh &&
        cd tools/warehouse_monitor && exec python3 -B -c 'from mn_four import probe_map; probe_map()'
    """], cwd=ROOT, stdout=subprocess.PIPE, text=True, timeout=LIMITS['readiness']['startup_s'])
    if result.returncode:
        raise ValueError('无法核对常驻车桥和当前车图，请检查 ugv_bridge.service')
    return json.loads(result.stdout)


def task_key(target):
    return ROUNDTRIP if target == ROUNDTRIP else PATROL_TASKS[target]


def check_mode(points, site_id, level_ev):
    if PATROL_TASKS.get(points) in LEVEL_ONLY_TASKS and (site_id != 'mn_four_level' or not level_ev):
        label = points if points in ROUTE_TASKS else f'{points} 点'
        raise ValueError(f'{label} 仅支持 --site mn_four_level --level-ev')
    if points == 56 and site_id != 'mn_four_level':
        raise ValueError('56 点仅支持调平版，请指定 --site mn_four_level')


def selection(points, site_id=SITE, *, level_ev=False, pace=Pace()):
    check_mode(points, site_id, level_ev)
    data = catalog(site_id=site_id, include_terminal=True, level_ev=level_ev, level_task=task_key(points), pace=pace)
    task = next((t for t in data['tasks'] if t['id'] == task_key(points)), None)
    if not task or task['attachProfile'] != 'ugv' or not task['automatic']:
        raise ValueError('场地与车载任务不匹配')
    if task.get('blocked'):
        raise ValueError(task['blocked'])
    if bool(task.get('levelEv')) != level_ev:
        raise ValueError('外部定位模式与任务不匹配')
    if points == ROUNDTRIP:
        if not task.get('groundOnly') or not task['ugvTrack'].get('roundtrip') or task.get('prewind'):
            raise ValueError('须使用全程上锁、无预紧的地面往返任务')
    elif len(task['points']) != ROUTE_COUNTS.get(points, points) or not data['site'].get('fourStations'):
        raise ValueError('场地与巡检点数不匹配')
    return data, task


def describe_pace(pace, task):
    speed = '只调速度' if pace.velocity_only else '速度与加速度联调'
    if pace.mode == 'standard':
        speed = '沿用原速度与加速度'
    from tools.uav.missions.roof_route import config
    car = config('tools/ugv/pnc.yaml')
    limits = pace.follow_config(config('tools/uav/uav.yaml'))
    accel = car['accel_v']*(1. if pace.velocity_only else pace.ugv_scale)
    dwell = ('每列首末点 1 秒，中间点 0.5 秒，下降仍收线补至 1 秒'
             if pace.d05s2c3t else f"到点悬停 {task['dwell']:g} 秒")
    return (f"巡检档位 {pace.mode} · S{pace.uav_level} / C{pace.ugv_level} · {speed} · "
            f"起飞悬停 {task['hover']:g} 秒 · {dwell}\n"
            f"同列升降速度 ×{pace.uav_scale:g} · 加速度 ×{1. if pace.velocity_only else pace.uav_scale:g} · "
            f"小车 {car['max_v']*pace.ugv_scale:.2f} m/s、{accel:.2f} m/s² · "
            f"随动 {limits['follow_max_vel']:g} m/s、{limits['follow_max_acc']:.2f} m/s²")


def preview(points, site_id, folder=None, *, level_ev=False, pace=Pace()):
    data, task = selection(points, site_id, level_ev=level_ev, pace=pace)
    site = data['site']
    ground = points == ROUNDTRIP
    label = task['title'] if ground or points in ROUTE_TASKS else f'{points} 点'
    print(f"{site['title']} · {site['mapId']} · {label} · 仅预览，不启动设备")
    print(f"航线 {task['routeRevision']}，机图 {site['mapSha256']}")
    if level_ev and not ground:
        print('调平巡检任务版本', task['revision'])
        if 'pace' in task:
            print(describe_pace(pace, task))
    track = task['ugvTrack']
    if track.get('return_via'):
        print(task['route'])
        print(describe_pace(pace, task))
    if points in ROUTE_TASKS:
        print(task['route'])
        plan = track['planning']
        if 'nav_radius_m' in plan:
            print(f"EGO 膨胀半径 {plan['nav_radius_m']:.2f} m，半高 {plan['nav_half_height_m']:.2f} m")
    if ground:
        from tools.uav.missions.roof_route import config
        route = check_route(track, track['points'][0], config('tools/ugv/pnc.yaml'))
        print(f"名义车轨通过，单程 {track['length_m']/2:.2f} m，往返 {track['length_m']:.2f} m。"
              "按本趟实测停车位返回并恢复朝向。全程着地上锁，不预紧、不起飞。")
        for i, (name, pose) in enumerate(zip(track['labels'], route), 1):
            print(f"{i}/5 {name} · 车图 XY ({pose[0]:.3f}, {pose[1]:.3f}) m · 静止 {track['sample_s']:g} 秒")
    if folder is not None:
        from map_manager.four_stations import flight_site
        from map_manager.site import load_site
        for module in ('localization/uav_mapping', 'localization/uav_relocalization', 'drivers/ugv_bridge'):
            sys.path.append(str(ROOT/'src'/module/'src'))
        from uav_relocalization import cache, settings
        selected = flight_site(load_site(site_id), track)
        if ground and level_ev:
            # 地面往返不启动 EGO，但 map_manager 仍需核对场地默认先验。
            prior = selected.verify_map(folder)
            print('调平场地默认先验指纹通过', prior.name)
        elif ground:
            from tools.warehouse_common import fingerprint
            if folder.name != site['mapId'] or fingerprint(folder/'map_world.pcd') != site['mapSha256']:
                raise ValueError('往返机图目录或点云指纹不符')
        else:
            from tools.uav.missions.four_route import FourCorridor
            from uav_mapping.prior_grid import verify
            prior = selected.verify_map(folder)
            verify(folder, prior)
        cfg = settings.load(selected.reloc_config, zone_center_xy_m=selected.uav['reloc_center_xy_m'],
                            zone_center_z_m=selected.uav['reloc_center_z_m'])
        if not cache.cache_valid(folder, cfg):
            raise ValueError('重定位缓存缺失或与地图、配置不符')
        if ground:
            print('机图与重定位缓存指纹通过。地面任务不使用 EGO，实测车位和现场净空另验。')
            return
        corridor = FourCorridor(selected, track, prior)
        corridor.check(track['points'][0])
        if pace.motion:
            from tools.uav.missions.four_route import check_continuous_home
            check_continuous_home(track, track['points'][0], corridor.pnc)
        print(f'{prior.name}、重定位缓存指纹和名义通道通过，实测起降与现场净空另验')
    elif ground:
        print('未核验本地机图及缓存，可加 --map-dir。')
        return
    else:
        print('仅检查任务配置。可加 --map-dir 核验本地地图、先验和名义通道。')
    named = points in ROUTE_TASKS
    heading = "点位       uav_map X/Y/Z (m)             map X/Y/Z (m)"
    print("站位  " + heading + "             map 机头 (°)" if named else heading)
    for i, station in enumerate(track['stations']):
        yaw = station.get('yaw_deg', track['yaw_deg'])
        for p in station['targets']:
            coords = '   '.join(' '.join(f'{v:8.4f}' for v in p[key]) for key in ('uav_map', 'xyz'))
            if named:
                print(f"{station['name']:<5} {p['name']:<8} {coords}    {yaw:8.2f}")
            else:
                print(f"{p['name']:<8}", coords)
        if i == track.get('crossover', {}).get('after'):
            print(f"第 {i+1} 站后同列换面 · {station['name']} → {track['stations'][i+1]['name']} · "
                  f"保持 {station['targets'][-1]['name']} 高度，{' → '.join(CROSSING)}")


def checked(reply):
    if reply.get('error'):
        raise ValueError(reply['error'])
    if reply.get('protocol') != PROTOCOL:
        raise ValueError('板端控制台版本不匹配')
    return reply


def description(view):
    active = view.get('active')
    if not active:
        return view['message']
    if active['state'] == 'prepared':
        return '本趟准备完成，复核任务和地图版本'
    if active['phase'] == 'WAIT_ARM':
        return '等待人工解锁 · 仅以当前动态提示为准'
    message = active['message']
    winch = active.get('winchStatus')
    if winch and winch not in message and active['state'] in ('running', 'finishing'):
        return message + ' · ' + winch
    return message


def photo_progress(active):
    progress = active.get('photoProgress')
    if not isinstance(progress, dict) or not progress:
        return ''
    text = (f"照片已采集 {progress.get('captured','—')} · 已保存 {progress.get('saved','—')} · "
            f"待保存 {progress.get('pending','—')} · 缓存 {progress.get('used','—')}/{progress.get('capacity','—')} · "
            f"缺拍 {progress.get('missed','—')} · 写盘失败 {progress.get('write_failed','—')}")
    return text + (f" · {progress['error']}" if progress.get('error') else '')


class Display:
    """解锁提示不写入历史行。即使下一次 RPC 阻塞，也要在本次回执过期时撤回。"""
    def __init__(self, simulated):
        self.simulated = simulated
        self.timer = None
        self.lock = Lock()
        self.previous = None
        self.logs = []

    def clear(self):
        with self.lock:
            if self.timer:
                self.timer.cancel()
                self.timer = None
                print('\r' + ' '*54, end='\r', flush=True)

    def show(self, *parts):
        self.clear()
        print('【模拟】' if self.simulated else time.strftime('%H:%M:%S'), *parts, flush=True)

    def prompt(self, expires):
        def expire():
            with self.lock:
                if self.timer is timer:
                    print('\r回执过期，请保持上锁。' + ' '*30, flush=True)
                    self.timer = None

        with self.lock:
            remaining = expires - time.monotonic()
            if remaining <= 0:
                return
            if self.timer:
                self.timer.cancel()
            timer = self.timer = Timer(remaining, expire)
            timer.daemon = True
            print('\r实时有效 · CH6 保持高位，POSCTL 人工解锁', end='', flush=True)
            timer.start()

    def update(self, view, sent):
        active = view.get('active') or {}
        waiting = active.get('phase') == 'WAIT_ARM'
        expires = sent + view.get('armFreshMs', 0)/1000
        valid = waiting and view.get('armPrompt') and expires > time.monotonic()
        if not valid:
            self.clear()
        logs = view.get('logs', [])
        for row in logs:
            if row not in self.logs:
                self.show(row['time'], row['level'], row['text'])
        self.logs = logs
        message = description(view)
        if waiting and not valid:
            message = '等待人工解锁 · 状态待核对，请保持上锁'
        recording = active.get('checks', {}).get('recording', {}).get('detail')
        current = (message, recording, photo_progress(active))
        if current != self.previous:
            self.show(' · '.join(filter(None, current)))
            self.previous = current
        if valid and not self.simulated:
            self.prompt(expires)


def bind_trip(points, stop, api, display, view, owner, site_id=SITE, *, level_ev=False, saved=None, pace=Pace(),
              import_task=None, request_id=None, photos=False):
    if import_task is not None:
        from tools.orange_task.plan import executor
        task_id = executor(import_task)
    elif saved and saved.get('importDigest'):
        task_id = saved['taskId']
    else:
        task_id = task_key(points)
    if view['state'] != 'stopped':
        if import_task is not None:
            raise ValueError('已有底座，导入任务不能重复启动或接管')
        trip = board.read(owner, {}) if saved is None else saved
        if 'importDigest' in trip:
            if saved is None or view.get('levelFlight') != flight_binding(trip):
                raise ValueError('仅允许接回原趟导入任务，禁止重新派发')
        if trip.get('session') != view['session'] or trip.get('taskId') != task_id:
            raise ValueError('其他入口或其他任务的底座正在运行，不能接管')
        if trip.get('siteId', SITE) != site_id or view.get('siteId') != site_id:
            raise ValueError('底座场地与指定场地不一致，拒绝接管')
        if bool(trip.get('levelEv')) != level_ev or bool(view.get('levelEv')) != level_ev:
            raise ValueError('外部定位模式不符，不能接回原趟')
        if pace != binding_pace(trip, simulated=display.simulated):
            raise ValueError('提速模式或档位已变更，不能接回原趟')
        if pace.mode != 'standard' and 'importDigest' not in trip:
            _, task = selection(points, site_id, level_ev=level_ev, pace=pace)
            if task['revision'] != trip.get('revision'):
                raise ValueError('提速配置或版本已变更，不能接回原趟')
            display.show(describe_pace(pace, task))
        return trip, view

    if import_task is not None:
        from import_route import build
        data, task = build(import_task, photos=photos)
        if for_task(task) != pace:
            raise ValueError('本趟车机档位与签名任务不一致')
    else:
        data, task = selection(points, site_id, level_ev=level_ev, pace=pace)
    site = data['site']
    display.show(site['title'], site['mapId'])
    display.show(task['title'], '· 逐点拍照、不扫码 · 核对车图和楼层' if photos
                 else '· 不拍照、不扫码 · 核对车图和楼层')
    if task['ugvTrack'].get('return_via'):
        display.show(task['route'])
        display.show(describe_pace(pace, task))
    if points in ROUTE_TASKS or import_task is not None:
        stations = ' → '.join(s['name'] for s in task['ugvTrack']['stations'])
        display.show('巡检站序', stations, '· 一次起降，末站精准返顶')
    if task_id == ROUNDTRIP:
        length = task['ugvTrack']['length_m']
        display.show(f'点 1 出发，名义单程 {length/2:.2f} m，往返 {length:.2f} m。'
                     '固定飞机，全程着地上锁，核实两端转向及绳路净空。'
                     '遇障取消，不自动续走。请全程监护急停。')
    else:
        frames = task['stationPolicy']['obstacle_frames']
        display.show(f'载机归位和换列均在激光连续命中 {frames} 帧时停车取消，确认前继续行驶。请全程监护急停。')
    actual = api.observed_map(site) if display.simulated else observed_map()
    if (actual['mapId'], actual['floorId']) != (site['ugvMapId'], site['floorId']):
        if site_id == BCLEAR:
            raise ValueError('当前车图或楼层与双走廊不匹配，请在 M65 手动切图并确认定位')
        raise ValueError('当前车图或楼层与任务不匹配，不自动切图')
    body = dict(protocol=PROTOCOL, session=view['session'], id=uuid.uuid4().hex, profile='ugv',
                siteId=site_id, siteSignature=site['siteSignature'], siteRevision=site['revision'],
                observedMap=actual, switchMap=False, confirmed=True)
    trip = dict(id=request_id or uuid.uuid4().hex, siteId=site_id, taskId=task_id, revision=task['revision'], mapKey=task['mapKey'],
                siteRevision=site['revision'], siteSignature=site['siteSignature'])
    if import_task is not None:
        trip['importDigest'] = task['importDigest']
    if photos:
        trip['capturePhotos'] = True
    if 'pace' in task:
        display.show(describe_pace(pace, task))
        if pace.ugv_level:
            display.show('高车速超出已有标定范围，须单独核验制动、车机随动与绳况。')
        trip['pace'] = task['pace']
    if level_ev:
        trip['levelEv'] = body['levelEv'] = True
        if task_id != ROUNDTRIP:
            body['levelFlight'] = flight_binding(trip)
            display.show('调平巡检任务版本', task['revision'][:12], '· 本次底座仅执行此趟')
    validate(data, 'up', body)
    def remember(session):
        if stop.is_set():
            raise ValueError('已取消启动')
        trip['session'] = session
        board.write(owner, trip)

    if stop.is_set():
        raise ValueError('已取消启动')
    if task_id == ROUNDTRIP:
        display.show('保持 CH6 低位。底座启动时绞盘会切入 AUTO，准备往返时切回 OFF 并确认零输出。')
    else:
        display.show('启动底座，检查通过后自动收线。保持着地上锁、CH6 低位，确认转向和绳路净空。')
    options = {'import_task': import_task} if import_task is not None else {}
    if api is board and import_task is not None and task['ugvTrack'].get('terminal_aisle'):
        track = task['ugvTrack']
        options['terminal_code'] = track.get('terminal_release', track['terminal_aisle'])
    return trip, checked(api.start(body, on_session=remember, **options))


def run_imported(task, stop, api, display, *, request_id, photos=False):
    """仅供验签、预检和取得车载终端锁后的网关及双廊终端调用。不会接管现有底座。"""
    from console_protocol import ID
    from tools.orange_task.plan import executor, task_site
    imported_site = task_site(task).site_id
    if not isinstance(request_id, str) or not ID.fullmatch(request_id):
        raise ValueError('导入任务趟次编号无效')
    if executor(task) not in PATROL_TASKS.values():
        raise ValueError('导入任务配置不受支持')
    pace = Pace.parse(task['pace']) if 'pace' in task else Pace()
    return run(None, stop, api, display, imported_site, level_ev=True, pace=pace,
               import_task=task, request_id=request_id, photos=photos)


def run(points, stop, api, display, site_id=SITE, *, level_ev=False, attach_only=False, pace=Pace(),
        import_task=None, request_id=None, photos=False):
    if photos is not False and (photos is not True or not pace.d05s2c3t or not import_task or attach_only):
        raise ValueError('逐点拍照仅限新启动的 D05S2C3T 签名终端任务')
    if pace.mode != 'standard':
        if attach_only:
            raise ValueError('接回时请保留原趟配置')
        if pace.d05s2c3:
            from tools.orange_task.plan import executor, digest
            if not import_task:
                raise ValueError('D05S2C3 需要签名终端任务')
            pace.check_scope(executor(import_task), site_id, level_ev, photos, import_digest=digest(import_task))
        else:
            key = import_task['profile'] if import_task is not None else POINT_TASKS.get(points)
            pace.check_scope(key, site_id, level_ev, False)
    owner = api.STATE/'mn_four.json'
    sent = time.monotonic()
    view = checked(api.rpc('status', {}))
    reconnect = view['state'] != 'stopped'
    saved = None
    if attach_only:
        # 只用本次开机的终端记录，仍由 bind_trip 核对当前会话、场地和定位模式。
        if not reconnect:
            display.show('底座未运行，未启动新任务。', view['message'])
            return 0
        saved = board.read(owner, {})
        if not isinstance(saved, dict):
            raise ValueError('MN 终端记录无效，拒绝接回')
        pace = binding_pace(saved, simulated=display.simulated)
        photos = binding_photos(saved)
        task = saved.get('taskId')
        site_id = saved.get('siteId')
        level_ev = saved.get('levelEv', False)
        if saved.get('importDigest'):
            points = None
            valid = task in PATROL_TASKS.values() and site_id in MONITOR_SITES and level_ev is True
        else:
            points = ROUNDTRIP if task == ROUNDTRIP else next((n for n,t in PATROL_TASKS.items() if t == task), None)
            valid = points is not None and site_id in SITES and type(level_ev) is bool
        if not valid:
            raise ValueError('没有匹配的 MN 终端记录，拒绝接回')
    check_mode(points, site_id, level_ev)
    if level_ev and site_id not in MONITOR_SITES:
        raise ValueError('调平外部定位仅限调平巡检场地')
    if site_id == BCLEAR and not (level_ev and (import_task or (saved and saved.get('importDigest')))):
        raise ValueError('B-clear 只允许签名巡检或接回原趟')
    trip, view = bind_trip(points, stop, api, display, view, owner, site_id, level_ev=level_ev, saved=saved, pace=pace,
                           import_task=import_task, request_id=request_id, photos=photos)
    key = trip['id']
    ground = trip['taskId'] == ROUNDTRIP
    common = dict(protocol=PROTOCOL, session=trip['session'])
    request = dict(common, id=key, taskId=trip['taskId'], revision=trip['revision'],
                   mapKey=trip['mapKey'], confirmed=True)
    if 'pace' in trip:
        request['pace'] = trip['pace']
    if level_ev:
        request['levelEv'] = True
    if trip['taskId'] == FOUR_20 or photos:
        request['capturePhotos'] = photos
    result = None
    uncertain = False
    prepare_elapsed = None
    while True:
        if view['session'] != trip['session']:
            raise ValueError('底座会话已变更')
        state = view['state']
        if state == 'stopped':
            display.show(view['message'])
            if not trip.get('down') or view['message'] != '已关闭底座':
                raise ValueError('底座意外停止，请核对板端日志')
            return int(bool(result and result['state'] == 'failed'))
        if view.get('profile') != 'ugv' or view.get('siteId') != site_id:
            raise ValueError('车载底座或场地不匹配')
        if bool(view.get('levelEv')) != level_ev:
            raise ValueError('底座外部定位模式已改变，拒绝派发')
        if (view.get('levelFlight') != (flight_binding(trip) if level_ev and not ground else None)
                or binding_photos(view.get('levelFlight') or {}) != photos):
            raise ValueError('调平巡检底座与本趟绑定不符')
        active = view.get('active')
        if active and (any(active.get(k) != request[k] for k in ('id','taskId','revision','mapKey'))
                       or active.get('importDigest') != trip.get('importDigest')
                       or binding_pace(active, simulated=display.simulated) != pace
                       or active.get('capturePhotos', False if ground else None) is not photos):
            raise ValueError('趟次、配置或拍照方式已变更，拒绝接管')
        if ground and (view.get('armPrompt') or (active or {}).get('phase') == 'WAIT_ARM'):
            raise ValueError('地面往返出现飞行提示，保持上锁并核实停车')
        if prepare_elapsed is not None:
            if active and active['state'] == 'preparing':
                display.show(f'路线预检通过 · 准备回执耗时 {prepare_elapsed:.2f} s · 等待 EGO 和设备就绪')
            prepare_elapsed = None
        if reconnect:
            display.show('接回原趟', trip['taskId'], key[:8])
            if photos:
                display.show('沿用本趟逐点拍照设置')
            if attach_only:
                display.show('仅接回原趟，不会准备或派发任务。确认着地上锁后按 Ctrl+C 请求收尾。')
            reconnect = False
        if not active and not result:
            result = next((r for r in view.get('recent', []) if r['id'] == key), None)
            if result:
                display.show('本趟结束', result['message'], result['outDir'])
                if level_ev and not ground:
                    display.show('请核对本趟关包回执。封包检查会在后台完成，确认质量报告和配置快照后再断电。')
                if not trip.get('closing'):
                    display.show('底座继续运行。请按一次 Ctrl+C 关闭底座。')
        if state == 'stopping':
            display.update(dict(view, message='正在停用底座，等待板端确认关闭。'), sent)
        elif 'importDigest' in trip or not result or (trip.get('closing') and not view.get('manualAllowed')):
            display.update(view, sent)

        if stop.is_set() and not trip.get('closing') and state != 'stopping':
            stop.clear()
            display.clear()
            if active:
                sent = time.monotonic()
                # cancel_ground 专用于飞行任务地面阶段。往返沿用底座按会话和趟次取消的接口。
                view = checked(api.rpc('cancel' if ground else 'cancel_ground', dict(common, id=key)))
                if view.get('cancelDenied'):
                    display.show('未确认着地上锁，未取消。空中请由飞手通过 POSCTL 接管。')
                    continue
            trip['closing'] = True
            board.write(owner, trip)
            display.show('已请求收尾。等待停车、着地上锁、绞盘 OFF、写零与关包，请勿断电。')
            continue

        if trip.get('closing'):
            if not active and state == 'ready' and view.get('manualAllowed') and not trip.get('down'):
                trip['down'] = True
                board.write(owner, trip)
                view = checked(api.rpc('down', dict(common, id=uuid.uuid4().hex, profile='ugv', confirmed=True)))
                continue
        elif not attach_only and not result and not uncertain and (
                (not active and state == 'ready' and view.get('available'))
                or (active and active['state'] == 'prepared')):
            verb = 'submit' if active else 'prepare'
            if trip.get(verb):
                # 请求可能未实际送达。只给出收尾入口，不能在重连时重新派发。
                display.show('未收到本趟状态回执，禁止重复请求。核实地面状态后按 Ctrl+C 收尾。')
                uncertain = True
                continue
            if any(view.get(k) != trip[k] for k in ('siteRevision','siteSignature')):
                raise ValueError('底座场地版本变化')
            if import_task is not None:
                from import_route import frozen
                data, _ = frozen(api.STATE, flight_binding(trip))
            else:
                data, _ = selection(points, site_id, level_ev=level_ev, pace=pace)
            if data['site']['revision'] != trip['siteRevision']:
                raise ValueError('场地配置变化')
            selected = validate(data, verb, request)
            # 先写入发送意图。即使 SSH 在板端处理请求时断开，也不重放不确定的请求。
            trip[verb] = True
            board.write(owner, trip)
            message = '正式派发，等待预紧和开包提示'
            if ground:
                message = '已确认绞盘 OFF 和零输出，等待本趟拨高 CH6 提示'
            if verb == 'prepare':
                message = '准备本趟'
                if not ground:
                    stations = selected['ugvTrack']['stations']
                    message += f" · 正在检查 {len(stations)} 站、{len(selected['points'])} 个航点"
            display.show(message, key[:8])
            if stop.is_set():
                continue
            sent = time.monotonic()
            view = checked(api.rpc(verb, request))
            if verb == 'prepare' and not ground:
                prepare_elapsed = time.monotonic() - sent
            continue

        time.sleep(.08 if display.simulated else .25)
        sent = time.monotonic()
        view = checked(api.rpc('status', {}))


def terminal_plan(code, folder=None):
    from tools.orange_task import aisle, plan
    from import_route import build
    task = aisle.read_release(code)
    site = plan.task_site(task, allow_unbound=True)
    result = plan.compile_plan(task, folder or site.mapping)
    _, selected = build(task)
    track = selected['ugvTrack']
    print(task['name'], task['version'], '·', len(track['stations']), '站', len(selected['points']), '点')
    window = track['planning']
    prior = window['virtual_walls']['file'] if 'virtual_walls' in window else window['prior_grid']
    print('机图', result['mapId'], '·', prior, '· 计划', result['planId'][:12])
    if code in EGO_BACKENDS:
        mode = {'column': '固定窗口柱状', 'incremental': '固定窗口增量',
                'rolling': '滚动窗口增量（串行）', 'concurrent': '滚动窗口增量与地图并发'}
        kind, sha = (('点云先验', window['prior_sha256']) if 'prior_grid' in window
                     else ('虚拟墙', window['virtual_walls']['sha256']))
        print('EGO', mode[window['map_backend']], '·', kind, sha[:12],
              '· 车图栅格', track['grid']['sha256'][:12], '· 实际加载状态须由板端回读')
    print('任务', selected['revision'][:12], '航线', selected['routeRevision'][:12], '· 已通过完整地图静态预检')
    if 'reloc_center_m' in window:
        print('从第一廊入口 K 点启动，车头朝里。请先结束原厂导航并确认停车。')
        print('左进右出，端墙低位换面。第 175、406 点后沿原列降至 02 行，不计点。')
    if code == S203P18:
        print('双走廊 B-clear，沿用 15、16 号第一廊起点及朝向，车头朝入口 K。')
        print('右排 D1R-B11-C01 至 D1R-B01-C03，第 203 点后沿原列降至 02 行，不计点。')
    if code == S203E18:
        print('单走廊点 1 进站，S29 至 S01。第 203 点后沿原列降至 02 行，不计点。')
    if code in LONG_RELEASES:
        print('本趟关闭拍照和扫码。')
    if code in EGO_BACKENDS:
        print('须现场确认通道及上方净空。随车换列没有独立的空中实时点云检查。')
    print(selected['route'])
    pace = for_task(selected)
    if pace.d05s2c3:
        print(describe_pace(pace, selected))
        if pace.d05s2c3t:
            stations = track['stations']
            middle = sum(len(s['targets']) - 2 for s in stations)
            turns = sum(bool(s.get('turns')) for s in stations[:-1])
            ordinary = len(stations) - 1 - turns
            legs = ordinary + turns * len(CROSSING)
            print(f'{middle} 个中间点复用稳定时间，{ordinary} 次普通换列按需对正。'
                  f'{legs} 个空中车段核实车端停稳及新车姿后继续。')
        else:
            print('24 段上升、24 段下降，8 段直行。原地转向、停稳、起降和绕线器保持标准。')
    speed = .60 if track.get('home_profile') else .30 * pace.ugv_scale
    hold = '地面进站和起降保持原流程' if pace.d05s2c3t else '逐点悬停 1 秒'
    print(f"开包确认后载机进站约 {track['approach_m']:.2f} m，直线最高 {speed:.2f} m/s，实际按停车位复核。"
          f"起飞后车速上限 {.30 * pace.ugv_scale:.2f} m/s，{hold}。")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--site', choices=SITES, help='默认保留原图，mn_four_level 使用 1224MN 调平图')
    parser.add_argument('--level-ev', action='store_true', help='仅 mn_four_level 巡检或上锁往返，调平位姿从首帧送 PX4')
    parser.add_argument('--pace', choices=MODES, help='默认 standard。其他档位仅限调平右排 15/56/42 点')
    parser.add_argument('--uav-speed-level', type=int, choices=range(5), help='升降档位 S0～S4，默认 0')
    parser.add_argument('--ugv-speed-level', type=int, choices=range(5), help='小车档位 C0～C4，默认 0')
    parser.add_argument('--velocity-only', action='store_true', help='fast 只提升速度，不提升加速度')
    parser.add_argument('--map-dir', type=Path, help='仅供 --preview 校验离线地图目录')
    parser.add_argument('--photos', action='store_true', help='D05 计时版逐点拍照，保持原悬停时间')
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--aisle', choices=('D05', D05S2C3, D05S2C3T, *EGO_BACKENDS, 'D06', 'D07'),
                        help='签名巡检。14 至 16 号使用 D05，17 仅离线，18 号双廊右排 203 点，19 号双面 406 点。18、19 号不拍照')
    target.add_argument('--points', type=int, choices=sorted(POINT_TASKS),
                        help='右排点数，56 点仅限调平图，15、42、203 点须用 --site mn_four_level --level-ev')
    target.add_argument('--route', dest='points', choices=tuple(ROUTE_TASKS),
                        help='左排或右排转左排，须用 --site mn_four_level --level-ev')
    target.add_argument('--roundtrip', dest='points', action='store_const', const=ROUNDTRIP,
                        help='点 1 载机地面往返一次，全程上锁')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--status', action='store_true', help='只查询底座和当前任务，不启动设备')
    mode.add_argument('--attach', action='store_true', help='只接回当前 MN 终端会话，不启动底座、不准备或派发任务')
    mode.add_argument('--simulate', action='store_true', help='临时目录隔离模拟，不连接 ROS 或真实控制接口')
    mode.add_argument('--preview', action='store_true', help='预览路线和指纹，不访问设备')
    args = parser.parse_args()
    if args.aisle in OFFLINE_RELEASES and not (args.preview or args.simulate):
        parser.error('17 号已取消现场测试，仅保留预检和隔离模拟')
    if args.photos and args.aisle not in (D05S2C3T, *D05_EGO_BACKENDS):
        parser.error('--photos 仅支持 D05 计时版，查询和接回沿用原趟配置')
    if args.aisle in D05_EGO_BACKENDS and args.aisle != D05S2C3TV and not (args.photos or args.preview):
        parser.error('该阶段须开启逐点拍照')
    if args.aisle and (args.site or args.level_ev or args.status or args.attach or args.pace
                       or args.uav_speed_level is not None or args.ugv_speed_level is not None or args.velocity_only):
        parser.error('--aisle 独立绑定场地、调平与车速，支持预览、隔离模拟和 T 版逐点拍照')
    if (args.attach or args.status) and (args.pace or args.uav_speed_level is not None
                                         or args.ugv_speed_level is not None or args.velocity_only):
        parser.error('查询与接回沿用原趟配置，请勿指定提速参数')
    if args.attach and (args.site or args.points or args.level_ev):
        parser.error('--attach 自动核对当前趟次，请勿指定场地、点数、路线、往返或定位模式')
    args.site = args.site or SITE
    if args.level_ev and (args.site != 'mn_four_level' or not args.points or args.status):
        parser.error('--level-ev 仅限 --site mn_four_level 配合 --points、--route 或 --roundtrip，查询请单独使用 --status')
    try:
        check_mode(args.points, args.site, args.level_ev)
        pace = Pace(args.pace or 'standard', args.uav_speed_level or 0, args.ugv_speed_level or 0, args.velocity_only)
        if pace.mode != 'standard':
            pace.check_scope(POINT_TASKS.get(args.points), args.site, args.level_ev, False)
    except ValueError as exc:
        parser.error(str(exc))
    if args.map_dir and not args.preview:
        parser.error('--map-dir 只能与 --preview 同用')
    display = Display(args.simulate)
    try:
        if args.status:
            view = checked(board.rpc('status', {}))
            if view.get('levelEv'):
                flight = view.get('levelFlight')
                display.show('调平外部定位 · PX4 ·', '巡检 '+flight['taskId'] if flight else '地面往返专用')
            active = view.get('active') or {}
            display.show(view['state'], view.get('siteId') or '', active.get('taskId', ''),
                         active.get('state', ''), description(view))
            if active.get('taskId') in PATROL_TASKS.values():
                display.show('拍照', active.get('capturePhotos'), '本趟目录', active['outDir'])
                if active.get('photoProgress'):
                    display.show(photo_progress(active))
            elif (view.get('levelFlight') or {}).get('capturePhotos') is True:
                display.show('本趟已绑定逐点拍照')
            elif active.get('taskId') == ROUNDTRIP:
                display.show('地面往返，全程上锁。本趟目录', active['outDir'])
            return 0
        if args.aisle and (args.preview or args.simulate):
            execution = terminal_plan(args.aisle, args.map_dir)
            if args.photos:
                count = sum(len(s['targets']) for s in execution['task']['stations'])
                print(f'本趟逐点拍照 · {count} 点 · OV13855 全分辨率灰度 PNG · 沿用原悬停时间')
            if args.simulate:
                from tools.orange_task.simulate import simulate
                result = simulate(execution, photos=True) if args.photos else simulate(execution)
                print(f"隔离模拟完成 {result['progress']}/{result['total']}，未连接设备")
                if args.photos:
                    summary = result['photos']
                    print(f"模拟照片已保存 {summary['saved']}/{summary['total']}，未调用真实相机")
            return 0
        if not args.points and not args.attach and not args.aisle:
            parser.error('须指定 --attach、--aisle、--roundtrip、--route 或 --points，点数支持 ' + '、'.join(map(str, sorted(POINT_TASKS))))
        if args.level_ev:
            label = f'{args.points} ' if args.points in ROUTE_TASKS else f'{args.points} 点'
            kind = '仅限全程上锁地面往返' if args.points == ROUNDTRIP else f'{label}巡检 · 初始化期间保持着地上锁'
            display.show('调平外部定位实验 · 重定位锁定后首帧起送 PX4 · '+kind)
        if args.preview:
            preview(args.points, args.site, args.map_dir, level_ev=args.level_ev, pace=pace)
            return 0
        if not sys.stdin.isatty():
            parser.error('请用 ssh -t 打开交互终端')
        stop = Event()
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        if args.simulate:
            from mn_four_sim import simulation
            display.show('只测试终端流程，不连接设备，不录包，请勿解锁。')
            with simulation(args.site) as api:
                return run(args.points, stop, api, display, args.site, level_ev=args.level_ev, pace=pace)
        board.STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
        with (board.STATE/'mn_four.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError('车载终端已打开，请勿重复启动') from None
            if args.aisle:
                task = terminal_plan(args.aisle)['task']
                return run_imported(task, stop, board, display, request_id=uuid.uuid4().hex, photos=args.photos)
            return run(args.points, stop, board, display, args.site, level_ev=args.level_ev, attach_only=args.attach, pace=pace)
    except (OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
        display.show('操作未确认，未重发。', exc)
        if not args.simulate and not args.preview:
            if args.points == ROUNDTRIP:
                display.show('请现场确认停车、着地上锁和绳况。断线不保证停车，用 --status 核实底座。')
            else:
                display.show('请用 --status 或网页核实状态，确认停车和飞手接管。')
        return 1
    finally:
        display.clear()


if __name__ == '__main__':
    sys.exit(main())
