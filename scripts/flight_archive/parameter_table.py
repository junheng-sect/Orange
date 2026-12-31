"""巡检参数的只读视图。字段名与单位用于展示，数值只来自所选趟次。"""
from dataclasses import dataclass, field
import html
import json
import math

from tools.uav.mn_pace import (EGO_BACKENDS, EGO_STAGES, LONG_RELEASES, POINT_RELEASES,
                               STAGE_ROUTES, WALL_STAGES)


STAGE_BY_CODE = {code: number for source in (WALL_STAGES, EGO_STAGES) for number, code in source.items()}
# 仅供旧版归档解码。相同的现场编号曾签发并发版，不将旧摘要加入运行白名单。
HISTORICAL_CONCURRENT = {
    'S203P18': '6bd466b40424a6c6f49b3c690362908cd8f43abec12212b0355cb13c9e858e13',
    'D07P19': 'e8c783a614c78078c5072e4a91171a51d11c5e2ac791d75316902160ba777ad9',
}


def mapping(value):
    return value if isinstance(value, dict) else {}


def _list(value):
    return value if isinstance(value, list) else []


def _text(value):
    if value is None or isinstance(value, float) and not math.isfinite(value):
        return '未知'
    if isinstance(value, bool):
        return '是' if value else '否'
    if isinstance(value, (dict, list)):
        value = json.dumps(value, ensure_ascii=False, sort_keys=True)
    return html.escape(str(value), quote=False).replace('|', '&#124;').replace('\n', ' ').replace('\r', '')


def _line(*items):
    return '| ' + ' | '.join(_text(item) for item in items) + ' |'


def _header(*items):
    return [_line(*items), _line(*(['---'] * len(items)))]


# 仅包含显示信息，禁止在这里定义任何运行默认值或调速公式。
LABELS = dict(pair.split('=', 1) for pair in """
route=路线 stage=EGO对照编号 timing=分段计时 ego_active=EGO膨胀方式 wall_match=虚拟墙双端匹配 prior_match=点云先验双端匹配
test=任务代码 task_title=任务名称 id=导入任务 version=任务版本 profile=任务策略 end=任务结果
board_git_commit=开包提交 board_git_dirty=存在未提交改动 board_git_changed_count=工作区变更条数
site_id=场地 site_signature=场地指纹 revision=任务指纹 route_revision=路线指纹 import_digest=导入指纹
thresholds_sha256=门限指纹 station_count=车站数 target_count=巡检点数 retreat_count=回撤点数
height=起飞首点目标高度 heightFrame=高度坐标系 hover=初始悬停 delay=解锁倒计时 dwell=默认或首点悬停
landVel=任务降落速度 capturePhotos=拍照 rows=行高 rowsByFace=分面行高 level_ev=调平外部定位
total=计划拍照 saved=已保存 missed=缺拍 write_failed=写盘失败 not_reached=未到达
dll_observer=定位旁路观测 mode=提速模式 uav_level=升降档位 ugv_level=车速档位 level=升降档位
velocity_only=仅调速度 enabled=启用 z_only=仅垂向 uav_scale=升降速度倍率 ugv_scale=车速倍率
uav_acc_scale=升降加速度倍率 ugv_acc_scale=车加速度倍率 car_profile=车端档位 home_profile=进站专用档
max_vel=速度上限 max_acc=加速度上限 max_vel_z=垂向速度上限 max_acc_z=垂向加速度上限
follow_max_vel=随动速度上限 follow_max_acc=随动加速度上限 follow_tau_s=随动时间常数
follow_feed_gap_s=随动指令间隔 follow_timeout_s=随动超时 yaw_rate_deg=航向角速度
arrival_m=到点距离 arrival_deg=到点航向误差 settled_mps=停稳速度 settle_s=停稳时间
land_vel=降落速度 press_policy=下压策略 takeoff_delay_s=起飞延时 ground_drop_m=起飞面下方距离
press_fast_height_m=快速下压高度 press_fast_vz_mps=快速下压垂速 press_fast_hold_s=快速下压持续时间
press_slow_height_m=慢速下压高度 press_slow_vz_mps=慢速下压垂速 press_slow_hold_s=慢速下压持续时间
press_xy_mps=下压水平速度 press_depth_m=下压深度 press_vel=下压指令速度 press_max_vz_mps=下压垂速上限
press_timeout_s=下压超时 short_leg_m=短航段长度 lever_body=机体杆臂 sensor_offset_imu=传感器偏移
bounds_min=局部下界 bounds_max=局部上界 body_half_extent=机体半尺寸 max_map_z=地图高度上限
warehouse_min_m=仓库下界 warehouse_max_m=仓库上界 odom_timeout_s=里程计超时
future_tolerance_s=未来时间容差 fcu_timeout_s=飞控反馈超时 pairing_s=配对时间窗
alignment_s=对齐时长 alignment_scatter_m=对齐距离离散度 alignment_scatter_deg=对齐角度离散度
planner_timeout_s=规划超时 candidate_timeout_s=候选轨迹超时 mode_retry_s=切换重试间隔
mode_attempts=切换尝试次数 disarm_timeout_s=上锁超时
end_xy_m=首末站停车容差 middle_xy_m=中间站停车容差 yaw_deg=航向容差 frames=连续超限帧数
obstacle_frames=障碍确认帧数 winch=绞盘策略 terminal_aisle=终端路线 terminal_release=终端发行代号 crossover=跨侧策略
map_id=机图 map_sha256=机图指纹 ugv_map_id=车图 floor_id=楼层 track_id=车轨
calibration_sha256=标定指纹 grid_sha256=车图栅格指纹 ground_grid_sha256=地面规划栅格指纹 virtual_walls_sha256=虚拟墙指纹
prior_grid=先验文件 prior_sha256=先验文件指纹 prior_map_sha256=先验关联机图指纹 prior_bounds_m=先验边界
ego_size_x_m=规划窗口长度 ego_size_y_m=规划窗口宽度 ego_center_x_m=规划中心X ego_ceil_z_m=规划高度上界
local_max_x_m=局部X上界 local_half_y_m=局部Y半宽 local_max_z_m=局部Z上界 warehouse_max_z_m=仓库高度上界
nav_radius_m=膨胀半径 nav_half_height_m=膨胀半高 map_backend=目标地图模式 reloc_center_m=重定位中心
resolution=栅格分辨率 map_size_x=规划窗口长度 map_size_y=规划窗口宽度 map_size_z=规划窗口高度
map_center_x_active=实际中心X map_center_x=配置中心X ground_height=栅格底面 virtual_ceil_height=栅格顶面
nav_radius=膨胀半径 nav_half_height=膨胀半高 incremental_active=增量模式 rolling_active=滚动模式
column_inflation_active=柱状膨胀 incremental_layers=增量层数 column_inflation_layers=柱状层数
column_inflation=配置柱状膨胀 incremental=配置增量模式 rolling=配置滚动模式 concurrent=配置地图并发
concurrent_active=地图并发回读 virtual_walls_active_sha256=已加载虚拟墙指纹 prior_grid_active_sha256=已加载点云先验指纹
reloc_status_s=重定位状态时效 future_s=未来时间容差 spline_min_s=最短样条时长 spline_max_s=最长样条时长
high_ray_range_m=高处射线范围 window_s=时间窗 min_pass_windows=最少通过窗口数 return_margin_m=回波余量
min_reference_seconds=最少参考秒数 pose_age_s=位姿时效 pose_twist_skew_s=位姿速度时间差
head_skew_s=最新帧时间差 head_skew_duration_s=持续时间 handoff_timeout_s=交接超时
min_height_m=最低高度 max_height_m=最高高度 delay_s=倒计时 min_delay_s=最短倒计时 max_delay_s=最长倒计时
default_velocity_mps=默认速度 min_velocity_mps=最低速度 max_velocity_mps=最高速度 feedback_age_s=反馈时效
alignment_xy_m=水平对齐距离 alignment_yaw_deg=航向对齐容差 alignment_speed_mps=对齐速度 alignment_duration_s=对齐时长
stopped_s=停稳时长 scan_station_xy_m=巡检中间站容差 station_exceed_frames=站位超限帧数 mn_obstacle_frames=障碍确认帧数
rest_speed_mps=静止线速度 rest_yaw_rate_radps=静止角速度 status_s=状态时效 track_age_s=轨迹时效 connect_s=连接超时
service_wait_s=服务等待 startup_s=启动等待 stale_s=过期时间 probe_timeout_s=探测超时 max_roundtrip_s=往返延迟上限
refresh_s=刷新间隔 max_hold_s=保持时间上限 step_s=跳变时间 max_tags=目标数上限 min_frames=最少帧数
sample_variation_m=采样离散度 print_interval_s=打印间隔 score_ok=匹配评分 inlier_ok=内点比例 fit_ok=拟合质量
rmse_ok=均方根误差 degen_ok=退化指标 amb_max=歧义上限 candidate_ratio=候选比例 max_tilt_deg=最大倾角
window=确认时间窗 confirmations=确认次数 consensus_m=位置一致性 consensus_deg=角度一致性 still_m=静止位移
still_deg=静止角度 freshness=时效 timeout=超时 tries=尝试次数 fit_v_ok=验证拟合质量
""".split())
UNITS = {}
for unit, keys in {
    'm/s': 'max_vel max_vel_z follow_max_vel land_vel landVel press_vel',
    'm/s²': 'max_acc max_acc_z follow_max_acc',
    's': 'dwell hover delay window timeout freshness',
    'm': ('height rows rowsByFace lever_body sensor_offset_imu body_half_extent bounds_min bounds_max '
          'max_map_z resolution map_size_x map_size_y map_size_z map_center_x map_center_x_active '
          'ground_height virtual_ceil_height nav_radius nav_half_height rmse_ok'),
    '°/s': 'yaw_rate_deg', 'rad/s': 'rest_yaw_rate_radps', '帧': 'frames obstacle_frames min_frames',
    '倍': 'uav_scale ugv_scale uav_acc_scale ugv_acc_scale',
    '张': 'total saved missed write_failed', '点': 'not_reached',
}.items():
    UNITS.update(dict.fromkeys(keys.split(), unit))

GROUPS = dict(localization='定位', navigation='导航', prior_fusion='先验融合', follow='跟随',
              takeoff='起飞', landing='降落', roof_landing='车顶降落', ugv='小车', winch='绞盘',
              readiness='就绪', bridge='车桥', inspection='巡检', warnings='告警', relocalization='重定位')


def _unit(key):
    return UNITS.get(key, {'m': 'm', 'mps': 'm/s', 'deg': '°', 's': 's', 'frames': '帧',
                           'seconds': 's'}.get(key.rsplit('_', 1)[-1], '—'))


@dataclass
class Run:
    run: str
    request: str
    notes: list
    rows: dict = field(default_factory=dict)
    stations: list = field(default_factory=list)
    points: list = field(default_factory=list)
    frame: tuple = ()

    def add(self, group, source, values, keys='', required=False):
        for key in (keys.split() if keys else sorted(values)):
            if key not in values and not required:
                continue
            value = values.get(key)
            name = key.split('.')[-1]
            label = LABELS.get(name, group)
            if group == '全局门限':
                label = GROUPS.get(key.split('.')[0], '历史') + ' · ' + label
            if key in ('uav_level', 'level') and type(value) is int:
                value = 'S' + str(value)
            elif key == 'ugv_level' and type(value) is int:
                value = 'C' + str(value)
            self.rows[group, key] = (label, value, _unit(name), source)


def _route(run, track, dwell):
    stations, car = _list(track.get('stations')), _list(track.get('points'))
    if not stations:
        run.notes.append('未记录逐站航线，路线和点数未知')
        return
    if car:
        labels = _list(track.get('labels'))
        run.stations.append((0, labels[0] if labels else '预检起点', car[0], '—', '—', '—'))
    count = 0
    for i, item in enumerate(stations):
        station = mapping(item)
        name, yaw = station.get('name'), station.get('yaw_deg', track.get('yaw_deg'))
        change = {k: station[k] for k in ('pivot', 'turns', 'relative_yaw_deg') if k in station}
        run.stations.append((i+1, name, car[i+1] if i+1 < len(car) else None,
                             station.get('car_yaw_deg'), yaw, change or '—'))
        for role, targets in [('巡检', station.get('targets')), ('回撤', station.get('exit_via')),
                              ('返顶途经', track.get('return_via') if i == len(stations)-1 else None)]:
            for target in _list(targets):
                point = mapping(target)
                if role == '巡检':
                    count += 1
                run.points.append((count if role == '巡检' else '—', name, role, point.get('name'),
                                   point.get('xyz'), point.get('uav_map'), point.get('yaw_deg', yaw),
                                   point.get('hover_s', dwell) if role == '巡检' else '—'))
    run.add('任务', 'flight.track', dict(station_count=len(stations), target_count=count,
                                      retreat_count=len(run.points)-count))


def _photos(run, flight):
    """仅展示任务收尾时的整趟汇总。某段 bag 可能在照片写盘完成前已关包。"""
    photos = mapping(flight.get('photos'))
    if not photos and run.rows.get(('任务', 'capturePhotos'), (None, None))[1] is not True:
        return
    counts = {k: n for k in ('total', 'saved') if type(n := photos.get(k)) is int and n >= 0}
    for key in ('missed', 'write_failed', 'not_reached'):
        if isinstance(photos.get(key), list):
            counts[key] = len(photos[key])
    run.add('整趟拍照结果', 'flight.photos', counts, 'total saved missed write_failed not_reached', True)
    if photos.get('error') or len(counts) < 5:
        run.notes.append('拍照收尾有异常或缺项，请复核整趟照片清单和原图')
    elif counts['total'] != sum(counts[k] for k in ('saved', 'missed', 'write_failed', 'not_reached')):
        run.notes.append('拍照统计与总数不符，请复核整趟照片清单和原图')


def _stage(run, code, plan, grid, walls, import_digest):
    """编号只表示本趟选用的策略，实测开关仅据节点回读。"""
    number = STAGE_BY_CODE[code]
    backend = ('concurrent' if code in HISTORICAL_CONCURRENT and import_digest == HISTORICAL_CONCURRENT[code]
               else EGO_BACKENDS[code])
    run.add('巡检', 'flight.track.terminal_release', dict(stage=number))
    if code in LONG_RELEASES and run.rows.get(('任务', 'capturePhotos'), (None, None))[1] is not False:
        run.notes.append(f'{number} 号未确认关闭拍照，请核对本趟记录')
    run.add('规划配置', 'flight.track.planning', plan, 'map_backend', True)
    if plan.get('map_backend') != backend:
        run.notes.append(f'{number} 号任务的地图模式缺失或与阶段不符')
    if code not in POINT_RELEASES and not walls:
        run.notes.append(f'{number} 号任务缺少虚拟墙指纹，无法核对双端加载')
    # 旧版节点可能未回写互斥标志。配置和缺测都不能替代实际关闭的证据。
    expected = {'column_inflation_active': backend == 'column',
                'incremental_active': backend != 'column',
                'rolling_active': backend in ('rolling', 'concurrent'),
                'concurrent_active': backend == 'concurrent'}
    for key, state in expected.items():
        if type(grid.get(key)) is not bool:
            run.notes.append(f'{number} 号任务的{LABELS[key]}缺失或无效')
            run.add('规划栅格回读', '/uav_ego/grid_map', {key: None})
        elif grid[key] != state:
            run.notes.append(f'{number} 号任务的{LABELS[key]}与目标不符')


def extract(identity, doc, flight, audit, uav, imported, gates, notes):
    """任务、控制文件与开包回读分别保留。历史记录中没有的值不向当前程序查询。"""
    mission = mapping(doc.get('mission'))
    track = mapping(flight.get('track'))
    params = mapping(audit.get('parameters'))
    binding = mapping(audit.get('level_ev'))
    run = Run(identity, str(flight.get('request_id') or binding.get('request_id') or ''), notes)
    run.frame = (flight.get('map_sha256'), track.get('ugv_map_id'), track.get('calibration_sha256'),
                 flight.get('site_signature'), flight.get('map_id'))
    run.add('任务', 'flight', flight, 'test task_title end level_ev dll_observer')
    run.add('任务', 'manifest', {k: v for k, v in mission.items() if k not in flight}, 'test end')
    run.add('任务', 'flight.import_task', mapping(flight.get('import_task')), 'id version profile')
    title = imported.get('name') or mapping(flight.get('import_task')).get('name')
    if title and not flight.get('task_title'):
        run.add('任务', 'import_task.json' if imported else 'flight.import_task', dict(task_title=title))
    if imported:
        run.add('任务', 'import_task.json', imported, 'id version profile')
    for data, source in ((mission.get('parameters'), 'manifest'), (audit.get('task_parameters'), '开包附件'),
                         (flight.get('parameters'), 'flight.parameters')):
        run.add('任务', source, mapping(data), 'height heightFrame hover dwell delay landVel capturePhotos rows rowsByFace')
    _photos(run, flight)
    scan = mapping(flight.get('scan_preview'))
    if scan:
        for i, pose in enumerate(_list(scan.get('stations')), 1):
            run.stations.append((i, None, pose, None, None, '—'))
        for i, target in enumerate(_list(scan.get('targets')), 1):
            point = mapping(target)
            run.points.append((i, None, '扫码预览', point.get('name'), None, point.get('uav_map'),
                               None, point.get('seconds')))
        run.add('任务', 'flight.scan_preview', dict(station_count=len(run.stations), target_count=len(run.points)))
    else:
        _route(run, track, run.rows.get(('任务', 'dwell'), ('', None))[1])
    run.add('选用档位', 'flight.pace', mapping(flight.get('pace')), 'mode uav_level ugv_level velocity_only')
    profile = mapping(flight.get('inspection_profile'))
    run.add('选用档位', 'flight.inspection_profile', profile,
            'mode uav_level ugv_level velocity_only uav_scale ugv_scale uav_acc_scale ugv_acc_scale car_profile')
    if not profile and not scan:
        notes.append('未记录完整档位及倍率，缺项未知')
    run.add('车机协同', 'flight.stationPolicy', mapping(flight.get('stationPolicy')),
            'middle_xy_m end_xy_m yaw_deg frames obstacle_frames winch', True)
    run.add('车机协同', 'flight.track', track, 'home_profile terminal_aisle terminal_release crossover')
    control = mapping(params.get('/uav/_ego/config'))
    if not control:
        notes.append('缺少开包时的控制参数回读')
    for key in sorted((control.keys() | uav.keys()) & LABELS.keys()):
        if key == 'map_id':
            continue
        section = '起降控制' if key.startswith(('press_', 'takeoff_', 'land_', 'ground_')) else '飞行控制'
        if key in uav:
            run.add(section, 'uav.yaml', uav, key)
        if key in control:
            if key in uav and control[key] != uav[key]:
                notes.append(f'{key} 控制文件与开包回读不一致')
                run.add('控制文件差异', 'uav.yaml', uav, key)
            run.add(section, 'uav.yaml + ROS' if key in uav and uav[key] == control[key] else '/uav/_ego/config',
                    control, key)
    for group, source in [('飞行档位回读', '/uav/pace_profile'), ('升降段规划回读', '/uav_ego/row_profile'),
                          ('控制器加载回读', '/uav/loaded_config'), ('规划栅格回读', '/uav_ego/grid_map')]:
        values = mapping(params.get(source))
        if not values:
            notes.append(f'{group}未知')
        run.add(group, source, {k: v for k, v in values.items() if k in LABELS})
    plan = mapping(track.get('planning'))
    run.add('规划配置', 'flight.track.planning', {k: v for k, v in plan.items() if k in LABELS})
    if plan.get('ground_grid_sha256') and plan['ground_grid_sha256'] != track.get('grid_sha256'):
        notes.append('地面规划栅格指纹与本趟车图记录不一致')
    walls = track.get('virtual_walls_sha256')
    grid = mapping(params.get('/uav_ego/grid_map'))
    key = 'virtual_walls_active_sha256'
    manager = params.get('/map_manager/' + key)
    # 简称只用于展示。保留原任务身份，开包状态不能用当前配置或任务名代填。
    code = track.get('terminal_release') or track.get('terminal_aisle')
    staged = isinstance(code, str) and code in STAGE_BY_CODE
    if staged or code in ('D05', 'D05S2C3', 'D05S2C3T', 'D06', 'D07'):
        route = STAGE_ROUTES[STAGE_BY_CODE[code]] if staged else code[:3]
        run.add('巡检', 'flight.track', dict(route=route))
        if staged:
            _stage(run, code, plan, grid, walls, flight.get('import_digest'))
        mode = profile.get('mode')
        if mode in ('standard', 'd05s2c3', 'd05s2c3t'):
            run.add('巡检', 'flight.inspection_profile', dict(timing=mode == 'd05s2c3t'))
        active = None
        if grid.get('incremental_active') is True:
            if grid.get('column_inflation_active') is True:
                notes.append('开包回读同时启用柱状和增量膨胀，请核对原始记录')
            elif type(grid.get('rolling_active')) is bool:
                active = '滚动窗口增量' if grid['rolling_active'] else '固定窗口增量'
        elif grid.get('column_inflation_active') is True:
            active = '柱状'
        run.add('巡检', '/uav_ego/grid_map', dict(ego_active=active))
        if code in POINT_RELEASES:
            prior_key = 'prior_grid_active_sha256'
            actual = params.get('/map_manager/' + prior_key)
            expected = plan.get('prior_sha256')
            loaded = grid.get(prior_key)
            run.add('地图管理回读', '/map_manager/' + prior_key, {prior_key: actual})
            run.add('规划栅格回读', '/uav_ego/grid_map', grid, prior_key, True)
            matched = None
            if not expected:
                notes.append('缺少本趟点云先验指纹')
            for node, value in [('map_manager', actual), ('EGO', loaded)]:
                if not value:
                    notes.append(f'缺少 {node} 点云先验指纹回读')
                elif value != expected:
                    notes.append(f'{node} 点云先验指纹与本趟记录不一致')
            if expected and actual and loaded:
                matched = actual == expected == loaded
            if walls or manager or grid.get(key) or plan.get('virtual_walls'):
                matched = False
                notes.append('点云先验任务出现虚拟墙指纹，请核对本趟实际启动配置')
            run.add('巡检', '任务、map_manager、EGO', dict(prior_match=matched))
        elif walls or staged:
            matched = (manager == grid[key] == walls) if walls and manager and grid.get(key) else None
            run.add('巡检', '任务、map_manager、EGO', dict(wall_match=matched))
    if walls or manager or grid.get(key):
        run.add('地图管理回读', '/map_manager/' + key, {key: manager})
        run.add('规划栅格回读', '/uav_ego/grid_map', grid, key, True)
        for node, value in [('map_manager', manager), ('EGO', grid.get(key))]:
            if walls and not value:
                notes.append(f'缺少 {node} 虚拟墙指纹回读')
            elif value and value != walls:
                notes.append(f'{node} 虚拟墙指纹与本趟记录不一致')
    if plan.get('map_backend') in ('incremental', 'rolling', 'concurrent') and grid.get('incremental_active') is not True:
        notes.append('开包回读未确认已启用增量地图')
    run.add('地图回读', '/uav/_ego/config', control, 'map_id')
    run.add('地图回读', '开包附件', audit, 'prior_map_sha256')
    if 'map_id' not in flight:
        run.add('定位与版本', '开包附件' if audit.get('map_id') else 'manifest',
                audit if audit.get('map_id') else doc, 'map_id')
    run.add('定位与版本', 'flight', flight, 'site_id map_id map_sha256 site_signature revision route_revision import_digest thresholds_sha256')
    run.add('定位与版本', 'flight.track', track, 'track_id floor_id ugv_map_id grid_sha256 calibration_sha256 virtual_walls_sha256')
    for key in ('board_git_commit', 'board_git_dirty', 'board_git_changed_count'):
        run.add('定位与版本', '开包附件' if key in audit else 'manifest', audit if key in audit else doc, key, True)
    if audit.get('board_git_dirty', doc.get('board_git_dirty')):
        notes.append('板端开包时存在未提交改动，仅凭提交号不能完整还原程序')
    notes.extend(str(note) for note in _list(flight.get('parameter_notes')))
    notes.extend(str(note) for note in _list(audit.get('notes')) if '参数服务器' in str(note) or '巡检' in str(note)
                 or str(note).startswith('开包未读到 /uav'))
    run.add('全局门限', 'flight.thresholds', {f'{group}.{key}': value for group, items in gates.items()
                                        for key, value in mapping(items).items()})
    return run


def _summary(run):
    title = run.rows.get(('任务', 'task_title'), run.rows.get(('任务', 'test')))
    return f"{_text(title[1] if title else None)} · {_text(run.request or None)} · {_text(run.run)}"


def _warnings(run):
    if not run.notes:
        return []
    return ['> ' + _text('。'.join(dict.fromkeys(run.notes))) + '。', '']


def _overview(run):
    fields = (('任务', 'target_count'), ('任务', 'dwell'), ('选用档位', 'uav_level'),
              ('选用档位', 'ugv_level'), ('飞行控制', 'max_vel_z'), ('升降段规划回读', 'max_vel_z'),
              ('飞行控制', 'follow_max_vel'), ('车机协同', 'middle_xy_m'), ('起降控制', 'press_policy'))
    if ('巡检', 'route') in run.rows:
        summary = [('巡检', 'route'), ('巡检', 'stage'), ('巡检', 'timing'), ('任务', 'capturePhotos'),
                   ('规划配置', 'map_backend'), ('巡检', 'ego_active'), ('规划栅格回读', 'concurrent_active'),
                   ('巡检', 'wall_match'), ('巡检', 'prior_match'), ('定位与版本', 'map_id'),
                   ('定位与版本', 'ugv_map_id'), ('定位与版本', 'board_git_commit')]
        fields = tuple(pair for pair in summary if pair in run.rows) + fields
    lines = _header('常用参数', '数值', '单位', '来源')
    for group, key in fields:
        label, value, unit, source = run.rows.get((group, key), (LABELS[key], None, _unit(key), '未记录'))
        lines.append(_line(f'{group} · {label}', value, unit, source))
    return lines


def render(run):
    lines = ['# 巡检参数表', '', _summary(run), '',
             '本表记录计划和开包回读。速度为配置限值，逐点航线不代表已完成进度。', '']
    lines += _overview(run) + [''] + _warnings(run)
    groups = list(dict.fromkeys(group for group, _ in run.rows))
    for group in groups:
        lines += [f'## {group}', ''] + _header('参数', '字段', '数值', '单位', '来源')
        for (section, key), (label, value, unit, source) in run.rows.items():
            if section == group:
                lines.append(_line(label, key, value, unit, source))
        lines.append('')
    if run.stations:
        lines += ['## 车站与换列', '', '取自 flight.track 或扫码任务的 flight.scan_preview。第 0 行为预检起点，不计车站数。车站坐标按车图记录，车头与机头角度为联合图航向。', '']
        lines += _header('站序', '站名', '车图 x, y, yaw（m, m, rad）', '车头（°）', '机头（°）', '转向设置')
        lines += [_line(*row) for row in run.stations]
        lines += ['', '## 逐点计划', '', '逐点 hover_s 优先，其次使用本趟 dwell。回撤和返顶途经点不计巡检进度。扫码预览取自本趟计划的 seconds。', '']
        lines += _header('点序', '站名', '动作', '点名', 'map XYZ（m）', 'uav_map XYZ（m）', '航向（°）', '悬停（s）')
        lines += [_line(*row) for row in run.points]
    return '\n'.join(lines)


def _route_diff(left, right):
    lines = ['## 路线变化', '']
    if not left.stations or not right.stations:
        return lines + ['至少一趟缺少逐站记录，无法比较路线。']
    same_frame = all(left.frame[:3]) and left.frame == right.frame
    if not same_frame:
        lines += ['地图或标定不同或未确认，跳过坐标及航向对比。', '']
    changes = []
    for title, a, b, fields, spatial in [
        ('车站', left.stations, right.stations, ('站序', '站名', '车图 x/y/yaw', '车头°', '机头°', '转向'), {2, 3, 4}),
        ('航点', left.points, right.points, ('点序', '站名', '动作', '点名', 'map XYZ', 'uav_map XYZ', '航向°', '悬停秒'), {4, 5, 6}),
    ]:
        for index in range(max(len(a), len(b))):
            old = a[index] if index < len(a) else None
            new = b[index] if index < len(b) else None
            columns = [i for i in range(len(fields)) if (same_frame or i not in spatial)
                       and (not old or not new or old[i] != new[i])]
            if not columns:
                continue
            def describe(row):
                if not row:
                    return '—'
                return '，'.join(f'{fields[i]} {row[i] if row[i] is not None else "未知"}' for i in columns)
            label = (old or new)[1 if title == '车站' else 3]
            changes.append(_line(title, index+1, label, describe(old), describe(new)))
    if changes:
        lines += ['按计划行序对照，含预检起点和回撤行。坐标单位为 m，车图 yaw 单位为 rad。', '']
        lines += _header('类型', '行序', '对照名称', '基准', '目标') + changes
    else:
        lines.append('可比的航线字段相同。')
    return lines


def compare(left, right):
    lines = ['# 巡检参数对比', '', '**基准**　' + _summary(left), ''] + _warnings(left)
    lines += ['**目标**　' + _summary(right), ''] + _warnings(right)
    changes = []
    for group, key in dict.fromkeys([*left.rows, *right.rows]):
        a, b = left.rows.get((group, key)), right.rows.get((group, key))
        label, _, unit, _ = a or b
        old, new = a[1] if a else None, b[1] if b else None
        if old == new and isinstance(old, bool) == isinstance(new, bool):
            continue
        state = '变更'
        if not a or not b:
            state = '新增记录' if b else '缺少记录'
            if group == '全局门限' and any(k[0] == group for k in (left.rows if b else right.rows)):
                state = '新增' if b else '删除'
        elif old is None or new is None:
            state = '缺失'
        changes.append(_line(state, group, label, key, old, new, unit,
                             a[3] if a and b and a[3] == b[3] else f'{a[3] if a else "—"} → {b[3] if b else "—"}'))
    lines += ['## 参数变化', '', '缺少记录的值保留为未知，不能据此认定功能已关闭。', '']
    if changes:
        lines += _header('状态', '分组', '参数', '字段', '基准', '目标', '单位', '来源') + changes
    else:
        lines.append('可比参数没有变化。')
    return '\n'.join(lines + [''] + _route_diff(left, right))
