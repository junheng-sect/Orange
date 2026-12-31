#!/usr/bin/env python3
"""读开包时的配置与封包后的原始日志。此进程没有 ROS 发布者、控制服务或飞控连接。"""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
from xmlrpc.client import ServerProxy, Transport

if __package__:
    from .recording_quality import inspect_bag
else:
    from recording_quality import inspect_bag

ROOT = Path(__file__).resolve().parents[2]
# Never archive the whole parameter server, .env, command lines, or device endpoints.
PARAM_KEYS = (
    '/uav/_ego/config', '/uav_ego/grid_map/prior_map_sha256',
    '/mapping', '/preprocess', '/degeneracy', '/common/time_sync_en',
    '/common/time_offset_lidar_to_imu', '/filter_size_map', '/filter_size_surf',
    '/point_filter_num', '/max_iteration', '/feature_extract_enable',
    '/uav_0_ego_planner_node/grid_map/prior_map_sha256', '/mavros/param',
)
# 只在巡检开包时各读一次。保留节点输出的实际档位与几何，排除路径和其他私有字段。
INSPECTION_KEYS = {
    '/map_manager/prior_grid_active_sha256': None,
    '/map_manager/virtual_walls_active_sha256': None,  # 仅虚拟墙任务有此标量，避免读取节点整棵参数树。
    '/uav/pace_profile': ('mode', 'level', 'ugv_level', 'velocity_only', 'follow_max_vel', 'follow_max_acc'),
    '/uav_ego/row_profile': ('enabled', 'level', 'velocity_only', 'z_only',
                             'max_vel', 'max_acc', 'max_vel_z', 'max_acc_z'),
    '/uav/loaded_config': ('press_policy', 'bounds_min', 'bounds_max'),
    '/uav_ego/grid_map': ('map_size_x', 'map_size_y', 'map_size_z', 'map_center_x', 'map_center_x_active',
                          'resolution', 'ground_height', 'virtual_ceil_height', 'nav_radius', 'nav_half_height',
                          'incremental', 'incremental_active', 'incremental_layers', 'rolling', 'rolling_active',
                          'concurrent', 'concurrent_active',
                          'column_inflation', 'column_inflation_active', 'column_inflation_layers',
                          'virtual_walls_active_sha256', 'prior_grid_active_sha256'),
}
TASK_KEYS = ('height_m', 'height', 'distance_m', 'land_vel_mps', 'hover_s', 'delay_s',
             'follow_profile', 'ugv_mode', 'real_output', 'MPC_TKO_RAMP_T')
SENSITIVE = re.compile(r'password|passwd|secret|token|credential|host|address|url|endpoint|serial|(^|_)ip($|_)', re.I)


class _Timeout(Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 0.5
        return conn


def safe_values(value):
    if isinstance(value, dict):
        return {k: safe_values(v) for k, v in value.items()
                if not SENSITIVE.search(k) and re.fullmatch(r'[a-zA-Z_0-9]+', k)}
    if isinstance(value, (tuple, list)):
        return [safe_values(x) for x in value[:128]]
    if isinstance(value, str) and re.fullmatch(r'[a-zA-Z0-9_/-]{1,150}', value):
        return value.rsplit('/', 1)[-1]
    if isinstance(value, (int, float)) and math.isfinite(value):
        return value
    return None


def read_parameters(uri, *, inspection=False, notes=None):
    values = {}
    if notes is None:
        notes = []
    if not uri:
        notes.append('未配置 ROS 参数服务器，开包参数回读不可用')
        return values
    with ServerProxy(uri, transport=_Timeout()) as server:
        for key in PARAM_KEYS:
            try:
                code, _, value = server.getParam('/rc_record_audit', key)
            except Exception as exc:
                notes.append(f'开包未读到 {key}（{type(exc).__name__}）')
                return values  # 参数服务断开时保留已读项目，不逐项等待连接超时。
            if code != 1:
                continue
            if key == '/mavros/param':
                # Cached numeric settings only. Never trigger a MAVLink parameter transfer.
                if not isinstance(value, dict):
                    continue
                value = {k: v for k, v in value.items() if isinstance(v, (int, float))
                         and k.startswith(('MC_', 'MPC_', 'EKF2_', 'SDLOG_', 'IMU_', 'RC_MAP_AUX'))}
            values[key] = safe_values(value)
        if inspection:
            for key, fields in INSPECTION_KEYS.items():
                try:
                    code, _, value = server.getParam('/rc_record_audit', key)
                    if fields is None:
                        if code == 1 and isinstance(value, str) and re.fullmatch(r'[0-9a-f]{64}', value):
                            values[key] = value
                        continue
                    if code != 1 or not isinstance(value, dict):
                        notes.append(f'开包未读到 {key}')
                        continue
                    values[key] = safe_values({k: value[k] for k in fields if k in value})
                except Exception as exc:
                    notes.append(f'开包未读到 {key}（{type(exc).__name__}）')
    return values


def git_snapshot(root):
    def git(*args):
        return subprocess.check_output(
            ['git', '--no-optional-locks', '-C', str(root), *args],
            stderr=subprocess.DEVNULL, timeout=2, text=True).strip()
    commit = git('rev-parse', 'HEAD')
    changes = git('status', '--porcelain', '--untracked-files=normal')
    return dict(board_git_commit=commit, board_git_dirty=bool(changes),
                board_git_changed_count=len(changes.splitlines()))


def capture(start):
    notes = []
    config = dict(recorder=start['recorder'], opened_ns=start['opened_ns'],
                  captured_ns=time.time_ns(), notes=notes, parameters={},
                  board_git_commit=None, board_git_dirty=None)
    try:
        config['parameters'] = read_parameters(os.environ.get('ROS_MASTER_URI'),
                                               inspection=start.get('prefix', '').startswith('uav_mn_four'),
                                               notes=notes)
    except Exception as exc:
        notes.append('参数服务器不可用：' + type(exc).__name__)
    try:
        config.update(git_snapshot(ROOT))
    except (OSError, subprocess.SubprocessError, UnicodeError):
        notes.append('无法读取板端 Git 版本或工作区状态')
    params = config['parameters']
    if not params.get('/mavros/param'):
        notes.append('未读到 MAVROS 飞控参数缓存，请以配对 ULog 为准')
    nav = params.get('/uav/_ego/config') or params.get('/uav_nav/config') or {}
    if isinstance(nav, dict):
        config['map_id'] = Path(str(nav['map_id'])).name if nav.get('map_id') else None
    prior = (params.get('/uav_ego/grid_map/prior_map_sha256') or
             params.get('/uav_0_ego_planner_node/grid_map/prior_map_sha256'))
    if isinstance(prior, str) and re.fullmatch(r'[0-9a-fA-F]{64}', prior):
        config['prior_map_sha256'] = prior
    return config


def attach_mission(config, path, prefix, closed_ns):
    # A directory may contain several recording segments or several tasks.
    candidates = []
    for p in path.parent.glob('flight_*.json'):
        try:
            if p.is_symlink() or p.stat().st_size > 16 * 1024 * 1024:
                continue
            flight = json.loads(p.read_text(encoding='utf-8'))
            if not isinstance(flight, dict) or flight.get('test') != prefix:
                continue
            start = float(flight['start_wall'])
            end = float(flight.get('end_wall') or closed_ns / 1e9)
            if start <= closed_ns / 1e9 and end >= config['opened_ns'] / 1e9:
                candidates.append((p.name, flight))
        except (KeyError, OSError, TypeError, ValueError):
            continue
    if len(candidates) != 1:
        config['notes'].append('未找到唯一同任务且时间相交的 flight JSON')
        return
    name, flight = candidates[0]
    config['flight_file'] = name
    if prefix.startswith('uav_mn_four') and flight.get('level_ev') is True:
        config['level_ev'] = safe_values({k: flight.get(k) for k in
                                         ('session_id', 'request_id', 'site_id', 'revision', 'route_revision')})
    params = flight.get('parameters')
    values = dict(params) if isinstance(params, dict) else {}
    values.update({k: flight[k] for k in TASK_KEYS if k in flight})
    config['task_parameters'] = safe_values(values)
    track = flight.get('track')
    if isinstance(track, dict):
        config['track'] = safe_values({k: track.get(k) for k in
                                       ('track_id', 'ugv_map_id', 'grid_sha256', 'virtual_walls_sha256', 'calibration_sha256',
                                        'length_m', 'transfer_map_z', 'center_standoff_m')})
    if flight.get('map_id'):
        config['map_id'] = safe_values(Path(str(flight['map_id'])).name)


def write_report(path, data):
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                     prefix='.' + path.name, delete=False) as f:
        tmp = Path(f.name)
        try:
            json.dump(data, f, indent=2, ensure_ascii=False, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)


def finalize(start, end, config):
    path = Path(start['path'])
    prefix = start['prefix']
    before = path.stat()
    errors = list(end.get('errors', []))
    recorder = start.get('recorder', {})
    try:
        requested = recorder.get('topics', []) + recorder.get('skipped_topics', [])
        result = inspect_bag(path, prefix, counts=end.get('counts'), requested=requested,
                             sections=recorder.get('record_sections'), rules=recorder.get('quality_rules'))
    except Exception as exc:
        result = dict(state='bad', detail='无法读取录包：%s' % str(exc)[:200], topics=[])
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(block)
    after = path.stat()
    if (before.st_ino, before.st_mtime_ns, before.st_size) != (after.st_ino, after.st_mtime_ns, after.st_size):
        raise ValueError('检查期间原包发生变化，不发布检查结果')
    identity = dict(schema_version=1, bag_name=path.name, bag_size=after.st_size,
                    bag_sha256=checksum.hexdigest(), prefix=prefix, closed_ns=end['closed_ns'])
    for name in ('registry_sha256', 'selection', 'record_sections'):
        if name in recorder:
            identity[name] = recorder[name]
    config.update(identity)
    attach_mission(config, path, prefix, end['closed_ns'])
    result.update(identity, write_errors=errors, write_counts=end.get('counts', {}),
                  received_counts=end.get('received', {}), latched_counts=end.get('latched', {}))
    if 'level_ev' in config:
        # 只检查已封包的实验数据，绝不参与飞行就绪、行车或关包控制。
        expected = ['/fastlio/level_start', '/fastlio/odom_world_raw', '/fastlio/odom_world',
                    '/fastlio/velocity_world', '/mavros/vision_pose/pose_cov', '/mavros/local_position/odom',
                    '/mavros/local_position/velocity_local', '/mavros/estimator_status', '/uav_reloc/result',
                    '/tf_static', '/tf', '/uav/odom', '/ugv/odom', '/winch/state', '/winch/duty']
        actual = {row['topic']: row['count'] for row in result['topics']}
        result['level_ev_missing'] = [topic for topic in expected if not actual.get(topic)]
        if result['level_ev_missing'] and result['state'] != 'bad':
            result.update(state='warn', detail='调平巡检录包缺少 ' + '、'.join(result['level_ev_missing'])
                          + '。' + result['detail'])
    for row in result['topics']:
        row['received'] = result['received_counts'].get(row['topic'], 0)
        row['latched'] = result['latched_counts'].get(row['topic'], 0)
    if errors:
        result.update(state='bad', detail=errors[0])
    try:
        write_report(path.with_suffix('.experiment_config.json'), config)
    except (OSError, ValueError, TypeError):
        result.update(state='bad', detail='实验参数快照保存失败。' + result['detail'])
    write_report(path.with_suffix('.recording_quality.json'), result)


if __name__ == '__main__':
    os.nice(12)
    opened = json.loads(sys.stdin.readline())
    snapshot = capture(opened)
    line = sys.stdin.readline()
    closed = json.loads(line) if line else dict(closed_ns=time.time_ns(), errors=['录包器异常退出，未收到封包结果'])
    # A backlog of large point-cloud bags must not spawn parallel scans of the
    # same drive. Only the readback workers take this advisory lock.
    with Path(__file__).open('rb') as script:
        fcntl.flock(script.fileno(), fcntl.LOCK_EX)
        finalize(opened, closed, snapshot)
