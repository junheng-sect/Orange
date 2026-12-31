"""离线归档副本，无需使用生产配置、ROS 或设备。"""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from . import params


class Reports(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.stem = 'uav_mn_four_000001'
        self.flight = 'flight_uav_mn_four.json'
        self.audit = self.stem + '.experiment_config.json'

    def trip(self, label='a', points=203, map_sha='a'*64):
        folder = self.root / label
        folder.mkdir()
        gates = dict(ugv=dict(station_exceed_frames=3), follow=dict(pose_age_s=.35))
        gate_hash = params._digest(gates)
        stations = []
        for n in range(0, points, 7):
            targets = [dict(name=f'P{i}', xyz=[1, 2, i], uav_map=[0, 0, i], yaw_deg=90)
                       for i in range(n+1, n+8)]
            targets[-1]['hover_s'] = .5
            stations.append(dict(name=f'S{n}', targets=targets))
        stations[0]['exit_via'] = stations[0]['targets'][-2::-1]
        track = dict(stations=stations, ugv_map_id='map', calibration_sha256='b'*64,
                     points=[[i, 1, 0] for i in range(len(stations)+1)],
                     planning=dict(press_policy='standard'), return_via=stations[-1]['targets'][:2])
        flight = dict(test='uav_mn_four', request_id=label*32, end='ABORTED', task_title='短程|调试',
                      thresholds=dict(values=gates, sha256=gate_hash), thresholds_sha256=gate_hash,
                      parameters=dict(dwell=1., delay=3), track=track, map_sha256=map_sha,
                      inspection_profile=dict(mode='fast', uav_level=2, ugv_level=3, velocity_only=False,
                                              uav_scale=1.5, ugv_scale=1.5, car_profile='c3'),
                      stationPolicy=dict(middle_xy_m=.08))
        info = dict(name=self.stem + '.bag', size=1, sha256='a'*64)
        readings = {'/uav/_ego/config': dict(max_vel_z=.3, press_policy='standard'),
                    '/uav_ego/row_profile': dict(level=2, z_only=True, max_vel_z=.43),
                    '/uav/pace_profile': dict(mode='fast', level=2, ugv_level=3, velocity_only=False),
                    '/uav_ego/grid_map': dict(nav_radius=.5, column_inflation_active=True, concurrent_active=True),
                    '/mavros/param': dict(MPC_XY_P=1234)}
        audit = dict(schema_version=1, bag_name=info['name'], bag_size=info['size'], bag_sha256=info['sha256'],
                     parameters=readings, board_git_dirty=True, board_git_commit='1'*40)
        (folder / self.flight).write_text(json.dumps(flight))
        (folder / self.audit).write_text(json.dumps(audit))
        (folder / 'uav.yaml').write_text('max_vel_z: 0.3\npress_policy: standard\nhost: private\n')
        (folder / 'manifest.json').write_text(json.dumps(dict(run_id=f'2026-01-01/123456_{self.stem}', files=[info])))
        self.rehash(folder)
        return folder

    def rehash(self, folder):
        path = folder / 'manifest.json'
        doc = json.loads(path.read_text())
        doc['files'] = doc['files'][:1] + [dict(name=f.name, size=f.stat().st_size,
            sha256=hashlib.sha256(f.read_bytes()).hexdigest()) for f in sorted(folder.iterdir())
            if f.name != 'manifest.json' and f.suffix in ('.json', '.yaml') and not f.is_symlink()]
        path.write_text(json.dumps(doc))

    def change(self, folder, file, **values):
        path = folder / file
        path.write_text(json.dumps(dict(json.loads(path.read_text()), **values)))
        self.rehash(folder)

    def test_complete_route_profiles_and_repeated_generation(self):
        for label, count in [('a', 203), ('b', 406)]:
            folder = self.trip(label, count)
            originals = {p: p.read_bytes() for p in folder.iterdir()}
            report = params.auto_report(folder)
            mtime = report.stat().st_mtime_ns
            self.assertEqual(params.show(folder).stat().st_mtime_ns, mtime)
            self.assertTrue(all(p.read_bytes() == data for p, data in originals.items()))
            text = report.read_text()
            self.assertEqual(text.count(' | 巡检 | P'), count)
            self.assertEqual(text.count(' | 回撤 | P'), 6)
            self.assertEqual(text.count(' | 返顶途经 | P'), 2)
            self.assertIn(f'| {count} | S{count-7} | 巡检 | P{count} |', text)
            for item in ('ABORTED', '未提交改动', 'S2', 'C3', '0.43', '0.3', 'concurrent_active',
                         'follow.pose_age_s', '短程&#124;调试', '90 | 0.5 |', '90 | 1.0 |'):
                self.assertIn(item, text)
            for item in ('MPC_XY_P', 'private', '未知的旧值'):
                self.assertNotIn(item, text)

    def test_combined_ground_grid_ego_walls_and_trip_photos(self):
        folder = self.trip(points=56)
        track = json.loads((folder / self.flight).read_text())['track']
        track.update(terminal_aisle='D05S2C3T', terminal_release='D05S2C3TV',
                     grid_sha256='d'*64, virtual_walls_sha256='e'*64)
        track['planning'].update(map_backend='incremental', virtual_walls=dict(sha256='e'*64),
                                 ground_grid_sha256='d'*64)
        self.change(folder, self.flight, track=track, parameters=dict(capturePhotos=True),
                    inspection_profile=dict(mode='d05s2c3t', uav_level=2, ugv_level=3),
                    photos=dict(total=56, saved=53, missed=['A'], write_failed=['B'], not_reached=['C']))
        readings = {'/map_manager/virtual_walls_active_sha256': 'e'*64,
                    '/uav_ego/grid_map': dict(incremental_active=True, incremental_layers=85, rolling_active=False,
                                              virtual_walls_active_sha256='e'*64, column_inflation=False)}
        self.change(folder, self.audit, parameters=readings)
        text = params.auto_report(folder).read_text()
        top = text.split('## 任务')[0]
        for item in ('路线 | D05', '分段计时 | 是', '拍照 | 是', 'EGO膨胀方式 | 固定窗口增量',
                     '虚拟墙双端匹配 | 是', '开包提交 | ' + '1'*40):
            self.assertIn(item, top)
        for item in ('| grid_sha256 | '+'d'*64, 'virtual_walls_sha256 | '+'e'*64, 'map_backend | incremental',
                     'ground_grid_sha256 | '+'d'*64, 'terminal_release | D05S2C3TV',
                     'incremental_active | 是', 'incremental_layers | 85', 'column_inflation | 否',
                     'capturePhotos | 是', 'total | 56 | 张', 'saved | 53 | 张', 'missed | 1 | 张',
                     'write_failed | 1 | 张', 'not_reached | 1 | 点'):
            self.assertIn(item, text)
        self.assertEqual(text.count('| virtual_walls_active_sha256 | '+'e'*64), 2)
        self.assertNotIn('拍照统计与总数不符', text)
        del readings['/map_manager/virtual_walls_active_sha256']
        readings['/uav_ego/grid_map'] = dict(virtual_walls_active_sha256='c'*64)
        self.change(folder, self.audit, parameters=readings)
        self.change(folder, self.flight, photos=dict(error='private'))
        text = params.show(folder).read_text()
        self.assertIn('EGO膨胀方式 | 未知', text)
        self.assertIn('虚拟墙双端匹配 | 未知', text)
        for item in ('缺少 map_manager 虚拟墙指纹回读', 'EGO 虚拟墙指纹与本趟记录不一致',
                     '开包回读未确认已启用增量地图', 'saved | 未知', '拍照收尾有异常'):
            self.assertIn(item, text)
        self.assertNotIn('private', text)

    def test_rollback_record_does_not_inherit_planned_ego(self):
        folder = self.trip(points=56)
        track = json.loads((folder/self.flight).read_text())['track']
        track.update(terminal_aisle='D05S2C3T', planning=dict(prior_grid='prior_grid_rack.bin'))
        self.change(folder, self.flight, track=track, inspection_profile=dict(mode='d05s2c3t'))
        params_on_board = {'/uav_ego/grid_map': dict(column_inflation_active=True)}
        self.change(folder, self.audit, parameters=params_on_board)
        text = params.show(folder).read_text()
        self.assertIn('EGO膨胀方式 | 柱状', text)
        self.assertNotIn('虚拟墙双端匹配', text)
        params_on_board['/uav_ego/grid_map']['incremental_active'] = True
        self.change(folder, self.audit, parameters=params_on_board)
        text = params.show(folder).read_text()
        self.assertIn('同时启用柱状和增量', text)
        self.assertIn('EGO膨胀方式 | 未知', text)

    def test_point_stage_prior_readback_is_required_and_exclusive(self):
        for n, release, route in ((15, 'D05P15', 'D05'), (16, 'D05P16', 'D05'), (17, 'D05P17', 'D05'),
                                  (18, 'S203P18', 'S203'), (19, 'D07P19', 'D07')):
            folder = self.trip(str(n), points={18: 203, 19: 406}.get(n, 56))
            track = json.loads((folder/self.flight).read_text())['track']
            track.update(terminal_aisle='D05S2C3T', terminal_release=release)
            backend = {15: 'incremental', 17: 'concurrent'}.get(n, 'rolling')
            track['planning'].update(map_backend=backend, prior_sha256='f'*64)
            self.change(folder, self.flight, track=track)
            grid = dict(incremental_active=True, column_inflation_active=False, rolling_active=n>=16,
                        concurrent_active=n==17, prior_grid_active_sha256='f'*64)
            readings = {'/uav_ego/grid_map': grid, '/map_manager/prior_grid_active_sha256': 'f'*64}
            for key, expected in (('f'*64, '是'), ('d'*64, '否'), (None, '未知')):
                grid['prior_grid_active_sha256'] = key
                self.change(folder, self.audit, parameters=readings)
                text = params.show(folder).read_text()
                self.assertIn(f'点云先验双端匹配 | {expected}', text)
                self.assertIn(f'EGO对照编号 | {n}', text)
                self.assertIn(f'路线 | {route}', text)
                self.assertNotIn('缺少虚拟墙指纹', text)
            grid.update(prior_grid_active_sha256='f'*64, virtual_walls_active_sha256='a'*64)
            self.change(folder, self.audit, parameters=readings)
            self.assertIn('点云先验双端匹配 | 否', params.show(folder).read_text())

    def test_long_scan_archive_disambiguates_same_code_by_digest(self):
        from .parameter_table import HISTORICAL_CONCURRENT
        from tools.uav.mn_pace import EGO_DIGESTS
        for code, old in HISTORICAL_CONCURRENT.items():
            folder = self.trip(code)
            track = json.loads((folder/self.flight).read_text())['track']
            track.update(terminal_aisle='D05S2C3T', terminal_release=code)
            track['planning'].update(map_backend='concurrent', prior_sha256='f'*64)
            grid = dict(incremental_active=True, rolling_active=True, column_inflation_active=False,
                        concurrent_active=True, prior_grid_active_sha256='f'*64)
            self.change(folder, self.audit, parameters={'/uav_ego/grid_map':grid})
            self.change(folder, self.flight, track=track, import_digest=old)
            text = params.show(folder).read_text()
            self.assertNotIn('与阶段不符', text)
            self.assertNotIn('地图并发回读与目标不符', text)
            self.change(folder, self.flight, import_digest=EGO_DIGESTS[code])
            text = params.show(folder).read_text()
            self.assertIn('与阶段不符', text)
            self.assertIn('地图并发回读与目标不符', text)

    def test_d05_stage_plan_and_observed_modes(self):
        previous = None
        for number, release, backend, active in (
            (14, 'D05E14', 'column', '柱状'), (15, 'D05S2C3TV', 'incremental', '固定窗口增量'),
            (16, 'D05E16', 'rolling', '滚动窗口增量'), (17, 'D05E17', 'concurrent', '滚动窗口增量')):
            folder = self.trip(str(number), points=56)
            track = json.loads((folder/self.flight).read_text())['track']
            track.update(terminal_aisle='D05S2C3T', terminal_release=release, virtual_walls_sha256='e'*64)
            track['planning'].update(map_backend=backend)
            self.change(folder, self.flight, track=track)
            grid = dict(incremental_active=number != 14, column_inflation_active=number == 14,
                        rolling_active=number >= 16, concurrent_active=number == 17,
                        virtual_walls_active_sha256='e'*64)
            readings = {'/uav_ego/grid_map': grid, '/map_manager/virtual_walls_active_sha256': 'e'*64}
            self.change(folder, self.audit, parameters=readings)
            text = params.show(folder).read_text().split('## 任务')[0]
            for row in ('路线 | D05', f'EGO对照编号 | {number}', f'目标地图模式 | {backend}',
                        f'EGO膨胀方式 | {active}', '虚拟墙双端匹配 | 是',
                        '地图并发回读 | ' + ('是' if number == 17 else '否')):
                self.assertIn(row, text)
            self.assertNotIn('与目标不符', text)
            if number == 17:
                self.assertIn('concurrent_active | 否 | 是', params.diff(previous, folder).read_text())
            previous = folder
        # 并发配置缺少节点证据或被关闭时，不能仅靠代码、任务号或期望配置认定已启用。
        grid['concurrent'] = True
        del grid['concurrent_active']
        self.change(folder, self.audit, parameters=readings)
        text = params.show(folder).read_text()
        self.assertIn('地图并发回读 | 未知', text)
        self.assertIn('地图并发回读缺失或无效', text)
        grid.update(concurrent_active=False, rolling_active=False)
        self.change(folder, self.audit, parameters=readings)
        text = params.show(folder).read_text()
        for msg in ('地图并发回读 | 否', '地图并发回读与目标不符', '滚动模式与目标不符', 'EGO膨胀方式 | 固定窗口增量'):
            self.assertIn(msg, text)
        track.pop('virtual_walls_sha256')
        track['planning']['map_backend'] = 'rolling'
        self.change(folder, self.flight, track=track)
        text = params.show(folder).read_text()
        for msg in ('虚拟墙双端匹配 | 未知', '虚拟墙指纹，无法核对双端加载', '地图模式缺失或与阶段不符'):
            self.assertIn(msg, text)

    def test_full_scans_report_release_route_independently_of_drive_mode(self):
        for stage, release, route, count in [('18','S203E18','S203',203), ('19','D07E19','D07',406)]:
            folder = self.trip(stage, points=count)
            track = json.loads((folder/self.flight).read_text())['track']
            track.update(terminal_aisle='D05S2C3T', terminal_release=release, virtual_walls_sha256='e'*64)
            track['planning'].update(map_backend='concurrent')
            self.change(folder, self.flight, track=track, parameters=dict(capturePhotos=False))
            self.change(folder, self.audit, parameters={})
            text = params.show(folder).read_text()
            for row in (f'路线 | {route}', f'EGO对照编号 | {stage}', '地图并发回读 | 未知', '拍照 | 否'):
                self.assertIn(row, text)
            self.assertNotIn('未确认关闭拍照', text)
            self.change(folder, self.flight, parameters=dict(capturePhotos=True))
            self.assertIn('未确认关闭拍照', params.show(folder).read_text())

    def test_diff_uses_only_selected_runs_and_respects_frames(self):
        left, right = self.trip(), self.trip('b', map_sha='c'*64)
        self.change(right, self.flight, stationPolicy=dict(middle_xy_m=.05),
                    parameters=dict(delay=3., dwell=1.), inspection_profile=dict(ugv_level=2, velocity_only=True,
                                                                              car_profile='v2'))
        values = {'/uav/_ego/config': dict(press_policy='fast_depth', max_vel_z=.3)}
        self.change(right, self.audit, parameters=values)
        data = params.diff(left, right)
        self.assertEqual(data.name, '参数对比_aaaaaaaa.md')
        self.assertEqual(data.parent, right)
        text = data.read_text()
        for part in ('0.08 | 0.05', 'standard | fast_depth', '控制文件与开包回读不一致', 'C2', 'v2', '缺少记录', '跳过坐标'):
            self.assertIn(part, text)
        self.assertNotIn('解锁倒计时', text)
        self.assertNotIn('[1, 2, 203]', text)
        self.assertFalse((left / '参数表.md').exists())

    def test_changed_route_and_deleted_gate(self):
        a, b = self.trip(), self.trip('b')
        track = json.loads((b/self.flight).read_text())['track']
        track['stations'][-1]['targets'][-1]['hover_s'] = .25
        values = dict(ugv=dict(station_exceed_frames=3, extra=10))
        digest = params._digest(values)
        self.change(b, self.flight, track=track, thresholds_sha256=digest,
                    thresholds=dict(values=values, sha256=digest))
        text = params.diff(a,b).read_text()
        for part in ('新增 | 全局门限', '删除 | 全局门限', 'P203', '0.25'):
            self.assertIn(part, text)

    def test_missing_legacy_and_untrusted_evidence(self):
        folder = self.trip()
        self.change(folder, self.flight, thresholds_sha256='0'*64, inspection_profile=None)
        self.change(folder, self.audit, bag_sha256='0'*64)
        (folder/'uav.yaml').write_text('max_vel_z: 99')
        text = params.show(folder).read_text()
        for part in ('门限快照与任务指纹不符', 'uav.yaml 校验或解析失败', '开包快照与主包不符', '未知'):
            self.assertIn(part, text)
        self.assertNotIn('follow.pose_age_s', text)
        self.assertNotIn('0.43', text)
        (folder/self.flight).unlink()
        text = params.show(folder).read_text()
        self.assertNotIn('P203', text)
        self.assertIn('未知', text)

    def test_historical_name_and_request_binding(self):
        folder = self.trip()
        (folder/self.flight).rename(folder/'flight_old.json')
        self.rehash(folder)
        self.assertIn('P203', params.show(folder).read_text())
        self.change(folder, self.audit, level_ev=dict(request_id='f'*32))
        self.change(folder, 'manifest.json', mission=dict(parameters=dict(delay=9000)))
        text = params.show(folder).read_text()
        self.assertIn('任务身份', text)
        self.assertNotIn('P203', text)
        self.assertNotIn('9000', text)

    def test_generated_outputs_protect_originals(self):
        folder = self.trip()
        report = params.show(folder)
        report.write_text(report.read_text()+'人工备注')
        with self.assertRaises(ValueError):
            params.show(folder)
        self.assertTrue(report.read_text().endswith('人工备注'))
        report.unlink()
        report.symlink_to(folder/self.flight)
        with self.assertRaises(ValueError):
            params.show(folder)
        self.assertTrue(report.is_symlink())
