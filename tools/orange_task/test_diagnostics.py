"""诊断回归只用临时日志、模拟网关和内存底座，无 ROS 或设备 RPC。"""
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

from . import diagnostics as diag, gateway, job, plan
from map_manager.validator import read


class Diagnostics(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.trips = self.root/'nav_test'
        self.folder = self.trips/'simulated'
        self.folder.mkdir(parents=True)
        self.task = plan.prepare(read(Path(__file__).with_name('example.yaml')))
        self.execution = plan.compile_plan(self.task)
        self.rid = '3'*32
        self.sid = '8'*32
        self.identity = dict(session=self.sid, tripId=self.rid, planId=self.execution['planId'])
        self.active = dict(id=self.rid, state='running', outDir=str(self.folder),
                           importDigest=plan.digest(self.task), phase='POINT_DONE', completed=1)
        self.flight = self.folder/('flight_'+plan.executor(self.task)+'.json')
        self.flight.write_text(json.dumps(dict(request_id=self.rid, session_id=self.sid,
                                                import_digest=self.active['importDigest'])))
        self.progress = self.folder/'progress.jsonl'
        self.progress.touch()
        self.log = self.folder/'nav_test.log'
        self.log.touch()

    def reporter(self):
        return diag.Recorder(self.root, self.trips, self.execution, self.rid)

    def page(self, after=0):
        return diag.read_events(self.root, self.sid, self.rid, after)

    def test_lock_first_error_recover_and_finish(self):
        base = [dict(level='phase', text='已连接'), dict(level='warn', text='小车 UGV · 等待反馈')]
        first = dict(level='error', text='绞盘 · 写出失败，请核对设备', time='14:32:08')
        report = self.reporter()
        self.progress.write_text(json.dumps(dict(phase='POINT_DONE', point='A1', index=1, wall=time.time(),
                                                message='1/5 · A1 完成'))+'\n')
        report.update(self.sid, base, self.active, 'POINT_DONE', 1)
        report.update(self.sid, [*base, first], self.active, 'POINT_DONE', 1)
        report.update(self.sid, [*base, first], self.active, 'POINT_DONE', 1)
        report.finish(self.sid, 'unknown', '本趟结果待核对', False)
        self.assertEqual(report.summary['errors'], 1)
        keep = report.summary['firstError']
        self.assertEqual(keep, dict(level='error', seq=4, source='底座', module='绞盘', phase='POINT_DONE',
                                    point='A1', station='A', progress=1, time=first['time'], text=first['text']))
        self.assertEqual(report.summary['warnings'], 1)
        self.assertNotIn('time', report.summary['lastWarning'])
        # 恢复进程重读同一窗口，旧进度、旧故障不重复计入。恢复不擦掉首错。
        report = self.reporter()
        self.log.write_text('Traceback (most recent call last):\n  File "trip_entry.py", line 1\n'
                            '    run()\nRuntimeError: 车机定位或绞盘 AUTO 回执异常\n')
        result = dict(self.active, state='failed', message='任务异常，请核对停车和飞手接管',
                      phase='ABORTED', endedAt=time.time())
        rows = [base[1], first, dict(level='ok', text='绞盘 · AUTO')]
        report.update(self.sid, rows, result, 'ABORTED', 1)
        report.update(self.sid, rows, result, 'ABORTED', 1)
        footer = dict(level='ok', text='底座已关闭')
        job.board.write(self.root/'base.events', dict(session=self.sid, profile='ugv', logs=rows+[footer]))
        report.finish(self.sid, 'failed', '本趟取消或失败，底座已关闭', False)
        summary = report.summary
        self.assertFalse(summary.get('incomplete'))
        self.assertEqual((summary['errors'], summary['warnings']), (2, 1))
        self.assertEqual(summary['firstError'], keep)
        self.assertEqual((summary['outcome'], summary['reason']), ('failed', result['message']))
        page = self.page()
        self.assertEqual(page['latest'], summary['latest'])
        self.assertEqual(page['events'][-2]['text'], footer['text'])
        errors = [r for r in page['events'] if r['level']=='error']
        self.assertEqual(errors[1]['text'], 'RuntimeError: 车机定位或绞盘 AUTO 回执异常')
        self.assertTrue(all('TCP' not in r['text'] for r in page['events']))
        self.assertEqual(page['events'][0]['level'], 'phase')
        self.assertEqual(self.page(summary['latest'])['events'], [])

    def test_original_fields_and_no_text_guess(self):
        report = self.reporter()
        self.log.write_text('WARN: 站位偏差，实测 0.082 m，门限 0.08 m\n'
                            '站位告警汇总 A XY 第 1 帧，累计 3 次，峰值 0.0920 m，门限 0.08 m\n'
                            '无等级的错误描述，不得因文本误判\n'
                            '[WARN] [1700000000.30]: 采集提示\n'
                            '[ERROR] [1700000001.30]: [V4/0102] 原文保留\n'
                            'ERROR: [V4/9999] 未注册编号\n')
        self.progress.write_text('\n'.join(json.dumps(r) for r in [
            dict(phase='WAIT_ARM', message='保持 CH6 高位，在 POSCTL 人工解锁'),
            dict(phase='TAKEOVER', message='飞手接管，自动任务已中止'),
            dict(phase='POINT', message='等待反馈', level='WARN', actual=0.0, limit=0.5, unit='s',
                 error_code='0102', error_policy_version=3),
        ])+'\n')
        rows = [dict(level='phase', text='ERROR 字样仅供说明'),
                dict(level='warn', text='接收龄 0.08 s（共 7 次，绝对峰值 0.17 s）')]
        report.update(self.sid, rows, self.active, 'TAKEOVER', None)
        report.finish(self.sid, 'failed', '任务结束', False)
        events = self.page()['events']
        self.assertEqual([e['level'] for e in events[:3]], ['phase','warn','phase'])
        self.assertEqual((events[1]['count'], events[1]['peak'], events[1]['unit']), (7, .17, 's'))
        self.assertNotIn('解锁', json.dumps(events, ensure_ascii=False))
        old = next(e for e in events if e.get('policyVersion') == 3)
        self.assertEqual((old['actual'], old['limit'], old['level']), (0., .5, 'warn'))
        nav = [e for e in events if e['source'] == '任务']
        self.assertEqual(len(nav), 5)
        self.assertEqual((nav[0]['actual'], nav[0]['limit'], nav[0]['unit']), (.082, .08, 'm'))
        self.assertEqual((nav[1]['count'], nav[1]['peak']), (3, .092))
        self.assertIn('time', nav[2])
        self.assertEqual((nav[3]['code'], nav[3]['policyVersion']), ('0102', 4))
        self.assertNotIn('code', nav[4])
        self.assertEqual(report.summary['firstError'], nav[3])

    def test_framing_and_station_fault(self):
        with sqlite3.connect(':memory:') as db:
            record = diag.Journal(db, self.identity, self.task, self.trips)
            self.log.write_bytes('WARN: 先写半行'.encode()[:-1])
            self.progress.write_text('{"phase":"STATION_FAULT","message":"站位监护失效')
            record.collect([], self.active, 'STATION', 1)
            self.assertEqual(record.summary['latest'], 0)
            self.log.write_text('WARN: 先写半行\nTraceback (most recent call last):\n'
                                'tools.uav.station_gate.StationFault: 站位监护失效\n')
            self.progress.write_text('{"phase":"STATION_FAULT","message":"站位监护失效"}\n')
            record.collect([], self.active, 'FINISH', 1)
            record.collect([], self.active, 'FINISH', 1)
            self.assertEqual((record.summary['errors'], record.summary['warnings']), (1,1))
            self.assertEqual(record.summary['firstError']['text'], '站位监护失效')
            self.assertEqual(record.summary['lastWarning']['text'], 'WARN: 先写半行')
            self.assertFalse(record.summary.get('incomplete'))

    def test_progress_replay_does_not_backfill_current_position(self):
        report = self.reporter()
        self.progress.write_text('\n'.join(json.dumps(r) for r in [
            dict(phase='PREWIND', message='正在预紧'),
            dict(phase='POINT', message='1/5 · A1 到位，悬停 1 秒'),
            dict(phase='POINT_DONE', point='A1', index=1, message='1/5 · A1 完成'),
            dict(phase='POINT', message='2/5 · 其他航点 到位，悬停 1 秒'),
            dict(phase='OBSTACLE', message='小车遇障，路线已取消'),
        ])+'\n')
        report.update(self.sid, [], self.active, 'FINISH', 1)
        report.finish(self.sid, 'failed', '任务结束', False)
        rows = self.page()['events']
        self.assertNotIn('progress', rows[0])
        self.assertEqual((rows[1]['station'], rows[1]['point']), ('A','A1'))
        self.assertNotIn('point', rows[3])
        self.assertEqual(rows[4]['progress'], 1)
        self.assertEqual(report.summary['firstError'], rows[4])

    def test_cross_session_and_changed_plan_never_overwrite_history(self):
        original = self.reporter()
        original.update(self.sid, [dict(level='error', text='原趟首错')], self.active, 'HOME', 0)
        original.finish(self.sid, 'done', '任务结束', False)
        saved = self.page()
        for session, plan_id in [('a'*32,self.execution['planId']), (self.sid, 'other')]:
            other = diag.Recorder(self.root, self.trips, dict(self.execution, planId=plan_id), self.rid)
            other.update(session, [dict(level='error', text='另一趟')], self.active, 'HOME', 0)
            other.finish(session, 'done', '结束', False)
            self.assertTrue(other.summary['incomplete'])
            self.assertEqual(self.page(), saved)
            other.update(session, [], self.active, 'HOME', 0)
            self.assertLessEqual(other.queue.qsize(), 1)

    def test_page_read_only_and_gaps(self):
        rows = [dict(level='phase', text=f'设备事件{i}') for i in range(70)]
        report = self.reporter()
        report.update(self.sid, rows, self.active, 'HOME', 0)
        report.update(self.sid, [dict(level='ok', text='无重叠窗口')], self.active, 'HOME', 0)
        report.finish(self.sid, 'cancelled', '已取消', False)
        params = dict(session=self.sid, tripId=self.rid, after=0)
        with patch.object(job.board,'STATE',self.root), \
                patch.object(gateway,'running',side_effect=AssertionError('查询触发底座')), \
                patch.object(job.board,'rpc',side_effect=AssertionError('查询触发 RPC')), \
                patch.object(gateway.Gateway,'acquire',side_effect=AssertionError('查询取得操作权')):
            gw = gateway.Gateway()
            self.assertIn('diagnostics-v1', gw.call('capabilities', {})['features'])
            one = gw.call('events', params)
            self.assertTrue(one['incomplete'])
            self.assertEqual(one['planId'], self.identity['planId'])
            self.assertEqual(one['latest'], 72)
            self.assertEqual(one, gw.call('events', params))
            two, three = [gw.call('events', dict(params, after=n)) for n in (32,64)]
            self.assertEqual([len(p['events']) for p in (one,two,three)], [32,32,8])
            self.assertEqual([r['seq'] for p in (one,two,three) for r in p['events']],list(range(1,73)))
            self.assertFalse(gw.operator)
            for invalid in [dict(session=''),dict(session='x'),dict(tripId='../x'),dict(tripId='a'*32),
                            dict(after=-1),dict(after=0.5),dict(after=True),dict(after=99),
                            dict(after=2**65),dict(path='nav_test.log')]:
                with self.assertRaises(ValueError):
                    gw.call('events', dict(params,**invalid))
            self.assertEqual(len(list((self.root/'monitor-events').glob('*.sqlite'))), 1)

    def test_missing_nav_log_does_not_change_result(self):
        report = self.reporter()
        self.log.unlink()
        report.update(self.sid, [], self.active, 'RUNNING', 0)
        report.finish(self.sid, 'done', '任务结束', False)
        self.assertEqual(report.summary['outcome'], 'done')
        self.assertEqual(report.summary['errors'], 0)
        self.assertTrue(self.page()['incomplete'])

    def test_corruption_missing_files_and_cross_trip(self):
        report = self.reporter()
        self.log.unlink()
        self.progress.write_text('bad JSON\n{"phase":"POINT","message":"本趟已到位"}\n')
        report.update(self.sid, [None,dict(level='ok', text='正常')], self.active, 'POINT', None)
        report.finish(self.sid, 'done', '结束', False)
        self.assertTrue(report.summary['incomplete'])
        self.assertIn('本趟已到位', [e['text'] for e in self.page()['events']])
        other = self.trips/'other'
        other.mkdir()
        (other/'nav_test.log').write_text('ERROR: 不可读取其它趟\n')
        (other/self.flight.name).write_text(json.dumps(dict(request_id=self.rid, session_id='other',
                                                            import_digest=plan.digest(self.task))))
        report = self.reporter()
        report.update(self.sid, [], dict(self.active, outDir=str(other)), 'POINT', None)
        report.finish(self.sid, 'failed', '结束', False)
        self.assertEqual(report.summary['errors'],0)
        self.assertTrue(self.page()['incomplete'])

    def test_storage_failure_does_not_change_permissions_or_finish(self):
        (self.root/'monitor-events').touch()  # 构造写入错误
        run = job.Job(self.execution, self.rid)
        def fake(task, stop, api, display, request_id):
            view = dict(session=self.sid, state='ready', active=dict(self.active, message='本趟进行中',
                        phase='WAIT_ARM', canCancel=True), armPrompt=True, armFreshMs=int(job.FRESH*1000),
                        monitor={'ground':True}, logs=[None])
            display.update(view, time.monotonic())
            self.assertGreater(display.snapshot()['armFreshMs'],0)
            self.assertTrue(display.snapshot()['canFinish'])
            self.assertFalse(stop.is_set())
            display.outcome = 'done'
            return 0
        with patch.object(job.board,'STATE',self.root), patch.object(job.mn_four,'run_imported',fake):
            result = run.run(job.board, self.task)
        self.assertTrue(result['diagnostics']['incomplete'])
        self.assertEqual(result['state'], 'done')
        self.assertFalse(result['canFinish'])
        self.assertEqual(result['armFreshMs'], 0)
        self.assertFalse(run.stop.is_set())


if __name__ == '__main__':
    unittest.main()
