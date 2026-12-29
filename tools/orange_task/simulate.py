"""开发机隔离流程验收。禁止到真实 RPC，不替代轨迹或飞行验收。"""
from unittest.mock import patch
from contextlib import ExitStack
from functools import partial
import uuid

from . import job, plan
from mn_four_sim import simulation


def simulate(execution, *, photos=False):
    class SimulationJob(job.Job):
        def update(self, view, sent):
            super().update(view, sent)
            current = self.snapshot()
            if current['armFreshMs']:
                raise AssertionError('隔离模拟出现动作许可')
            if self.outcome and current['canFinish'] and not self.stop.is_set():
                self.snapshot(job.identity(current))

    run = SimulationJob(execution, uuid.uuid4().hex, True)
    denied = AssertionError('隔离模拟不得访问设备')
    task = execution['task']
    with ExitStack() as stack, simulation(task['site'], photos=photos) as api, patch.object(job.board, 'rpc', side_effect=denied), \
            patch.object(job.board, 'start', side_effect=denied), \
            patch.object(job.mn_four, 'observed_map', side_effect=denied), \
            patch.object(job.mn_four.time, 'sleep'):
        # 仅替换模拟硬件的登记回读。未注册的场地不产生可供实际网关使用的绑定。
        if plan.task_site(task, allow_unbound=True).ugv['map_id'] is None:
            stack.enter_context(patch('map_manager.site.registered_map', return_value='9000000000001'))
        if photos:
            # 仅模拟终端入口，正式 Monitor 网关保持无拍照参数。
            stack.enter_context(patch.object(job.mn_four, 'run_imported',
                                            partial(job.mn_four.run_imported, photos=True)))
        result = run.run(api, task)
        if (result['state'] != 'done' or result['progress'] != result['total']
                or api.hw.executions != [plan.executor(task)] or not api.app.stop):
            # 临时目录退出即删除，保留相机启动、磁盘和子进程等具体失败原因。
            reason = api.app.recent[0]['message'] if api.app and api.app.recent else result['message']
            raise ValueError('单趟隔离模拟失败 · '+reason)
        if photos:
            result['photos'] = api.verify_photos()
        return result
