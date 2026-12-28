"""单趟执行与状态中继。执行线程不读写 SSH，SSH 退出不结束本进程。"""
from collections import deque
import json
from pathlib import Path
import socket
import threading
import time

from . import plan  # 加载板端 Python 路径
from .diagnostics import Recorder
import console_rpc as board
import mn_four
from orange_gates import LIMITS

ACTIVE = ('starting', 'running', 'closing')
FRESH = LIMITS['readiness']['track_age_s']


def status(state='idle', message='等待导入任务'):
    return dict(state=state, session='', tripId='', planId='', phase='', message=message,
                progress=0, total=0, armFreshMs=0, canFinish=False, attached=False,
                uav=None, ugv=None, logs=[], modules={})


def identity(view):
    return {k:view[k] for k in ('tripId', 'session')}


class Job:
    """复用 mn_four 单次派发状态机。只提供展示与一次性地面收尾请求。"""

    def __init__(self, execution, request_id, simulated=False):
        self.simulated = simulated
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.state = status('starting', '复核任务与场地，保持车辆停稳、飞机着地上锁')
        self.state.update(tripId=request_id, planId=execution['planId'],
                          total=sum(len(s['targets']) for s in execution['task']['stations']))
        self.sent = 0.
        self.arm_expires = 0.
        self.history = deque(maxlen=12)
        self.outcome = None
        self.execution = execution
        self.recorder = None

    def clear(self):
        with self.lock:
            self.arm_expires = 0.

    def show(self, *parts):
        message = ' '.join(map(str, parts)).replace('按一次 Ctrl+C', '点击收尾').replace('按 Ctrl+C', '点击收尾')
        with self.lock:
            self.arm_expires = 0.
            self.state['message'] = message[:2048]
            self.history.append(message[:1024])

    def update(self, view, sent):
        with self.lock:
            current = self.state
            if current['session'] and view['session'] != current['session']:
                raise ValueError('底座会话已变更')
            current['session'] = view['session']
            active = view.get('active') or {}
            record = next((r for r in view.get('recent', []) if r['id'] == current['tripId']), None)
            monitor = view.get('monitor', {})
            phase = active.get('phase', view['state'].upper())
            current.update(phase=phase, message=mn_four.description(view)[:2048],
                           state='running' if active else 'starting',
                           uav=monitor.get('uav'), ugv=monitor.get('ugv'),
                           modules=monitor.get('modules', {}),
                           canFinish=bool(monitor.get('ground') and
                                          (active.get('canCancel') or view.get('manualAllowed'))))
            if active:
                current['progress'] = active.get('completed', current['progress'])
            if record:
                self.outcome = record['state']
                current.update(state='running', phase=record['phase'],
                               progress=record.get('completed', current['progress']),
                               message=record['message']+' · 核实停车和关包，点击收尾关闭底座')
            if view['state'] == 'stopping' or active.get('state') == 'finishing':
                current.update(state='closing', canFinish=False, message=mn_four.description(view))
            self.arm_expires = 0.
            if phase == 'WAIT_ARM' and view.get('armPrompt') and not self.simulated:
                self.arm_expires = sent + view.get('armFreshMs', 0)/1000
            self.sent = sent
            logs = view.get('logs')
            logs = logs if isinstance(logs, list) else []
            current['logs'] = [f"{row.get('time', '')} {row['text']}"[:1024] for row in logs[-10:]
                               if isinstance(row, dict) and isinstance(row.get('text'), str)
                               and '解锁' not in row['text']]
            if self.recorder:
                try:
                    self.recorder.update(current['session'], logs, dict(active or record or {}),
                                         current['phase'], current['progress'])
                except Exception:
                    self.recording_unavailable()

    def recording_unavailable(self):
        summary = self.recorder.summary if self.recorder else None
        self.state['diagnostics'] = dict(summary or dict(latest=0, errors=0, warnings=0), incomplete=True)
        self.recorder = None

    def snapshot(self, finish=None):
        with self.lock:
            now = time.monotonic()
            result = self.state.copy()
            result['logs'] = list(self.history) + result['logs']
            if self.recorder and self.recorder.summary:
                result['diagnostics'] = self.recorder.summary
            result['armFreshMs'] = max(0, int((self.arm_expires-now)*1000))
            if now-self.sent > FRESH:
                result.update(uav=None, ugv=None, canFinish=False, modules={}, armFreshMs=0)
                if self.sent and result['state'] in ACTIVE:
                    result.update(message='底座回执已过期，请核实现场状态', phase='STALE')
            if finish is not None:
                if (not result['session'] or identity(result) != finish or not result['canFinish']
                        or self.stop.is_set()):
                    raise ValueError('当前未确认着地上锁、趟次不符或收尾中，未排队')
                self.stop.set()  # 底座在处理 cancel_ground 时再次核对实际着地上锁
                self.arm_expires = 0.
                self.state['canFinish'] = False
                result.update(message='已请求地面收尾，等待板端确认', canFinish=False, armFreshMs=0)
            return result

    def run(self, api, task, recover=False, event_root=None):
        try:
            trips = api.STATE/'nav_test' if self.simulated else Path.home()/'test_data/nav_test'
            self.recorder = Recorder(event_root or api.STATE, trips, self.execution, self.state['tripId'])
        except Exception:
            # 诊断线程不可用时仍执行原有单趟流程。客户端标明记录缺失。
            self.recording_unavailable()
        exception = False
        try:
            if recover:
                rc = mn_four.run(None, self.stop, api, self, attach_only=True)
            else:
                rc = mn_four.run_imported(task, self.stop, api, self, request_id=self.state['tripId'])
            ok = not rc and self.outcome == 'done'
            final = 'done' if ok else 'failed'
            message = '本趟已完成，底座已关闭' if ok else '本趟取消或失败，底座已关闭'
        except Exception as exc:
            exception = True
            final = 'failed'
            message = '执行未确认，禁止重发，请核实设备 · '+str(exc)
            try:
                if api.rpc('status', {})['state'] != 'stopped':
                    final = 'unknown'
            except Exception:
                final = 'unknown'
        with self.lock:
            self.state.update(canFinish=False, uav=None, ugv=None, modules={})
            self.arm_expires = 0.
        # 控制流程已退出，撤回所有提示和动作许可后，在锁外归档最后一批记录。
        if self.recorder:
            try:
                self.recorder.finish(self.state['session'], final, message, exception)
            except Exception:
                self.recording_unavailable()
        with self.lock:
            self.state.update(state=final, message=message[:2048], phase=final.upper())
        return self.snapshot()


def listen(server, job):
    while True:
        try:
            conn, _ = server.accept()
        except OSError:
            return
        with conn:
            conn.settimeout(2)
            try:
                data = json.loads(conn.makefile('rb').readline(1024))
                try:
                    response = job.snapshot(data.get('finish'))
                except ValueError as exc:
                    response = dict(error=str(exc))
                conn.sendall(json.dumps(response, allow_nan=False).encode()+b'\n')
            except (OSError, ValueError, AttributeError):
                continue


def worker(fd, request_id, recover=False):
    """由网关在独占 mn_four.lock 后派生，继承锁直到本次单趟执行结束。"""
    from . import archive
    with socket.socket(fileno=fd) as server:
        execution = board.read(board.STATE/'monitor-plan.json', {})
        job = Job(execution, request_id)
        if recover:
            owner = board.read(board.STATE/'mn_four.json', {})
            if owner.get('id') != request_id or owner.get('importDigest') != plan.digest(execution['task']):
                raise ValueError('趟次记录已变更，禁止接管')
            job.state['session'] = owner['session']
        threading.Thread(target=listen, args=(server, job), daemon=True).start()
        try:
            if not recover:
                # 不信任临时副本。重读签名与计划指纹，阻止预览后替换场地或任务。
                task = archive.verify((board.STATE/'monitor.orangetask').read_bytes())
                verified = plan.compile_plan(plan.prepare(task, signed=True), plan.task_site(task).mapping)
                if verified != execution:
                    raise ValueError('任务或场地已改变，请重新预览')
            else:
                task = None
            result = job.run(board, task, recover)
        except Exception as exc:
            result = dict(status('failed', '启动前核对失败 · '+str(exc)),
                          tripId=request_id, planId=execution['planId'])
        board.write(board.STATE/'monitor-result.json', result)


if __name__ == '__main__':
    import sys
    worker(int(sys.argv[1]), sys.argv[2], sys.argv[3] == 'recover')
