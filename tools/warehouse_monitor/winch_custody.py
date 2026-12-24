"""MN 底座托管。子进程只可申请一次地面预紧和一次首站交接。"""
import math
import os
from pathlib import Path
import time

import yaml

from orange_gates import LIMITS

PREWIND = yaml.safe_load((Path(__file__).resolve().parents[1]/'winch/winch.yaml').read_text())['prewind']
AUTOMATIC = ('LOW', 'MID', 'HIGH')


def describe_winch(hw):
    try:
        mode, duty, distance = hw.winch()
    except (RuntimeError, ValueError, KeyError):
        return '绞盘反馈过期，输出待核实'
    if duty < 0:
        return '绞盘写出失败，输出待核实'
    if mode == 'OFF':
        return '绞盘 OFF，已写零' if duty == 0 else '绞盘 OFF，等待写零'
    if mode in AUTOMATIC:
        if not math.isfinite(distance):
            return '定位保护，' + ('已写零' if duty == 0 else '等待写零')
        return f'绞盘 AUTO · {mode} · DUTY {duty}'
    return f'绞盘 {mode} · DUTY {duty}'


class WinchCustody:
    def __init__(self, hw, session, request_id, task):
        self.hw = hw
        self.binding = dict(session=session, id=request_id, taskId=task['id'],
                            revision=task['revision'])
        self.phase = 'ready'
        self.failure = ''
        self.stop_sent = False

    def request(self, body):
        if any(body.get(k) != v for k,v in self.binding.items()):
            raise ValueError('控线请求的会话、趟次或版本不一致')
        action = body.get('action')
        if set(body) != set(self.binding) | {'action', 'token'}:
            raise ValueError('控线请求字段错误')
        if self.failure:
            raise RuntimeError(self.failure)
        if action == 'prewind' and self.phase == 'ready' and body['token'] is None:
            self.hw.check_ground_winch()
            self.start = self.next_at = time.monotonic()
            self.phase = 'winding'
        elif action == 'auto' and self.phase == 'home':
            token = body['token']
            if type(token) is not int or token <= 0:
                raise ValueError('首站回执编号无效')
            if not self.hw.parked():
                return dict(phase='home')
            self.hw.check_ground_winch(token)
            self.hw.switch('AUTO')
            self.phase = 'auto'
        elif action != 'status':
            raise ValueError('拒绝乱序、重复或不支持的控线操作')
        return dict(phase=self.phase)

    def tick(self):
        """预紧由底座计时，任务退出或地面证据失效后不再续发。"""
        if self.phase not in ('winding', 'settling'):
            return
        try:
            now = time.monotonic()
            if self.phase == 'winding':
                self.hw.check_ground_winch(winding=True)
                if now-self.start >= PREWIND['duration_s']:
                    self.zero()
                elif now >= self.next_at:
                    self.hw.hold(PREWIND['duty'])
                    self.next_at = now + PREWIND['interval_s']
            elif now-self.zero_at >= PREWIND['settle_s'] and self.hw.confirmed('OFF', self.zero_at):
                self.phase = 'home'
        except (ValueError, RuntimeError) as exc:
            self.failure = '预紧失败，' + str(exc)
            self.zero()

    def zero(self):
        self.phase = 'settling'
        self.zero_at = time.monotonic()
        self.hw.zero_manual()

    def interrupt(self):
        try:
            if not self.stop_sent:
                self.stop_sent = True
                self.hw.stop_motion()
        finally:
            if self.phase == 'winding':
                self.zero()


class TripWinch:
    """通过本机控制套接字调用，不创建 ROS 控制发布者。"""
    def __init__(self, task, exchange):
        self.exchange = exchange
        self.binding = dict(session=os.environ['ORANGE_BASE_SESSION'], id=os.environ['ORANGE_TRIP_ID'],
                            taskId=task, revision=os.environ['ORANGE_TASK_REVISION'])

    def wait(self, action, token, done, check_cancel):
        end = time.monotonic() + LIMITS['readiness']['connect_s']
        while time.monotonic() < end:
            check_cancel()
            reply = self.exchange('trip_winch', dict(self.binding, action=action, token=token))
            if reply.get('error'):
                raise RuntimeError(reply['error'])
            if reply.get('phase') == done:
                return
            if action == 'prewind':
                action = 'status'
            time.sleep(.05)
        raise TimeoutError('等待底座控线回执超时')

    def prewind(self, *, check_cancel):
        self.wait('prewind', None, 'home', check_cancel)

    def enable_auto(self, token, *, check_cancel):
        self.wait('auto', token, 'auto', check_cancel)
