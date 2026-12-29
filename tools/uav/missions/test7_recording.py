"""test7 首条运动指令前，确认 CH6 为当前会话新开的主包。"""
import json
import os
from pathlib import Path
import time

from map_manager.four_stations import FOUR_TASKS
from orange_gates import LIMITS
from trip_progress import report


def recording_open(session, status, expected):
    if (session.get('bag_dir'), session.get('bag_prefix')) != expected or session.get('pending_bag_dir'):
        raise RuntimeError('录包会话已变化，请取消本趟并重新准备')
    if 'rc_valid=True' not in status or 'healthy=True' not in status:
        raise RuntimeError('遥控器或录包器异常，已中止任务')
    path = session.get('active_bag_path')
    return (status.startswith('state=REC ') and session.get('recording') and bool(path)
            and str(Path(path).parent) == expected[0] and (' last='+path+' rc_valid=') in status)


def wait_recording(ugv, *, feedback=report, check_cancel=lambda: None, task='uav_test7', before_departure=None):
    import rospy
    from mavros_msgs.msg import State, ExtendedState
    from std_msgs.msg import String
    latest = {}
    def receive(msg, key):
        latest[key] = time.monotonic(), msg
    kinds = {'/rc_record/status': String, '/rc_record/session': String, '/winch/state': String,
             '/mavros/state': State, '/mavros/extended_state': ExtendedState}
    subs = [rospy.Subscriber(key, kind, receive, key, queue_size=1) for key, kind in kinds.items()]
    try:
        folder = os.environ.get('ORANGE_TRIP_FOLDER')
        expected = None
        start = time.monotonic()
        def checked(snapshot, now):
            def fresh(key, ttl):
                at, msg = snapshot[key]
                if now-at > ttl:
                    raise RuntimeError(key+' 反馈过期，取消任务')
                return msg
            fcu = fresh('/mavros/state', LIMITS['navigation']['fcu_timeout_s'])
            ext = fresh('/mavros/extended_state', LIMITS['landing']['feedback_age_s'])
            if not fcu.connected or fcu.armed or ext.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
                raise RuntimeError('开包前须保持飞控连接、着地、上锁')
            if fresh('/winch/state', LIMITS['winch']['status_s']).data != 'OFF':
                raise RuntimeError('开包前绞盘未确认 OFF')
            ugv.check_ready()
            session = json.loads(snapshot['/rc_record/session'][1].data)
            status = fresh('/rc_record/status', LIMITS['readiness']['connect_s']).data
            return session, status

        def guard():
            check_cancel()
            if rospy.is_shutdown():
                raise InterruptedError('ROS 结束，任务取消')
            session, status = checked(latest.copy(), time.monotonic())
            if (not recording_open(session, status, expected)
                    or session.get('active_bag_path') != opened):
                raise RuntimeError('自检期间主包变化或已关闭，取消发车')

        while not rospy.is_shutdown():
            check_cancel()
            snapshot = latest.copy()
            now = time.monotonic()
            if len(snapshot) != len(kinds):
                if now-start > LIMITS['readiness']['connect_s'] or ugv._closed:
                    raise RuntimeError('启动前缺少车桥、飞控、绞盘或录包回执')
                time.sleep(.05)
                continue
            session, status = checked(snapshot, now)
            if expected is None:
                if not status.startswith('state=IDLE ') or session.get('recording'):
                    raise RuntimeError('请先拨低 CH6 关包，重新派发 '+task)
                expected = (folder, task) if folder else (session['bag_dir'], session['bag_prefix'])
                recording_open(session, status, expected)
                message = '请保持上锁，确认净空后拨高 CH6，开包确认后小车自动归位 P1'
                if task in FOUR_TASKS:
                    message = f"保持着地上锁，确认转向及绳路净空后拨高 CH6。开包后小车自动转向并驶至 {ugv.route['labels'][1]}"
                elif task == 'uav_mn_follow':
                    message = '小车保持点 1 驻车，请保持上锁，确认净空后拨高 CH6，等待人工解锁提示'
                print(message, flush=True)
                feedback('WAIT_RECORD', message)
            elif recording_open(session, status, expected):
                opened = session['active_bag_path']
                print('已确认本趟录包', opened, flush=True)
                if before_departure is not None:
                    before_departure(guard)
                    guard()
                return
            time.sleep(.05)
        raise InterruptedError('ROS 结束，任务取消')
    finally:
        for sub in subs:
            sub.unregister()
