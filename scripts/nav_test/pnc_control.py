#!/usr/bin/env python3
"""Run inside the stack job's trip lock. Never issue motion or replay a service."""
import argparse
import json
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from car_motion.orange_path import MODES
from orange_gates import DIGEST, LIMITS
from orange_gates.events import format_warning


def invoke(operation):
    service = '/car_motion/pnc_' + operation
    rospy.wait_for_service(service, timeout=LIMITS['readiness']['service_wait_s'])
    response = rospy.ServiceProxy(service, Trigger)()
    if not response.success:
        raise ValueError(response.message)
    print('[ OK ]', response.message, flush=True)


def current():
    # The service can appear before the first complete stationary window.
    end = time.monotonic() + LIMITS['readiness']['service_wait_s']
    while time.monotonic() < end and not rospy.is_shutdown():
        msg = rospy.wait_for_message('/car_motion/status', String, timeout=LIMITS['readiness']['service_wait_s'])
        status = json.loads(msg.data)
        if status.get('thresholds_sha256') != DIGEST:
            raise ValueError('M65 运动控制门限版本不一致，请在地面重新启动模块')
        stamp = status.get('stamp')
        if (type(stamp) not in (float, int) or not 0 < stamp
                or not -LIMITS['localization']['future_s'] <= rospy.Time.now().to_sec() - stamp <= LIMITS['car']['feedback_gap_s']):
            raise ValueError('M65 状态过期，请核对连接及时间')
        if status.get('lease_active') or status.get('track_phase'):
            raise ValueError('行车租约或停车锚点尚未释放')
        if status.get('online') and status.get('stopped') and status.get('stop_confirmed'):
            return status['pnc']
        time.sleep(LIMITS['readiness']['grid_poll_s'])
    raise ValueError('M65 未连接或尚未确认停车')


def apply(operation, expected=None):
    pnc = current()
    owned = pnc.get('owned') is True
    actual = (pnc.get('mode') or 'unknown') if owned else (pnc.get('backend') or 'off')
    if expected is not None and actual != expected:
        raise ValueError('底座控制器已变化，请刷新后重新确认')
    if operation == 'release':
        invoke(operation)
        return
    if owned:
        if actual == operation:
            if not pnc.get('ready'):
                raise ValueError(pnc.get('reason') or 'OrangePNC 尚未就绪')
            print('[REUSE] OrangePNC 已就绪，未发车')
            return
        if expected is None or actual == 'unknown':
            raise ValueError('请在底座区显式切换或先释放原控制器')
        invoke('release')
    invoke(operation)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=(*MODES, 'vendor', 'release'))
    parser.add_argument('--expected', choices=(*MODES, 'vendor', 'off', 'unknown'))
    args = parser.parse_args()
    rospy.init_node('stack_pnc_control', anonymous=True)
    try:
        apply(args.operation, args.expected)
    except (rospy.ROSException, rospy.ServiceException, KeyError, TypeError):
        print('[BLOCK]', format_warning('M27', '控制器操作回执未确认，请查看底座状态', actual='未确认'))
        return 1
    except ValueError as exc:
        print('[BLOCK]', format_warning('M27', str(exc), actual='拒绝'))
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
