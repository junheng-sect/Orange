#!/usr/bin/env python3
"""Stack job only. The caller owns the normal trip flock throughout this request."""
import argparse

import rospy
from std_srvs.srv import Trigger
from orange_gates import LIMITS
from orange_gates.events import format_warning


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=('full', 'laser', 'car', 'release'))
    op = parser.parse_args().operation
    rospy.init_node('test6_pnc_control', anonymous=True)
    service = '/car_motion/pnc_' + op
    try:
        rospy.wait_for_service(service, timeout=LIMITS['readiness']['service_wait_s'])
        response = rospy.ServiceProxy(service, Trigger)()
    except (rospy.ROSException, rospy.ServiceException):
        print('[BLOCK]', format_warning('M27', 'OrangePNC 操作回执未确认，请查看底座状态', actual='未确认'))
        return 1
    print('[ OK ]' if response.success else '[BLOCK]', response.message)
    return 0 if response.success else 1


if __name__ == '__main__':
    raise SystemExit(main())
