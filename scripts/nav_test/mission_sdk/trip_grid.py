"""One EGO occupancy map per dispatched follow mission. The stdin pipe is the ownership lease."""
from orange_gates import LIMITS
from pathlib import Path
import subprocess
import time
import uuid

import roslib.packages
import rospy
from traj_utils.srv import CheckTrajectory

from nav_forward import path_of
from .runtime import MissionAbort, say


class TripGrid:
    def __init__(self, map_id, directory, task='tether_test5'):
        self.map_id = map_id
        self.directory = Path(directory)
        self.name = '/' + task + '_grid_' + uuid.uuid4().hex
        self.check_name = self.name + '/check_trajectory'
        self.path = rospy.ServiceProxy(self.check_name, CheckTrajectory)
        self.entry = rospy.ServiceProxy(self.name + '/check_entry', CheckTrajectory)
        self.process = None

    def start(self, guard):
        binary = roslib.packages.find_node('plan_env', 'tether_trip_grid')
        if not binary:
            raise MissionAbort('底座缺少本趟栅格节点 tether_trip_grid')
        # A new process constructs both raw and inflated buffers from the verified prior.
        # On SIGKILL the kernel closes the pipe. The grid then watches PX4 until landed.
        with (self.directory / 'trip_grid.log').open('a') as log:
            self.process = subprocess.Popen(
                [binary[0], self.map_id, '__name:=' + self.name[1:], '__ns:=/',
                 '~grid_map/cloud:=/drone_nav/cloud', '~grid_map/odom:=/drone_nav/sensor_odom'],
                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        limit = time.monotonic() + LIMITS['readiness']['service_wait_s']
        while time.monotonic() < limit:
            guard()
            self.guard()
            try:
                rospy.wait_for_service(self.entry.resolved_name, timeout=.15)
                say('本趟净空栅格已启动，等待当前走廊观测')
                return
            except rospy.ROSException:
                continue
        raise MissionAbort('本趟净空栅格启动超时，见 trip_grid.log')

    def guard(self):
        if self.process is not None and self.process.poll() is not None:
            raise MissionAbort('本趟净空栅格已退出，见 trip_grid.log')

    def check_entry(self, points, drone, guard, *, warmup=False):
        path = path_of(points)
        limit = time.monotonic() + (LIMITS['readiness']['grid_warmup_s'] if warmup else 0.)
        while True:
            reply = drone.service_call('check_entry', self.entry, path, guard=guard)
            if reply.valid:
                return
            pending = (reply.reason in ('stale map or invalid frame', 'waiting for fresh trip observations in launch corridor')
                       or reply.reason.startswith(('unknown footprint', 'unknown path center')))
            if not pending or time.monotonic() >= limit:
                reason = '本趟起飞走廊预检未通过：' + reply.reason
                if not warmup:
                    drone.warn('0727', reason, source='F13', metric='entry_clearance', actual='拒绝')
                    drone.request_blocked(reason)
                if drone.on_request_blocked is None:
                    raise MissionAbort(reason)
                drone.s.record_state('F12', reason, metric='entry_clearance', actual='未确认')
            drone.pause(LIMITS['follow']['check_period_s'], guard=guard)

    def close(self):
        if self.process is not None and self.process.stdin is not None:
            self.process.stdin.close()
