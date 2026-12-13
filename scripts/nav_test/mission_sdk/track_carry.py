"""Clearance while the disarmed aircraft rides on the vehicle below the flight volume."""
from orange_gates import LIMITS
from orange_gates.events import ClearanceStop
import math
from pathlib import Path
import time

import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

from drone_mapping.mapio import read_pcd
from .runtime import MissionAbort, is_msg_fresh


def check_swept(points, path, radius, half_height, source='carried'):
    """Conservative horizontal disk swept along the loaded vehicle's path."""
    low = path.min(axis=0) - [radius, radius, half_height]
    high = path.max(axis=0) + [radius, radius, half_height]
    xy = points[np.all((points >= low) & (points <= high), axis=1), :2]
    if not len(xy):
        return
    for a, b in zip(path[:, :2], path[1:, :2]):
        d = b - a
        v = xy - a
        u = np.clip(np.sum(v * d, axis=1) / max(1e-12, d @ d), 0., 1.)
        squared = np.sum((v - u[:, None] * d) ** 2, axis=1)
        if np.any(squared <= radius ** 2):
            hit = dict(source=source, min_dist_m=math.sqrt(float(squared.min())), threshold_m=float(radius),
                       half_height_m=float(half_height), wall=time.time())
            label = {'prior': '先验地图', 'live': '实时点云'}.get(source, '点云')
            raise ClearanceStop('E10 前往起点的载机高度净空不足，' + label + '命中扫掠范围', report=dict(hit=hit))


class CarryClearance:
    def __init__(self, drone, car, plan, z):
        self.drone, self.car, self.z = drone, car, z
        self.latest = self.checked = None
        self.xy = np.asarray(plan)[:, :2]
        # Cover all in-place turns without relying on the planner's intermediate yaw.
        body = drone.cfg['body_half_extent']
        pad = drone.cfg['clearance']
        self.offset = float(np.linalg.norm(car.roof_offset))
        self.radius = math.hypot(*body[:2]) + pad + self.offset
        self.half_height = body[2] + pad
        self.tf = car.car_from_odom
        self.path = self._centers(self.xy)
        prior, _ = read_pcd(Path(drone.cfg['map_id']) / 'map_world.pcd')
        if not len(prior):
            raise MissionAbort('载机走廊检查缺少先验点云')
        r, t = drone.reference
        self.prior = (prior - t) @ r
        check_swept(self.prior, self.path, self.radius, self.half_height, 'prior')
        self.sub = rospy.Subscriber('/drone_nav/cloud', PointCloud2, self._observe, queue_size=1,
                                    buff_size=16777216)

    def _centers(self, xy):
        local = np.linalg.solve(self.tf[:2, :2], (xy - self.tf[:2, 3] - self.tf[:2, 2] * self.z).T).T
        return np.column_stack((local, np.full(len(xy), self.z)))

    def _observe(self, message):
        self.latest = message, time.monotonic()

    def ready(self):
        return self.latest is not None and is_msg_fresh(*self.latest, LIMITS['follow']['pose_age_s'])

    def check(self):
        item = self.latest
        if not item or not is_msg_fresh(*item, LIMITS['follow']['pose_age_s']) or item[0].header.frame_id != 'drone_odom':
            raise MissionAbort('载机归位点云过期或坐标系错误')
        if item is self.checked:
            return
        pose = self.car.check()
        center = self._centers(pose[None, :2])[0]
        points = np.asarray(list(point_cloud2.read_points(item[0], ('x', 'y', 'z'), skip_nans=True)))
        if not points.size or not np.isfinite(points).all():
            raise MissionAbort('归位点云无效')
        check_swept(self.prior, np.array([center, center]), self.radius, self.half_height, 'prior')
        check_swept(points, np.array([center, center]), self.radius, self.half_height, 'live')
        check_swept(points, self.path, self.radius, self.half_height, 'live')
        self.checked = item

    def close(self):
        self.sub.unregister()
