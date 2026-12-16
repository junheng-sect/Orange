"""test7 末段专用。用起飞参考点在车体系的偏置，落在 P2 车顶同一位置。"""
from importlib.util import find_spec
from math import degrees, radians
from pathlib import Path
import sys

import numpy as np
from math_util import rz, wrap, yaw

# 与板端共用阈值，开发机的 --dry-run 也可以直接从仓库读取。
if find_spec('orange_gates') is None:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/navigation/orange_gates/src'))
from orange_gates import LIMITS
from orange_gates.events import fault_event, format_error

ROOF = LIMITS['roof_landing']


def return_target(car, offset, yaw_offset, odom_from_map, drone_map_from_odom, height):
    """先将车顶落点转入 drone_odom，再沿重力竖直方向升至指定地图高度。"""
    r, t = odom_from_map
    map_r, map_t = drone_map_from_odom
    if not map_r[2, 2] > 0:
        raise ValueError(format_error(fault_event('0105', '地图与里程计竖直方向不一致',
                                                  'mission_test7', 'G05', None)))
    point = r @ (np.asarray(car[:3]) + rz(radians(car[3])) @ offset) + t
    point[2] += (height - (map_r @ point + map_t)[2]) / map_r[2, 2]
    heading = yaw(r @ rz(radians(car[3] + yaw_offset)))
    if not np.isfinite(point).all() or not np.isfinite(heading):
        raise ValueError(format_error(fault_event('0109', 'P2 车顶目标无效', 'mission_test7', 'G05', None)))
    return (*point, degrees(heading))


class RoofAlignment:
    """按实际定位帧计时，50 Hz 控制循环不能重复使用一帧累积时间。"""

    def __init__(self, target, heading, timeout):
        self.target, self.heading = target.copy(), heading
        self.since, self.last, self.timeout = None, None, timeout

    def observe(self, stamp, position, speed, heading):
        if self.last is not None:
            if stamp <= self.last:
                return
            if stamp - self.last > self.timeout:
                self.since = None
        self.last = stamp
        if (np.linalg.norm(position[:2] - self.target[:2]) <= ROOF['alignment_xy_m']
                and np.linalg.norm(speed) <= ROOF['alignment_speed_mps']
                and abs(wrap(heading - self.heading)) <= radians(ROOF['alignment_yaw_deg'])):
            if self.since is None:
                self.since = stamp
        else:
            self.since = None

    def aligned(self):
        return self.since is not None and self.last - self.since >= ROOF['alignment_duration_s']
