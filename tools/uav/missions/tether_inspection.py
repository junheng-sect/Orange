"""多站巡检数据和循环。扫码动作与车机转场可以单独调用。"""
from dataclasses import dataclass
import math

from skills import follow_leg, scan_station, transfer_point


@dataclass(frozen=True)
class InspectionPlan:
    stations: list  # 每站 [(name, (x, y, z, yaw_deg)), ...]，uav_map
    ugv_legs: list  # 相邻站间 [(x, y, yaw_rad), ...]，ugv_map
    home_pose: tuple
    track_meta: dict
    takeoff_z: float = .70
    transfer_z: float = 1.35
    return_z: float = 1.35
    land_vel: float = .10
    transfer_pause_s: float = 1.
    scan_retry: bool = True

    def __post_init__(self):
        def valid(row, size):
            return len(row) == size and all(map(math.isfinite, row))
        if not self.stations or len(self.ugv_legs) != len(self.stations)-1:
            raise ValueError('站点数量与车轨段数不匹配')
        for station in self.stations:
            if not station or not all(name and valid(point, 4) for name, point in station):
                raise ValueError('扫码站点为空或航点无效')
        if not valid(self.home_pose, 3) or any(not leg or not all(valid(p, 3) for p in leg)
                                               for leg in self.ugv_legs):
            raise ValueError('归位点或车轨无效')
        if any(self.track_meta.get(k) in (None, '') for k in ('map_id', 'floor_id')):
            raise ValueError('缺少车图或楼层')
        if (not all(map(math.isfinite, (self.transfer_z, self.return_z, self.takeoff_z,
                                        self.land_vel, self.transfer_pause_s)))
                or self.takeoff_z <= 0 or self.land_vel <= 0 or self.transfer_pause_s < 0):
            raise ValueError('高度、降落速度或停留时间无效')


def inspect_stations(ctx, plan, roof, *, visit=None, transfer_leg=None):
    """站内作业与转场分别注入。默认沿用室内扫码任务的排序、回顶及转场。"""
    for i, points in enumerate(plan.stations):
        last = i == len(plan.stations)-1
        if visit is not None:
            visit(ctx, i, points, roof)
        else:
            scan_inspection_station(ctx, plan, points, roof, last)
        if not last:
            if transfer_leg is not None:
                transfer_leg(ctx, i, roof)
            else:
                follow_leg(ctx, roof, plan.ugv_legs[i], pause_s=plan.transfer_pause_s,
                           **scan_transfer(plan, points))


def scan_transfer(plan, points):
    return dict(height=plan.transfer_z, height_frame='uav_map', yaw_mode='map_fixed',
                yaw_deg=points[-1][1][3], yaw_frame='uav_map')


def scan_inspection_station(ctx, plan, points, roof, last):
    if last:
        scan_station(ctx, points, retry=plan.scan_retry)
        return

    def transfer():
        p = transfer_point(ctx.uav, roof, **scan_transfer(plan, points))
        r, t = ctx.uav.transform('uav_map', 'map')
        return r @ p[:3]+t

    scan_station(ctx, points, retry=plan.scan_retry, transfer=transfer)
