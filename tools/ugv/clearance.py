"""M65 map, laser and straight-line clearance checks shared by both mission clients."""
import math
import time

import numpy as np
from ugv_bridge.geometry import pose_xyyaw
from orange_gates import LIMITS

UGV = LIMITS['ugv']
YAW_LIMIT = math.radians(UGV['yaw_deg'])
CORRIDOR_X_PAD = UGV['corridor_pad_m']
CORRIDOR_Y_LIMIT = UGV['corridor_y_m']


class TripError(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise TripError(reason)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]])


def check_corridor(start, pose, distance):
    x, y = rotate(np.subtract(pose[:2], start[:2]), -start[2])
    require(-CORRIDOR_X_PAD <= x <= distance+CORRIDOR_X_PAD and abs(y) <= CORRIDOR_Y_LIMIT
            and abs(wrap(pose[2]-start[2])) <= YAW_LIMIT,
            '小车偏离已核验的 %g m 走廊或车头方向' % distance)
    return x


def map_obstacles(m):
    info = m['info']
    r, w, h = info['resolution'], info['width'], info['height']
    ox, oy, a = pose_xyyaw({'pose': info['origin']})
    # M65 leaves the frame empty on its native /map. UgvTrip.check gates its use
    # on the calibrated floor map ID and a fresh tracked pose in the map frame.
    frame = m['header']['frame_id']
    require(frame in ('', 'map', '/map'), '小车 /map 坐标系 %r 与 map 不符' % frame)
    require(0 < r <= UGV['max_grid_resolution_m'] and abs(a) < .001, '小车 /map 分辨率或原点朝向无效 (r=%g, yaw=%g)' % (r, a))
    data = np.asarray(m['data'])
    require(type(w) is int and type(h) is int and w > 0 and h > 0 and data.shape == (w*h,),
            '小车 /map 尺寸与栅格数据不符')
    require(np.issubdtype(data.dtype, np.integer) and data.min() >= -1 and data.max() <= 100,
            '小车 /map 占用值无效')
    cells = data.reshape(h, w)
    rows, cols = np.where((cells < 0) | (cells >= 50))
    return np.column_stack([ox+(cols+.5)*r, oy+(rows+.5)*r]), r, (ox, oy, ox+w*r, oy+h*r)


def scan_points(m):
    ranges = np.asarray(m['ranges'], float)
    a = m['angle_min'] + np.arange(len(ranges))*m['angle_increment']
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(ranges) & (ranges > m['range_min']) & (ranges < m['range_max'])
    require(m['header']['frame_id'].strip('/') == 'scan' and valid.sum() >= UGV['scan_min_points'], '车端激光无效')
    return np.column_stack([ranges[valid]*np.cos(a[valid]), ranges[valid]*np.sin(a[valid])])


def clearance(pts, grid, scan, ugv, record=None):
    """Conservative swept envelope including grid cells, scan returns and map boundaries."""
    obs, res, bounds = grid
    # The circle covers the full 0.65 x 0.55 m chassis at every yaw plus 10 cm.
    radius = math.hypot(.325, .275) + UGV['clearance_m']
    bounds = np.asarray(bounds)
    require(np.all(pts >= bounds[:2]+radius) and np.all(pts <= bounds[2:]-radius), '车身净空越出已知地图')
    laser = rotate(scan, ugv[2]) + ugv[:2]
    for source, points, pad in (('grid', obs, res/math.sqrt(2)), ('scan', laser, 0.)):
        near = points[np.all((points >= pts.min(axis=0)-radius-pad) &
                             (points <= pts.max(axis=0)+radius+pad), axis=1)]
        if not len(near):
            continue
        min_dists = np.full(len(near), np.inf)
        for a, b in zip(pts, pts[1:]):
            d = b-a
            v = near-a
            u = np.clip((v @ d)/max(1e-12, d@d), 0., 1.)
            min_dists = np.minimum(min_dists, np.linalg.norm(v-u[:, None]*d, axis=1))
        thresh = radius + pad
        hit_mask = min_dists <= thresh
        if np.any(hit_mask):
            idx = int(np.argmin(min_dists))
            pt_map = near[idx]
            pt_ugv = rotate(pt_map - ugv[:2], -ugv[2])
            ugv_range = float(np.hypot(pt_ugv[0], pt_ugv[1]))
            ugv_angle_deg = float(math.degrees(math.atan2(pt_ugv[1], pt_ugv[0])))
            hits = int(np.count_nonzero(hit_mask))
            min_d = float(min_dists[idx])
            if record is not None:
                record['clearance_hit'] = dict(
                    source=source,
                    hits=hits,
                    min_dist_m=round(min_d, 4),
                    threshold_m=round(float(thresh), 4),
                    nearest_map_xy=[round(float(pt_map[0]), 4), round(float(pt_map[1]), 4)],
                    nearest_ugv_forward_left_m=[round(float(pt_ugv[0]), 4), round(float(pt_ugv[1]), 4)],
                    nearest_ugv_range_m=round(ugv_range, 4),
                    nearest_ugv_angle_deg=round(ugv_angle_deg, 1),
                    ugv_map_xyyaw=[round(float(ugv[0]), 4), round(float(ugv[1]), 4), round(float(ugv[2]), 4)],
                    path_endpoints_xy=[pts[0].tolist(), pts[-1].tolist()],
                    wall=time.time(),
                )
            if source == 'grid':
                raise TripError(
                    '车身扫过区域内存在地图障碍或未知栅格，净空不足（%d 格，最近 %.3f/%.3f m，车体前 %+.2f m 左 %+.2f m）'
                    % (hits, min_d, thresh, pt_ugv[0], pt_ugv[1]))
            raise TripError(
                '车身扫过区域内存在实时激光障碍，净空不足（%d 点，最近 %.3f/%.3f m，车体前 %+.2f m 左 %+.2f m，距车 %.2f m / %+.1f°）'
                % (hits, min_d, thresh, pt_ugv[0], pt_ugv[1], ugv_range, ugv_angle_deg))
