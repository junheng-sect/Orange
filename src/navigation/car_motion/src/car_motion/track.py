"""Immutable M65 map-frame route shared with both read-only web overlays."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np


def read_route(filename):
    root = Path(__file__).resolve().parents[2]
    if not (root / 'package.xml').is_file():  # catkin install space
        import rospkg
        root = Path(rospkg.RosPack().get_path('car_motion'))
    return json.loads((root / 'config' / filename).read_text())


TRACK = read_route('tether_test6.json')
TRACK_ID = TRACK['track_id']
MAP_ID, FLOOR_ID = TRACK['map_id'], TRACK['floor_id']
GRID = TRACK['grid']
BREAKS = tuple(TRACK['breaks'])
LENGTH = TRACK['length_m']
POINTS = np.asarray(TRACK['points'], dtype=float)
POINTS.setflags(write=False)
START = POINTS[0]
XY_TOL = .05
YAW_TOL = math.radians(5.)


def at_pose(p, goal):
    yaw = p[2] - goal[2]
    return bool(np.linalg.norm(np.subtract(p[:2], goal[:2])) <= XY_TOL + 1e-9
                and abs(math.atan2(math.sin(yaw), math.cos(yaw))) <= YAW_TOL + 1e-9)


def at_start(p):
    return at_pose(p, START)


def check_grid(m):
    """Check raw occupancy bytes AND the metric embedding before using absolute XY."""
    info = m['info']
    p, q = info['origin']['position'], info['origin']['orientation']
    data = np.asarray(m['data'])
    if (m['header']['frame_id'].strip('/') != 'map'
            or info['width'] != GRID['width'] or info['height'] != GRID['height']
            or not math.isclose(info['resolution'], GRID['resolution'], abs_tol=1e-8)
            or not np.allclose([p['x'], p['y']], GRID['origin'], atol=1e-6, rtol=0)
            or not np.allclose([q['x'], q['y'], q['z'], abs(q['w'])], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or data.shape != (GRID['width'] * GRID['height'],)
            or not np.issubdtype(data.dtype, np.integer) or data.min() < -1 or data.max() > 100
            or hashlib.sha256(data.astype(np.int8).tobytes()).hexdigest() != GRID['sha256']):
        raise ValueError('M65 地图栅格与固定跑道绑定的 10.21 地图不符')
