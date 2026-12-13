"""Immutable M65 map-frame route shared with both read-only web overlays."""
from orange_gates import LIMITS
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
LABELS = TRACK['labels']
SEGMENTS = tuple(a + b for a, b in zip(LABELS, LABELS[1:]))
LENGTH = TRACK['length_m']
POINTS = np.asarray(TRACK['points'], dtype=float)
POINTS.setflags(write=False)
if (LABELS != 'PBCQDAP' or BREAKS != (0, 6, 48, 69, 75, 117, 138)
        or POINTS.shape != (139, 3) or not np.isfinite(POINTS).all()):
    raise ValueError('固定跑道的分段或采样点不符')
Q_INDEX = BREAKS[LABELS.index('Q')]
START, Q = POINTS[0], POINTS[Q_INDEX]
_ds = np.linalg.norm(np.diff(POINTS[:, :2], axis=0), axis=1)
if (not np.allclose(POINTS[[0, Q_INDEX, -1], :2], [[1.30, .85], [.45, 1.20], [1.30, .85]], rtol=0)
        or not np.allclose(np.degrees(POINTS[[0, Q_INDEX, -1], 2]), [37., 217., 397.], atol=1e-6, rtol=0)
        or _ds.min() <= 0 or _ds.max() > .031 or not math.isclose(_ds.sum(), LENGTH)
        or np.max(np.abs(np.diff(POINTS[:, 2]))) > .08):
    raise ValueError('固定跑道的停车坐标、方向或连续性不符')
XY_TOL = LIMITS['car']['station_xy_m']
YAW_TOL = math.radians(LIMITS['car']['station_yaw_deg'])
CORRECTION_LIMIT = LIMITS['car']['correction_limit_m']


def at_pose(p, goal):
    yaw = p[2] - goal[2]
    return bool(np.linalg.norm(np.subtract(p[:2], goal[:2])) <= XY_TOL + 1e-9
                and abs(math.atan2(math.sin(yaw), math.cos(yaw))) <= YAW_TOL + 1e-9)


def at_start(p):
    return at_pose(p, START)


def at_q(p):
    return at_pose(p, Q)


def check_grid(m):
    """Check raw occupancy bytes AND the metric embedding before using absolute XY."""
    info = m['info']
    p, q = info['origin']['position'], info['origin']['orientation']
    data = np.asarray(m['data'])
    # The M65 publishes an explicitly empty frame for the surveyed /map.
    # Its pose still needs frame=map and both IDs are checked on every trip.
    frame = m.get('header', {}).get('frame_id')
    if (frame not in ('map', '/map', '')
            or (frame == '' and (p.get('z') != 0. or not np.array_equal(data, GRID['data'])))
            or info['width'] != GRID['width'] or info['height'] != GRID['height']
            or not math.isclose(info['resolution'], GRID['resolution'], abs_tol=1e-8)
            or not np.allclose([p['x'], p['y']], GRID['origin'], atol=1e-6, rtol=0)
            or not np.allclose([q['x'], q['y'], q['z'], abs(q['w'])], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or data.shape != (GRID['width'] * GRID['height'],)
            or not np.issubdtype(data.dtype, np.integer) or data.min() < -1 or data.max() > 100
            or hashlib.sha256(data.astype(np.int8).tobytes()).hexdigest() != GRID['sha256']):
        raise ValueError('M65 地图栅格与固定跑道绑定的 10.21 地图不符')
