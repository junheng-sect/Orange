"""Fixed P1→P2 transfer in the same M65 occupancy map as tether_test6."""
import math

import numpy as np

from . import track

TRACK = track.read_route('tether_test7.json')
TRACK_ID = TRACK['track_id']
MAP_ID, FLOOR_ID = TRACK['map_id'], TRACK['floor_id']
GRID = track.GRID
if (TRACK['grid_source'] != 'tether_test6.json' or MAP_ID != track.MAP_ID or FLOOR_ID != track.FLOOR_ID
        or TRACK['grid'] != {k: v for k, v in GRID.items() if k != 'data'}):
    raise ValueError('扫码路线与绑定的 10.21 车图不匹配')
TRACK['grid'] = GRID
LENGTH = TRACK['length_m']
BREAKS = tuple(TRACK['breaks'])
POINTS = np.asarray(TRACK['points'], dtype=float)
POINTS.setflags(write=False)
START, END = POINTS[0], POINTS[-1]
XY_TOL, YAW_TOL = track.XY_TOL, track.YAW_TOL
SHELF_EDGE = np.asarray(TRACK['shelf_edge_xy'], dtype=float)
CENTER_STANDOFF = TRACK['center_standoff_m']
left = np.array([-math.sin(START[2]), math.cos(START[2])])
if (CENTER_STANDOFF != 1. or SHELF_EDGE.shape != (2, 2)
        or not np.allclose(SHELF_EDGE, POINTS[[0, -1], :2] + CENTER_STANDOFF * left, atol=1e-6, rtol=0)):
    raise ValueError('车位与货架前沿的垂直距离或方向错误')
if (POINTS.shape != (31, 3) or BREAKS != (0, 30) or not np.isfinite(POINTS).all()
        or not np.allclose(POINTS[:, 2], START[2], atol=1e-8, rtol=0)
        or not np.allclose(POINTS, np.linspace(START, END, 31), atol=1e-8, rtol=0)
        or not np.allclose(END[:2] - START[:2], LENGTH * np.array([math.cos(START[2]), math.sin(START[2])]),
                           atol=1e-8, rtol=0)):
    raise ValueError('扫码转场路线、长度或航向不匹配')


def at_start(p):
    return track.at_pose(p, START)


def at_end(p):
    return track.at_pose(p, END)
