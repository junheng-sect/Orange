"""地图标定几何与稳定的车轨签名。"""
import hashlib
import json
import math
import numpy as np


def se2(x,y,z,yaw_deg):
    a=math.radians(yaw_deg);c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0,x],[s,c,0,y],[0,0,1,z],[0,0,0,1.]])


def yaw(T):
    return math.atan2(T[1,0],T[0,0])


def signature(site):
    """Identity of the actual maps and transforms loaded by a running bridge."""
    values = [site['uav_map'], site['ugv_map_id'], site['height'],
              site['map_uav'].tolist(), None if site['map_ugv'] is None else site['map_ugv'].tolist()]
    return hashlib.sha256(json.dumps(values, allow_nan=False).encode()).hexdigest()
