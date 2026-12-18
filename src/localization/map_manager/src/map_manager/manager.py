"""状态归并只用当前会话的证据。ROS 时间戳与接收时刻分开检查。"""
import math


def current(stamp, now, limit, future):
    return math.isfinite(stamp) and stamp > 0 and -future <= now-stamp <= limit


def decide(site, frames, ugv, uav, fresh_ugv, fresh_uav):
    configured = bool(frames and frames.configured)
    valid_uav = bool(configured and fresh_uav and uav.get('valid') is True
                     and uav.get('state') == 'LOCALIZED' and uav.get('map') == site.uav['map_id']
                     and frames.uav_pose_valid)
    valid_ugv = bool(configured and site.ugv and fresh_ugv and ugv.ws_connected
                     and ugv.location_ok and ugv.pose_fresh
                     and ugv.map_id == site.ugv['map_id'] and ugv.floor_id == site.ugv['floor_id']
                     and ugv.connection_gen == frames.connection_gen and frames.ugv_pose_valid)
    ready = valid_uav and (valid_ugv or not site.ugv)
    reason = ''
    if site.ugv and fresh_ugv and (ugv.map_id,ugv.floor_id) != (site.ugv['map_id'],site.ugv['floor_id']):
        reason = 'UGV 地图或楼层不匹配'
    elif not configured:
        reason = (frames and frames.why) or '等待坐标桥绑定'
    elif site.ugv and not valid_ugv:
        reason = 'UGV 状态或位姿失效'
    elif not valid_uav:
        reason = '等待 UAV 地图重定位和有效机姿'
    return valid_ugv, valid_uav, ready, reason
