"""Display-only projection of the small ROS interfaces. All cache reads hold Monitor.lock."""
import json
import math
import time
import numpy as np

from orange_gates import LIMITS
from tools.uav.math_util import rotation

POSE_AGE = LIMITS['localization']['odom_timeout_s']
WINCH_AGE = LIMITS['winch']['status_s']


def point(p):
    return [p.x, p.y, p.z]


def inverse_site(p, edge):
    x, y, z = [v-edge[k] for v, k in zip(p, 'xyz')]
    a = math.radians(edge['yawDeg'])
    return [x*math.cos(a)+y*math.sin(a), y*math.cos(a)-x*math.sin(a), z]


def now_expired(sample):
    return sample and time.monotonic() - sample[0] > POSE_AGE


class LiveTopics:
    def live_subscriptions(self):
        from mavros_msgs.msg import PositionTarget
        from geometry_msgs.msg import PoseStamped, PoseArray, TwistStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool, String, Int32, Float32
        types = {'/uav/pose': PoseStamped, '/uav/state': String, '/uav/ready': Bool,
                 '/uav/goal': PoseStamped, '/uav/align_goal': PoseStamped,
                 '/uav/follow_pose': PoseStamped,
                 '/uav/setpoint_preview': PositionTarget, '/uav/_ego/status': String, '/uav/_ego/rejected': String,
                 '/ugv/pose_map': PoseStamped, '/ugv/twist_map': TwistStamped, '/ugv/state': String, '/uav/pose_map': PoseStamped, '/ugv/loc_score': Float32,
                 '/winch/state': String, '/winch/duty': Int32, '/winch/distance': Float32,
                 '/winch/endpoints': PoseArray, '/winch/mode': String, '/winch/manual_duty': Int32}
        return [(name, kind, self.receive_live, {'callback_args':name}) for name,kind in types.items()]

    def receive_live(self, msg, key):
        with self.lock:
            caller = (getattr(msg, '_connection_header', None) or {}).get('callerid')
            value = getattr(msg, 'data', msg)
            if isinstance(value, float) and not math.isfinite(value):
                value = None
            if key == '/uav/state':
                expired = now_expired(self.live.get(key))
                if expired or value in ('IDLE', 'LANDING', 'FOLLOWING'):
                    for topic in ('/uav/goal', '/uav/align_goal', 'spline'):
                        self.live.pop(topic, None)
                if expired or value != 'FOLLOWING':
                    for topic in ('/uav/follow_pose',):
                        self.live.pop(topic, None)
            if key in ('/uav/goal', '/uav/align_goal'):
                self.live.pop('spline', None)
                self.live.pop('/uav/_ego/rejected', None)
            self.live[key] = time.monotonic(), value, caller

    def sample_live(self, key, now, age=POSE_AGE, source=None):
        at, msg, caller = self.live.get(key, (-math.inf, None, None))
        return msg if now-at <= age and (not source or source == caller) else None

    def live_winch(self, now, aligned):
        source = self.live.get('/winch/state', (None,None,None))[2]
        def get(key, age=WINCH_AGE):
            return self.sample_live('/winch/'+key, now, age, source)
        state = get('state')
        if not state:
            return None, None
        duty, distance, pair = get('duty'), get('distance'), get('endpoints')
        anchor = self.anchor_mode
        if pair and pair.header.frame_id == 'map' and len(pair.poses) == 2:
            anchor = 'ugv'
        automatic = state in ('LOW', 'MID', 'HIGH')
        ends = None
        if anchor == 'ugv' and pair and aligned and distance is not None and len(pair.poses) == 2 and pair.header.frame_id == 'map':
            pts = [point(p.position) for p in pair.poses]
            if np.isfinite(pts).all():
                ends = pts
        valid = distance is not None and (anchor != 'ugv' or ends is not None)
        problem = '写出失败' if duty == -1 else '等待写出反馈' if duty is None else ''
        return dict(mode=state, anchorMode=anchor, frame='map' if anchor == 'ugv' else None,
                    lastSentDuty=duty, distanceM=distance, enabled=automatic, inputValid=valid,
                    communicationError=problem, commandValid=False, reason='' if valid else '距离或端点失效'), ends

    def live_snapshot(self, result, now):
        health = result['stackHealth']
        winch, ends = self.live_winch(now, result['aligned'])
        result.update(winch=winch, tetherEndpoints=ends)
        if winch is None:
            health['winch'] = dict(ok=False, mode='', detail='等待绞盘')
        else:
            health['winch'] = dict(winch, ok=not winch['communicationError'] and
                                   (winch['inputValid'] or winch['mode'] == 'OFF'), detail=winch['mode'])
        ugv = self.sample_live('/ugv/pose_map', now)
        odom = self.sample_live('/ugv/twist_map', now)
        score = self.sample_live('/ugv/loc_score', now, LIMITS['bridge']['stale_s'])
        speed = math.hypot(odom.twist.linear.x, odom.twist.linear.y) if odom else None
        if speed is not None and not math.isfinite(speed):
            speed = None
        bridge = result['ugvBridge'] or {}
        status = bridge.get('status') or {}
        ok = bool(result['aligned'] and status.get('valid') and status.get('map_ok') and
                  status.get('uav_map') == result['mapId'] and bridge.get('mapFromUavMap'))
        result['ugv'] = dict(score=score, speed=speed, pose=None)
        lio = self.poses.get('fastlio')
        if lio and len(lio) == 4 and now-lio[0] <= POSE_AGE:
            result['localPosition'] = lio[2].tolist()
        if ok and ugv and ugv.header.frame_id == 'map':
            p = point(ugv.pose.position)
            q = ugv.pose.orientation
            if np.isfinite(p+[q.x,q.y,q.z,q.w]).all():
                x,y,z = inverse_site(p, bridge['mapFromUavMap'])
                yaw = math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
                result['ugv']['pose'] = dict(x=x,y=y,z=z,yawDeg=yaw - bridge['mapFromUavMap']['yawDeg'])
        result['ugvState'] = self.sample_live('/ugv/state', now)
        state = self.sample_live('/uav/state', now)
        ready = self.sample_live('/uav/ready', now)
        ego = self.sample_live('/uav/_ego/status', now)
        preview = self.sample_live('/uav/setpoint_preview', now)
        pose = self.sample_live('/uav/pose', now)
        result['uav'] = dict(state=state, ready=ready, ego=ego,
                             frame=pose.header.frame_id if pose else None,
                             previewFrame=preview.header.frame_id if preview else None)
        if preview and np.isfinite(point(preview.position)).all():
            result['uav']['preview'] = point(preview.position)
        if state or ready is not None:
            health['uav'] = dict(ok=ready is True, state=state, detail=state or '等待 UAV')
            health['ego_planner'] = dict(ok=ego in ('0','1','2','3','4','6'), detail=ego or '等待 EGO')
        rejected = self.sample_live('/uav/_ego/rejected', now)
        if rejected:
            try:
                detail = json.loads(rejected)['detail']
                if isinstance(detail, str):
                    health['ego_planner'] = dict(ok=False, detail=detail)
            except (ValueError, KeyError, TypeError):
                pass
        if not result['aligned'] or not state:
            return
        follow = state == 'FOLLOWING'
        if follow:
            target = self.sample_live('/uav/follow_pose', now)
        else:
            goals = (self.live[k] for k in ('/uav/goal', '/uav/align_goal') if k in self.live)
            latest = max(goals, key=lambda row: (row[1].header.stamp.to_nsec(), row[0]), default=None)
            target = latest[1] if latest else None
        if not target or state not in ('MOVING', 'FOLLOWING', 'HOVER'):
            return
        p, frame = point(target.pose.position), target.header.frame_id
        if not np.isfinite(p).all():
            return
        if frame == 'uav_odom':
            q, offset = self.solution
            p = (rotation(q) @ p + offset).tolist()
        elif frame == 'map' and ok:
            p = inverse_site(p, bridge['mapFromUavMap'])
        elif frame != 'uav_map':
            return
        result['target'] = dict(xyz=p, follow=follow, sourceFrame=frame)
