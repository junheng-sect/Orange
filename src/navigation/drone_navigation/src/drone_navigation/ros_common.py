from orange_gates import LIMITS, DIGEST
from orange_gates.policy import ERROR_POLICY_VERSION, WARNS, policy_matches
from orange_gates.events import WarnTracker, fault_event, format_error, format_warning, measurement
import copy,json,math,threading,time
import numpy as np
import rospy
from std_msgs.msg import String,Empty
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from .core import rotation,yaw,finite


def config():
    values = rospy.get_param('/drone_nav/config')
    if 'error_policy_version' in values and not policy_matches(values):
        raise ValueError('导航模块错误码版本与底座不一致')
    if values.get('thresholds_sha256', DIGEST) != DIGEST:
        raise ValueError('导航模块门限配置与底座不一致')
    return values
def xyz(v):return np.array([v.x,v.y,v.z],dtype=float)
def quat(q):return [q.x,q.y,q.z,q.w]
def put(v,a):v.x,v.y,v.z=map(float,a)


def boundary_measurement(error):
    return measurement('boundary_gap', error.face + ' 边界净距', error.gap, error.margin, 'm', minimum=True)


def dynamics(v, a, vmax, amax, vertical=False):
    if vertical:
        return [measurement('vertical_speed', '垂直速度绝对值', v, vmax, 'm/s'),
                measurement('vertical_acceleration', '垂直加速度绝对值', a, amax, 'm/s²')]
    return [measurement('speed', '三维速度', v, vmax, 'm/s'),
            measurement('acceleration', '三维加速度', a, amax, 'm/s²')]


def stamp_metric(msg, key, label, now, timeout):
    stamp = msg.header.stamp.to_sec()
    if stamp <= 0:
        return measurement(key + '_stamp', label + '时间戳', '无效')
    if stamp > now:
        return measurement(key + '_future', label + '时间戳超前', stamp - now,
                           LIMITS['localization']['future_s'], 's')
    return measurement(key + '_age', label + '时间戳龄期', now - stamp, timeout, 's')


def age_metrics(msg, receipt, key, label, timeout):
    if msg is None:
        return [measurement(key + '_state', label, '未收到消息')]
    return [measurement(key + '_gap', label + '接收间隔',
                        time.monotonic() - receipt if receipt is not None else None, timeout, 's'),
            stamp_metric(msg, key, label, rospy.Time.now().to_sec(), timeout)]


def odom_fault_code(msg, received, age):
    if msg is None or received is None:
        return '0103'
    return '0101' if time.monotonic() - received > age else '0104'


def dynamic_violations(metrics):
    # dynamics() returns both readings, even if only one exceeds its limit.
    for item in metrics:
        if item.get('excess'):
            yield ('0320' if item['metric'] in ('speed', 'vertical_speed') else '0321'), item


def fresh(m,receipt,age=LIMITS['navigation']['status_timeout_s']):
    if m is None or time.monotonic()-receipt>age:return False
    stamp=m.header.stamp.to_sec();delta=rospy.Time.now().to_sec()-stamp
    return stamp>0 and -LIMITS['localization']['future_s']<=delta<=age

class TakeoffTransition:
    """One vertical climb request. All updates run under the consumer's state lock."""
    MAX_AIR_REST_S = 2.0

    def __init__(self, estimator):
        self.first_air_at = None
        self.expired = False
        self.cleared = not estimator.const_pos_mode_status_flag

    def on_extended(self, msg, receipt):
        if (self.first_air_at is None and msg.landed_state == msg.LANDED_STATE_IN_AIR
                and fresh(msg, receipt, LIMITS['landing']['feedback_age_s'])):
            self.first_air_at = receipt

    def on_estimator(self, msg):
        if (not self.cleared and self.first_air_at is not None
                and time.monotonic() - self.first_air_at > self.MAX_AIR_REST_S):
            self.expired = True
        if not msg.const_pos_mode_status_flag:
            self.cleared = True

    def problem(self, est, est_at, ext, ext_at):
        return self.diagnosis(est, est_at, ext, ext_at)[1]

    def diagnosis(self, est, est_at, ext, ext_at):
        """Return the review source and reason from the same freshness check."""
        if not fresh(est, est_at, LIMITS['navigation']['estimator_s']):
            return 'D12', '起飞时 EKF 状态过期'
        if not fresh(ext, ext_at, LIMITS['landing']['feedback_age_s']):
            return 'D10', '起飞时着地状态过期'
        if self.expired:
            return 'G11', '离地超过 2 s，const_pos 未及时清除'
        if not est.const_pos_mode_status_flag:
            return '', ''
        if self.first_air_at is None and ext.landed_state == ext.LANDED_STATE_ON_GROUND:
            return '', ''
        if (self.first_air_at is not None and not self.cleared
                and ext.landed_state in (ext.LANDED_STATE_IN_AIR, ext.LANDED_STATE_ON_GROUND)
                and time.monotonic() - self.first_air_at <= self.MAX_AIR_REST_S):
            return '', ''
        return 'G11', '起飞时 const_pos 超出离地过渡条件'


def odom_timeout(c):
    # Age limit for everything paced by the 10 Hz LIO odometry/cloud, including PX4 samples paired with them.
    # 0.3 s left ~0.15 s for a board-wide stall; a 0.2 s one (11-07) aborted a flight. navigation.launch sets it.
    t=float(c.get('odom_timeout',LIMITS['localization']['odom_timeout_s']))
    if not .1<=t<=1.:raise ValueError('odom_timeout must be in [0.1, 1] s')
    return t

_warnings = WarnTracker()


def reset_warnings():
    global _warnings
    _warnings = WarnTracker()


def warn(code, message, detail=None, *, phase='', **kw):
    if _warnings.record(code, message, phase, detail, **kw):
        rospy.logwarn('%s', format_warning(code, message, **kw))


def record_warning_metrics(code, reason, metrics=(), *, source='', phase='', cause=''):
    readings = (dynamic_violations(metrics) if metrics and code in ('0320', '0321') else
                ((code, m) for m in metrics or ({},)))
    for reading_code, reading in readings:
        warn(reading_code, str(reason), phase=phase, source=source or WARNS[reading_code][1].split()[0],
             cause=cause, metric=reading.get('metric', ''), actual=reading.get('actual'),
             limit=reading.get('limit'), unit=reading.get('unit', ''), minimum=reading.get('minimum', False))


def warn_gap(code, message, metric, elapsed, limit, receipt, phase='', source=''):
    if elapsed > limit:
        warn(code, message, source=source, phase=phase, metric=metric, actual=elapsed,
             limit=limit, unit='s', duration_s=elapsed-limit, episode=receipt)


def status(pub,state,**kw):
    kw['error_policy_version'] = ERROR_POLICY_VERSION
    if kw.get('error_event') is None:
        kw.pop('error_event', None)
    warnings = _warnings.summary()
    kw.update(warnings=warnings, warn_count=sum(w['count'] for w in warnings), thresholds_sha256=DIGEST)
    kw.update(state=state,stamp=rospy.Time.now().to_sec());pub.publish(String(json.dumps(kw,allow_nan=False)))

def read_status(m):
    try:return json.loads(m.data)
    except (ValueError,TypeError):return {}

def loop(fn,hz=50):
    def run():
        while not rospy.is_shutdown():
            start=time.monotonic()
            try:fn()
            except Exception as e:rospy.logerr_throttle(2.,'%s: %s',rospy.get_name(),e)
            time.sleep(max(.001,1./hz-(time.monotonic()-start)))
    threading.Thread(target=run,daemon=True).start()

def path_of(points):
    p=Path();p.header.stamp=rospy.Time.now();p.header.frame_id='drone_odom'
    for x in points:
        q=PoseStamped();q.header=p.header;put(q.pose.position,x);q.pose.orientation.w=1.;p.poses.append(q)
    return p

def tf_matrix(buf,target,source,stamp):
    tr=buf.lookup_transform(target,source,stamp,rospy.Duration(LIMITS['localization']['tf_wait_s'])).transform
    return rotation(quat(tr.rotation)),xyz(tr.translation)


# Path and legacy publishers have independent ROS Header.seq counters.
PATH_GENERATION = 1 << 32


def path_endpoint(path):
    if not path.poses or path.header.frame_id != 'drone_odom' or not fresh(path, time.monotonic()):
        return None
    goal = copy.deepcopy(path.poses[-1])
    goal.header = copy.deepcopy(path.header)
    goal.header.seq += PATH_GENERATION  # internal only, never serialize this PoseStamped
    return goal
