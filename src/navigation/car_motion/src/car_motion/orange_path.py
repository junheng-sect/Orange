"""M65 OrangePNC V3 wire protocol. Never expose the SID in reports."""
import re
import secrets

from orange_gates import DIGEST, LIMITS

PATH = '/orange_pnc/path'
STATUS = '/orange_pnc/status'
HEARTBEAT = '/orange_pnc/heartbeat'
RESUME = '/orange_pnc/resume'
STOP = '/orange_pnc/stop'
PUBLICATIONS = ((PATH, 'map_msgs/PoseEntryList'), (HEARTBEAT, 'std_msgs/String'),
                (RESUME, 'std_msgs/String'), (STOP, 'std_msgs/String'))
ACTIVE = ('PENDING', 'TRACKING', 'HELD')
CAR = LIMITS['car']
LEGACY_VERSION = '61b8876fe3b4022c'
V2_VERSION = '76d4e2778508eb30'
PREVIOUS_V3_VERSION = '0719477052380cc0'
DUAL_DEPTH_VERSION = '8d8f210946f285e6'
PREVIOUS_V4_VERSION = '9193d104e3cf040c'
AUTO_RESUME_VERSION = 'f3e8249e96773f69'
VERSION = '9f759be5f7e781d1'
FLIGHT_MODES = ('lower', 'laser')
CAR_MODES = ('car_lower', 'car')
MODES = FLIGHT_MODES + CAR_MODES


class Session:
    def __init__(self, key, mode):
        if not re.fullmatch('[0-9a-f]{16}', key) or mode not in MODES:
            raise ValueError('OrangePNC 进程凭证无效')
        self.key = key
        self.version = VERSION
        self.mode = mode
        self.laser_only = mode in ('laser', 'car')
        self.sensor_mode = 'laser' if self.laser_only else 'lower'
        self.reset()

    def reset(self):
        self.sid = ''
        self.last_seq = self.ack = -1
        self.state = ''
        self.received = self.arrival = None
        self.last_heartbeat = None

    def blocked(self, status):
        if self.version != VERSION or status.get('thresholds_sha256') != DIGEST:
            return '版本或门限摘要不一致，请在地面重新准备'
        if (status.get('drive') is not True or status.get('laser_only') is not self.laser_only
                or status.get('sensor_mode') != self.sensor_mode):
            return '输出或传感器模式不符'
        if status.get('ready') != '':
            return str(status.get('ready') or '车端未就绪')
        lower = status.get('lower_depth')
        if not self.laser_only and (not isinstance(lower, dict) or lower.get('fresh') is not True):
            return 'camera_scan'
        if not all(status.get(k) is True for k in ('map_ok', 'floor_ok', 'walls_ok', 'stopped')):
            return '等待车图、虚拟墙或停车复核'
        if status.get('state') in ('FAULT', 'REJECTED'):
            return '请复核并释放本次 OrangePNC：' + str(status.get('reason') or status['state'])
        if status.get('state') not in ('IDLE', 'ARRIVED'):
            return '控制器忙'
        return ''

    def start(self, message, status, now):
        why = self.blocked(status)
        if why:
            raise ValueError('OrangePNC ' + why)
        self.reset()
        self.sid = self.key + '-' + secrets.token_hex(8)
        self.received = now
        for point in message['poseEntrys']:
            point['session_id'] = self.sid

    def observe(self, item, now):
        if not self.sid:
            return
        if item.get('id') != self.sid:
            if item.get('state') in ACTIVE:
                raise ValueError('OrangePNC 检测到其他行车会话')
            return
        if item.get('thresholds_sha256') != DIGEST:
            raise ValueError('OrangePNC 门限摘要不一致')
        seq = item.get('seq')
        if type(seq) is not int or seq <= self.last_seq:
            return
        self.received, self.last_seq, self.state = now, seq, item.get('state')
        if (item.get('drive') is not True or item.get('laser_only') is not self.laser_only
                or item.get('sensor_mode') != self.sensor_mode
                or self.state not in ACTIVE + ('ARRIVED',)
                or (self.arrival is not None and self.state != 'ARRIVED')):
            raise ValueError('OrangePNC ' + str(item.get('reason') or self.state))
        if self.state == 'ARRIVED':
            if item.get('stopped') is not True:
                raise ValueError('OrangePNC 到达回执缺少停车确认')
            if self.arrival is None:
                self.arrival = now

    def tick(self, now, send, leg=None):
        limit = CAR['feedback_gap_s'] if self.state else CAR['action_sync_s']
        if now - self.received > limit:
            raise ValueError('OrangePNC 状态超时')
        if self.last_seq > self.ack and self.arrival is None:
            self.ack = self.last_seq
            send(dict(op='publish', topic=HEARTBEAT, msg={'data': '%s %d' % (self.sid, self.ack)}))
            if leg is not None:
                leg['heartbeat_count'] = leg.get('heartbeat_count', 0) + 1
                leg['max_reply_delay_s'] = max(leg.get('max_reply_delay_s', 0.), now - self.received)
                if self.last_heartbeat is not None:
                    leg['max_heartbeat_gap_s'] = max(leg.get('max_heartbeat_gap_s', 0.), now - self.last_heartbeat)
            self.last_heartbeat = now
        # Reconfirm the station throughout the final zero-command burst.
        return self.arrival is not None and now - self.arrival >= CAR['stopped_s']
