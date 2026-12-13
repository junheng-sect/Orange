"""Session-scoped rosbridge client. Only the execution loop renews the M65 watchdog."""
import json
import re
import secrets

PATH = '/orange_pnc/path'
STATUS = '/orange_pnc/status'
HEARTBEAT = '/orange_pnc/heartbeat'
RESUME = '/orange_pnc/resume'
STOP = '/orange_pnc/stop'
PUBLICATIONS = ((PATH, 'map_msgs/PoseEntryList'), (HEARTBEAT, 'std_msgs/String'),
                (RESUME, 'std_msgs/String'), (STOP, 'std_msgs/String'))


class Session:
    def __init__(self, key):
        if not re.fullmatch('[0-9a-f]{16}', key):
            raise ValueError('orange 后端需要本次 M65 进程的 session key')
        self.key = key
        self.reset()

    def reset(self):
        self.sid = ''
        self.last_seq = self.ack = -1
        self.state = ''
        self.received = self.arrival = None

    def start(self, message, status, now):
        self.reset()
        if (status.get('drive') is not True or status.get('ready') != '' or not status.get('stopped')
                or status.get('state') not in ('IDLE', 'ARRIVED', 'FAULT', 'REJECTED')):
            raise ValueError('车端 orange_pnc 未就绪')
        self.sid = self.key + '-' + secrets.token_hex(8)
        self.received = now
        for point in message['poseEntrys']:
            point['session_id'] = self.sid

    def observe(self, data, now):
        item = json.loads(data)
        if not self.sid or item.get('id') != self.sid:
            return item
        seq = item['seq']
        if type(seq) is not int or seq <= self.last_seq:
            return item
        self.received, self.last_seq, self.state = now, seq, item['state']
        if (not item['drive'] or self.state not in ('PENDING', 'TRACKING', 'HELD', 'ARRIVED')
                or (self.arrival is not None and self.state != 'ARRIVED')):
            raise ValueError('orange_pnc 中止 ' + str(item.get('reason', self.state)))
        if self.state == 'ARRIVED':
            if not item.get('stopped'):
                raise ValueError('orange_pnc 提前到达')
            if self.arrival is None:
                self.arrival = now
        return item

    def tick(self, now, send):
        if now-self.received > (.35 if self.state else 1.):
            raise ValueError('orange_pnc 状态超时')
        if self.last_seq > self.ack and self.arrival is None:
            self.ack = self.last_seq
            send(dict(op='publish', topic=HEARTBEAT, msg={'data': '%s %d' % (self.sid, self.ack)}))
        # The chassis sends a final zero burst for one second before releasing ownership.
        return self.arrival is not None and now-self.arrival >= 1.15
