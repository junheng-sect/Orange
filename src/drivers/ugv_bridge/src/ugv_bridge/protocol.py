"""单条 rosbridge 连接。接收、发送及 RPC 等待互不占用线程。"""
from collections import deque
import json
import logging
import math
import secrets
import threading
import time
from urllib.parse import urlsplit

COMMANDS = {'/ugv/goal': 'geometry_msgs/PoseStamped', '/ugv/path': 'nav_msgs/Path',
            '/ugv/roof_path': 'nav_msgs/Path',
            '/ugv/mn_roof_path': 'nav_msgs/Path', '/ugv/mn_transfer_path': 'nav_msgs/Path',
            '/ugv/stop': 'std_msgs/Empty'}
# 常驻车桥先于 M65 运动节点连接。未发布的话题无法由 rosbridge 推断类型，
# 订阅失败后即使发布者上线也不会自动补订。首次连接和重连都显式声明。
STREAM_TYPES = {'/ugv/pose': 'geometry_msgs/PoseStamped', '/ugv/odom': 'nav_msgs/Odometry',
                '/ugv/state': 'std_msgs/String', '/ugv/loc_score': 'std_msgs/Float32',
                '/ugv/roof_state': 'std_msgs/String', '/ugv/mn_roof_state': 'std_msgs/String',
                '/ugv/mn_pace_state': 'std_msgs/String'}
STREAMS = tuple(STREAM_TYPES)
TOPICS = STREAMS + ('/current_floormap', '/androidmsg_mapstatus', '/location_status',
                    '/androidmsg_locationstatus', '/driver_info')


def endpoint(host):
    if not host or any(c.isspace() for c in host):
        raise ValueError('小车 rosbridge 地址为空或含空白')
    value = urlsplit(host if '://' in host else 'ws://' + host)
    if (value.scheme not in ('ws', 'wss') or not value.hostname or value.username is not None
            or value.port == 0 or value.fragment):
        raise ValueError('小车 rosbridge 地址无效')
    return value._replace(netloc=value.netloc if value.port else value.netloc + ':9090').geturl()


def numeric_id(value):
    if type(value) not in (str, int) or not str(value).isascii() or not str(value).isdigit() or int(value) <= 0:
        raise ValueError('地图或楼层 ID 无效')
    return int(value)


def encode(packet):
    return json.dumps(packet, allow_nan=False, separators=(',', ':'))


class Protocol:
    def __init__(self, host, stale, publish, warn, changed, *, trust_driver=False,
                 clock=time.monotonic, stamp=time.time_ns):
        self.urls = tuple(dict.fromkeys(endpoint(item.strip()) for item in host.split(',')))
        self.stale = stale
        self.publish, self.warn, self.changed = publish, warn, changed
        self.trust_driver, self.clock, self.stamp = trust_driver, clock, stamp
        self.cv = threading.Condition()
        self.quit = threading.Event()
        self.ws = None
        self.gen = secrets.randbits(32)  # 节点进程重启也要让旧客户端失效
        self.latest = {}
        self.outgoing = deque()
        self.pending = {}

    def snapshot(self):
        with self.cv:
            data, connected, gen = self.latest.copy(), self.ws is not None, self.gen
        now = self.clock()
        def age(key):
            return now-data[key][0] if key in data else math.nan
        def msg(key):
            return data.get(key, (None, {}))[1]
        pose, odom = age('/ugv/pose'), age('/ugv/odom')
        alive = any(age(k) <= self.stale for k in STREAMS[:3])
        loc, android = '/location_status', '/androidmsg_locationstatus'
        has_loc = loc in data or android in data
        ok = (has_loc and (loc not in data or msg(loc).get('data') in (3, 13))
              and (android not in data or msg(android).get('data') == 10))
        floor = msg('/current_floormap')
        status = msg('/androidmsg_mapstatus').get('data')
        lock = 0
        if self.trust_driver and age('/driver_info') <= self.stale:
            lock = {0: 1, 1: 2}.get(msg('/driver_info').get('MotorEnabled'), 0)
        why = next((reason for passed, reason in (
            (connected, '车桥未连接'), (floor.get('mapId'), '等待车图'),
            (ok, '等待小车重定位'), (alive, '车端 UGV 无反馈'),
            (pose <= self.stale, '车姿缺失或过期'), (odom <= self.stale, '轮速缺失或过期'))
                    if not passed), '')
        return dict(ws_connected=connected, ugv_alive=alive, connection_gen=gen,
                    pose_age_s=pose, odom_age_s=odom, pose_fresh=pose <= self.stale,
                    odom_fresh=odom <= self.stale, has_location_status=has_loc, location_ok=ok,
                    map_id=str(floor.get('mapId') or ''), floor_id=str(floor.get('floorId') or ''),
                    map_name=str(floor.get('mapName') or ''), has_map_status=status is not None,
                    map_status=-1 if status is None else status, why=why), lock

    def connect(self, ws):
        # 订阅完成前套接字只归建连线程所有，不允许发送运动指令。
        try:
            for topic, kind in COMMANDS.items():
                ws.send(encode(dict(op='advertise', topic=topic, type=kind, latch=False)))
            for topic in TOPICS:
                packet = dict(op='subscribe', topic=topic, queue_length=1)
                if topic in STREAM_TYPES:
                    packet['type'] = STREAM_TYPES[topic]
                ws.send(encode(packet))
            with self.cv:
                if self.quit.is_set():
                    raise InterruptedError('车桥已关闭')
                self.ws, self.cutoff = ws, self.stamp()
        except Exception:
            self._shutdown(ws)
            raise
        self.changed()

    def _shutdown(self, ws):
        try:
            ws.shutdown()
        except (OSError, AttributeError) as exc:
            self.warn('关闭车桥连接失败：%s' % exc)

    def disconnect(self, ws):
        with self.cv:
            if ws is None or self.ws is not ws:
                return
            # 只有取走当前连接的线程负责关闭。旧连接的 finally 不能影响新连接。
            self.ws = None
            self.gen = (self.gen + 1) % (1 << 32)
            self.latest.clear()
            self.outgoing.clear()
            self.pending.clear()
            self.cv.notify_all()
        self._shutdown(ws)
        self.changed()

    def receive(self, ws, packet):
        with self.cv:
            if self.ws is not ws:
                return
            if packet.get('op') == 'service_response':
                key = packet.get('id')
                if key in self.pending:
                    self.pending[key] = packet
                    self.cv.notify_all()
                return
            topic, msg = packet.get('topic'), packet.get('msg')
            if packet.get('op') != 'publish' or topic not in TOPICS or not isinstance(msg, dict):
                return
            if topic == '/androidmsg_mapstatus':
                if type(msg.get('data')) is not int or not -32768 <= msg['data'] <= 32767:
                    raise ValueError('地图加载状态越界')
            if topic == '/driver_info' and type(msg.get('MotorEnabled')) is not int:
                msg = {}
            if topic == '/ugv/loc_score' and not math.isfinite(msg['data']):
                return
            if topic in STREAMS:
                self.publish(topic, msg)  # 转换校验失败的帧不计入新鲜度
            old = self.latest.get(topic, (None, {}))[1]
            self.latest[topic] = self.clock(), msg
            keys = {'/current_floormap': ('mapId','floorId'), '/location_status': ('data',),
                    '/androidmsg_locationstatus': ('data',)}.get(topic, ())
            notify = any(old.get(k) != msg.get(k) for k in keys)
        if notify:
            self.changed()  # 快照会取协议锁，发布必须在锁外

    def command(self, topic, msg, stamp_ns=0):
        if topic not in COMMANDS:
            raise ValueError('未知运动指令')
        with self.cv:
            if self.ws is None:
                raise RuntimeError('车桥未连接，指令已丢弃')
            gen = self.gen
        wire = encode(dict(op='publish', topic=topic, msg=msg))
        with self.cv:
            if self.ws is None or self.gen != gen:
                raise RuntimeError('车桥连接已变化，指令已丢弃')
            item = (topic, wire)
            if topic == '/ugv/stop':
                self.cutoff = self.stamp()
                self.outgoing = deque(i for i in self.outgoing if i[0] not in COMMANDS)
                self.outgoing.appendleft(item)
            else:
                if stamp_ns <= self.cutoff or stamp_ns > self.stamp() or not self.snapshot()[0]['ugv_alive']:
                    raise RuntimeError('运动指令时间戳无效、已过期或车端 UGV 离线')
                if any(k in COMMANDS for k, _ in self.outgoing):
                    raise RuntimeError('上一条车控指令尚未发出')
                self.outgoing.append(item)
            self.cv.notify_all()

    def call(self, service, args, timeout):
        key = secrets.token_hex(16)
        wire = encode(dict(op='call_service', id=key, service=service, args=args))
        with self.cv:
            if self.ws is None:
                raise RuntimeError('车桥未连接')
            self.pending[key] = None
            self.outgoing.append((key, wire))
            self.cv.notify_all()
            try:
                if not self.cv.wait_for(lambda: key not in self.pending or self.pending[key] is not None, timeout):
                    raise TimeoutError('调用 %s 超时，结果未确认' % service)
                reply = self.pending.get(key)
                if not reply or reply.get('result') is not True:
                    raise RuntimeError('连接中断或调用 %s 失败' % service)
                return reply.get('values') or {}
            finally:
                self.pending.pop(key, None)

    def write_loop(self, ws):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.ws is not ws or self.outgoing)
                if self.ws is not ws:
                    return
                key, wire = self.outgoing.popleft()
                if key not in COMMANDS and key not in self.pending:
                    continue
            try:
                ws.send(wire)
            except Exception as exc:
                self.disconnect(ws)
                self.warn('车桥发送失败，指令不重发：%s' % exc)
                return

    def _dial(self, create_connection):
        """每轮只交付一个套接字。慢地址握手结束后自行关闭，不能进入下一轮。"""
        def open_ws(url):
            return create_connection(url, timeout=5, enable_multithread=True)

        if len(self.urls) == 1:
            return self.urls[0], open_ws(self.urls[0])

        winner = None
        errors = []

        def attempt(url):
            nonlocal winner
            try:
                ws = open_ws(url)
            except Exception as exc:
                with self.cv:
                    errors.append(str(exc))
                    self.cv.notify_all()
                return
            with self.cv:
                if winner is None and not self.quit.is_set():
                    winner = (url, ws)
                    self.cv.notify_all()
                    return
            self._shutdown(ws)

        with self.cv:
            for url in self.urls:
                threading.Thread(target=attempt, args=(url,), daemon=True).start()
            self.cv.wait_for(lambda: winner or self.quit.is_set() or len(errors) == len(self.urls))
            if winner:
                return winner
            if self.quit.is_set():
                raise InterruptedError('车桥已关闭')
            raise ConnectionError('所有小车地址连接失败：' + '；'.join(errors))

    def run(self):
        import websocket
        while not self.quit.is_set():
            ws = None
            try:
                url, ws = self._dial(websocket.create_connection)
                if self.quit.is_set():
                    self._shutdown(ws)
                    return
                self.connect(ws)
                logging.getLogger('rosout').info('UGV 车桥已连接 %s', urlsplit(url).netloc)
                threading.Thread(target=self.write_loop, args=(ws,), daemon=True).start()
                waiting = False
                while not self.quit.is_set() and self.ws is ws:
                    try:
                        opcode, raw = ws.recv_data(control_frame=True)
                    except websocket.WebSocketTimeoutException:
                        if waiting:
                            raise
                        # 小车运动节点未起时只有变化才推送地图信息。用 pong 区分静默与断网。
                        ws.ping()
                        waiting = True
                        continue
                    waiting = False
                    if opcode == websocket.ABNF.OPCODE_CLOSE:
                        break
                    if opcode == websocket.ABNF.OPCODE_TEXT:
                        try:
                            self.receive(ws, json.loads(raw))
                        except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as exc:
                            self.warn('车端消息无效：%s' % exc)
            except Exception as exc:
                if not self.quit.is_set():
                    self.warn('小车连接中断，等待重连：%s' % exc)
            finally:
                self.disconnect(ws)
            self.quit.wait(2.)

    def close(self):
        self.quit.set()
        with self.cv:
            ws = self.ws
            self.cv.notify_all()
        self.disconnect(ws)
