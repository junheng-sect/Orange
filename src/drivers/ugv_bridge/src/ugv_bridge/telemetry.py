"""只读标定采样。"""
import json
import time
import threading
from .clock import ClockMonitor
TOPICS=(('/tracked_pose',0),('/current_floormap',0),('/location_status',0),('/androidmsg_locationstatus',0),('/local_global_score',1000))
RAW_ODOM = '/raw_odom'


def location_ok(loc,android_loc=None):
    """M65 reports /location_status (3/13 ok) on changes and latched /androidmsg_locationstatus (10 ok, 9 lost)."""
    loc_v=loc.get('data') if isinstance(loc,dict) else loc
    android_v=android_loc.get('data') if isinstance(android_loc,dict) else android_loc
    if loc_v is None and android_v is None:return False
    if loc_v is not None and loc_v not in (3,13):return False
    if android_v is not None and android_v!=10:return False
    return True


class Bridge(threading.Thread):
    """Latest message per topic from the ugv rosbridge; subscribe only, reconnect every 2 s.
    on_message(topic, msg, monotonic_receive_time) runs in this thread."""

    def __init__(self,url,on_message=None,board_now=None,topics=TOPICS):
        super().__init__(daemon=True);self.url=url;self.on_message=on_message;self.lock=threading.Lock();self.latest={}
        self.stop=threading.Event();self.ws=None;self.last_error=None
        self.board_now = board_now
        self.topics = topics
        self.receive_wall = None
        self.clock = None

    def get(self,topic,max_age=None):
        with self.lock:r=self.latest.get(topic)
        if r is None or max_age is not None and time.monotonic()-r[0]>max_age:return None
        return r[1]

    def stamp(self,topic):
        with self.lock:return self.latest.get(topic,(0.,None))[0]

    def run(self):
        import websocket
        while not self.stop.is_set():
            try:
                self.ws=ws=websocket.create_connection(self.url,timeout=3)
                self.last_error=None
                if self.board_now:
                    self.clock = ClockMonitor(self.url, self.board_now)
                    self.clock.start()
                for topic,ms in self.topics:ws.send(json.dumps(dict(op='subscribe',topic=topic,throttle_rate=ms,queue_length=1)))
                last=time.monotonic()
                while not self.stop.is_set() and time.monotonic()-last<5:
                    try:
                        raw = ws.recv()
                        received = time.monotonic()
                        self.receive_wall = self.board_now() if self.board_now else None
                        m = json.loads(raw)
                    except websocket.WebSocketTimeoutException:continue
                    if m.get('op')=='publish':
                        last=received
                        with self.lock:self.latest[m['topic']]=(last,m['msg'])
                        if self.on_message:self.on_message(m['topic'],m['msg'],last)
            except Exception as exc:  # rosbridge offline, restarting, or malformed frame
                self.last_error=str(exc)
            finally:
                if self.clock:
                    self.clock.stopped.set()
                    self.clock = None
                with self.lock:self.latest.clear()
                if self.on_message:self.on_message('disconnect',{},time.monotonic())
                try:self.ws.close()
                except Exception:pass  # noqa: BLE001
            self.stop.wait(2.)
