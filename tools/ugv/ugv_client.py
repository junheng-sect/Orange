"""M65 七话题客户端。坐标用车端 map，距离用米，yaw 用弧度。"""
import json
import math
import os
import threading
import time


def _pose(x, y, yaw):
    return {"header": {"frame_id": "map"}, "pose": {
        "position": {"x": x, "y": y, "z": 0.0},
        "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw/2), "w": math.cos(yaw/2)}}}


class UGVClient:
    def __init__(self, endpoint=None):
        import websocket
        endpoint = endpoint or os.getenv("CAR_HOST") or os.getenv("CAR_ROSBRIDGE_URL") or "spirit.local"
        host = endpoint.split("://")[-1].rstrip("/")
        url = "ws://" + host + ("" if ":" in host else ":9090")
        self._ws = websocket.create_connection(url, timeout=5, enable_multithread=True)
        self._ws.settimeout(None)
        self.pose = self.odom = self.state = self.loc_score = None
        self._rest = None
        self._arrived = self._closed = False
        self._cv = threading.Condition()
        for topic, kind in [("/ugv/goal", "geometry_msgs/PoseStamped"),
                            ("/ugv/path", "nav_msgs/Path"), ("/ugv/stop", "std_msgs/Empty")]:
            self._ws.send(json.dumps(dict(op="advertise", topic=topic, type=kind)))
        for topic, kind in [("/ugv/pose", "geometry_msgs/PoseStamped"),
                            ("/ugv/odom", "nav_msgs/Odometry"),
                            ("/ugv/state", "std_msgs/String"),
                            ("/ugv/loc_score", "std_msgs/Float32")]:
            self._ws.send(json.dumps(dict(op="subscribe", topic=topic, type=kind)))
        self._reader = threading.Thread(target=self._receive, daemon=True)
        self._reader.start()
        time.sleep(.25)  # 给首次 advertise 建立 TCPROS 连接的时间

    def __enter__(self):
        return self

    def __exit__(self, *args):
        if self._ws.connected:
            self._ws.send_close()
        self._reader.join(timeout=1)
        self._ws.shutdown()

    def _receive(self):
        import websocket
        try:
            while True:
                frame = self._ws.recv()
                if not frame:
                    return
                packet = json.loads(frame)
                if packet.get("op") != "publish":
                    continue
                topic, msg = packet["topic"], packet["msg"]
                with self._cv:
                    if topic == "/ugv/pose":
                        self.pose = msg
                    elif topic == "/ugv/state":
                        self.state = msg["data"]
                        if self.state != "ARRIVED":
                            self._rest = None
                            self._arrived = False
                    elif topic == "/ugv/loc_score":
                        val = msg.get("data")
                        if isinstance(val, (int, float)) and math.isfinite(val):
                            self.loc_score = float(val)
                    elif topic == "/ugv/odom":
                        self.odom = msg
                        twist = msg["twist"]["twist"]
                        v, w = twist["linear"]["x"], twist["angular"]["z"]
                        if (self.state == "ARRIVED" and v is not None and w is not None
                                and abs(v) <= .01 and abs(w) <= .05):
                            now = time.monotonic()
                            if self._rest is None:
                                self._rest = now
                            self._arrived = now - self._rest >= 1.
                        else:
                            self._rest = None
                            self._arrived = False
                        if self._arrived:
                            self._cv.notify_all()
        except (websocket.WebSocketConnectionClosedException, OSError):
            pass
        finally:
            with self._cv:
                self._closed = True
                self._cv.notify_all()

    def _publish(self, topic, message):
        with self._cv:
            self.state = self._rest = None
            self._arrived = False
            self._ws.send(json.dumps(dict(op="publish", topic=topic, msg=message), allow_nan=False))

    def send_goal(self, x, y, yaw):
        self._publish("/ugv/goal", _pose(x, y, yaw))

    def send_path(self, points):
        self._publish("/ugv/path", {"header": {"frame_id": "map"}, "poses": [_pose(*p) for p in points]})

    def stop(self):
        self._publish("/ugv/stop", {})

    def wait_arrived(self, timeout=None):
        """收到 ARRIVED 和连续约 1 秒近零里程计后返回 True。超时不下发停车。"""
        with self._cv:
            self._cv.wait_for(lambda: self._arrived or self._closed, timeout)
            return self._arrived
