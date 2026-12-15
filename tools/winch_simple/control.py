"""按机端采样时间拟合两端距离，按单调时钟检查收包和手动超时。"""
from collections import deque
import math


def pose_remaining(cfg, age):
    if not -cfg["future_tolerance_s"] <= age < cfg["pose_timeout_s"]:
        raise ValueError("无效定位时间")
    return cfg["pose_timeout_s"] - max(0.0, age)


def endpoint(position, quaternion, offset):
    """将机体或车体局部偏移旋转到位姿所在坐标系。"""
    norm = math.hypot(*quaternion)
    if not norm or not math.isfinite(norm):
        raise ValueError("无效姿态")
    x, y, z, w = (v / norm for v in quaternion)
    a, b, c = offset
    u, v, t = y*c - z*b, z*a - x*c, x*b - y*a
    return (position[0] + a + 2*(w*u + y*t - z*v),
            position[1] + b + 2*(w*v + z*u - x*t),
            position[2] + c + 2*(w*t + x*v - y*u))


class Controller:
    def __init__(self, cfg, mode):
        self.cfg, self.fit = cfg, cfg[mode]
        self.auto = True
        self.manual_until = None
        self.samples = deque()
        self.reset()

    def _low(self):
        self.level = "LOW"
        self.peak = self.distance
        self.mid_since = self.high_since = self.slack_until = None

    def reset(self):
        self.samples.clear()
        self.distance = math.nan
        self.received = None
        self._low()

    def mode(self, value):
        if value in ("OFF", "AUTO"):
            if self.manual_until is None and self.auto == (value == "AUTO"):
                return
            self.auto = value == "AUTO"
            self.manual_until = None
            self._low()

    def manual(self, duty, now):
        if type(duty) is int and 0 <= duty <= 500:
            self.manual_duty = duty
            self.manual_until = now + self.cfg["manual_timeout_s"]
            self._low()

    def output(self, now):
        if self.received is not None and now - self.received > self.cfg["pose_timeout_s"]:
            self.reset()
        if self.manual_until is not None:
            if now < self.manual_until:
                return "MANUAL", self.manual_duty
            self.manual_until = None
            self._low()
            return ("LOW" if self.auto else "OFF"), 0
        if not self.auto:
            return "OFF", 0
        if len(self.samples) < self.fit["min_samples"]:
            return "LOW", 0
        return self.level, self.cfg[self.level.lower() + "_duty"]

    def update(self, stamp, anchor, drone, now=None):
        distance = math.dist(anchor, drone)
        if not math.isfinite(distance) or not math.isfinite(stamp):
            self.reset()
            return
        samples = self.samples
        now = stamp if now is None else now
        timeout = self.cfg["pose_timeout_s"]
        if samples and (not 0 < stamp - samples[-1][0] <= timeout or now - self.received > timeout):
            self.reset()
        was_ready = len(samples) >= self.fit["min_samples"]
        self.received, self.distance = now, distance
        samples.append((stamp, distance))
        while stamp - samples[0][0] > self.fit["window_s"] + 1e-9:
            samples.popleft()
        if was_ready and len(samples) < self.fit["min_samples"]:
            samples.clear()
            samples.append((stamp, distance))
        if len(samples) < self.fit["min_samples"] or not self.auto or self.manual_until is not None:
            self._low()
            return
        # 先减掉首帧时间，避免 Unix 时间戳平方引起的消差。
        times = [t - samples[0][0] for t, _ in samples]
        mean = sum(times) / len(times)
        center = sum(d for _, d in samples) / len(samples)
        numerator = sum((t - mean) * (d - center) for t, (_, d) in zip(times, samples))
        speed = numerator / sum((t - mean)**2 for t in times)
        self._select(stamp, speed)

    def _select(self, stamp, speed):
        c, d = self.cfg, self.distance
        if d <= c["near_anchor_m"]:
            self._low()
            return
        fast = speed < c["high_enter_speed"] and c["high_duty"] > c["mid_duty"]
        if self.level == "LOW":
            self.peak = d if math.isnan(self.peak) else max(d, self.peak)
            if speed >= c["enter_speed"]:
                self.mid_since = None
            elif self.mid_since is None:
                self.mid_since = stamp
            if self.mid_since is None or stamp - self.mid_since + 1e-9 < c["hold_s"]:
                if not (0 < c["slack_enter_m"] <= self.peak - d + 1e-9
                        and speed < c["slack_abort_depart_speed"]):
                    return
                self.slack_until = stamp + c["slack_retract_s"]
            self.level = "MID"
            self.high_since = stamp if fast else None
            return

        if self.slack_until is not None:
            if speed >= c["slack_abort_depart_speed"]:
                self._low()
                return
            if stamp + 1e-9 >= self.slack_until:
                self.slack_until = None
        if self.slack_until is None and speed >= c["exit_speed"]:
            self._low()
        elif self.level == "HIGH":
            if speed >= c["high_exit_speed"]:
                self.level = "MID"
                self.high_since = None
        elif not fast:
            self.high_since = None
        elif self.high_since is None:
            self.high_since = stamp
        elif stamp - self.high_since + 1e-9 >= c["hold_s"]:
            self.level, self.slack_until = "HIGH", None
