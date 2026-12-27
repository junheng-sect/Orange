"""MN 只读车端能力和同车段停稳证据。与旧版 mn1 正式回执相互独立。"""
import math


def decode_pace(data, digest, profile=''):
    fields = data.split() if isinstance(data, str) else []
    if (len(fields) != 6 or fields[:2] != [('pace2-'+profile) if profile else 'pace1', digest]
            or fields[-1] not in ('MOVING', 'REST', 'ARRIVED')
            or not all(v.isascii() and v.isdigit() and len(v) <= 20 for v in fields[2:5])):
        return None
    token, stamp, seq = map(int, fields[2:5])
    if seq == 0 or not stamp or (not token and fields[-1] != 'MOVING'):
        return None
    return token, stamp, seq, fields[-1]


class RestWindow:
    """仅复用正式到站之前的连续低速窗口。额外证据不可用时继续原时长。"""
    def __init__(self, token, hold_s, credit_s, freshness_s):
        self.token, self.hold_s = token, hold_s
        self.maximum, self.gap = min(credit_s, hold_s), freshness_s
        self.clear()

    def clear(self):
        self.first = self.last = self.seq = self.arrived = None
        self.start_ns = self.last_ns = self.arrived_ns = None
        self.credit = 0.

    def feed(self, now, token, stamp_ns, seq, phase):
        if (token != self.token or not token or stamp_ns <= 0 or seq <= 0 or not math.isfinite(now)
                or phase not in ('REST', 'ARRIVED')):
            self.clear()
            return 0.
        if self.last is not None and (seq != self.seq+1 or not 0 < now-self.last <= self.gap
                                      or not 0 < stamp_ns-self.last_ns <= self.gap*1e9
                                      or (self.arrived is not None and phase == 'REST')):
            self.clear()
        if self.first is None:
            self.first, self.start_ns = now, stamp_ns
        self.last, self.last_ns, self.seq = now, stamp_ns, seq
        if phase == 'ARRIVED' and self.arrived is None:
            self.arrived, self.arrived_ns = now, stamp_ns
            self.credit = min(self.maximum, now-self.first, (stamp_ns-self.start_ns)*1e-9)
        return self.credit

    def eligible(self, now, since):
        # 必须积满完整的源时间、接收时间及回执后独立观察时间。
        if (self.arrived is None or since is None or not 0 <= now-self.last <= self.gap
                or self.last-self.first < self.hold_s
                or self.last_ns-self.start_ns < self.hold_s*1e9
                or self.last-self.arrived < self.hold_s-self.maximum
                or self.last_ns-self.arrived_ns < (self.hold_s-self.maximum)*1e9):
            return 0.
        return max(0., min(self.credit, since-self.first))
