"""Estimate board minus M65 ROS time using the read-only rosapi/GetTime service."""
from orange_gates import LIMITS
import json
import threading
import time
from contextlib import closing

PROBE_COUNT = 8
PROBE_TIMEOUT_S = LIMITS['bridge']['probe_timeout_s']
MAX_RTT_S = LIMITS['bridge']['max_roundtrip_s']
REFRESH_S = LIMITS['bridge']['refresh_s']
MAX_HOLD_S = LIMITS['bridge']['max_hold_s']
STEP_S = LIMITS['bridge']['step_s']


def ros_seconds(stamp):
    sec, nsec = stamp['secs'], stamp['nsecs']
    if type(sec) is not int or type(nsec) is not int or sec < 0 or not 0 <= nsec < 10**9:
        raise ValueError('invalid ROS stamp')
    if sec == nsec == 0:
        raise ValueError('zero ROS stamp')
    return sec + nsec * 1e-9


def estimate(samples):
    # With a stable clock, the car timestamp was taken between board send and receive.
    good = [(a, b, car, rtt) for a, b, car, rtt in samples
            if 0 <= b-a <= MAX_RTT_S and 0 <= rtt <= MAX_RTT_S and abs((b-a)-rtt) <= .002]
    if len(good) < 3:
        raise ValueError('too few low-RTT clock samples')
    lo = max(a-car for a, b, car, rtt in good)
    hi = min(b-car for a, b, car, rtt in good)
    if lo > hi:
        raise ValueError('inconsistent clock samples')
    a, b, car, rtt = min(good, key=lambda row: row[3])
    offset = (lo + hi) / 2
    return dict(offset_s=offset, uncertainty_s=(hi-lo)/2, min_rtt_s=rtt,
                board_sample_s=(a+b)/2, samples=len(good), attempted=len(samples))


def measure(open_socket, board_now=time.time):
    samples = []
    with closing(open_socket(PROBE_TIMEOUT_S)) as ws:
        # Opening and closing the connection are outside all timing intervals.
        for idx in range(PROBE_COUNT):
            ident = 'clock-%d' % idx
            query = json.dumps(dict(op='call_service', service='/rosapi/get_time', id=ident, args={}))
            start = time.monotonic()
            before = board_now()
            ws.send(query)
            packet = ws.recv()
            after = board_now()
            elapsed = time.monotonic() - start
            reply = json.loads(packet)
            if (reply.get('op') != 'service_response' or reply.get('id') != ident
                    or reply.get('service') != '/rosapi/get_time' or reply.get('result') is not True):
                raise ValueError('invalid /rosapi/get_time reply')
            samples.append((before, after, ros_seconds(reply['values']['time']), elapsed))
    return estimate(samples)


class ClockMonitor(threading.Thread):
    """One probe worker per telemetry connection. Retired workers cannot update a new session."""

    def __init__(self, url, board_now):
        super().__init__(daemon=True)
        self.url = url
        self.board_now = board_now
        self.stopped = threading.Event()
        self.lock = threading.Lock()
        self.generation = 0
        self.sample = None
        self.updated = 0.
        self.error = 'clock acquiring'

    def invalidate(self, reason):
        with self.lock:
            self.generation += 1
            self.sample = None
            self.error = reason

    def snapshot(self):
        with self.lock:
            if self.sample and time.monotonic() - self.updated > MAX_HOLD_S:
                return None, self.generation, 'clock estimate expired'
            return self.sample, self.generation, self.error

    def run(self):
        import websocket
        while not self.stopped.is_set():
            _, generation, _ = self.snapshot()
            try:
                sample = measure(lambda timeout: websocket.create_connection(self.url, timeout=timeout),
                                 self.board_now)
                with self.lock:
                    if generation != self.generation:
                        continue
                    if self.sample and abs(sample['offset_s'] - self.sample['offset_s']) > STEP_S:
                        self.generation += 1
                        self.sample = None
                        self.error = 'clock offset jumped; reacquiring'
                    else:
                        self.sample = sample
                        self.updated = time.monotonic()
                        self.error = ''
            except Exception as exc:
                with self.lock:
                    self.error = 'clock probe: %s' % exc
            sample, _, error = self.snapshot()
            self.stopped.wait(REFRESH_S if sample and not error else 1.)
