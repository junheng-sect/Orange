"""Time-aligned moving tether anchor. Callbacks and watchdog share the node lock."""

from orange_gates import LIMITS
from collections import deque
from dataclasses import dataclass
import math

from .controller import ACTIVE_MODES, Config, Controller, attachment_position, finite_number, vector


@dataclass(frozen=True)
class CarConfig(Config):
    frame_id: str = 'map'
    window_sec: float = LIMITS['winch_car']['window_sec']
    min_samples: int = LIMITS['winch_car']['min_samples']
    car_anchor_offset: tuple = (0.0, 0.0, 0.20)
    car_timeout_sec: float = LIMITS['winch_car']['car_timeout_sec']
    status_timeout_sec: float = LIMITS['winch_car']['status_timeout_sec']
    pair_gap_sec: float = LIMITS['winch_car']['pair_gap_sec']
    car_max_position_speed_mps: float = LIMITS['winch_car']['car_max_position_speed_mps']
    car_position_jump_slack_m: float = LIMITS['winch_car']['car_position_jump_slack_m']

    def __post_init__(self):
        super().__post_init__()
        object.__setattr__(
            self, 'car_anchor_offset', vector(self.car_anchor_offset, 3, 'car_anchor_offset')
        )
        for key in (
            'car_timeout_sec',
            'status_timeout_sec',
            'pair_gap_sec',
            'car_max_position_speed_mps',
        ):
            if finite_number(getattr(self, key), key) <= 0:
                raise ValueError(key + ' must be positive')
        if (
            self.frame_id != 'map'
            or self.pair_gap_sec > self.timeout_sec
            or self.car_timeout_sec <= self.window_sec
            or finite_number(self.car_position_jump_slack_m, 'car jump slack') < 0
        ):
            raise ValueError('invalid moving-anchor frame, time limits or jump tolerance')


def unit_quaternion(q):
    q = vector(q, 4, 'orientation')
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid orientation')
    return tuple(i / norm for i in q)


def interpolate_car(left, right, stamp, offset):
    t, p, yaw = left
    u, r, end_yaw = right
    f = (stamp - t) / (u - t) if u > t else 0.0
    delta = math.atan2(math.sin(end_yaw - yaw), math.cos(end_yaw - yaw))
    angle = yaw + f * delta
    point = tuple(a + f * (b - a) for a, b in zip(p, r))
    return attachment_position(point, (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2)), offset)


class CarController(Controller):
    def __init__(self, config):
        super().__init__(config)
        self.transforms = {}
        self.health = {}
        self.side_issues = {}
        self.poses = {}
        self.cars = deque(maxlen=config.max_samples)
        self.drones = deque(maxlen=config.max_samples)
        self.endpoints = None
        self.identity = None

    def _reset_pairs(self):
        self.cars.clear()
        self.drones.clear()
        self.endpoints = None
        self._clear_history()

    def _unavailable(self, reason):
        if self.mode in ACTIVE_MODES:
            self.trip(reason)
        else:
            self._reset_pairs()
            if self.mode == 'DISABLED':
                self.reason = reason

    def trip(self, reason):
        self._reset_pairs()
        return super().trip(reason)

    def transform(self, child, translation, quaternion):
        if child not in ('car_map', 'drone_map'):
            return
        try:
            p = vector(translation, 3, 'static translation')
            q = unit_quaternion(quaternion)
            old = self.transforms.get(child)
            if old and sum(a * b for a, b in zip(q, old[1])) < 0:
                q = tuple(-v for v in q)
            self.transforms[child] = (p, q)
            if old and max(abs(v - w) for v, w in zip(p + q, old[0] + old[1])) > 1e-6:
                self._unavailable('map -> ' + child + ' static transform changed')
        except ValueError as exc:
            self.transforms.pop(child, None)
            self._unavailable(str(exc))

    def _stamp(self, stamp, source_now, limit):
        stamp = finite_number(stamp, 'source stamp')
        if stamp <= 0 or not -self.config.future_tolerance_sec <= source_now - stamp <= limit:
            raise ValueError('stale or future source stamp')
        return stamp

    def observe_status(self, side, data, now, source_now):
        self.tick(now, source_now)
        try:
            stamp = self._stamp(data['stamp'], source_now, self.config.status_timeout_sec)
            if side in self.health and stamp < self.health[side][1]:
                raise ValueError(side + ' status timestamp moved backwards')
            if side == 'car':
                valid = all(data.get(k) is True for k in ('valid', 'online', 'map_ok', 'drone_map_ok'))
                name = data['drone_map']
                car_id = data['map_id']
                if valid and (car_id is None or not name):
                    raise ValueError('missing car map identity')
            else:
                valid = data.get('valid') is True and data.get('state') == 'LOCALIZED'
                name = data['map']
            if not valid or not isinstance(name, str) or not name:
                raise ValueError(side + ': ' + str(data.get('why') or 'localization invalid'))
            if side == 'car':
                pair = (name, str(car_id))
                if self.identity is not None and pair != self.identity:
                    self._unavailable('car map pair changed')
                self.identity = pair
            self.health[side] = (now, stamp, name)
            self.side_issues.pop(side, None)
            reason = self._gate(now, source_now)
            if reason:
                self._unavailable(reason)
        except (KeyError, TypeError, AttributeError, ValueError) as exc:
            self.health.pop(side, None)
            detail = str(exc)
            message = detail if detail.startswith(side + ': ') else side + ' status: ' + detail
            self.side_issues[side] = (now, message)
            self._unavailable(message)

    def _gate(self, now, source_now):
        for side in ('drone', 'car'):
            state = self.health.get(side)
            if not state:
                issue = self.side_issues.get(side)
                if issue and now - issue[0] <= self.config.status_timeout_sec:
                    return issue[1]
                return 'waiting for ' + side + ' localization status'
            if max(now - state[0], source_now - state[1]) > self.config.status_timeout_sec:
                return side + ' status timeout'
        if self.health['drone'][2] != self.health['car'][2]:
            return 'drone map identity mismatch'
        for child in ('drone_map', 'car_map'):
            if child not in self.transforms:
                return 'waiting for map -> ' + child + ' static TF'
        return ''

    def tick(self, now, source_now):
        try:
            self._check_clocks(now, source_now)
            reason = self._gate(now, source_now)
            for side, limit in (
                ('drone', self.config.timeout_sec),
                ('car', self.config.car_timeout_sec),
            ):
                prev = self.poses.get(side)
                if prev and max(now - prev[1], source_now - prev[0]) > limit:
                    del self.poses[side]
                    reason = side + ' pose timeout'
            if (
                not reason
                and self._last_stamp is not None
                and max(now - self._last_receive, source_now - self._last_stamp)
                > self.config.timeout_sec + 1e-6
            ):
                reason = 'time-aligned pose pair timeout'
            if reason:
                self._unavailable(reason)
            elif self.mode == 'DISABLED' and self._velocity is None:
                self.reason = 'waiting for fresh time-aligned car and drone poses'
        except ValueError as exc:
            self.health.clear()
            self.side_issues.clear()
            self.poses.clear()
            self._unavailable(str(exc))
        return self.status()

    def observe_pose(self, side, stamp, position, orientation, frame, now, source_now):
        self.tick(now, source_now)
        c = self.config
        is_car = side == 'car'
        try:
            stamp = self._stamp(stamp, source_now, c.car_timeout_sec if is_car else c.timeout_sec)
            if frame != ('map' if is_car else 'drone_map'):
                raise ValueError(side + ' pose frame mismatch')
            p = vector(position, 3, 'position')
            q = unit_quaternion(orientation)
            prev = self.poses.get(side)
            if prev:
                dt = stamp - prev[0]
                if dt <= 0:
                    raise ValueError(side + ' pose timestamp out of order')
                speed = c.car_max_position_speed_mps if is_car else c.max_position_speed_mps
                slack = c.car_position_jump_slack_m if is_car else c.position_jump_slack_m
                if math.dist(p, prev[2]) > slack + speed * dt:
                    raise ValueError(side + ' position jump')
            self.poses[side] = (stamp, now, p)
            if self._gate(now, source_now):
                return
            if is_car:
                x, y, z, w = q
                yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                self.cars.append((stamp, p, yaw))
            else:
                attach = attachment_position(p, q, c.attachment_offset)
                t, rot = self.transforms['drone_map']
                self.drones.append((stamp, attachment_position(t, rot, attach)))
            return self._pair(now, source_now)
        except (ValueError, TypeError, OverflowError) as exc:
            self.poses.pop(side, None)
            self._unavailable(str(exc))

    def _pair(self, now, source_now):
        pairs = []
        while self.cars and self.drones:
            stamp, attach = self.drones[0]
            while len(self.cars) >= 2 and self.cars[1][0] <= stamp:
                self.cars.popleft()
            left = self.cars[0]
            if stamp < left[0]:
                self.drones.popleft()
                continue
            if stamp == left[0]:
                right = left
            elif len(self.cars) >= 2:
                right = self.cars[1]
            else:
                return pairs
            self.drones.popleft()
            if (
                right[0] - left[0] > self.config.pair_gap_sec + 1e-6
                or source_now - stamp > self.config.timeout_sec + 1e-6
            ):
                self._unavailable('car interpolation interval too long')
                return pairs
            anchor = interpolate_car(left, right, stamp, self.config.car_anchor_offset)
            self._last_stamp, self._last_receive = stamp, now
            self._record_distance(stamp, math.dist(anchor, attach))
            if self._last_stamp is None:  # Regression window invalidated while enabled.
                self._reset_pairs()
                return pairs
            self.endpoints = (stamp, anchor, attach)
            pairs.append(self.endpoints)
        return pairs
