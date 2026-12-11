"""Horizontal reference dynamics shared by the live follower and its clearance rollout."""
import math

import numpy as np


def limit(vector, maximum):
    length = np.linalg.norm(vector)
    return vector * (maximum / length) if length > maximum else vector


class RoofEstimate:
    """Propagate with wheel velocity and spread each new pose innovation over time."""

    def __init__(self):
        self.position = None
        self.stamp = None
        self.remaining = np.zeros(2)

    def update(self, target, feed, stamp, dt):
        if self.position is None:
            self.position, self.stamp = target.copy(), stamp
            return self.position
        self.position = self.position + feed * dt
        if stamp != self.stamp:
            self.remaining, self.stamp = target - self.position, stamp
        correction = -math.expm1(-dt / .10) * self.remaining
        self.remaining = self.remaining - correction
        self.position = self.position + correction
        return self.position


RESPONSE_S = .12


def advance(state, target, feed, vmax, amax, dt, shaped):
    p, v, a = state
    desired = limit(feed + 2. * (target - p), vmax)
    if shaped:
        return advance_velocity(state, desired, amax, dt)
    accel = limit((desired - v) / dt, amax)
    vel = v + accel * dt
    return p + .5 * (vel + v) * dt, vel, accel


def advance_velocity(state, desired, amax, dt):
    # u is a speed-bounded guide. Move it linearly over dt, and solve
    # tau * v' = u - v exactly. Thus |a| <= amax and |jerk| <= 2*amax/tau,
    # including when the guide brakes or changes direction at the speed limit.
    p, v, a = state
    tau = RESPONSE_S
    guide = v + tau * a
    slope = limit((desired - guide) / max(tau, dt), amax)
    blend = -math.expm1(-dt / tau)
    diff = a - slope
    return (p + v * dt + .5 * slope * dt**2 + diff * tau * (dt - tau * blend),
            v + slope * dt + diff * tau * blend, a - diff * blend)


def stopping_points(state, amax, max_points):
    dt = .05
    zero = np.zeros(2)
    for _ in range(max_points - 1):
        state = advance_velocity(state, zero, amax, dt)
        p, v, a = state
        yield p
        guide = v + RESPONSE_S * a
        if np.linalg.norm(guide) <= min(.001, amax * RESPONSE_S) and np.linalg.norm(v) <= .001:
            # Linear guide segments now decay geometrically. Integrate their tail
            # and tau*v' = u-v to include the final submillimetre of travel.
            yield p + (RESPONSE_S - dt / 2.) * guide + RESPONSE_S * v
            return
    raise ValueError('随动制动轨迹超过净空服务可检查的点数')
