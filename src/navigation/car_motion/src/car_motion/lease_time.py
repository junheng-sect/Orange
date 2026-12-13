"""Freshness limits for test7 scan telemetry. Never compare ROS time to wall time."""

from orange_gates import LIMITS
MAX_AGE = LIMITS['car']['scan_status_age_s']


def source_age(stamp, now, previous=0.):
    """Reject old, repeated or implausible timestamps before accepting a receipt."""
    if type(stamp) not in (int, float) or not previous < stamp <= now + LIMITS['localization']['future_s']:
        return None
    age = now - stamp
    return max(0., age) if age <= MAX_AGE else None


def status_age(status, ros_now, receipt_age):
    """Bound both source and receipt age, even if the ROS clock stops advancing."""
    age = source_age(status.get('stamp'), ros_now)
    if age is None or not 0 <= receipt_age <= MAX_AGE:
        return None
    return max(age, receipt_age)
