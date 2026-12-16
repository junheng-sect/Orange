"""Lightweight readiness checks for the managed OV13855 scan chain."""
import math
import time

CAMERA_FRAME = 'ov13855_optical_frame'
SMALL_SIZE = (1280, 960)
FULL_SIZE = (4224, 3136)
SMALL_INFO = '/ov13855/camera_info'
FULL_INFO = '/ov13855_full/camera_info'
CORNERS = '/ov13855_apriltag_vision/corners'
SERVICES = tuple('/barcode_reader_camera/' + name for name in ('decode', 'cancel', 'set_session'))


def valid_camera_info(info, size):
    return (info is not None and (info.width, info.height) == size
            and info.header.frame_id == CAMERA_FRAME and info.K[0] > 0 and info.K[4] > 0
            and info.distortion_model in ('plumb_bob', 'rational_polynomial')
            and len(info.D) in (0, 4, 5, 8, 12, 14)
            and all(math.isfinite(value) for value in (*info.K, *info.D)))


def fresh_message(msg, ros_now, max_age=.5):
    return (msg is not None and msg.header.stamp.to_sec() > 0
            and -.02 <= (ros_now - msg.header.stamp).to_sec() <= max_age)


class CameraScanTelemetry:
    def __init__(self, *, allow_missing_corners=False):
        import rospy
        from sensor_msgs.msg import CameraInfo

        try:
            from ov13855_apriltag_vision.msg import TagCornerArray
        except ImportError:
            if not allow_missing_corners:
                raise
            TagCornerArray = None
        self._rospy = rospy
        self._samples = {}
        self._subs = [
            rospy.Subscriber(SMALL_INFO, CameraInfo, self._on_message, 'small', queue_size=1),
            rospy.Subscriber(FULL_INFO, CameraInfo, self._on_message, 'full', queue_size=1),
        ]
        if TagCornerArray is not None:
            self._subs.append(rospy.Subscriber(CORNERS, TagCornerArray, self._on_message, 'corners', queue_size=1))

    def _on_message(self, msg, key):
        self._samples[key] = (msg, time.monotonic())

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        ros_now = self._rospy.Time.now()

        def fresh(key, max_age):
            msg, received = self._samples.get(key, (None, 0.))
            return msg if now - received <= max_age and fresh_message(msg, ros_now, max_age) else None

        corners = fresh('corners', .5)
        corners_ok = (corners is not None and (corners.width, corners.height) == SMALL_SIZE
                      and corners.header.frame_id == CAMERA_FRAME and corners.family == 'tag36h11')
        small_ok = valid_camera_info(fresh('small', 1.), SMALL_SIZE)
        full_ok = valid_camera_info(fresh('full', 1.), FULL_SIZE)
        checks = ((corners_ok, 'AprilTag 角点流'), (small_ok, '1280×960 标定'), (full_ok, '4224×3136 标定'))
        missing = [label for ok, label in checks if not ok]
        return dict(ok=not missing, state='READY' if not missing else 'WAITING',
                    cornersFresh=corners_ok, smallInfoOk=small_ok, fullInfoOk=full_ok,
                    detail='等待 ' + '、'.join(missing) if missing else '双路标定与角点流正常')

    def close(self):
        for sub in self._subs:
            sub.unregister()
