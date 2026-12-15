"""L3 RecorderSession: non-truncating /recorder/set_session client and read-only status watcher."""
from orange_gates import LIMITS
from pathlib import Path
import threading

import rospy
from std_msgs.msg import String


class RecorderRefused(RuntimeError):
    pass


def switch_recorder_session(bag_dir, bag_prefix, timeout_s=LIMITS['recording']['switch_timeout_s']):
    """Switch resident recorder session without truncating any active CH6 bag."""
    from recorder_msgs.srv import SetRecorderSession
    rospy.wait_for_service('/recorder/set_session', timeout=timeout_s)
    srv = rospy.ServiceProxy('/recorder/set_session', SetRecorderSession)
    resp = srv(bag_dir=str(Path(bag_dir).expanduser().resolve()), bag_prefix=str(bag_prefix))
    if not resp.success:
        raise RecorderRefused('切换录包会话失败：%s' % resp.message)
    return dict(
        deferred=bool(resp.deferred),
        message=resp.message,
        active_bag_dir=resp.active_bag_dir,
        active_bag_prefix=resp.active_bag_prefix,
        pending_bag_dir=resp.pending_bag_dir,
        pending_bag_prefix=resp.pending_bag_prefix,
    )


class RecorderSession:
    """Composable L3 handle for resident CH6 + M65 paired recorder (never stops recorder)."""

    def __init__(self, bag_dir='', bag_prefix='', *, timeout_s=LIMITS['recording']['switch_timeout_s'], enabled=True):
        self.bag_dir = str(bag_dir or '')
        self.bag_prefix = str(bag_prefix or '')
        self.timeout_s = float(timeout_s)
        self.enabled = bool(enabled)
        self.last_switch = None
        self._lock = threading.Lock()
        self._status = ''
        self._bag_path = ''
        self._subs = []

    def activate(self, bag_dir=None, bag_prefix=None):
        if bag_dir is not None:
            self.bag_dir = str(bag_dir)
        if bag_prefix is not None:
            self.bag_prefix = str(bag_prefix)
        if not self.enabled or not self.bag_dir:
            self.last_switch = dict(
                enabled=False,
                deferred=False,
                message='录包会话切换已跳过',
                active_bag_dir='',
                active_bag_prefix='',
                pending_bag_dir='',
                pending_bag_prefix='',
            )
            return dict(self.last_switch)
        target = Path(self.bag_dir).expanduser().resolve()
        target.mkdir(parents=True, exist_ok=True)
        info = switch_recorder_session(str(target), self.bag_prefix, timeout_s=self.timeout_s)
        info['enabled'] = True
        self.last_switch = info
        return dict(info)

    def activate_bounded(self):
        """Bound both discovery and the RPC. Never replay an ambiguous switch."""
        done, result = threading.Event(), {}

        def switch():
            try:
                result['info'] = self.activate()
            except Exception as exc:
                result['error'] = exc
            finally:
                done.set()

        threading.Thread(target=switch, name='recorder-session', daemon=True).start()
        if not done.wait(self.timeout_s):
            raise RuntimeError('录包会话回执超时，未重发')
        if 'error' in result:
            if isinstance(result['error'], RecorderRefused):
                raise result['error']
            raise RuntimeError(str(result['error'])) from result['error']
        return result['info']

    def watch(self, on_status=None, on_bag_path=None):
        """Attach read-only status/bag_path subscribers."""
        if self._subs:
            return

        def _on_status(msg):
            with self._lock:
                changed = msg.data != self._status
                self._status = msg.data
            if changed and on_status is not None:
                on_status(msg.data)

        def _on_bag(msg):
            with self._lock:
                changed = msg.data != self._bag_path
                self._bag_path = msg.data
            if changed and on_bag_path is not None:
                on_bag_path(msg.data)

        self._subs = [
            rospy.Subscriber('/rc_record/status', String, _on_status, queue_size=5),
            rospy.Subscriber('/rc_record/bag_path', String, _on_bag, queue_size=5),
        ]

    @property
    def status(self):
        with self._lock:
            return self._status

    @property
    def bag_path(self):
        with self._lock:
            return self._bag_path

    def close(self):
        for sub in self._subs:
            try:
                sub.unregister()
            except Exception:
                pass
        self._subs = []
