"""Own an optional observation process for one automatic trip. No control publishers."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

import yaml
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT/'src/localization/map_manager/src'))
from map_manager.site import load_site
LAUNCH = ROOT/'src/localization/fastlio_dll/scripts/start_observer.sh'
AUTOMATIC = frozenset(('uav_test7',))


class Observer:
    def __init__(self):
        self.process = self.timer = self.publisher = None
        self.lock = threading.Lock()
        self.marker = {}

    def start(self, task, folder, mapping, *, cli=False, site=None):
        if task not in AUTOMATIC:
            return
        # A concurrent cancellation must see the child as soon as Popen returns.
        with self.lock:
            self._start(task, folder, mapping, cli, site)
        self.announce()

    def _start(self, task, folder, mapping, cli, site):
        self.folder = Path(folder)
        self.marker = dict(mode='dll', task=task, run=str(folder), cli=cli, map=str(mapping), pending=True)
        try:
            import rospy
            from std_msgs.msg import String
            self.publisher = rospy.Publisher('/nav_test/observer', String, queue_size=1, latch=True)
            self.timer = rospy.Timer(rospy.Duration(1), self.announce)
            site = site or load_site()
            route = site.uav
            if mapping.name != route['map_id']:
                raise ValueError('任务与 DLL 地图不一致')
            self.marker['map_sha256'] = route['map_sha256']
            with (self.folder/'dll.log').open('ab') as log:
                self.process = subprocess.Popen(
                    ['nice', '-n', '10', 'bash', str(LAUNCH), str(mapping),
                     str(site.reloc_config),
                     str(self.folder), route['map_sha256']],
                    start_new_session=True, stdin=subprocess.DEVNULL, stdout=log,
                    stderr=subprocess.STDOUT, env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
        except Exception as exc:
            self.unavailable(str(exc))

    def unavailable(self, reason):
        self.marker['note'] = reason
        print('DLL 旁路不可用，主任务继续', reason, flush=True)
        try:
            (self.folder/'dll_unavailable.txt').write_text(reason + '\n')
        except OSError:
            pass

    def announce(self, event=None):
        with self.lock:
            if not self.publisher:
                return
            if self.process is not None and self.process.poll() is not None and 'note' not in self.marker:
                try:
                    reason = (self.folder/'dll_unavailable.txt').read_text().strip()
                except OSError:
                    reason = 'DLL 进程已退出，请查看 dll.log'
                self.unavailable(reason)
            # The launcher writes this receipt only after acquiring the observation
            # lock and verifying the map and current relocalization session.
            if self.marker.get('pending') and (self.folder/'dll_observer.json').is_file():
                self.marker['pending'] = False
            try:
                self.publisher.publish(json.dumps(self.marker, ensure_ascii=False))
            except Exception as exc:
                print('DLL 旁路状态发布失败', exc, flush=True)

    def close(self):
        with self.lock:
            if self.timer is not None:
                self.timer.shutdown()
                self.timer = None
            child, self.process = self.process, None
            if self.publisher is not None:
                try:
                    self.publisher.publish(json.dumps(dict(self.marker, mode='off')))
                    self.publisher.unregister()
                except Exception as exc:
                    print('DLL 旁路状态收尾失败', exc, flush=True)
                self.publisher = None
        if child is None:
            return
        # start_new_session makes the child's PID its PGID. Before exec roslaunch
        # the shell can be waiting for a ROS or map probe holding the same lock.
        for sig, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 5)):
            if child.poll() is not None:
                return
            try:
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    pass  # Exited between poll and killpg. Still reap the child.
                child.wait(timeout=timeout)
                return
            except subprocess.TimeoutExpired:
                continue
            except OSError as exc:
                self.unavailable(str(exc))
                return
        self.unavailable('未确认本趟 DLL 退出')


@contextmanager
def cli_observer(task, site=None):
    """Only called by standalone entry points after rospy.init_node."""
    owner = Observer()
    try:
        try:
            site = site or load_site()
            route = site.uav
            root = Path.home()/'test_data'
            (root/'nav_test').mkdir(parents=True, exist_ok=True)
            folder = tempfile.mkdtemp(prefix=time.strftime('%Y%m%d_%H%M%S_')+task+'_', dir=root/'nav_test')
            owner.start(task, folder, root/'mapping'/route['map_id'], cli=True, site=site)
        except Exception as exc:
            print('DLL 旁路启动失败，主任务继续', exc, flush=True)
        yield
    finally:
        owner.close()
