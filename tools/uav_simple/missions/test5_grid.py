"""test5 专属 EGO 栅格。子进程只读本趟 uav.launch 的参数和点云。"""
import subprocess
import threading
import time
import uuid

from orange_gates import LIMITS

NAV = LIMITS['navigation']
READY = LIMITS['readiness']


def grid_args(binary, name, folder, keys):
    # tether_trip_grid 使用老规划器的绝对参数名。仅对该进程重映射，不写旧命名空间。
    return [binary, str(folder), '__name:=' + name, '__ns:=/',
            '~grid_map/cloud:=/uav/_ego/cloud', '~grid_map/odom:=/uav/_ego/sensor_odom',
            *['/drone_0_ego_planner_node/grid_map/%s:=/uav_ego/grid_map/%s' % (k, k) for k in keys],
            *['/drone_nav/config/%s:=/uav/_ego/config/%s' % (k, k) for k in
              ('map_id', 'bounds_min', 'bounds_max', 'body_half_extent', 'allow_unknown_above')]]


class Corridor:
    """净空 RPC 不阻塞随动发送。许可按发起时刻计时，切换检查方式时丢弃旧响应。"""
    def __init__(self):
        self.name = 'simple_test5_grid_' + uuid.uuid4().hex
        self.process = None
        self.done = threading.Event()
        self.request = self.result = None

    def start(self, folder, logdir):
        import rospy
        from roslib.packages import find_node
        from traj_utils.srv import CheckTrajectory
        cfg = rospy.get_param('/uav_ego/grid_map')
        if cfg['prior_grid_file'] != str(folder / 'prior_grid.bin'):
            raise RuntimeError('本趟栅格与室内图不一致')
        cmd = grid_args(find_node('plan_env', 'tether_trip_grid')[0], self.name, folder, cfg)
        with (logdir / 'grid.log').open('w') as output:
            self.process = subprocess.Popen(cmd, stdin=subprocess.PIPE, start_new_session=True,
                                            stdout=output, stderr=subprocess.STDOUT)
        self.calls = {k: rospy.ServiceProxy('/' + self.name + '/check_' + k, CheckTrajectory)
                      for k in ('entry', 'trajectory')}
        rospy.wait_for_service(self.calls['entry'].resolved_name, timeout=READY['service_wait_s'])
        threading.Thread(target=self.worker, daemon=True).start()

    def worker(self):
        from nav_forward import path_of
        while not self.done.is_set():
            req = self.request
            if req:
                kind, points = req
                begin = time.monotonic()
                try:
                    reply = self.calls[kind](path_of(points))
                    self.result = kind, begin, reply.valid, reply.reason
                except Exception as exc:
                    self.result = kind, begin, False, str(exc)
            self.done.wait(LIMITS['follow']['check_period_s'])

    def check(self, kind, points):
        if self.process.poll() is not None:
            return '净空栅格退出，检查 grid.log'
        self.request = kind, points
        res = self.result
        if not res or res[0] != kind:
            return '等待本趟走廊检查'
        _, started, valid, why = res
        if not valid:
            return why or '净空未通过'
        ttl = READY['grid_response_s'] if kind == 'entry' else NAV['clearance_lease_s']
        return '净空检查超时' if time.monotonic() - started > ttl else ''

    def close(self):
        self.done.set()
        if self.process:
            # 保留原栅格的 EOF 行为，飞控着地上锁后才释放。
            self.process.stdin.close()
            try:
                self.process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                # 栅格在 EOF 后还要独立核验地面状态，不能强杀。
                print('专属净空栅格仍在等待飞控确认，pid', self.process.pid, flush=True)
