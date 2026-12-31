"""手持采集的进度和原始包检查。进度只由录包工作进程发布。"""
import math
from pathlib import Path
import signal
import time


class Capture:
    def __init__(self, update, stop_requested):
        self.update = update
        self.stop_requested = stop_requested or (lambda: False)
        self.stop_signal = None
        self.state = dict(directory='', elapsedS=None, pathM=None, distanceM=None,
                          lidarCount=None, imuCount=None, bytes=None)
        self.started = None
        self.reason = None

    def emit(self, phase, message, **fields):
        self.state.update(phase=phase, message=message, **fields)
        self.update(self.state.copy())

    def terminate(self, sig, _frame):
        if self.stop_signal is None:
            self.stop_signal = signal.Signals(sig).name
            self.problem('采集进程收到 %s，提前收尾' % self.stop_signal)

    def stopping(self):
        return self.stop_signal is not None or self.stop_requested()

    def begin(self):
        self.started = time.monotonic()
        self.emit('initializing', '已开始录包，请保持静止，等待 FAST-LIO 初始化')

    def tick(self, odo, ready, warnings, soft_limit):
        values = dict(elapsedS=time.monotonic() - self.started, pathM=None, distanceM=None)
        if odo.first is not None and odo.last is not None:
            distance = math.dist(odo.last, odo.first)
            if math.isfinite(distance) and math.isfinite(odo.path):
                values.update(pathM=odo.path, distanceM=distance)
        if ready:
            message = ('采集已超过 %.0f 分钟，建议回到起点收尾' % (soft_limit / 60) if 'soft' in warnings else
                       '初始化完成，可以开始慢走。沿途覆盖作业区域，最后回到起点静止')
            self.emit('recording', message, **values)
        else:
            message = ('尚未收到里程计，请保持静止并检查雷达与 IMU' if 'noodom' in warnings and odo.first is None
                       else '请保持静止，等待 FAST-LIO 初始化')
            self.emit('initializing', message, **values)

    def problem(self, message):
        self.reason = self.reason or message

    def audit(self, directory, recorded, min_lidar):
        """只读最终索引。异常但可读的包留存，未完成文件不冒充已关闭的 raw.bag。"""
        raw = Path(directory) / 'raw.bag'
        if not recorded:
            self.problem('录包阶段异常或提前停止')
        if raw.with_suffix('.bag.active').exists():
            self.problem('raw.bag.active 尚未完成收尾')
        if not raw.is_file():
            return 'failed', self.reason or '未找到已关闭的 raw.bag'
        self.state['bytes'] = raw.stat().st_size
        try:
            import rosbag
            with rosbag.Bag(str(raw)) as bag:
                topics = bag.get_type_and_topic_info().topics
                lidar_topic = topics.get('/livox/lidar')
                imu_topic = topics.get('/livox/imu')
                lidar = lidar_topic.message_count if lidar_topic else 0
                imu = imu_topic.message_count if imu_topic else 0
                for name, topic, expected in (('/livox/lidar', lidar_topic, 'livox_ros_driver2/CustomMsg'),
                                              ('/livox/imu', imu_topic, 'sensor_msgs/Imu')):
                    if topic and topic.msg_type != expected:
                        self.problem('%s 消息类型为 %s，预期 %s' % (name, topic.msg_type, expected))
                if lidar or imu:
                    duration = bag.get_end_time() - bag.get_start_time()
                    if math.isfinite(duration) and duration >= 0:
                        self.state['elapsedS'] = duration
        except Exception:
            return 'failed', 'raw.bag 无法正常读取，已保留现场文件'
        self.state.update(lidarCount=lidar, imuCount=imu)
        if lidar < min_lidar:
            self.problem('雷达仅 %d 帧，未达到 %d 帧' % (lidar, min_lidar))
        if not imu:
            self.problem('未录到 IMU 数据')
        if self.reason:
            return 'partial', self.reason + '，已保留可读原始包，请复核'
        return 'saved', '采集完成，原始包已保存。未执行建图'
