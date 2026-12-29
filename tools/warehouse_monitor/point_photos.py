"""低空 20 点照片。底座持有匿名内存，单独的 ROS 订阅进程只负责取帧。"""
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time

WIDTH, HEIGHT = 4224, 3136
PIXELS = WIDTH * HEIGHT
STAMP = struct.Struct('<QQ')  # 先写完整图像，再提交采集与接收时间（ns）
SLOT = STAMP.size + PIXELS
TOPIC = '/ov13855_full/image_raw'


def collect(fd, offset, start_ns, deadline, subscribe):
    """仅接受本点窗口内采集、收到的首张完整灰度图。迟到回调无法改变其他槽。"""
    done = threading.Event()
    lock = threading.Lock()
    result = None

    def receive(msg):
        nonlocal result
        arrived = time.time_ns()
        stamp = msg.header.stamp.to_nsec()
        if (time.monotonic() >= deadline or not start_ns <= stamp <= arrived
                or msg.encoding != 'mono8' or (msg.width, msg.height) != (WIDTH, HEIGHT)
                or msg.step != WIDTH or len(msg.data) != PIXELS):
            return
        with lock:
            if done.is_set() or time.monotonic() >= deadline:
                return
            try:
                if (os.pwrite(fd, msg.data, offset + STAMP.size) == PIXELS
                        and os.pwrite(fd, STAMP.pack(stamp, arrived), offset) == STAMP.size):
                    result = (stamp, arrived)
            finally:
                done.set()

    if time.monotonic() >= deadline:
        return
    sub = subscribe(receive)
    try:
        done.wait(max(0., deadline - time.monotonic()))
    finally:
        # 归还槽位前等本次写入结束，旧回调即使在退订后到达也不能再写。
        with lock:
            done.set()
        sub.unregister()
    return result


def capture(fd):
    import rospy
    from sensor_msgs.msg import Image

    rospy.init_node('mn_point_photos', anonymous=True, disable_signals=True)

    def subscribe(callback):
        return rospy.Subscriber(TOPIC, Image, callback, queue_size=1, buff_size=PIXELS*2)

    for line in sys.stdin:
        offset, start_ns, deadline = json.loads(line)
        try:
            collect(fd, offset, start_ns, deadline, subscribe)
        except Exception as exc:
            print(f'第 {offset//SLOT+1} 点取帧异常，记为缺拍，飞行继续：{exc}', flush=True)


def write_file(path, data):
    """完整写入并同步后才公布正式文件名。"""
    temp = path.with_name('.' + path.name)
    try:
        with temp.open('wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


def encode_png(data):
    import cv2
    import numpy as np

    if len(data) != PIXELS:
        raise ValueError('灰度原图不完整')
    image = np.frombuffer(data, dtype=np.uint8).reshape(HEIGHT, WIDTH)
    ok, png = cv2.imencode('.png', image)
    if not ok:
        raise OSError('PNG 编码失败')
    return png


def save_png(path, data):
    write_file(path, encode_png(data))


class PhotoTrip:
    """每趟一份缓存。采集故障不参与飞行就绪判断，落地收尾才启动保存线程。"""

    def __init__(self, folder, stops):
        self.folder = folder / 'photos'
        self.rows = [dict(index=i, point=s['name'], status='not_reached')
                     for i, s in enumerate(stops, 1)]
        self.fd = self.worker = self.driver = self.writer = None
        self.result = None
        self.error = None

    def start(self, log):
        opts = dict(stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            self.fd = os.memfd_create('mn-point-photos')
            os.ftruncate(self.fd, SLOT * len(self.rows))
            self.driver = subprocess.Popen(['roslaunch', '--wait', 'tools/uav/point_camera.launch'],
                                           stdin=subprocess.DEVNULL, **opts)
            self.worker = subprocess.Popen([sys.executable, '-uB', str(Path(__file__).resolve()), str(self.fd)],
                                           stdin=subprocess.PIPE, pass_fds=(self.fd,), **opts)
            os.set_blocking(self.worker.stdin.fileno(), False)
        except (AttributeError, OSError) as exc:
            self.error = f'相机采集未启动，缺拍继续：{exc}'

    def observe(self, event):
        if event['phase'] not in ('POINT', 'POINT_DONE'):
            return
        index = event.get('index')
        if not isinstance(index, int) or not 1 <= index <= len(self.rows):
            return
        row = self.rows[index - 1]
        if event.get('point') != row['point'] or row['status'] != 'not_reached':
            return
        # 即使丢了 POINT 事件，也能从 POINT_DONE 识别已到达的缺拍点。
        row['status'] = 'missed'
        if event['phase'] == 'POINT_DONE' or self.worker is None:
            return
        start = event.get('photo_start_ns')
        deadline = event.get('photo_end_mono')
        if not isinstance(start, int) or not isinstance(deadline, (int, float)):
            row['reason'] = '到位事件缺少拍摄窗口'
            return
        row['start_ns'] = start
        if time.monotonic() >= deadline:
            row['reason'] = '到位事件到达时已结束悬停'
            return
        try:
            # 单次非阻塞写入，消息远小于 PIPE_BUF。相机即使挂起也不等待。
            request = [(index - 1)*SLOT, start, deadline]
            os.write(self.worker.stdin.fileno(), (json.dumps(request)+'\n').encode())
        except OSError as exc:
            row['reason'] = f'采集进程未接收请求：{exc}'

    def stop_capture(self):
        # 接管时可能仍处于悬停窗口。关停订阅，内存归底座所有，仍不写盘。
        if self.worker and not self.worker.stdin.closed:
            self.worker.stdin.close()
            if self.worker.poll() is None:
                self.worker.terminate()

    def finish(self):
        if self.writer is None:
            self.writer = threading.Thread(target=self._finish, name='save-point-photos')
            self.writer.start()
        return None if self.writer.is_alive() else self.result

    def _finish(self):
        try:
            self.stop_capture()
            if self.worker:
                if self.worker.poll() is None:
                    self.worker.kill()
                self.worker.wait()
            self.result = self.save()
        except Exception as exc:
            self.result = dict(error=f'照片保存异常，请核对板端目录：{exc}')
        finally:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None

    def save(self):
        self.folder.mkdir(exist_ok=True)
        for row in self.rows:
            if self.fd is None or row['status'] != 'missed':
                continue
            offset = (row['index'] - 1)*SLOT
            stamp, received = STAMP.unpack(os.pread(self.fd, STAMP.size, offset))
            if not stamp or received < stamp:
                row.setdefault('reason', '悬停内未收到有效灰度帧')
                continue
            name = f"{row['index']:02d}_{row['point']}.png"
            row.update(stamp_ns=stamp, received_ns=received)
            try:
                save_png(self.folder/name, os.pread(self.fd, PIXELS, offset+STAMP.size))
                row.update(status='saved', file=name)
            except Exception as exc:
                row.update(status='write_failed', reason=str(exc))
        summary = dict(total=len(self.rows), saved=sum(r['status']=='saved' for r in self.rows))
        for state in ('missed', 'not_reached', 'write_failed'):
            summary[state] = [r['point'] for r in self.rows if r['status'] == state]
        if self.error:
            summary['error'] = self.error
        doc = dict(trip=self.folder.parent.name, width=WIDTH, height=HEIGHT, encoding='mono8',
                   summary=summary, points=self.rows)
        write_file(self.folder/'manifest.json', (json.dumps(doc, ensure_ascii=False,
                   indent=2, allow_nan=False)+'\n').encode())
        for directory in (self.folder, self.folder.parent):
            fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        return summary


if __name__ == '__main__':
    capture(int(sys.argv[1]))
