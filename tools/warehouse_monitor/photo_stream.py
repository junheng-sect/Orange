"""D05S2C3T 专用拍照通道。底座持有 8 槽，两个独立进程分别取帧和落盘。"""
import json
import os
from pathlib import Path
import select
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT/'src/navigation/orange_gates/src')]
from orange_gates import LIMITS
from tools.uav.photo_trigger import PhotoTrigger, read_packet, send_packet
from tools.warehouse_monitor.point_photos import (
    HEIGHT, PIXELS, SLOT, STAMP, TOPIC, WIDTH, collect, encode_png, write_file)

CAPACITY = 8


def _space(folder, size):
    free = shutil.disk_usage(folder).free
    reserve = LIMITS['photos']['min_free_bytes']
    if free - size < reserve:
        raise OSError(f'余量不足，可用 {free} 字节，待写 {size} 字节，录包预留 {reserve} 字节')


def _sync(folder):
    fd = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _check_storage(folder):
    # 测试文件不含照片，不占用任何巡检序号。
    _space(folder, PIXELS)
    with tempfile.TemporaryFile(dir=folder) as stream:
        stream.write(b'probe')
        stream.flush()
        os.fsync(stream.fileno())


def _writer(channel, fd, folder):
    os.nice(10)
    import cv2
    cv2.setNumThreads(1)
    import numpy as np
    if not cv2.imencode('.png', np.zeros((1, 1), dtype=np.uint8))[0]:
        raise RuntimeError('无法编码 PNG')
    halted = ''
    while True:
        key, name, stamps = read_packet(channel)
        slot, index = key
        try:
            if halted:
                raise OSError(halted)
            if not index:
                _check_storage(folder)
            else:
                offset = slot*SLOT
                if STAMP.unpack(os.pread(fd, STAMP.size, offset)) != tuple(stamps):
                    raise OSError('原图槽位提交标记异常')
                png = encode_png(os.pread(fd, PIXELS, offset+STAMP.size))
                _space(folder, png.nbytes)
                write_file(folder/name, png)
                _sync(folder)
            send_packet(channel, [key, ''])
        except (ValueError, OSError, cv2.error) as exc:
            # 已排队的槽也必须逐条回执。空间异常后严禁继续写入。
            halted = str(exc) or type(exc).__name__
            send_packet(channel, [key, halted])


def _capture(channel, fd, virtual):
    if virtual:
        from types import SimpleNamespace as NS

        def subscribe(callback):
            frame = bytes([index % 256])*PIXELS
            callback(NS(width=WIDTH, height=HEIGHT, encoding='mono8', step=WIDTH,
                        data=frame, header=NS(stamp=NS(to_nsec=lambda: stamp))))
            return NS(unregister=lambda: None)
    else:
        import rospy
        from sensor_msgs.msg import Image
        rospy.init_node('mn_photo_capture', anonymous=True, disable_signals=True)

        def subscribe(callback):
            return rospy.Subscriber(TOPIC+'_pts', Image, callback, queue_size=1, buff_size=PIXELS*2)

    while True:
        key, start_ns, deadline = read_packet(channel)
        slot, index = key
        offset = slot*SLOT
        stamp = time.time_ns()
        try:
            stamps = collect(fd, offset, start_ns, deadline, subscribe)
            error = '' if stamps else '悬停窗口内未收到合格新帧'
        except Exception as exc:
            stamps, error = None, f'相机采集异常（{exc}）'
        send_packet(channel, [key, stamps, error])


def _terminate(proc):
    if proc and proc.poll() is None:
        proc.kill()
        try:
            proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            pass  # 不可中断的磁盘 I/O 不能阻塞底座退出。


class PhotoStream:
    """底座只传小报文。协调线程独占槽位表，(槽号, 点序) 在单趟内唯一。"""
    def __init__(self, folder, stops):
        self.folder = folder/'photos'
        self.rows = [dict(index=i, point=s['name'], status='not_reached')
                     for i, s in enumerate(stops, 1)]
        self.events = {}
        self.driver = self.worker = self.writer = self.thread = None
        self.fd = None
        self.channels = []
        self.stop = threading.Event()
        self.abort = threading.Event()
        self.prepared = False
        self.error = ''
        self.slots = {}
        self.last = 0
        self.finalizer = self.result = None

    def _pair(self):
        pair = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.channels.extend(pair)
        # rospy 订阅后可能设置全局 socket 超时。超时模式会在内核中置
        # O_NONBLOCK，跨 exec 只继承这个标志，子进程空闲时 recv 会报 EAGAIN。
        # 协调线程只在 select 就绪后接收，发送仍用 MSG_DONTWAIT。
        for channel in pair:
            channel.setblocking(True)
        return pair

    def start(self, log, *, virtual=False):
        opts = dict(stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)
        try:
            self.folder.mkdir(mode=0o700)
            self.fd = os.memfd_create('mn-photo-ring')
            os.posix_fallocate(self.fd, 0, SLOT*CAPACITY)
            self.sender, self.requests = self._pair()
            self.sender.setblocking(False)  # 传给飞行任务的请求端永远不等写盘。

            def launch(kind):
                local, child = self._pair()
                proc = subprocess.Popen([sys.executable, '-uB', __file__, kind,
                                         str(child.fileno()), str(self.fd), str(self.folder)],
                                        pass_fds=(child.fileno(), self.fd), **opts)
                child.close()
                return proc, local

            self.writer, self.writes = launch('write')
            if not virtual:
                self.driver = subprocess.Popen(['roslaunch', '--wait', 'tools/uav/point_camera.launch',
                                                'strict_pts:=true'], **opts)
            self.worker, self.frames = launch('virtual' if virtual else 'capture')
            self.thread = threading.Thread(target=self._serve, name='photo-coordinator', daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def fileno(self):
        return self.sender.fileno()

    def ready(self):
        if self.error:
            raise RuntimeError('拍照准备失败，禁止发车 · '+self.error)
        if any(p and p.poll() is not None for p in (self.worker, self.writer, self.driver)):
            raise RuntimeError('相机或拍照进程退出，禁止发车')
        if not self.prepared or not self.thread.is_alive():
            raise RuntimeError('等待相机新帧、原图缓存和照片保存检查')

    def _probe(self, nonce, deadline):
        # 预热和发车各自使用新时间戳。两项检查并行，任何单项失败不放行。
        self.probing = {self.frames, self.writes}
        self.nonce = nonce
        send_packet(self.frames, [[0, 0], nonce, deadline])
        send_packet(self.writes, [[0, 0], '', None])

    def _checked(self, source, error):
        self.probing.discard(source)
        if error:
            self.error = error
        if self.prepared:
            if not self.probing or self.error:
                send_packet(self.requests, [self.nonce, self.error])
        elif not self.probing and not self.error:
            self.prepared = True

    def _request(self):
        index, name, stamp, deadline = read_packet(self.requests)
        if index == 0:
            if self.prepared and not self.probing and not self.last:
                self._probe(stamp, deadline)
            return
        if not self.last < index <= len(self.rows):
            return
        row = self.rows[index-1]
        if row['point'] != name:
            return
        self.last = index
        row.update(start_ns=stamp, status='capturing')
        slot = next((i for i in range(CAPACITY) if i not in self.slots), None)
        if time.monotonic() >= deadline:
            row.update(status='missed', reason='请求到达时拍摄窗口已关闭')
        elif slot is None:
            row.update(status='missed', reason='原图缓存已满，保留待保存照片')
        else:
            send_packet(self.frames, [[slot, index], stamp, deadline])
            self.slots[slot] = index

    def _frame(self):
        (slot, index), stamps, error = read_packet(self.frames)
        if not index:
            self._checked(self.frames, error)
            return
        if self.slots.get(slot) != index:
            return
        row = self.rows[index-1]
        if row['status'] != 'capturing':
            return
        if error or (self.stop.is_set() and stamps[1] > self.stop_ns):
            row.update(status='missed', reason=error or '任务已结束')
            del self.slots[slot]
            return
        name = f"{index:03d}_{row['point']}.png"
        row.update(status='pending', stamp_ns=stamps[0], received_ns=stamps[1])
        send_packet(self.writes, [[slot, index], name, stamps])

    def _written(self):
        (slot, index), error = read_packet(self.writes)
        if not index:
            self._checked(self.writes, error)
            return
        if self.slots.get(slot) != index:
            return
        row = self.rows[index-1]
        if row['status'] != 'pending':
            return
        if error:
            row.update(status='write_failed', reason=error)
            self.error = error
        else:
            row.update(status='saved', file=f"{index:03d}_{row['point']}.png")
        del self.slots[slot]

    def _serve(self):
        try:
            self._probe(time.time_ns(), time.monotonic()+LIMITS['readiness']['startup_s'])
            while not self.abort.is_set():
                active = not self.error and not self.stop.is_set()
                # 即使采集端失效也排空已交付写盘的帧。写盘端退出则立即停止采集。
                channels = [self.writes]
                if active:
                    channels.append(self.requests)
                # 接管时停止新请求，已在途的取帧按接收时刻决定是否保存。
                if not self.error and (active or any(r['status']=='capturing' for r in self.rows)):
                    channels.append(self.frames)
                elif not any(r['status']=='pending' for r in self.rows):
                    break
                for source in select.select(channels, [], [], .02)[0]:
                    if source is self.writes:
                        try:
                            self._written()
                        except (EOFError, ConnectionResetError):
                            self.error = self.error or '照片写盘进程退出，请检查本趟 modules.log'
                            return
                    elif source is self.frames and not self.error:
                        try:
                            self._frame()
                        except (EOFError, ConnectionResetError):
                            self.error = '相机采集进程退出，请检查本趟 modules.log'
                    elif source is self.requests and not self.error and not self.stop.is_set():
                        self._request()
                if self.driver and self.driver.poll() is not None:
                    self.error = self.error or '相机主路退出'
        except Exception as exc:
            self.error = self.error or f'照片进程通信异常（{exc}）'
        finally:
            self.requests.close()
            self.frames.close()
            self.writes.close()
            for row in self.rows:
                if row['status'] in ('capturing', 'pending'):
                    row.update(status='missed' if row['status']=='capturing' else 'write_failed',
                               reason=self.error or '任务结束时未确认完成')
            self.slots.clear()

    def progress(self):
        states = [r['status'] for r in self.rows]
        lost = sum(states[i-1] == 'not_reached' and ('photo_error' in e or bool(self.error))
                   for i, e in self.events.items())
        return dict(captured=sum('stamp_ns' in r for r in self.rows), saved=states.count('saved'),
                    pending=states.count('pending'), used=len(self.slots), capacity=CAPACITY,
                    missed=states.count('missed')+lost, write_failed=states.count('write_failed'), error=self.error)

    def observe(self, event):
        # 进度文件仅作对账和补充几何信息，绝不再触发拍照。
        index = event.get('index')
        if (event.get('phase') not in ('POINT', 'POINT_DONE') or type(index) is not int
                or not 1 <= index <= len(self.rows) or self.rows[index-1]['point'] != event.get('point')):
            return
        dest = self.events.setdefault(index, {})
        for key in ('target', 'yaw_deg', 'actual', 'hold_s', 'photo_error'):
            if key in event:
                dest[key] = event[key]

    def stop_capture(self):
        if not self.stop.is_set():
            self.stop_ns = time.time_ns()
            self.stop.set()

    def close(self):
        self.stop_capture()
        self.abort.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(1)
        for channel in self.channels:
            channel.close()
        _terminate(self.worker)
        _terminate(self.writer)
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def finish(self):
        if not self.finalizer:
            self.stop_capture()
            self.finishing_at = time.monotonic()
            self.finalizer = threading.Thread(target=self._finish, name='photo-manifest', daemon=True)
            self.finalizer.start()
        if self.finalizer.is_alive():
            if time.monotonic()-self.finishing_at < 60:
                return None
            return dict(self.result or {}, error='照片收尾超时，请核对板端目录及清单')
        return self.result or dict(error='照片收尾异常，请核对板端目录及清单')

    def _finish(self):
        try:
            self._drain()
        except Exception as exc:
            self.result = dict(self.result or {}, error=f'照片收尾异常（{exc}）')

    def _drain(self):
        # 仅在停车、着地上锁、绞盘 OFF 及关包确认后开始回收进程。
        self.thread.join(timeout=30)
        if self.thread.is_alive():
            self.error = '写盘进程未响应，已停止等待，请核对照片目录'
        self.close()
        for index, extra in self.events.items():
            row = self.rows[index-1]
            row.update(extra)
            if row['status'] == 'not_reached':
                row.update(status='missed', reason=row.get('photo_error') or self.error or '未收到拍照请求')
        summary = dict(total=len(self.rows), saved=sum(r['status']=='saved' for r in self.rows))
        for state in ('missed', 'write_failed', 'not_reached'):
            summary[state] = [r['point'] for r in self.rows if r['status']==state]
        if self.error:
            summary['error'] = self.error
        self.result = summary
        try:
            doc = dict(trip=self.folder.parent.name, width=WIDTH, height=HEIGHT, encoding='mono8',
                       pose_at='POINT_DONE', summary=summary, points=self.rows)
            write_file(self.folder/'manifest.json',
                       (json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode())
            _sync(self.folder)
            _sync(self.folder.parent)
        except Exception as exc:
            summary['error'] = f"{self.error} 照片清单写入失败（{exc}）".strip()


if __name__ == '__main__':
    kind, sock, handle, path = sys.argv[1:]
    with socket.socket(fileno=int(sock)) as pipe:
        # 独立的写盘和采集进程都必须能等待下一条请求，不忙轮询。
        pipe.setblocking(True)
        try:
            if kind == 'write':
                _writer(pipe, int(handle), Path(path))
            else:
                _capture(pipe, int(handle), kind == 'virtual')
        except EOFError:
            pass
