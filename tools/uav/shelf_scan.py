"""固定朝向货架。按角点时刻配对位姿，每个标签只记录最终解码结果。"""
import json
from trip_progress import report
import queue
import threading
import time
from collections import defaultdict, deque
from pathlib import Path
import cv2
import numpy as np
import yaml
from scan_order import shortest_order
from math_util import rotation, rz, xyz
from orange_gates import LIMITS

ROOT = Path(__file__).resolve().parents[2]
FAMILY = 'tag36h11'
SCAN = LIMITS['inspection']


def paper_axes(a):
    normal, up = -rz(a)[:, 0], np.array([0., 0., 1.])
    return np.column_stack((np.cross(up, normal), up, normal))


def fit_center(pixels, size, axes, k, d):
    pixels = np.asarray(pixels, float)
    if size <= 0 or pixels.shape != (4, 2) or not np.isfinite(pixels).all():
        raise ValueError('角点无效')
    pts = .5*size*np.array([[-1.,-1.,0.], [1.,-1.,0.], [1.,1.,0.], [-1.,1.,0.]])
    offsets = pts @ axes.T
    rays = cv2.undistortPoints(pixels[:, None], k, d).reshape(4, 2)
    design = np.tile([[1.,0.,0.], [0.,1.,0.]], (4,1))
    design[:,2] = -rays.ravel()
    center, _, rank, _ = np.linalg.lstsq(design, (rays*offsets[:,2,None]-offsets[:,:2]).ravel(), rcond=None)
    if rank != 3:
        raise ValueError('退化角点')
    rot = cv2.Rodrigues(axes)[0]
    for _ in range(7):
        if not np.isfinite(center).all() or min(center[2]+offsets[:,2]) <= 0:
            raise ValueError('深度无效')
        proj, jac = cv2.projectPoints(pts, rot, center, k, d)
        residual = (pixels-proj.reshape(4, 2)).ravel()
        step = np.linalg.lstsq(jac[:,3:6], residual, rcond=None)[0]
        if np.linalg.norm(step) < 1e-8:
            break
        center += step
    return center, np.linalg.norm(residual)/2


def scan_target(tag, axes, label, lever, heading):
    paper = tag - axes @ [label['tag_offset_x_meters'], label['tag_offset_y_meters'], 0.]
    return paper + .80*axes[:, 2] - rz(heading) @ lever


def call(service, *args):
    result = queue.Queue()
    def run():
        try:
            result.put(service(*args))
        except Exception as exc:
            result.put(exc)
    threading.Thread(target=run, daemon=True).start()
    try:
        reply = result.get(timeout=6.)
    except queue.Empty:
        raise TimeoutError('相机服务超时')
    if isinstance(reply, TimeoutError):
        raise reply
    if isinstance(reply, Exception):
        raise RuntimeError(str(reply))
    return reply


class ShelfScan:
    def __init__(self, uav):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from ov13855_apriltag_vision.msg import TagCornerArray
        from sensor_msgs.msg import CameraInfo
        from barcode_reader_camera.srv import DecodeBarcodes, SetSession
        from std_srvs.srv import Trigger
        self.ros, self.uav = rospy, uav
        self.feedback, self.check_cancel = report, lambda: None
        tf = yaml.safe_load((ROOT/'config/ov13855_camera_tf.yaml').read_text())
        self.layout = yaml.safe_load((ROOT/'src/perception/barcode_reader_camera/config/layouts/qr_top_tag_bottom.yaml').read_text())
        self.lever = np.subtract(tf['translation'], uav.c.lever_body)
        self.cam = rotation(tf['rotation_quaternion'])
        self.results, self.poses, self.frames = [], deque(maxlen=100), deque(maxlen=100)
        self.attempted = set()  # 一趟任务共用，test7 转场时保留。
        self.info = self.active = None
        base = '/barcode_reader_camera/'
        self.roi = rospy.Publisher(rospy.get_param(base+'pose_topic', '/uav/_scan/pose'), PoseStamped, queue_size=2)
        self.decode = rospy.ServiceProxy(base+'decode', DecodeBarcodes)
        self.cancel = rospy.ServiceProxy(base+'cancel', Trigger)
        rospy.Subscriber('/uav/pose', PoseStamped, self.poses.append, queue_size=10)
        rospy.Subscriber('/ov13855/camera_info', CameraInfo, lambda m: setattr(self, 'info', m), queue_size=1)
        rospy.Subscriber('/ov13855_apriltag_vision/corners', TagCornerArray, self.corners, queue_size=3)
        folder = Path.home()/'test_data'/'uav_scan'/time.strftime('%Y%m%d_%H%M%S')
        folder.mkdir(parents=True, exist_ok=True)
        self.out = folder/'scan_result.json'
        report('SCAN_READY', '扫码会话', scanId=folder.name)
        print('扫码记录', self.out)
        try:
            reply = call(rospy.ServiceProxy(base+'set_session', SetSession), str(folder), 'off', True)
            if not reply.success:
                rospy.logwarn(reply.message)
        except (TimeoutError, RuntimeError) as exc:
            rospy.logwarn(str(exc))

    def corners(self, frame):
        from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
        from tf.transformations import quaternion_from_matrix
        info, active = self.info, self.active
        if (not info or not active or frame.family != FAMILY or frame.header.stamp < active[0]
                or (frame.width, frame.height) != (info.width, info.height) or not self.poses):
            return
        _, axes, selected = active
        t = frame.header.stamp.to_sec()
        pose = min(list(self.poses), key=lambda m: abs(m.header.stamp.to_sec()-t))
        if pose.header.frame_id != 'drone_map' or abs(pose.header.stamp.to_sec()-t) > self.uav.c.pairing_s:
            return
        ids = [tag.id for tag in frame.tags]
        for tag in frame.tags:
            if ids.count(tag.id) != 1 or (selected is not None and selected != tag.id):
                continue
            try:
                r = rotation(pose.pose.orientation)
                view = r @ self.cam
                center, rms = fit_center([(p.x,p.y) for p in tag.corners], self.layout['target_marker_size_m'],
                                         view.T @ axes, np.asarray(info.K).reshape(3,3), np.asarray(info.D))
                if not rms <= 2. or self.active is not active:
                    continue
                if selected is None:
                    self.frames.append((tag.id, t, xyz(pose.pose.position)+r @ self.lever+view @ center))
                else:
                    rot = np.eye(4)
                    rot[:3,:3] = view.T @ axes
                    self.roi.publish(PoseStamped(frame.header, Pose(Point(*center), Quaternion(*quaternion_from_matrix(rot)))))
                    self.frames.append((tag.id, t, None))
            except (ValueError, cv2.error, np.linalg.LinAlgError):
                continue

    def record(self, **item):
        self.results.append(item)
        print(item, flush=True)
        try:
            self.out.write_text(json.dumps(self.results, ensure_ascii=False, indent=2))
        except OSError as exc:
            self.ros.logwarn(str(exc))

    def scan_here(self, name, yaw_deg, finish, retry=False):
        """用下一航点作为排序终点，返回是否实际飞往读码点。"""
        heading = np.deg2rad(yaw_deg)
        self.check_cancel()
        self.feedback('SCAN', name + ' · 观察扫码')
        axes = paper_axes(heading)
        self.ros.sleep(1.)
        self.frames.clear()
        self.active = self.ros.Time.now(), axes, None
        try:
            self.ros.sleep(2.)
        finally:
            self.active = None
        self.check_cancel()
        samples, goals = defaultdict(dict), {}
        for tag_id, t, point in list(self.frames):
            samples[FAMILY, tag_id][t] = point
        if samples and self.attempted.issuperset(samples):
            print(f'{name} | 本趟已访问全部可见标签，继续下一航点', flush=True)
            return False
        for key, values in samples.items():
            if key in self.attempted:
                continue
            pts = np.array(list(values.values()))
            center = np.median(pts, axis=0)
            goal = scan_target(center, axes, self.layout['label'], self.lever, heading)
            if (len(pts) >= SCAN['min_frames']
                    and np.linalg.norm(pts-center, axis=1).max() <= SCAN['sample_variation_m']
                    and 0 < goal[2] <= self.uav.c.max_map_z):
                goals[key] = goal
        if not 0 < len(goals) <= SCAN['max_tags']:
            self.record(point=name, error='无有效目标或目标过多', count=len(goals))
            return False
        start = np.array(self.uav.pose()[:3])
        order, _ = shortest_order(start, goals, np.asarray(finish))
        print(f'{name} | 读码顺序 {[tag_id for _, tag_id in order]}', flush=True)
        for key in order:
            self.uav.goto(*goals[key], yaw_deg)
            self.attempted.add(key)
            self.read_label(name, axes, key[1], retry)
        return True

    def decode_once(self, *, tag_id=None, yaw_deg=None):
        """原地解码。独立调用可指定标签与观察航向来提供 ROI。"""
        self.check_cancel()
        if tag_id is not None:
            if yaw_deg is None or self.active is not None:
                raise ValueError('指定标签解码需要观察航向和空闲相机')
            self.frames.clear()
            self.active = self.ros.Time.now(), paper_axes(np.deg2rad(yaw_deg)), tag_id
        try:
            if tag_id is not None:
                self.ros.sleep(.25)
                self.check_cancel()
            return call(self.decode)
        except (TimeoutError, KeyboardInterrupt, InterruptedError):
            try:
                call(self.cancel)
            except (RuntimeError, TimeoutError) as error:
                self.ros.logwarn(str(error))
            raise
        finally:
            if tag_id is not None:
                self.active = None

    def read_label(self, name, axes, key, retry):
        for attempt in range(2 if retry else 1):
            self.frames.clear()
            self.active = self.ros.Time.now(), axes, key
            try:
                self.ros.sleep(.25)
                response = self.decode_once()
                if not response.success:
                    raise RuntimeError(response.error or '解码失败')
                t = response.header.stamp.to_sec()
                if not (response.used_tag_roi and len(response.codes) == 1
                        and any(i == key and abs(s-t) <= .01 for i,s,_ in list(self.frames))):
                    raise RuntimeError(response.error or '无法匹配目标标签')
                return self.record(point=name, tag=key, code=response.codes[0].code)
            except (RuntimeError, TimeoutError) as exc:
                if not isinstance(exc, TimeoutError) and retry and attempt == 0:
                    continue
                return self.record(point=name, tag=key, error=str(exc))
            finally:
                self.active = None
