"""沿架坐标 u 向入口增大，v 向 u 的左方增大，h 为联合 map 的 Z。"""
from dataclasses import dataclass
from pathlib import Path
import math

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]


def config(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf8'))


def rot(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def deg180(d):
    return (d + 180.) % 360. - 180.


@dataclass
class Frame:
    offset: np.ndarray
    angle: float
    tf: dict

    def unfold(self, xyz):
        uv = xyz[:, :2] @ rot(self.angle).T + self.offset
        return uv[:, 0], uv[:, 1], xyz[:, 2].astype(float) + self.tf['z']

    @property
    def yaw(self):
        return self.tf['yaw_deg'] - self.angle

    @property
    def origin(self):
        return np.array([self.tf['x'], self.tf['y']])

    def xy(self, u, v):
        return self.origin + rot(self.yaw) @ (np.array([u, v]) - self.offset)

    def uv(self, x, y):
        return self.offset + rot(self.yaw).T @ (np.array([x, y]) - self.origin)


class Camera:
    """按 P 设计内接有效画幅，再用原图 K、D 复核。只支持当前水平前视安装。"""
    def __init__(self):
        intr = config(ROOT / 'src/drivers/ov13855_cam/config/ov13855_4224x3136.yaml')
        tf = config(ROOT / 'config/ov13855_camera_tf.yaml')
        uav = config(ROOT / 'tools/uav/uav.yaml')
        if intr['distortion_model'] != 'plumb_bob' or not np.allclose(
                tf['rotation_quaternion'], [-.5, .5, -.5, .5]):
            raise ValueError('请核实相机畸变模型和前视安装姿态')
        self.lever = np.subtract(tf['translation'], uav['lever_body'])
        self.size = np.array([intr['image_width'], intr['image_height']])
        self.K = np.reshape(intr['camera_matrix']['data'], (3, 3))
        self.D = intr['distortion_coefficients']['data']
        self.P = np.reshape(intr['projection_matrix']['data'], (3, 4))
        # 从矫正图边界向内逐像素收缩，保证边界各像素能从原图采样。
        for pad in range(min(self.size) // 2):
            low = np.array([pad, pad])
            high = self.size - 1 - pad
            fx, fy = self.P[0, 0], self.P[1, 1]
            cx, cy = self.P[:2, 2]
            x = (np.arange(low[0], high[0] + 1) - cx) / fx
            y = (np.arange(low[1], high[1] + 1) - cy) / fy
            if (self.raw_valid(x, y[0]).all() and self.raw_valid(x, y[-1]).all()
                    and self.raw_valid(x[0], y).all() and self.raw_valid(x[-1], y).all()):
                self.pad = pad
                self.left, self.right, self.down, self.up = -x[0], x[-1], y[-1], -y[0]
                break
        else:
            raise ValueError('相机有效画幅为空')

    def raw_valid(self, x, y):
        k1, k2, p1, p2, k3 = self.D
        r2 = x*x + y*y
        f = 1 + r2*(k1 + r2*(k2 + r2*k3))
        a = self.K[0, 0]*(x*f + 2*p1*x*y + p2*(r2 + 2*x*x)) + self.K[0, 2]
        b = self.K[1, 1]*(y*f + 2*p2*x*y + p1*(r2 + 2*y*y)) + self.K[1, 2]
        return (a >= 0) & (a <= self.size[0]-1) & (b >= 0) & (b <= self.size[1]-1)

    def valid(self, x, y):
        return ((x >= -self.left) & (x <= self.right) & (y >= -self.up) &
                (y <= self.down) & self.raw_valid(x, y))

    def footprint(self, u, h, sign, depth):
        lo, hi = (self.left, self.right) if sign > 0 else (self.right, self.left)
        return [u-lo*depth, u+hi*depth, h-self.down*depth, h+self.up*depth]

    def pose(self, frame, sign, u, h, v, distance, car_v):
        # 正对 +v 时图像右为 +u，相机在控制点左前上方。
        ahead, left, up = self.lever
        cu, cv = u + sign*left, v - sign*(distance + ahead)
        x, y = frame.xy(cu, cv)
        cx, cy = frame.xy(cu, car_v)
        return dict(u=u, h=h, lens_v=v-sign*distance, distance=distance, x=x, y=y, z=h-up,
                    yaw_deg=deg180(frame.yaw+sign*90), car_x=cx, car_y=cy,
                    car_yaw_deg=deg180(frame.yaw), box=self.footprint(u, h, sign, distance))
