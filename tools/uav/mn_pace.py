"""调平巡检的不可变提速配置，纯 Python，无设备依赖。"""
from dataclasses import asdict, dataclass
import json
import os


MODES = ('standard', 'shadow', 'timing', 'motion', 'fast')
TASKS = frozenset({'uav_mn_four_15', 'uav_mn_four_56', 'uav_mn_four_42'})
ENV = 'ORANGE_MN_PACE'
# 实验档仅随这份签名终端任务传递，不开放到旧模板的 --pace。
D05S2C3 = 'D05S2C3'
D05S2C3_DIGEST = 'ee05d09371f9c6a4ad10e2680379f5cde1ffb5d8ef49f034aad70df314df967e'
D05S2C3T = 'D05S2C3T'
D05S2C3T_DIGEST = 'f5872f25016db2323db079928c63b6176382a1a8ae5d3193c9a390096ffa3b69'


@dataclass(frozen=True)
class Pace:
    mode: str = 'standard'
    uav_level: int = 0
    ugv_level: int = 0
    velocity_only: bool = False

    def __post_init__(self):
        if self.mode not in MODES and not self.d05s2c3:
            raise ValueError('未知 MN 提速模式')
        if (type(self.velocity_only) is not bool or
                any(type(n) is not int or n not in range(5) for n in (self.uav_level, self.ugv_level))):
            raise ValueError('MN 速度档位须为 0～4 的整数，速度对照须为布尔值')
        if self.d05s2c3:
            if (self.uav_level, self.ugv_level, self.velocity_only) != (2, 3, False):
                raise ValueError('D05S2C3 只支持升降 S2、直行与随动 C3，速度和加速度联调')
        elif self.mode != 'fast' and (self.uav_level or self.ugv_level or self.velocity_only):
            raise ValueError('仅 fast 模式可指定非零档位或速度对照')

    @property
    def d05s2c3(self):
        """两版共用 S2+C3 运动参数。T 版独立选用分段计时，不开启旧 timing/motion。"""
        return self.mode in ('d05s2c3', 'd05s2c3t')

    @property
    def d05s2c3t(self):
        return self.mode == 'd05s2c3t'

    @property
    def shadow(self):
        return self.mode == 'shadow'

    @property
    def timing(self):
        return self.mode in ('timing', 'motion', 'fast')

    @property
    def motion(self):
        return self.mode in ('motion', 'fast')

    @property
    def uav_scale(self):
        return (1., 1.25, 1.5, 1.75, 2.)[self.uav_level]

    @property
    def ugv_scale(self):
        return (1., 7/6, 4/3, 1.5, 2.)[self.ugv_level]

    @property
    def car_profile(self):
        # 作为进程参数，不把速度档写入常驻参数服务器或小车全局配置。
        if self.d05s2c3:
            return 'd05c3t' if self.d05s2c3t else 'd05c3'
        return ('v' if self.velocity_only else 'c')+str(self.ugv_level) if self.ugv_level else ''

    def follow_config(self, cfg):
        return dict(cfg, follow_max_vel=cfg['follow_max_vel']*self.ugv_scale,
                    follow_max_acc=cfg['follow_max_acc']*(1. if self.velocity_only else self.ugv_scale))

    def dwell(self, seconds):
        return 0.5 if self.timing else seconds

    def as_dict(self):
        return asdict(self)

    def check_scope(self, task_id, site, level_ev, capture_photos, *, import_digest=None):
        if self.d05s2c3:
            if (task_id != 'uav_mn_four' or site != 'mnpq_bclear_level'
                    or level_ev is not True or type(capture_photos) is not bool
                    or (capture_photos and not self.d05s2c3t)
                    or import_digest != (D05S2C3T_DIGEST if self.d05s2c3t else D05S2C3_DIGEST)):
                raise ValueError(f'S2+C3 实验档须绑定 {self.mode.upper()} 调平签名任务，仅 T 版可拍照')
            return
        if self.mode != 'standard' and (site != 'mn_four_level' or task_id not in TASKS
                                       or level_ev is not True or capture_photos is not False):
            raise ValueError('提速仅限 mn_four_level 调平、无采集的 15、56、42 点巡检')

    @classmethod
    def parse(cls, raw):
        if not isinstance(raw, dict) or set(raw) != {'mode', 'uav_level', 'ugv_level', 'velocity_only'}:
            raise ValueError('MN 提速配置字段无效')
        return cls(**raw)


EXPERIMENT = Pace('d05s2c3', 2, 3, False)
TIMED = Pace('d05s2c3t', 2, 3, False)


def for_task(task):
    terminal = (task.get('ugvTrack') or {}).get('terminal_aisle')
    for code, digest, expected in ((D05S2C3, D05S2C3_DIGEST, EXPERIMENT),
                                   (D05S2C3T, D05S2C3T_DIGEST, TIMED)):
        if (task.get('importDigest') == digest) != (terminal == code):
            raise ValueError(f'{code} 任务摘要与车轨不符')
        if terminal == code and task.get('pace') != expected.as_dict():
            raise ValueError(f'{code} 缺少匹配的车机档位')
    if 'pace' not in task:
        return Pace()
    pace = Pace.parse(task['pace'])
    pace.check_scope(task.get('id'), task.get('siteId'), task.get('levelEv'), task.get('capturePhotos'),
                     import_digest=task.get('importDigest'))
    return pace


def current():
    """标准模式不需要环境变量。配置存在时严查类型，不降级。"""
    if ENV not in os.environ:
        return Pace()
    return Pace.parse(json.loads(os.environ[ENV]))
