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
D05S2C3TV = 'D05S2C3TV'
D05S2C3TV_DIGEST = '115fef8b91000b5376df03931d539714b53de9869f3adba4bbd3a751c4a86748'
# 现场编号只选择一个发行件。旧版映射另保留，供回退、历史归档和旧签名集合校验。
D05P15, D05P16, D05P17 = 'D05P15', 'D05P16', 'D05P17'
S203E18, D07E19 = 'S203E18', 'D07E19'
S203P18, D07P19 = 'S203P18', 'D07P19'
D05_WALL_STAGES = {'14': 'D05E14', '15': D05S2C3TV, '16': 'D05E16', '17': 'D05E17'}
WALL_STAGES = {**D05_WALL_STAGES, '18': S203E18, '19': D07E19}
D05_EGO_STAGES = {'14': 'D05E14', '15': D05P15, '16': D05P16, '17': D05P17}
EGO_STAGES = {**D05_EGO_STAGES, '18': S203P18, '19': D07P19}
OFFLINE_RELEASES = frozenset((EGO_STAGES['17'], WALL_STAGES['17']))
POINT_RELEASES = frozenset((D05P15, D05P16, D05P17, S203P18, D07P19))
# SINGLE / DOUBLE 表示单面或双面，只有旧墙版 S203E18 仍用单走廊图。
SINGLE_RELEASES = frozenset((S203E18, S203P18))
DOUBLE_RELEASES = frozenset((D07E19, D07P19))
LONG_RELEASES = SINGLE_RELEASES | DOUBLE_RELEASES
D05_EGO_BACKENDS = {'D05E14': 'column', D05S2C3TV: 'incremental',
                    'D05E16': 'rolling', 'D05E17': 'concurrent',
                    D05P15: 'incremental', D05P16: 'rolling', D05P17: 'concurrent'}
D05E17_DIGEST = '85e6f50bd5d9da798f9cd7b0e76637d02bbdd892d522b11d5378c6aec1497f90'
D05_EGO_DIGESTS = {'D05E14': '88a5f37a1154d6d52d206a658ddab47819bfc6a1b07802daa311ad593320b013', D05S2C3TV: D05S2C3TV_DIGEST,
                   'D05E16': '644c0e8559d5a6dd86c7ce55f6de522604f3e830cb66004c001d0e95c19c0543', 'D05E17': D05E17_DIGEST,
                   D05P15: '7171faf9ab56d8b976e8268e73a43cfeb6d07307e39168f6dff70c44d6aea885',
                   D05P16: '435d9e5188a08e4da3da1990a4f5b61f16d8a8cbe0104bbaa4e367a846e4f6a4',
                   D05P17: '92cf37aa979a13f442d12981e3ad59abe1d146282c4fb3f9f6ee6e765dde8559'}
EGO_BACKENDS = {**D05_EGO_BACKENDS, S203E18: 'concurrent', D07E19: 'concurrent',
                S203P18: 'rolling', D07P19: 'rolling'}
EGO_DIGESTS = {**D05_EGO_DIGESTS,
               S203P18: '166270421440dc17e91a9f4dbcdb944397a00b4bef693bfcbad89fb02961813b',
               D07P19: '828c2efb9d827216eed2e998a6e67f9bd96b6f2d9da083b86c88fff0f07bb0ab',
               S203E18: 'ca88446d1971ee0860c403818aa29136fac5c6a3d669d76f3297bd18ac6d2ca7',
               D07E19: '5d2e75030a1726c439e58e89d1359cc76f62016a2d66548a5ba98d444d1e51e1'}
CONCURRENT_RELEASES = frozenset(code for code, mode in EGO_BACKENDS.items() if mode == 'concurrent')
# 整面巡检切到串行后仍须在 roslaunch 启动节点前验证签名、准备快照和底座会话。
GUARDED_RELEASES = CONCURRENT_RELEASES | LONG_RELEASES
EGO_SITES = {code: 'mn_four_level' if code == S203E18 else 'mnpq_bclear_level'
             for code in EGO_BACKENDS}
# 终端发行件对专用先验做二次身份核验。不可拿同一机图的默认先验或旧采样版代替。
POINT_PRIORS = {
    'mn_four_level': ('prior_grid_203.bin', 'e9b4cfa62406045fd4bfe4b6c302583f6e97f4892d8ac5aac3ed1375f53f92c9'),
    'mnpq_bclear_level': ('prior_grid_rack.bin', 'eeb0ddaef58be81d5ce1f798b185e71e2dcc7740e16826f8b18c0da1d5d5303d'),
}
STAGE_ROUTES = {**dict.fromkeys(D05_EGO_STAGES, 'D05'), '18': 'S203', '19': 'D07'}
STAGE_PHOTOS = {stage: code not in LONG_RELEASES for stage, code in EGO_STAGES.items()}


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
            release = next((code for code, sha in EGO_DIGESTS.items() if sha == import_digest), None)
            if (task_id != 'uav_mn_four' or site != EGO_SITES.get(release, 'mnpq_bclear_level')
                    or level_ev is not True or type(capture_photos) is not bool
                    or (capture_photos and (not self.d05s2c3t or release in LONG_RELEASES))
                    or import_digest not in ((D05S2C3T_DIGEST, *EGO_DIGESTS.values())
                                             if self.d05s2c3t else (D05S2C3_DIGEST,))):
                raise ValueError(f'{self.mode.upper()} 须绑定本趟调平签名任务及对应场地，18、19 号禁止拍照')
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
    track = task.get('ugvTrack') or {}
    terminal = track.get('terminal_aisle')
    release = track.get('terminal_release', terminal)
    if release in EGO_BACKENDS:
        plan = track.get('planning', {})
        if release in POINT_RELEASES:
            prior_ok = ('virtual_walls' not in plan and
                        (plan.get('prior_grid'), plan.get('prior_sha256')) == POINT_PRIORS[EGO_SITES[release]])
        else:
            prior_ok = plan.get('virtual_walls') and 'prior_grid' not in plan and 'prior_sha256' not in plan
        if (terminal != D05S2C3T or not track.get('grid') or not prior_ok
                or not plan.get('ground_grid_sha256')
                or plan['ground_grid_sha256'] != track['grid'].get('sha256')
                or plan.get('map_backend') != EGO_BACKENDS[release]):
            raise ValueError(f'{release} 车图、先验或 EGO 模式不匹配')
    elif release != terminal or (terminal == D05S2C3T and 'virtual_walls' in track.get('planning', {})):
        raise ValueError('终端发行件与车机策略不符')
    for code, digest, expected in ((D05S2C3, D05S2C3_DIGEST, EXPERIMENT),
                                   (D05S2C3T, D05S2C3T_DIGEST, TIMED),
                                   *((key, value, TIMED) for key, value in EGO_DIGESTS.items())):
        if (task.get('importDigest') == digest) != (release == code):
            raise ValueError(f'{code} 任务摘要与车轨不符')
        if release == code and task.get('pace') != expected.as_dict():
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
