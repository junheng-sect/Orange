"""无人机建图（rosrun uav_mapping build_map）：实机拉起 MID-360S 驱动 + FAST-LIO2 + 重力桥并录原始包；
Ctrl+C 收尾后离线跑 Voxel-SLAM，再拼图、摆正、降采样、出预览图，全部放进 ~/test_data/mapping/<时间>/。

背景：
- 10-19/20 用同样三个原始包离线对比：Voxel-SLAM 闭环差 2 mm、面厚度约 6 mm；FAST-LIO 是 8–11 cm、约 11 mm。
  实时 FAST-LIO 在起点静止的十几秒里就漂了 3–5 cm、yaw 1°，旧图整体偏了约 9 cm。所以建图换成 Voxel-SLAM。
- Voxel-SLAM 不发 nav_msgs/Odometry，飞行定位仍用 FAST-LIO。实机建图时 FAST-LIO 照样跑：给 raw.bag 录 /Odometry、
  在终端里报走了多远，但不再存它的点云。
- Voxel-SLAM 在录完以后离线跑（见 voxelslam.py），1 倍速回放，耗时约为录制时长再加 30 s；结果只取决于原始包。
- --algo fastlio 保留旧做法：FAST-LIO 的 pcd_save 只在本脚本生成的 launch 里打开（mid360s.yaml 不动，飞行不攒点），
  退出时写 src/localization/FAST_LIO/PCD/scans.pcd（camera_init 系），按重力桥发的 uav_odom→camera_init（/tf_static，10-21 前的包叫 world）摆正。
- 地图系：就是建图那次的 uav_odom（文件名 map_world 里的 world 是改名前的叫法；重定位时这个系叫 uav_map），
  z 朝上，原点 = 起点时的雷达 IMU，yaw 不动（两种算法一样）。

用法:
  build_map [--name NAME]                          实机建图（雷达要上电），Ctrl+C 结束
  build_map --no-build                             实机只录 raw.bag，收尾后可用 --bag 重建
  build_map --bag RAW.bag [--rate R] [--name NAME] 用录好的原始包离线重建（只用 /livox/lidar、/livox/imu）
  build_map --post DIR                             只重做 DIR 的拼图 / 后处理（比如换 --voxel），不重跑 SLAM
  共同选项: --algo voxelslam|fastlio（默认 voxelslam）  --voxel 0.05（体素边长，m）  --out-root ~/test_data/mapping
  --rate R        离线回放倍速，默认 1（只要不丢消息，倍速不改变结果；Voxel-SLAM 1 倍速约占 1 个核）
  --keep-frames   保留 Voxel-SLAM 的逐帧点云 voxelslam_tmp/（默认成功后删掉，约 0.4 MB/s）
  --carve R       去人：拼图时去掉设备走过空间里（水平 R、上下 0.12 m 以内）只短暂出现的点，默认 0.25，0 关闭
                  （拿设备的人；静止物体全程都看得到，不会被去掉。见 assemble.py；FAST-LIO 那一路不做）
                  同时去掉设备静止时旁边站着、走动的人（只在静止前后出现、其余时间被激光看穿的格子）；0 也一起关掉
  实机会先等 chrony 对上时间（同 fusion.sh，最多 60 s）；--allow-unsynced-clock 检查一次后立即继续。
  录包期间同 fusion.sh 冻结板端时钟（停 chronyd，录完收拢残留再恢复），运行中联网不会跳时间
  --set NAME=VALUE  只对本次覆盖实时 FAST-LIO 的参数，可重复，例如 --set preprocess/blind=1.0 --set filter_size_surf=0.3
产出（DIR = out-root/<YYYYmmdd_HHMMSS>[_NAME]）:
  raw.bag             实机：/livox/lidar /livox/imu /tf_static /fastlio/gravity_init /Odometry
  map_world.pcd       地图系、体素降采样，字段 x y z intensity
  preview.png         俯视 + 侧视 + 轨迹
  meta.json           算法、点数、地面拟合（起点离地高度、残余倾斜）、首尾位姿差、git 版本
  voxelslam_state.txt Voxel-SLAM 位姿（--post 靠它重新拼图）；voxelslam.yaml 本次参数；voxelslam.log
  fastlio 时：scans.pcd（camera_init 系、稠密），离线另有 odom.bag（只有后三个话题）
  params.yaml / build_map.launch / roslaunch.log / rosbag.log / build_map.log
退出码: 0 地图或仅录制的原始包已存好  1 采集或建图失败  2 用法错误  3 前置检查不通过  130 中途放弃
"""

import argparse
from contextlib import ExitStack
import fcntl
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time

import numpy as np

from uav_mapping import assemble, mapio, voxelslam
from uav_mapping.capture import Capture
from uav_mapping.lidar_config import network_addresses

PKG_DIR = Path(__file__).resolve().parents[2]
WS = next(parent.parent for parent in PKG_DIR.parents if parent.name == "src")
ROS_SETUP = '/opt/ros/noetic/setup.bash'
WS_SETUP = os.path.join(WS, 'devel/setup.bash')
PCD_DIR = os.path.join(WS, 'src/localization/FAST_LIO/PCD')        # FAST-LIO 编译时写死的 ROOT_DIR/PCD
VS_CONFIG = os.path.join(PKG_DIR, 'config/voxelslam_mid360s.yaml')
VS_BIN = os.path.join(WS, 'devel/lib/voxel_slam/voxelslam')
MASTER_PORT = 11311
LOCK_FILE = '/tmp/mid360s_build_map.lock'
REC_BIN, PLAY_BIN = '/opt/ros/noetic/lib/rosbag/record', '/opt/ros/noetic/lib/rosbag/play'
RAW_TOPICS = ['/livox/lidar', '/livox/imu']
META_TOPICS = mapio.META_TOPICS
NODES = ['/laserMapping', '/gravity_bridge']
DRIVER_NODE = '/livox_lidar_publisher2'
CONFLICT_PROCS = ['livox_ros_driver2_node', 'fastlio_mapping', 'gravity_bridge_node']
SOFT_LIMIT = 300.0       # 建图超过 5 min 提醒收尾
STILL_AFTER_INIT = 3.0   # 收到第一帧里程计后再静止这么久，保证 raw.bag 开头有静止段（离线重建要靠它初始化）
STOP_TIMEOUT = 60.0      # 等 roslaunch 收尾的上限；FAST-LIO 退出时才写 scans.pcd
MIN_FREE_GB = 5.0
MIN_LIDAR_MSGS = 50      # 原始包里雷达帧少于这么多（5 s）就不建图
CLOCK_SYNC_TIMEOUT = 60.0  # 等 chrony 对上（s）；开机约 30 s 完成，和 fusion.sh 一致
CLOCK_MAX_OFFSET = 0.05    # 对上之后允许的剩余偏差（s），超过说明还在大幅修正

LAUNCH = '''<launch>
  <!-- build_map 生成。和 start_mid360s_fastlio.sh 的联合 launch 相同，只多两处：
       algo=fastlio 时覆盖 mid360s.yaml 的 pcd_save（只对本次生效）；离线回放时不带驱动。
       注释里不能出现两个连写的减号，否则 roslaunch 解析失败 -->
%(head)s
  <include file="$(find fast_lio)/launch/mapping_mid360s.launch">
    <arg name="rviz" value="false"/>
  </include>
%(pcd)s%(extra)s
  <include file="$(find fastlio_gravity_bridge)/launch/gravity_bridge.launch">
    <arg name="send_to_mavros" value="false"/>
  </include>
</launch>
'''
PCD_SAVE = '''  <param name="/pcd_save/pcd_save_en" type="bool" value="true"/>
  <param name="/pcd_save/interval" type="int" value="-1"/>
'''
DRIVER = '''  <include file="$(find livox_ros_driver2)/launch_ROS1/msg_MID360s.launch">
    <arg name="rviz_enable" value="false"/>
    <arg name="rosbag_enable" value="false"/>
  </include>'''
# 离线回放不用仿真时间：FAST-LIO 只认消息时间戳，但主循环用 ros::Rate，仿真时间下回放一停 /clock 不走，
# SIGINT 后出不了循环，15 s 后被 roslaunch 改发 SIGTERM，地图就存不下来（10-18 实测）

LOG = {'f': None}
# stage：record（录包 / FAST-LIO 回放，第一次信号开始收尾）→ slam（离线 Voxel-SLAM，SIGINT/SIGTERM 放弃建图）
STOP = {'sig': None, 'stage': 'record', 'abort': False}


def say(msg):
    line = '[%s] %s' % (time.strftime('%H:%M:%S'), msg)
    try:                                   # ssh 断了以后 stdout 写不出去，不能因此中断收尾
        print(line, flush=True)
    except OSError:
        pass
    if LOG['f']:
        log = LOG['f']
        try:
            log.write(line + '\n')
            log.flush()
        except OSError:
            # 磁盘写满时也必须能发出录包、定位的退出信号，并恢复系统时钟。
            LOG['f'] = None
            try:
                log.close()
            except OSError:
                pass


def core_ip():
    """从 ros_net.sh 获取 ros0 的板内地址，接口未就绪时返回 None。"""
    probe = subprocess.run(['bash', '-c', 'source "$1" && printf "%s" "$ROS_IP"', 'ros_net',
                            os.path.join(WS, 'scripts/ros_net.sh')], stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, universal_newlines=True)
    return probe.stdout if probe.returncode == 0 else None


def ensure_ros_env(entry):
    """没套过环境就套一层 bash 重新执行入口脚本：source ROS 和本工作空间，按 start_mid360s_fastlio.sh 设 ROS_IP，本机 RViz 能看"""
    if os.environ.get('BUILD_MAP_ENV') == '1':
        return
    for f in (ROS_SETUP, WS_SETUP):
        if not os.path.isfile(f):
            print('[ERROR] 找不到 %s（工作空间没编译？）' % f)
            sys.exit(3)
    ip = core_ip() or '127.0.0.1'
    # source 前先清空位置参数，不然 --help 之类会传给 catkin 的 setup 脚本
    cmd = ('ros_setup=$1; ws_setup=$2; shift 2; ARGS=("$@"); set --; '
           'source "$ros_setup" && source "$ws_setup" && export BUILD_MAP_ENV=1 ROS_MASTER_URI=http://127.0.0.1:%d ROS_IP=%s '
           '&& unset ROS_HOSTNAME && exec python3 "$0" "${ARGS[@]}"' % (MASTER_PORT, ip))
    os.execvp('bash', ['bash', '-c', cmd, entry, ROS_SETUP, WS_SETUP] + sys.argv[1:])


def write_meta(d, meta):
    with open(os.path.join(d, 'meta.json'), 'w') as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)


# ------------------------------------------------------- FAST-LIO 后处理 ----
def post_fastlio(d, voxel, run=None):
    """scans.pcd + 包里的 uav_odom←camera_init → map_world.pcd / preview.png / meta.json；返回 meta"""
    t0 = time.time()
    meta_path = os.path.join(d, 'meta.json')
    meta = {}
    if os.path.isfile(meta_path):
        with open(meta_path) as f:
            meta = json.load(f)
    if run:
        meta['run'] = run
    meta['algo'] = 'fastlio'
    bag = next((os.path.join(d, b) for b in ('raw.bag', 'odom.bag') if os.path.isfile(os.path.join(d, b))), None)
    tf, grav, odom = mapio.read_bag(bag) if bag else (None, None, np.zeros((0, 8)))
    if bag is None:
        say('[WARN] 目录里没有 raw.bag / odom.bag，无法摆正')
    Rg = mapio.R_from_gravity(grav) if grav else None
    if tf:
        R, t, src = mapio.quat_R(*tf[0]), np.array(tf[1]), 'tf_static uav_odom->camera_init'
    elif Rg is not None:
        R, t, src = Rg, np.zeros(3), 'gravity_init（tf_static 缺失，按最小旋转推算）'
        say('[WARN] 包里没有 uav_odom→camera_init（旧包叫 world），改用 /fastlio/gravity_init 推算')
    else:
        R, t, src = np.eye(3), np.zeros(3), 'none（没摆正）'
        say('[WARN] 包里既没有 tf_static 也没有 gravity_init，map_world.pcd 没有摆正')
    meta['world_from_camera_init'] = dict(q_xyzw=mapio.R_quat(R), t=t.tolist(), source=src)
    if grav:
        meta['gravity_init'] = list(grav)
        dR = Rg.T @ R
        meta['tf_vs_gravity_deg'] = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))

    p, inten = mapio.read_pcd(os.path.join(d, 'scans.pcd'))
    pw = (p @ R.T.astype(np.float32)) + t.astype(np.float32)
    q, qi = mapio.voxel_down(pw, inten, voxel)
    mapio.write_pcd(os.path.join(d, 'map_world.pcd'), q, qi)
    fl = mapio.floor_fit(q)
    meta.update(voxel_m=voxel, points_raw=int(len(p)), points_world=int(len(q)),
                extent_world=dict(min=q.min(axis=0).tolist(), max=q.max(axis=0).tolist()), floor=fl)

    traj = np.zeros((0, 3))
    if len(odom):
        traj = odom[:, 1:4] @ R.T + t
        step = np.linalg.norm(np.diff(traj, axis=0), axis=1)

        def yaw(row):  # body 的 x 轴投到水平面上的朝向
            ax = R @ mapio.quat_R(*row[4:8])[:, 0]
            return math.atan2(ax[1], ax[0])
        dyaw = (yaw(odom[-1]) - yaw(odom[0]) + math.pi) % (2 * math.pi) - math.pi
        meta['trajectory'] = dict(n=int(len(odom)), duration_s=float(odom[-1, 0] - odom[0, 0]), path_m=float(step.sum()),
                                  start_world=traj[0].tolist(), end_world=traj[-1].tolist(),
                                  end_minus_start_m=(traj[-1] - traj[0]).tolist(),
                                  end_minus_start_dist_m=float(np.linalg.norm(traj[-1] - traj[0])),
                                  yaw_change_deg=math.degrees(dyaw))
    tr = meta.get('trajectory')
    text = ('points raw %d -> map %d (voxel %.2f m)   frame: uav_odom = start lidar IMU, z up\n' % (len(p), len(q), voxel)
            + ('trajectory %.0f s, %.1f m, end-start %.3f m / yaw %+.1f deg   ' %
               (tr['duration_s'], tr['path_m'], tr['end_minus_start_dist_m'], tr['yaw_change_deg']) if tr else '')
            + ('floor %.3f m below start, tilt %.2f deg, rms %.3f m, %d pts%s' % (fl['height_m'], fl['tilt_deg'], fl['rms_m'],
               fl['n'], '' if fl['trusted'] else ' (too few, untrusted)') if fl else 'floor not found'))
    mapio.preview(os.path.join(d, 'preview.png'), os.path.basename(os.path.normpath(d)), q, traj, fl, text)
    write_meta(d, meta)
    say('后处理 %.1f s：原始 %d 点 → 摆正降采样 %d 点（%.2f m 体素），范围 x %.1f…%.1f、y %.1f…%.1f、z %.1f…%.1f m'
        % (time.time() - t0, len(p), len(q), voxel, *[v for pair in zip(q.min(axis=0), q.max(axis=0)) for v in pair]))
    if 'tf_vs_gravity_deg' in meta:
        say('uav_odom←camera_init 来自 %s；和按重力推算的差 %.3f°' % (src, meta['tf_vs_gravity_deg']))
    if tr:
        say('轨迹 %.0f s、%.1f m；终点 − 起点 = %.3f m、yaw %+.2f°（回到起点停的话就是漂移）'
            % (tr['duration_s'], tr['path_m'], tr['end_minus_start_dist_m'], tr['yaw_change_deg']))
    say('地面：起点离地 %.3f m，残余倾斜 %.2f°，rms %.3f m（%d 点%s）' % (fl['height_m'], fl['tilt_deg'], fl['rms_m'], fl['n'],
        '' if fl['trusted'] else '，太少，不可信') if fl else '地面：没找到（起点下方没有大的水平面）')
    return meta


# -------------------------------------------------------- Voxel-SLAM ----
def slam(out, bag, a, run_info):
    """离线跑 Voxel-SLAM，再拼图；返回退出码。参数快照 voxelslam.yaml 就是本次实际加载的那份"""
    STOP['stage'] = 'slam'
    cfg = os.path.join(out, 'voxelslam.yaml')
    shutil.copy(VS_CONFIG, cfg)
    work = os.path.join(out, 'voxelslam_tmp')
    meta = dict(run=run_info, algo='voxelslam', source_bag=os.path.abspath(bag))
    t0 = time.time()
    try:
        info = voxelslam.run(bag, work, cfg, os.path.join(out, 'voxelslam.log'), rate=a.rate, say=say,
                             abort=lambda: STOP['abort'])
    except voxelslam.Aborted:
        shutil.rmtree(work, ignore_errors=True)
        say('已放弃离线建图。原始包在 %s，之后可以：rosrun uav_mapping build_map --bag %s' % (bag, bag))
        write_meta(out, dict(meta, error='aborted'))
        return 130
    except Exception as e:  # noqa: BLE001
        say('[ERROR] Voxel-SLAM 没跑完：%s' % e)
        say('原始包在 %s，中间文件留在 %s。可以重试 rosrun uav_mapping build_map --bag %s，'
            '或者加 --algo fastlio 用旧做法' % (bag, work, bag))
        write_meta(out, dict(meta, error=str(e)))
        return 1
    shutil.copy(info['state'], os.path.join(out, 'voxelslam_state.txt'))
    info.update(state='voxelslam_state.txt', total_s=round(time.time() - t0, 1))
    meta['voxelslam'] = info
    try:
        assemble.build(out, bag, os.path.join(out, 'voxelslam_state.txt'), cfg, a.voxel, meta, say=say, carve_r=a.carve)
    except Exception as e:  # noqa: BLE001  位姿已经存下了，拼图可以 --post 重做
        say('[ERROR] 拼图失败：%s（位姿已存，可以 build_map --post %s 重做）' % (e, out))
        write_meta(out, dict(meta, error=str(e)))
        return 1
    if not a.keep_frames:
        shutil.rmtree(work, ignore_errors=True)
    return 0


def post(d, voxel, carve_r=assemble.CARVE_R):
    """--post：有 Voxel-SLAM 位姿就重新拼图，否则按 FAST-LIO 的 scans.pcd 重做"""
    meta = {}
    if os.path.isfile(os.path.join(d, 'meta.json')):
        with open(os.path.join(d, 'meta.json')) as f:
            meta = json.load(f)
    state = os.path.join(d, 'voxelslam_state.txt')
    if not os.path.isfile(state):
        post_fastlio(d, voxel)
        return
    bag = os.path.join(d, 'raw.bag')
    if not os.path.isfile(bag):
        bag = meta.get('source_bag') or ''
    if not os.path.isfile(bag):
        raise RuntimeError('找不到原始包（%s 里没有 raw.bag，meta.json 里的 source_bag=%r）' % (d, bag))
    cfg = os.path.join(d, 'voxelslam.yaml')
    assemble.build(d, bag, state, cfg if os.path.isfile(cfg) else VS_CONFIG, voxel, meta, say=say, carve_r=carve_r)


# ---------------------------------------------------------------- 运行 ----
def rosnodes():
    try:
        r = subprocess.run(['rosnode', 'list'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           universal_newlines=True, timeout=8)
        return set(r.stdout.split())
    except (subprocess.TimeoutExpired, OSError):
        return set()


def git_rev():
    try:
        r = subprocess.run(['git', '-C', WS, 'rev-parse', '--short', 'HEAD'], stdout=subprocess.PIPE,
                           universal_newlines=True, timeout=5).stdout.strip()
        dirty = subprocess.run(['git', '-C', WS, 'status', '--porcelain', '-uno'], stdout=subprocess.PIPE,
                               universal_newlines=True, timeout=5).stdout.strip()
        return r + ('-dirty' if dirty else '')
    except (subprocess.TimeoutExpired, OSError):
        return ''


def clock_status():
    """(Leap status, |System time 偏差| s)；chronyc 不可用返回 None"""
    try:
        out = subprocess.run(['chronyc', '-n', 'tracking'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             universal_newlines=True, timeout=3).stdout
    except (subprocess.TimeoutExpired, OSError):
        return None
    leap = off = None
    for line in out.splitlines():
        k, _, v = line.partition(':')
        if k.strip() == 'Leap status':
            leap = v.strip()
        elif k.strip() == 'System time' and v.split():
            off = abs(float(v.split()[0]))
    return (leap, off) if leap is not None and off is not None else None


def wait_clock(allow):
    """雷达/IMU 用板端系统时间打戳（没跑 PTP）：建图中 chrony 一跳，FAST-LIO 出错、桥接 fatal、录的包时间也乱。
    板端 RTC 掉电不保持，开机约 30 s 才跳到正确时间（10-18 这次 +3748 s），所以先等它对上"""
    t0, why, said = time.monotonic(), '', False
    while True:
        st = clock_status()
        if st is None:
            why = 'chronyc 不可用'
        elif st[0] == 'Not synchronised':
            why = 'chrony 还没同步上时间源'
        elif st[1] < CLOCK_MAX_OFFSET:
            print('[OK] 板端时间已由 chrony 对上（剩余偏差 %.6f s）' % st[1], flush=True)
            return True
        else:
            why = 'chrony 已同步，但剩余偏差 %.3f s，还在修正' % st[1]
        if allow or time.monotonic() - t0 >= CLOCK_SYNC_TIMEOUT:
            break
        if not said:
            said = True
            print('板端时间还没对上（%s），最多等 %.0f s……' % (why, CLOCK_SYNC_TIMEOUT), flush=True)
        time.sleep(2)
    if allow:
        print('[WARN] 板端时间没对上（%s），按 --allow-unsynced-clock 跳过等待。录包期间暂停 chronyd，'
              '但包的绝对时间可能不准' % why)
        return True
    print('[ERROR] 板端时间没对上（%s）。确认外网后重试；确定没外网也要建图，加 --allow-unsynced-clock' % why)
    return False


# 实机录包期间冻结板端时钟，同 scripts/clock_guard.sh：持锁并停掉 chronyd，录完收拢残留、全退了再启动 chronyd。
# 录包起的进程打上环境变量标记（roslaunch 用 setsid 起节点、不传 fd，被强杀时节点成孤儿，靠标记找回）；
# MID360S_CLOCK_FROZEN=1 也让 chrony 的防启动检查（/usr/local/sbin/mid360s-chrony-guard）认得出孤儿。
CLOCK_FREEZE_LOCK = '/run/mid360s/clock_freeze.lock'
RUN_TAG = 'MID360S_RUN=mid360s-%d-%d:build_map' % (os.getpid(), int(time.time()))


def chrony_active():
    return subprocess.run(['systemctl', 'is-active', '--quiet', 'chrony.service']).returncode == 0


def clock_freeze():
    """返回持锁的文件对象；冻结不了返回 None"""
    f = None
    try:
        f = open(CLOCK_FREEZE_LOCK, 'a')
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
        if f is not None:
            f.close()
        say('[ERROR] 冻结不了板端时钟（%s）：另一个定位核心实例在跑？' % e)
        return None
    stopped = False
    try:
        stopped = subprocess.run(['sudo', '-n', '/usr/bin/systemctl', 'stop', 'chrony.service'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
        if not stopped or chrony_active():
            f.close()
            say('[ERROR] 停不掉 chronyd（/etc/sudoers.d/mid360s-chrony 没装？），录包中可能跳时间，不启动')
            return None
        say('已停 chronyd：录包期间系统时钟不跳、不调速，录完恢复对时')
        return f
    except BaseException:
        # 尚未向 record 交付锁，调用方的 finally 无法覆盖此时的异常。
        if stopped and not f.closed:
            clock_release(f)
        else:
            f.close()
        raise


def tagged_env():
    k, _, v = RUN_TAG.partition('=')
    return dict(os.environ, **{k: v, 'MID360S_CLOCK_FROZEN': '1'})


def tagged_pids():
    want, pids = RUN_TAG.encode(), []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                with open('/proc/%s/environ' % d, 'rb') as f:
                    if want in f.read().split(b'\0'):
                        pids.append(int(d))
            except OSError:
                pass
    return pids


def clock_release(f):
    """收拢孤儿（SIGINT 10 s → SIGTERM 5 s），全退了再放锁、启动 chronyd"""
    for sig, limit in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0)):
        left = tagged_pids()
        if not left:
            break
        say('[WARN] 录包进程还有残留 %s，%s 收拢' % (left, sig.name))
        for p in left:
            try:
                os.kill(p, sig)
            except OSError:
                pass
        t0 = time.time()
        while tagged_pids() and time.time() - t0 < limit:
            time.sleep(0.5)
    f.close()
    left = tagged_pids()
    if left:
        say('[WARN] 仍有残留进程 %s，chronyd 保持停止；处理掉后执行 sudo systemctl start chrony' % left)
    elif subprocess.run(['sudo', '-n', '/usr/bin/systemctl', 'start', 'chrony.service'], stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL).returncode == 0 and chrony_active():
        say('chronyd 已恢复（时间若有大偏差在此时一次校正）')
        return True
    else:
        say('[WARN] chronyd 没起来，执行 sudo systemctl start chrony')
    return False


def _lidar_problem():
    host, lidar = network_addresses(WS)
    addr = subprocess.run(['ip', '-4', 'addr'], stdout=subprocess.PIPE, universal_newlines=True).stdout
    if 'inet %s/' % host not in addr:
        return '板端没有雷达网口地址 %s（enP3p49s0 DOWN / 网线没插）' % host
    if subprocess.run(['ping', '-c', '1', '-W', '2', lidar], stdout=subprocess.DEVNULL).returncode:
        return '雷达 %s ping 不通（没上电？）' % lidar
    return None


def _conflicts(*, require_check=False):
    for n in CONFLICT_PROCS:
        rc = subprocess.run(['pgrep', '-f', n], stdout=subprocess.DEVNULL).returncode
        if rc == 0:
            yield '已有 %s 进程在跑' % n
        elif require_check and rc != 1:
            yield '无法查询 %s 进程' % n


def preflight(a):
    bad = []
    if a.bag:
        import rosbag
        try:
            with rosbag.Bag(a.bag) as b:
                info = b.get_type_and_topic_info().topics
        except Exception as e:  # noqa: BLE001
            bad.append('读不了 %s：%s' % (a.bag, e))
            info = {}
        for t in RAW_TOPICS:
            if info and t not in info:
                bad.append('%s 里没有 %s' % (a.bag, t))
        if '/livox/lidar' in info and info['/livox/lidar'].msg_type != 'livox_ros_driver2/CustomMsg':
            bad.append('/livox/lidar 是 %s，这里要 livox_ros_driver2/CustomMsg' % info['/livox/lidar'].msg_type)
        elif '/livox/lidar' in info and info['/livox/lidar'].message_count < MIN_LIDAR_MSGS:
            bad.append('%s 里只有 %d 帧雷达' % (a.bag, info['/livox/lidar'].message_count))
    else:
        try:
            reason = _lidar_problem()
            if reason:
                bad.append(reason)
        except (OSError, ValueError) as error:
            bad.append(str(error))
    # 离线 Voxel-SLAM 用自己的 master（127.0.0.1 空闲端口），不和在跑的链路冲突。其余情况用 11311 上开机常驻的
    # master（scripts/resident/，上面还常驻着 MAVROS），不再要求没有 master，只拦真正冲突的链路进程
    if not (a.bag and a.algo == 'voxelslam'):
        bad.extend(_conflicts())
    if a.algo == 'voxelslam' and not a.no_build:
        if not os.path.isfile(VS_BIN):
            bad.append('没有 %s（工作空间没编译 voxel_slam？跑 scripts/build.sh）' % VS_BIN)
        if not os.path.isfile(VS_CONFIG):
            bad.append('没有 Voxel-SLAM 参数 %s' % VS_CONFIG)
    os.makedirs(a.out_root, exist_ok=True)
    free = shutil.disk_usage(a.out_root).free / 1e9
    if free < MIN_FREE_GB:
        bad.append('%s 只剩 %.1f GB' % (a.out_root, free))
    return bad


def _output_root(out_root):
    return Path(out_root or '~/test_data/mapping').expanduser().absolute()


def monitor_preflight(out_root=None):
    """只读探测手持录包条件。不创建目录、不启动 ROS、不切换时钟或锁定设备。"""
    messages = []
    try:
        lidar = not _lidar_problem()
        if not lidar:
            messages.append('雷达网口或连接异常，请检查上电和网线')
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        lidar = False
        messages.append('无法检查雷达，请核对 MID-360S 配置和网络工具')
    free = None
    storage = False
    try:
        path = _output_root(out_root)
        while not path.exists() and path != path.parent:
            path = path.parent
        free = shutil.disk_usage(path).free
        if not path.is_dir() or not os.access(path, os.W_OK | os.X_OK):
            messages.append('采集目录不可写')
        elif free < MIN_FREE_GB * 1e9:
            messages.append('磁盘剩余 %.1f GB，手持采集至少需要 %.1f GB' % (free / 1e9, MIN_FREE_GB))
        else:
            storage = True
    except OSError:
        messages.append('无法读取采集目录的可用空间')
    busy = []
    if not all(os.access(f, os.R_OK) for f in (ROS_SETUP, WS_SETUP)) or not os.access(REC_BIN, os.X_OK):
        busy.append('ROS Noetic、工作空间或 rosbag 录制程序未就绪')
    try:
        if not core_ip():
            busy.append('板端 ROS 网口未就绪')
        with socket.create_connection(('127.0.0.1', MASTER_PORT), timeout=1):
            pass
    except OSError:
        busy.append('板端 ROS Master 未就绪')
    try:
        busy.extend(_conflicts(require_check=True))
    except OSError:
        busy.append('无法核对定位进程')
    for lock, label in ((LOCK_FILE, '建图'), (CLOCK_FREEZE_LOCK, '定位时钟')):
        try:
            with open(lock, 'rb') as f:
                fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except FileNotFoundError:
            if not os.access(os.path.dirname(lock), os.W_OK | os.X_OK):
                busy.append('%s锁目录不可用' % label)
        except OSError:
            busy.append('%s锁已占用或不可访问' % label)
    messages.extend(busy)
    return dict(lidar=lidar, storage=storage, available=not busy, freeBytes=free,
                message='，'.join(messages) or '雷达、存储和采集环境可用')


def monitor_capture(name, update, *, out_root=None, stop_requested=None):
    """供已加载板端环境的独立工作进程调用，只录原始包，沿用手持入口的时钟与锁。"""
    if not name or not name.isascii() or not all(c.isalnum() or c in '-_' for c in name):
        raise ValueError('采集目录后缀无效')
    capture = Capture(update, stop_requested)
    a = argparse.Namespace(name=name, bag=None, algo='voxelslam', no_build=True, rate=1., sets=[],
                           out_root=str(_output_root(out_root)), monitor=capture)
    handlers = ExitStack()
    try:
        # 独立 worker 不经过 CLI main。掉线不结束采集，显式终止仅置位，沿原流程收尾一次。
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous = signal.signal(sig, signal.SIG_IGN if sig == signal.SIGHUP else capture.terminate)
            handlers.callback(signal.signal, sig, previous)
        capture.emit('checking', '正在核对手持采集条件')
        check = monitor_preflight(a.out_root)
        if not all(check[key] for key in ('lidar', 'storage', 'available')):
            capture.emit('failed', check['message'])
            return 3
        with open(LOCK_FILE, 'a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                capture.emit('failed', '已有建图进程占用，未启动采集')
                return 3
            wait_clock(True)
            if capture.stopping():
                capture.emit('failed', '启动前已收到停止请求，未录制')
                return 1
            return run(a)
    except Exception as exc:
        say('[ERROR] 手持采集未完成：%s' % exc)
        capture.emit('failed', '手持采集或保存异常，请核对板端日志及文件')
        return 1
    finally:
        handlers.close()
        if LOG['f']:
            LOG['f'].close()
            LOG['f'] = None


def check_override(launch):
    """确认生成的 launch 里 pcd_save_en 最终是 true（roslaunch 解析，不启动任何节点）"""
    import yaml
    r = subprocess.run(['roslaunch', '--dump-params', launch], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       universal_newlines=True, timeout=30)
    try:
        params = yaml.safe_load(r.stdout) or {}
    except yaml.YAMLError:
        params = {}
    return params.get('/pcd_save/pcd_save_en') is True, r.stdout[-500:]


def stop_proc(p, name, timeout):
    """先 SIGINT（每 5 s 补一次），超时再 SIGTERM / SIGKILL；返回退出码"""
    if p is None or p.poll() is not None:
        return None if p is None else p.returncode
    say('SIGINT -> %s（pid %d）' % (name, p.pid))
    t0, last = time.time(), 0.0
    while p.poll() is None and time.time() - t0 < timeout:
        if time.time() - last >= 5.0:
            p.send_signal(signal.SIGINT)
            last = time.time()
        time.sleep(0.2)
    if p.poll() is None:
        say('[WARN] %s %.0f s 内没退出，SIGTERM' % (name, timeout))
        p.terminate()
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            say('[WARN] %s 还在，SIGKILL' % name)
            p.kill()
            p.wait()
    return p.returncode


class Odo:
    """订阅 /Odometry：判断 FAST-LIO 初始化完成、打印离起点多远"""

    def __init__(self):
        import rospy
        from nav_msgs.msg import Odometry
        self.first = self.last = self.prev = None
        self.t_first, self.path = None, 0.0
        rospy.init_node('build_map_monitor', anonymous=True, disable_signals=True)
        self.sub = rospy.Subscriber('/Odometry', Odometry, self.cb, queue_size=5)

    def cb(self, m):
        p = m.pose.pose.position
        v = np.array([p.x, p.y, p.z])
        if self.first is None:
            self.first, self.t_first, self.prev = v, time.time(), v
        if np.linalg.norm(v - self.prev) > 0.05:
            self.path += float(np.linalg.norm(v - self.prev))
            self.prev = v
        self.last = v

    def status(self):
        return '离起点 %.2f m，已走 %.1f m' % (float(np.linalg.norm(self.last - self.first)), self.path)


def record(a, out, launch, run_info):
    """起 roslaunch（实机：驱动 + FAST-LIO + 重力桥；fastlio 离线：不带驱动并回放包）并录包，
    等 Ctrl+C / 回放结束 / 出错，再按顺序收尾：先停回放和录包，再停 roslaunch。实机录包期间冻结板端时钟"""
    monitor = getattr(a, 'monitor', None)

    def stopping():
        return monitor.stopping() if monitor else STOP['sig'] is not None

    def failed(reason):
        if monitor:
            monitor.problem(reason)
        return False

    clock = None
    if monitor:
        monitor.emit('initializing', '正在启动雷达和定位，请保持静止')
        if stopping():
            return failed('启动前收到停止请求，未录制')
    if not a.bag:
        clock = clock_freeze()
        if clock is None:
            return failed('无法冻结板端时钟，未启动录制')
    rl = rec = play = odo = rl_log = bag_log = None
    try:
        env = tagged_env() if clock else None
        rl_log = open(os.path.join(out, 'roslaunch.log'), 'w')
        bag_log = open(os.path.join(out, 'rosbag.log'), 'w')
        rl = subprocess.Popen(['roslaunch', '--screen', '--required', launch], stdout=rl_log, stderr=subprocess.STDOUT,
                              stdin=subprocess.DEVNULL, start_new_session=True, env=env,
                              pass_fds=(clock.fileno(),) if clock else ())
        need = NODES + ([] if a.bag else [DRIVER_NODE])
        t_end = time.time() + 40
        while not stopping() and rl.poll() is None and time.time() < t_end:
            if not set(need) - rosnodes():
                break
            time.sleep(1.0)
        if monitor and stopping():
            return failed('节点初始化期间收到停止请求，未录制')
        miss = set(need) - rosnodes()
        if stopping() or rl.poll() is not None or miss:
            say('[ERROR] 节点没起全（缺 %s，roslaunch %s），看 %s' % (' '.join(sorted(miss)) or '无',
                '已退出' if rl.poll() is not None else '在运行', os.path.join(out, 'roslaunch.log')))
            return failed('雷达或定位节点启动异常')
        dump = subprocess.run(['rosparam', 'dump', os.path.join(out, 'params.yaml')], timeout=15)
        if monitor and dump.returncode:
            return failed('无法保存采集参数，未启动录制')
        if monitor and stopping():
            return failed('初始化期间收到停止请求，未录制')
        if a.algo == 'fastlio':
            got = subprocess.run(['rosparam', 'get', '/pcd_save/pcd_save_en'], stdout=subprocess.PIPE,
                                 universal_newlines=True, timeout=10).stdout.strip()
            if got != 'true':
                say('[ERROR] 运行时 /pcd_save/pcd_save_en = %r，地图不会保存，停止' % got)
                return False
        topics = META_TOPICS if a.bag else RAW_TOPICS + META_TOPICS
        rec = subprocess.Popen([REC_BIN, '-O', os.path.join(out, 'odom.bag' if a.bag else 'raw.bag')] + topics,
                               stdout=bag_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                               env=env)
        if monitor:
            monitor.begin()
        odo = Odo()
        time.sleep(1.5)  # 等录包节点连上话题
        if a.bag:
            play = subprocess.Popen([PLAY_BIN, '-q', '-d', '2', '-r', str(a.rate), a.bag, '--topics'] + RAW_TOPICS,
                                    stdout=bag_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
            say('开始回放 %s（%.1f 倍速）；放完自动收尾，Ctrl+C 提前结束' % (a.bag, a.rate))
        else:
            say('节点已起来，正在录包。请保持静止，等 FAST-LIO 初始化……')
        t_nodes, ready, warned, t_last, t_ready = time.time(), False, set(), 0.0, None
        while not stopping():
            if rl.poll() is not None:
                say('[ERROR] roslaunch 自己退出了（%s），看 roslaunch.log' % rl.returncode)
                return failed('雷达或定位节点提前退出')
            if rec.poll() is not None:
                say('[ERROR] 录包进程退出了（%s），看 rosbag.log；停止建图' % rec.returncode)
                return failed('录包进程提前退出')
            if play is not None and play.poll() is not None:
                say('回放结束，3 s 后收尾')
                time.sleep(3.0)
                break
            now = time.time()
            if odo.first is None:
                if now - t_nodes > 20 and 'noodom' not in warned:
                    warned.add('noodom')
                    say('[WARN] 20 s 了还没有 /Odometry：雷达没数据，或者 IMU 一直没初始化完')
                if now - t_nodes > 90:
                    say('[ERROR] 90 s 没有 /Odometry，停止')
                    return failed('等待里程计超时')
            elif not ready and (a.bag or now - odo.t_first >= STILL_AFTER_INIT):
                ready, t_ready = True, now
                if not a.bag:
                    say('初始化完成，可以开始走了。慢慢走、别猛转，低处也扫到；最后回到起点再按 Ctrl+C')
            if ready and now - t_last >= 10.0:
                t_last = now
                say('[%4.0f s] %s' % (now - t_ready, odo.status()))
                if not a.bag and now - t_ready > SOFT_LIMIT and 'soft' not in warned:
                    warned.add('soft')
                    say('[WARN] 已经超过 %.0f min，建议回到起点收尾（%s）' % (SOFT_LIMIT / 60,
                        'scans.pcd 是一次写出，点越多停得越慢' if a.algo == 'fastlio' else '离线建图耗时约等于录制时长'))
            if monitor:
                monitor.tick(odo, ready, warned, SOFT_LIMIT)
            time.sleep(0.5)
        if monitor:
            if rl.poll() is not None or rec.poll() is not None:
                return failed('收尾请求前采集进程已退出')
            if not ready:
                return failed('初始化完成前已停止')
        return True
    finally:
        def stop_monitor():
            import rospy
            odo.sub.unregister()
            rospy.signal_shutdown('build_map 收尾')

        def finish(proc, name, timeout, key):
            rc = stop_proc(proc, name, timeout)
            run_info[key] = rc
            if monitor and proc is not None and rc != 0:
                monitor.problem('%s 收尾异常（退出码 %s）' % (name, rc))

        def restore():
            if not clock_release(clock) and monitor:
                monitor.problem('采集进程或板端时钟未正常恢复')

        # 即使记录状态或停止某一进程失败，也要继续按顺序退出其余进程并恢复时钟。
        with ExitStack() as cleanup:
            if rl_log:
                cleanup.callback(rl_log.close)
            if bag_log:
                cleanup.callback(bag_log.close)
            if clock is not None:
                cleanup.callback(restore)
            cleanup.callback(finish, rl, 'roslaunch', STOP_TIMEOUT, 'roslaunch_rc')
            if odo is not None:
                cleanup.callback(stop_monitor)
            cleanup.callback(finish, rec, 'rosbag record', 20, 'rosbag_rc')
            cleanup.callback(stop_proc, play, 'rosbag play', 10)
            if monitor:
                monitor.emit('stopping', '正在关闭录包和定位，恢复板端时钟，请勿断电')
            say('收尾：先停录包，再停 FAST-LIO%s' % ('（它退出时写 scans.pcd）' if a.algo == 'fastlio' else ''))
        run_info.update(end=time.strftime('%F %T'), stop=('signal %d' % STOP['sig']) if STOP['sig'] else 'auto')
        if monitor and stopping():
            run_info['stop'] = monitor.stop_signal or 'monitor'
        for fn in ('raw.bag.active', 'odom.bag.active'):
            if os.path.exists(os.path.join(out, fn)):
                say('[WARN] %s 没收尾，可以 rosbag reindex 试试' % fn)


def run(a):
    stamp = time.strftime('%Y%m%d_%H%M%S')
    name = a.name or ('bag_' + os.path.splitext(os.path.basename(a.bag))[0] if a.bag else '')
    out = os.path.join(a.out_root, stamp + ('_' + name if name else ''))
    os.makedirs(out)
    monitor = getattr(a, 'monitor', None)
    if monitor:
        monitor.emit('checking', '已创建本次采集目录，正在保存配置', directory=os.path.abspath(out))
        if os.path.isfile(VS_CONFIG):
            shutil.copyfile(VS_CONFIG, os.path.join(out, 'voxelslam.yaml'))
    LOG['f'] = open(os.path.join(out, 'build_map.log'), 'a')
    say('输出目录 %s（%s）' % (out, 'Voxel-SLAM' if a.algo == 'voxelslam' else 'FAST-LIO'))
    run_info = dict(mode='bag' if a.bag else 'live', algo=a.algo, source_bag=os.path.abspath(a.bag) if a.bag else None,
                    rate=a.rate if a.bag or a.algo == 'voxelslam' else None, start=time.strftime('%F %T'), git=git_rev(),
                    host=socket.gethostname(), chrony=clock_status(), fastlio_set=dict(a.sets))
    if a.bag and a.algo == 'voxelslam':
        code = slam(out, a.bag, a, run_info)
        os.sync()
        say('已 sync。%s' % ('完成：' + out if code == 0 else '没完成，看 ' + out))
        return code

    launch = os.path.join(out, 'build_map.launch')
    with open(launch, 'w') as f:
        f.write(LAUNCH % {'head': '' if a.bag else DRIVER, 'pcd': PCD_SAVE if a.algo == 'fastlio' else '',
                          'extra': ''.join('  <param name="/%s" value="%s"/>\n' % kv for kv in a.sets)})
    if a.algo == 'fastlio':
        ok, dump = check_override(launch)
        if not ok:
            say('[ERROR] 生成的 launch 里 pcd_save_en 没被覆盖成 true，不启动。roslaunch --dump-params 输出末尾：\n' + dump)
            return 3
        for fn in sorted(os.listdir(PCD_DIR)):
            if fn.startswith('scans') and fn.endswith('.pcd'):  # 上次手动开 pcd_save 留下的，挪走免得和本次混
                src = os.path.join(PCD_DIR, fn)
                dst = os.path.join(a.out_root, 'leftover_%s_%s' % (time.strftime('%Y%m%d_%H%M%S', time.localtime(os.path.getmtime(src))), fn))
                shutil.move(src, dst)
                say('[WARN] %s 里有旧的 %s，已挪到 %s' % (PCD_DIR, fn, dst))

    t_start = time.time()
    try:
        recorded = record(a, out, launch, run_info)
    except Exception as e:  # noqa: BLE001  录包阶段意外出错：进程已在 record 里收尾，已经录下的照样处理
        say('[ERROR] 录包阶段出错：%s' % e)
        recorded = False
    if monitor:
        monitor.emit('stopping', '正在检查原始包并同步文件，请勿断电')
        phase, message = monitor.audit(out, recorded, MIN_LIDAR_MSGS)
        write_meta(out, dict(run=run_info, algo=a.algo, recorded_only=phase == 'saved',
                             source_bag=os.path.abspath(os.path.join(out, 'raw.bag')),
                             capture_status=phase, capture_message=message,
                             lidar_msgs=monitor.state['lidarCount'], imu_msgs=monitor.state['imuCount'],
                             bag_bytes=monitor.state['bytes'], duration_s=monitor.state['elapsedS']))
        say(message)
        os.sync()
        monitor.emit(phase, message)
        return 0 if phase == 'saved' else 1
    code = 1
    if a.algo == 'fastlio':
        src = os.path.join(PCD_DIR, 'scans.pcd')
        if os.path.isfile(src) and os.path.getmtime(src) >= t_start:
            shutil.move(src, os.path.join(out, 'scans.pcd'))
            say('scans.pcd %.0f MB 已挪进输出目录' % (os.path.getsize(os.path.join(out, 'scans.pcd')) / 1e6))
            try:
                post_fastlio(out, a.voxel, run_info)
                code = 0
            except Exception as e:  # noqa: BLE001  后处理失败不影响已经存下的原始地图，可以 --post 重做
                say('[ERROR] 后处理失败：%s（scans.pcd 和包都在，可以 build_map --post %s 重做）' % (e, out))
        else:
            say('[ERROR] 没有拿到本次的 scans.pcd（FAST-LIO 没正常退出，或者没收到点）')
            write_meta(out, {'run': run_info, 'algo': 'fastlio'})
    else:
        raw = os.path.join(out, 'raw.bag')
        n = 0
        if os.path.isfile(raw):
            import rosbag
            try:
                with rosbag.Bag(raw) as b:
                    n = b.get_message_count('/livox/lidar')
            except Exception as e:  # noqa: BLE001
                say('[ERROR] raw.bag 读不了：%s' % e)
        if n < MIN_LIDAR_MSGS:
            say('[ERROR] raw.bag %s，不建图' % ('只有 %d 帧雷达' % n if os.path.isfile(raw) else '没录下来（或者没收尾）'))
            write_meta(out, {'run': run_info, 'algo': 'voxelslam'})
        elif a.no_build:
            write_meta(out, dict(run=run_info, algo=a.algo, source_bag=os.path.abspath(raw),
                                 recorded_only=True, lidar_msgs=n))
            if not recorded:
                say('[WARN] 录包阶段异常，已保留可读的原始包（%d 帧雷达）' % n)
            say('已跳过离线建图（--no-build）。原始包在 %s，之后可以运行 rosrun uav_mapping build_map --bag %s'
                % (raw, shlex.quote(os.path.abspath(raw))))
            code = 0
        else:
            if not recorded:
                say('[WARN] 录包阶段不正常，仍然用已录下的 raw.bag（%d 帧雷达）建图' % n)
            os.sync()   # 先把原始包落盘，离线建图要好几分钟，期间掉电也不丢包
            code = slam(out, raw, a, run_info)
    os.sync()
    say('已 sync。%s' % ('完成：' + out if code == 0 else '没完成，看 ' + out))
    return code


def main(entry):
    """entry：入口脚本的路径（ensure_ros_env 用它重新执行）"""
    ensure_ros_env(entry)
    p = argparse.ArgumentParser(prog='build_map', description=__doc__.splitlines()[0])
    g = p.add_mutually_exclusive_group()
    g.add_argument('--bag', help='用录好的原始包离线重建')
    g.add_argument('--post', metavar='DIR', help='只重做 DIR 的拼图 / 后处理')
    p.add_argument('--no-build', action='store_true', help='实机只录 raw.bag 并落盘，跳过离线建图')
    p.add_argument('--algo', choices=['voxelslam', 'fastlio'], default='voxelslam', help='建图算法，默认 voxelslam')
    p.add_argument('--rate', type=float, default=1.0, help='离线回放倍速，默认 1')
    p.add_argument('--name', default='', help='输出目录名后缀')
    p.add_argument('--voxel', type=float, default=0.05)
    p.add_argument('--out-root', default=os.path.expanduser('~/test_data/mapping'))
    p.add_argument('--keep-frames', action='store_true', help='保留 Voxel-SLAM 的逐帧点云')
    p.add_argument('--carve', type=float, default=assemble.CARVE_R, metavar='R',
                   help='去人：去掉设备走过空间里（水平 R m 以内）只短暂出现的点和设备静止时旁边的人，默认 %(default)s，0 都关闭')
    p.add_argument('--allow-unsynced-clock', action='store_true', help='实机检查一次 chrony，未对时也立即继续')
    p.add_argument('--set', action='append', default=[], metavar='NAME=VALUE', help='只对本次覆盖实时 FAST-LIO 参数，可重复')
    a = p.parse_args()
    if a.no_build and (a.bag is not None or a.post is not None or a.algo != 'voxelslam'):
        print('--no-build 仅适用于默认 Voxel-SLAM 实机建图，不能与 --bag、--post 或 --algo fastlio 同用')
        return 2
    a.sets = []
    for kv in a.set:
        k, sep, v = kv.partition('=')
        if not sep or not k.strip('/ ') or not v.strip():
            print('--set 要写成 NAME=VALUE：%r' % kv)
            return 2
        a.sets.append((k.strip('/ '), v.strip()))
    if a.sets and a.bag and a.algo == 'voxelslam':
        print('--set 只改 FAST-LIO 参数，离线 Voxel-SLAM 用不到')
        return 2
    if a.post:
        LOG['f'] = open(os.path.join(a.post, 'build_map.log'), 'a')
        say('重做后处理 %s' % a.post)
        try:
            post(a.post, a.voxel, a.carve)
        except Exception as e:  # noqa: BLE001
            say('[ERROR] %s' % e)
            return 1
        os.sync()
        return 0
    if a.bag and not os.path.isfile(a.bag):
        print('找不到 %s' % a.bag)
        return 2
    lock = open(LOCK_FILE, 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('[ERROR] 已有 build_map 在跑（%s 被占用）' % LOCK_FILE)
        return 3
    if not a.bag and not wait_clock(a.allow_unsynced_clock):
        return 3
    bad = preflight(a)
    if bad:
        for b in bad:
            print('[ERROR] ' + b)
        return 3
    if a.bag and a.algo == 'voxelslam':
        STOP['stage'] = 'slam'

    def on_sig(sig, _frm):
        nm = signal.Signals(sig).name
        if STOP['stage'] == 'slam':   # 离线 Voxel-SLAM：SIGINT/SIGTERM 放弃；SIGHUP（ssh 断开）照样跑完
            if sig != signal.SIGHUP and not STOP['abort']:
                STOP['abort'] = True
                say('收到 %s，放弃离线建图（原始包保留），正在停 Voxel-SLAM……' % nm)
            return
        if STOP['sig'] is None:
            STOP['sig'] = sig
            if a.no_build:
                say('收到 %s，正在停止录包和 FAST-LIO，检查并保存 raw.bag' % nm)
            elif a.algo == 'fastlio':
                say('收到 %s，开始收尾，请等它跑完（存图 + 后处理约 10–60 s）' % nm)
            else:
                say('收到 %s，开始收尾：先停录包和 FAST-LIO，再离线跑 Voxel-SLAM（约等于录制时长）；'
                    '离线建图时再按 Ctrl+C 就放弃建图、只留 raw.bag' % nm)
        else:
            say('收尾进行中，不要再按')
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):  # ssh 断开（SIGHUP）也按正常收尾存图
        signal.signal(s, on_sig)
    return run(a)
