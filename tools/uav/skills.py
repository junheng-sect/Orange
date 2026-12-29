"""单趟任务可组合动作。业务顺序、录包时机和地图由调用方决定。"""
from contextlib import contextmanager
from dataclasses import dataclass
import math
import time
from typing import Callable

if __package__:
    from .trip_progress import report
else:
    from trip_progress import report


@dataclass(frozen=True)
class RoofBinding:
    offset: tuple  # 起飞参考点相对车体系的完整 XYZ，随动和返顶共用
    yaw_offset_deg: float


@dataclass
class MissionContext:
    uav: object
    ugv: object = None
    winch: object = None
    scanner: object = None
    feedback: Callable = report
    cancelled: Callable = lambda: False
    base_winch: bool = False
    before_action: Callable = lambda: None

    def check_cancel(self):
        if self.cancelled():
            raise InterruptedError('任务已取消')

    def permit(self):
        self.check_cancel()
        self.before_action()

    def __post_init__(self):
        self.uav.feedback = self.feedback
        self.uav.check_cancel = self.check_cancel
        if self.scanner is not None:
            self.scanner.feedback = self.feedback
            self.scanner.check_cancel = self.check_cancel


class PilotTakeover(RuntimeError):
    """车机自动任务已中止，已在运行的 AUTO 交由底座监护。"""


@contextmanager
def mission_guard(ctx):
    """异常先停车、停止机端任务。托管绞盘只由底座收尾。"""
    try:
        yield
    except BaseException:
        for obj in (ctx.ugv, ctx.uav):
            if obj is not None:
                try:
                    obj.stop()
                except Exception as exc:
                    print(f'停止请求失败，请现场核实 {exc}', flush=True)
        if ctx.winch is not None and not ctx.base_winch:
            try:
                ctx.winch.mode('OFF')
            except Exception as exc:
                print(f'绞盘关闭失败，请现场核实 {exc}', flush=True)
        raise


def check_ground(ctx):
    ctx.check_cancel()
    uav = ctx.uav
    if not uav.fcu.connected or uav.fcu.armed or uav.ext.landed_state != 1:
        raise RuntimeError('请保持飞控连接、着地、上锁')


def prewind(ctx):
    """复用地面预紧，等待定位可用后才允许收线。"""
    uav = ctx.uav
    ctx.check_cancel()
    uav.wait_ready()
    uav.wait(lambda: uav.fcu.connected and uav.ext.landed_state == 1)
    check_ground(ctx)
    if ctx.ugv is not None:
        ctx.ugv.check_ready()
    ctx.feedback('PREWIND', '系留线预紧，请保持上锁和 CH6 低位')
    ctx.winch.prewind(check_cancel=ctx.check_cancel)
    if not ctx.base_winch:
        ctx.winch.mode('OFF')
    check_ground(ctx)


def home_ugv(ctx, home_pose, *, approach=None):
    check_ground(ctx)
    if approach is not None:
        approach(ctx.ugv, ctx.check_cancel, ctx.feedback)
        check_ground(ctx)
        return ctx.ugv.loc_score
    ctx.feedback('HOME', '载机归位首站')
    ctx.ugv.send_goal(*home_pose)
    deadline = time.monotonic()+90  # 沿用原归位等待时间
    while not ctx.ugv.wait_arrived(.1):
        check_ground(ctx)
        if ctx.ugv._closed or time.monotonic() > deadline:
            raise RuntimeError('已取消载机归位')
    check_ground(ctx)
    return ctx.ugv.loc_score


def takeoff_from_ugv(ctx, height, hover_s=3., *, prompt='请保持 CH6 高位录包，在 POSCTL 人工解锁',
                     before_bind=None, before_arm=None):
    """高度可传入实时计算函数，在人工解锁倒计时后重新换算。"""
    uav = ctx.uav
    check_ground(ctx)
    uav.wait_ready()
    uav.wait_follow_ready()
    check_ground(ctx)
    if before_bind:
        ctx.permit()
        before_bind()
        check_ground(ctx)
    offset, angle = uav.measure_roof_offset()
    roof = RoofBinding(tuple(offset), angle)
    ctx.ugv.check_ready()
    if before_arm:
        before_arm(roof)
    ctx.permit()
    uav.wait_arm(prompt=prompt)
    ctx.permit()
    uav.takeoff(height() if callable(height) else height)
    uav.hover(hover_s)
    ctx.check_cancel()
    if not ctx.base_winch:
        ctx.winch.mode('AUTO')
    return roof


def transfer_point(uav, roof, height, *, height_frame='uav_map', yaw_mode='ugv_relative',
                   yaw_deg=None, yaw_frame='map'):
    """返回 map 下转场起点，固定朝向或保持起飞时的相对车头航向。"""
    angle = roof.yaw_offset_deg if yaw_deg is None else yaw_deg
    point, _ = uav.roof_goal(roof.offset, height, height_frame=height_frame,
                             yaw_mode=yaw_mode, yaw_deg=angle, yaw_frame=yaw_frame)
    return point


def _near_transfer(uav, goal):
    current = uav.pose('map')
    distance = math.dist(current[:3], goal[:3])
    angle = abs((current[3]-goal[3]+180.) % 360.-180.)
    return (math.isfinite(distance) and math.isfinite(angle)
            and distance < uav.c.short_leg_m and angle <= uav.c.arrival_deg)


def follow_leg(ctx, roof, path, *, height, height_frame='uav_map', yaw_mode='ugv_relative',
               yaw_deg=None, yaw_frame='map', pause_s=1., check_ride=None, align_first=False, next_entry=None,
               aligned=None):
    uav, ugv = ctx.uav, ctx.ugv
    ctx.permit()
    options = dict(height_frame=height_frame, yaw_mode=yaw_mode, yaw_frame=yaw_frame,
                   yaw_deg=roof.yaw_offset_deg if yaw_deg is None else yaw_deg)
    goal = transfer_point(uav, roof, height, **options)
    if aligned is None:
        needs_alignment = align_first or not _near_transfer(uav, goal)
    else:
        needs_alignment = not (_near_transfer(uav, goal) and aligned(goal))
    if needs_alignment:
        uav.goto(*goal, frame='map')
    ctx.before_action()
    with uav.follow_ugv(roof.offset, height, **options) as session:
        ctx.check_cancel()
        uav.guard('FOLLOWING')
        ctx.feedback('FOLLOWING', '车顶随动', lease_id=session.lease_id)
        drive_leg(ugv, path, check_cancel=ctx.check_cancel, check_ride=check_ride,
                  keep_following=lambda: uav.guard('FOLLOWING'), pause_s=pause_s)
        if next_entry is not None:
            # 只移交本段退出时的制动状态，站位、走廊和下一点仍由 visit 独立验收。
            ctx.check_cancel()
            uav.guard('FOLLOWING')
            session.prepare_entry(ugv.roof_token, next_entry)
    return session.lease_id


def drive_leg(ugv, path, *, check_cancel, check_ride, keep_following, pause_s):
    """正式任务和空车验证共用发车、回执、停稳及中断停车逻辑。"""
    try:
        ugv.send_path(path)
        seen_moving = ugv.state == 'MOVING'
        deadline, rest = time.monotonic()+90, None
        while True:
            check_cancel()
            state = ugv.state
            if check_ride is not None:
                check_ride()  # 专用回执区分遇障和外部取消，不能把 IDLE 当到站
            elif ugv._closed or (seen_moving and state == 'IDLE'):
                raise RuntimeError('小车任务中断')
            seen_moving |= state == 'MOVING'
            keep_following()
            now = time.monotonic()
            if now > deadline:
                raise TimeoutError('小车未到站')
            if rest is not None:
                if now >= rest:
                    break
                time.sleep(1/15)
            elif ugv.wait_arrived(1/15):
                rest = time.monotonic()+pause_s
    except BaseException:
        # 先请求停车，不能等退出会话的 HOVER 回执后才停车。
        try:
            ugv.stop()
        except Exception as exc:
            print(f'停车请求失败，请现场核实 {exc}', flush=True)
        raise


def scan_station(ctx, points, *, retry=False, transfer=None):
    """本站末点用转场目标参与排序，末站读码后经最后观察点返顶。"""
    scanner = ctx.scanner
    start = len(scanner.results)
    for i, (name, point) in enumerate(points):
        ctx.check_cancel()
        ctx.uav.goto(*point)
        last = i == len(points)-1
        finish = (transfer() if transfer else point[:3]) if last else points[i+1][1][:3]
        moved = scanner.scan_here(name, point[-1], finish, retry=retry)
        if last and transfer is None and moved:
            ctx.uav.goto(*point)
    return scanner.results[start:]


def return_to_roof(ctx, roof, height, *, height_frame='uav_map', precision=False):
    ctx.permit()
    return ctx.uav.return_to_roof(roof.offset, roof.yaw_offset_deg, height,
                                  height_frame=height_frame, precision=precision)


def land_on_roof(ctx, roof, height, land_vel=.10, *, height_frame='uav_map', precision=True):
    goal = return_to_roof(ctx, roof, height, height_frame=height_frame, precision=precision)
    ctx.permit()
    ctx.uav.land(land_vel, precision=precision)
    if not ctx.base_winch:
        ctx.winch.mode('OFF')
    return goal
