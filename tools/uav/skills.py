"""单趟任务可组合动作。业务顺序、录包时机和地图由调用方决定。"""
from contextlib import contextmanager
from dataclasses import dataclass
import time
from typing import Callable

from trip_progress import report


@dataclass(frozen=True)
class RoofBinding:
    offset: tuple  # 起飞参考点相对车体系的完整 XYZ，返顶时保留 Z
    yaw_offset_deg: float


@dataclass
class MissionContext:
    uav: object
    car: object = None
    winch: object = None
    scanner: object = None
    feedback: Callable = report
    cancelled: Callable = lambda: False

    def check_cancel(self):
        if self.cancelled():
            raise InterruptedError('任务已取消')

    def __post_init__(self):
        self.uav.feedback = self.feedback
        self.uav.check_cancel = self.check_cancel
        if self.scanner is not None:
            self.scanner.feedback = self.feedback
            self.scanner.check_cancel = self.check_cancel


@contextmanager
def mission_guard(ctx):
    """只清理异常退出，不做状态判定。单项清理失败不覆盖原始异常。"""
    try:
        yield
    except BaseException:
        for obj, method, args in ((ctx.car, 'stop', ()), (ctx.uav, 'stop', ()),
                                  (ctx.winch, 'mode', ('OFF',))):
            if obj is not None:
                try:
                    getattr(obj, method)(*args)
                except Exception as exc:
                    print(f'清理失败，请现场核实 {method} {exc}', flush=True)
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
    if ctx.car is not None:
        ctx.car.check_ready()
    ctx.feedback('PREWIND', '系留线预紧，请保持上锁和 CH6 低位')
    ctx.winch.prewind(check_cancel=ctx.check_cancel)
    ctx.winch.mode('OFF')
    check_ground(ctx)


def home_car(ctx, home_pose):
    check_ground(ctx)
    ctx.feedback('HOME', '载机归位首站')
    ctx.car.send_goal(*home_pose)
    deadline = time.monotonic()+90  # 沿用原归位等待时间
    while not ctx.car.wait_arrived(.1):
        check_ground(ctx)
        if ctx.car._closed or time.monotonic() > deadline:
            raise RuntimeError('已取消载机归位')
    check_ground(ctx)
    return ctx.car.loc_score


def takeoff_from_car(ctx, height, hover_s=3., *, prompt='请保持 CH6 高位录包，在 POSCTL 人工解锁'):
    uav = ctx.uav
    check_ground(ctx)
    uav.wait_ready()
    uav.wait_follow_ready()
    check_ground(ctx)
    offset, angle = uav.measure_roof_offset()
    roof = RoofBinding(tuple(offset), angle)
    ctx.car.check_ready()
    uav.wait_arm(prompt=prompt)
    uav.takeoff(height)
    uav.hover(hover_s)
    ctx.check_cancel()
    ctx.winch.mode('AUTO')
    return roof


def transfer_point(uav, roof, height, *, height_frame='drone_map', yaw_mode='car_relative',
                   yaw_deg=None, yaw_frame='map'):
    """返回 map 下转场起点，固定朝向或保持起飞时的相对车头航向。"""
    angle = roof.yaw_offset_deg if yaw_deg is None else yaw_deg
    point, _ = uav.roof_goal(roof.offset[:2], height, height_frame=height_frame,
                             yaw_mode=yaw_mode, yaw_deg=angle, yaw_frame=yaw_frame)
    return point


def follow_leg(ctx, roof, path, *, height, height_frame='drone_map', yaw_mode='car_relative',
               yaw_deg=None, yaw_frame='map', pause_s=1.):
    uav, car = ctx.uav, ctx.car
    ctx.check_cancel()
    options = dict(height_frame=height_frame, yaw_mode=yaw_mode, yaw_frame=yaw_frame,
                   yaw_deg=roof.yaw_offset_deg if yaw_deg is None else yaw_deg)
    uav.goto(*transfer_point(uav, roof, height, **options), frame='map')
    with uav.follow_car(roof.offset[:2], height, **options) as session:
        ctx.check_cancel()
        uav.guard('FOLLOWING')
        ctx.feedback('FOLLOWING', '车顶随动', lease_id=session.lease_id)
        try:
            car.send_path(path)
            seen_moving = car.state == 'MOVING'
            deadline, rest = time.monotonic()+90, None
            while True:
                ctx.check_cancel()
                state = car.state
                if car._closed or (seen_moving and state == 'IDLE'):
                    raise RuntimeError('小车任务中断')
                seen_moving |= state == 'MOVING'
                uav.guard('FOLLOWING')
                now = time.monotonic()
                if now > deadline:
                    raise TimeoutError('小车未到站')
                if rest is not None:
                    if now >= rest:
                        break
                    time.sleep(1/15)
                elif car.wait_arrived(1/15):
                    rest = time.monotonic()+pause_s
        except BaseException:
            # 先请求停车，不能等退出会话的 HOVER 回执后才停车。
            try:
                car.stop()
            except Exception as exc:
                print(f'停车请求失败，请现场核实 {exc}', flush=True)
            raise
    return session.lease_id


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


def return_to_roof(ctx, roof, height, *, height_frame='drone_map', precision=False):
    ctx.check_cancel()
    return ctx.uav.return_to_roof(roof.offset, roof.yaw_offset_deg, height,
                                  height_frame=height_frame, precision=precision)


def land_on_roof(ctx, roof, height, land_vel=.10, *, height_frame='drone_map', precision=True):
    goal = return_to_roof(ctx, roof, height, height_frame=height_frame, precision=precision)
    ctx.check_cancel()
    ctx.uav.land(land_vel, precision=precision)
    ctx.winch.mode('OFF')
    return goal
