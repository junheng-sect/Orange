"""SSH 走廊巡检。默认只做地图和任务预检，明确 --run 才会启动底座。"""
import argparse
import os
from pathlib import Path
import sys

from tools.uav.mn_pace import EGO_BACKENDS, EGO_STAGES, OFFLINE_RELEASES, POINT_RELEASES, STAGE_PHOTOS, STAGE_ROUTES


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config/patrol.yaml'
TERMINAL = ROOT / 'tools/warehouse_monitor/mn_four.py'
SPEED = {'standard': '标准', 's2c3': 'S2/C3', 'approach': '仅首段进站提速'}
EGO = {'column': '柱状膨胀＋原先验', 'virtual': '固定窗口增量＋虚拟墙',
       'incremental': '固定窗口增量＋点云先验'}
STAGE_EGO = {'column': '柱状膨胀', 'incremental': '固定窗口增量',
             'rolling': '滚动窗口增量（串行）', 'concurrent': '滚动窗口增量＋地图并发（仅离线）'}
FIELDS = ('speed', 'timing', 'photos', 'ego')
# 路线、速度、分段计时和空中避障共同选择既有任务。拍照由终端按趟锁定。
TASKS = {
    ('D05', 'standard', False, 'column'): 'D05',
    ('D05', 's2c3', False, 'column'): 'D05S2C3',
    ('D05', 's2c3', True, 'column'): 'D05S2C3T',
    ('D05', 's2c3', True, 'incremental'): 'D05P15',
    ('D05', 's2c3', True, 'virtual'): 'D05S2C3TV',
    ('D06', 'approach', False, 'column'): 'D06',
    ('D07', 'standard', False, 'column'): 'D07',
}
ROUTES = sorted({key[0] for key in TASKS})


def resolve(route, settings):
    if (not isinstance(settings, dict) or set(settings) != set(FIELDS)
            or type(settings['timing']) is not bool or type(settings['photos']) is not bool
            or not isinstance(settings['speed'], str) or not isinstance(settings['ego'], str)):
        raise ValueError(f'{route} 配置应包含 speed、timing、photos、ego，计时和拍照须是布尔值')
    code = TASKS.get((route, settings['speed'], settings['timing'], settings['ego']))
    if (not code or (settings['photos'] and not settings['timing'])
            or (code in POINT_RELEASES and not settings['photos'])):
        raise ValueError(f'{route} 不支持这个组合，未切换到其他任务。用 ./patrol --list 查看可用组合')
    return code


def defaults():
    # 共用工程的安全 YAML 读取器，拒绝重复键。查询和接回不读取下一趟配置。
    import yaml
    from src.localization.map_manager.src.map_manager.validator import read
    try:
        profiles = read(CONFIG)
    except yaml.YAMLError as exc:
        raise ValueError(f'{CONFIG.name} 格式错误 · {exc}') from exc
    if set(profiles) != set(ROUTES):
        raise ValueError(f'{CONFIG.name} 应分别配置 {"、".join(ROUTES)}')
    for route, settings in profiles.items():
        resolve(route, settings)
    return profiles


def parse(argv):
    parser = argparse.ArgumentParser(prog='./patrol', description=__doc__, allow_abbrev=False,
        epilog='电脑端归档用 ./patrol archive --help，查看参数用 ./patrol params --help。')
    parser.add_argument('route', nargs='?', type=str.upper, choices=sorted(set(ROUTES) | set(STAGE_ROUTES.values())))
    mode = parser.add_mutually_exclusive_group()
    for option, help_text in [('preview', '只预检，不连接设备（默认）'), ('simulate', '隔离模拟'),
                              ('run', '正式启动，检查通过会自动收线，开包后会自动发车'),
                              ('list', '列出支持的组合和默认配置'), ('status', '查询当前底座'),
                              ('attach', '只接回原趟，不重新派发')]:
        mode.add_argument('--'+option, dest='action', action='store_const', const=option, help=help_text)
    parser.add_argument('--stage', choices=EGO_STAGES,
                        help='D05 选 14–16，17 仅离线，S203 选 18，D07 选 19。固定档位及拍照状态，不能与单项设置混用')
    parser.add_argument('--speed', choices=SPEED, help='标准、车机提速、仅首段进站提速')
    parser.add_argument('--ego', choices=EGO, help='column 点云柱状，incremental 点云固定增量，virtual 虚拟墙固定增量')
    for key, label in [('timing', '分段计时'), ('photos', '逐点拍照')]:
        group = parser.add_mutually_exclusive_group()
        group.add_argument('--'+key, dest=key, action='store_true', default=None, help='开启'+label)
        group.add_argument('--no-'+key, dest=key, action='store_false', default=None, help='关闭'+label)
    flags = [arg.partition('=')[0] for arg in argv if arg.startswith('--')]
    if len(flags) != len(set(flags)):
        parser.error('同一选项只能指定一次')
    args = parser.parse_args(argv)
    overrides = {key: getattr(args, key) for key in FIELDS if getattr(args, key) is not None}
    if args.stage and (args.route != STAGE_ROUTES[args.stage] or overrides):
        parser.error(f'{args.stage} 号只支持 {STAGE_ROUTES[args.stage]}，不能同时指定速度、计时、拍照或 EGO')
    if args.stage and EGO_STAGES[args.stage] in OFFLINE_RELEASES and args.action == 'run':
        parser.error('17 号已取消现场测试，仅保留预检和隔离模拟')
    if args.route and args.route not in ROUTES and not args.stage:
        parser.error('双廊右排巡检请指定 S203 --stage 18')
    if args.action in ('list', 'status', 'attach'):
        if args.route or overrides:
            parser.error(f'--{args.action} 须单独使用，不带本趟配置')
    elif not args.route:
        parser.error('请指定路线 D05、D06、D07 或 S203 --stage 18')
    return args.action or 'preview', args.route, overrides, args.stage


def stage_description(stage):
    backend = EGO_BACKENDS[EGO_STAGES[stage]]
    camera = '开' if STAGE_PHOTOS[stage] else '关'
    source = '点云先验' if EGO_STAGES[stage] in POINT_RELEASES else '虚拟墙'
    return f'{STAGE_ROUTES[stage]} · {stage} 号 · S2/C3 · 计时开 · 拍照{camera} · {source}＋{STAGE_EGO[backend]}'


def main(argv=None):
    action, route, overrides, stage = parse(sys.argv[1:] if argv is None else argv)
    try:
        if action in ('status', 'attach'):
            args = ['--'+action]
        else:
            profiles = defaults()
            if action == 'list':
                print('支持的配置（运行前仍需预检）')
                for (name, speed, timed, ego), code in TASKS.items():
                    current = profiles[name]
                    selected = resolve(name, current) == code
                    photos = '开启' if code in POINT_RELEASES else ('可选' if timed else '关闭')
                    note = '  ← 默认，拍照'+('开' if current['photos'] else '关') if selected else ''
                    print(f"{name} · {SPEED[speed]} · 计时{'开' if timed else '关'} · 拍照{photos} · {EGO[ego]}{note}")
                print('分阶段测试（逐项核验，示例 ./patrol D05 --stage 14 仅预检）')
                for number in EGO_STAGES:
                    print(stage_description(number))
                return 0
            if stage:
                args = ['--aisle', EGO_STAGES[stage]]
                if STAGE_PHOTOS[stage]:
                    args.append('--photos')
                description = stage_description(stage)
            else:
                chosen = dict(profiles[route], **overrides)
                args = ['--aisle', resolve(route, chosen)]
                if chosen['photos']:
                    args.append('--photos')
                description = (f"{route} · {SPEED[chosen['speed']]} · 计时{'开' if chosen['timing'] else '关'}"
                               f" · 拍照{'开' if chosen['photos'] else '关'} · {EGO[chosen['ego']]}")
            if action != 'run':
                args.append('--'+action)
            elif not sys.stdin.isatty():
                raise ValueError('正式启动须在交互终端执行，请使用 ssh -t')
            title = {'run': '正式启动', 'preview': '仅预检', 'simulate': '隔离模拟'}[action]
            print(f'{title} · {description}', flush=True)
        # 不经过 shell 拼接。原终端独占 TTY，验签、地图复核、会话锁和 Ctrl+C 处理照旧。
        os.execv(sys.executable, [sys.executable, '-uB', str(TERMINAL), *args])
    except (OSError, ValueError) as exc:
        print(f'巡检未启动 · {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
