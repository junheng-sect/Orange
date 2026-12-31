"""python3 -B -m tools.orange_task --help"""
import argparse
from pathlib import Path

import yaml

from . import archive, plan
from map_manager.validator import read
from tools.uav.mn_pace import D07E19, POINT_RELEASES, S203E18, Pace


def main():
    parser = argparse.ArgumentParser(description='Orange Monitor 任务制作与离线校验，不连接设备')
    sub = parser.add_subparsers(dest='command', required=True)
    new = sub.add_parser('keygen', help='首次生成发布者密钥，指定尚不存在的目录')
    new.add_argument('directory', type=Path)
    maps = sub.add_parser('map', help='制作单独的签名静态地图，供桌面离线导入')
    maps.add_argument('site', choices=plan.MONITOR_SITES)
    maps.add_argument('map_dir', type=Path)
    maps.add_argument('output', type=Path)
    maps.add_argument('--key', type=Path, required=True)
    maps.add_argument('--rack-data', type=Path,
                      help='可选。使用该图的货架测量 data.json 生成带三维模型的 V2 地图')
    ugv = sub.add_parser('ugv-map', help='制作签名车图，供桌面离线预览，不注册或部署到车端')
    ugv.add_argument('map_dir', type=Path, help='包含 map.pgm、map.yaml 和 map.pbstream 的目录')
    ugv.add_argument('output', type=Path)
    ugv.add_argument('--name', required=True, help='车图显示名称')
    ugv.add_argument('--version', required=True, help='车图版本')
    ugv.add_argument('--key', required=True, type=Path, help='发布者 Ed25519 私钥')
    ugv.add_argument('--source-sha256', help='来源文件的 SHA-256，修订图必填')
    ugv.add_argument('--revision-note', help='填写后标为修订图，说明修改内容和来源')
    register = sub.add_parser('bind-bclear', help='从已核验的 M65 厂商导出副本制作本地绑定，不访问设备')
    register.add_argument('--replace-mnpq', action='store_true',
                          help='核实原 mnpq 同 ID 替换为 B-clear，仅生成预览绑定')
    register.add_argument('before', type=Path)
    register.add_argument('after', type=Path)
    register.add_argument('map_id')
    register.add_argument('output', type=Path)
    template = sub.add_parser('template', help='导出现有 MN 路线为可编辑的 YAML')
    template.add_argument('profile', choices=sorted(plan.PRESET_TASKS))
    template.add_argument('output', type=Path)
    template.add_argument('--pace', type=Path, help='原版提速实验的 Pace YAML')
    pack = sub.add_parser('pack', help='校验并发布任务')
    pack.add_argument('source', type=Path)
    pack.add_argument('output', type=Path)
    pack.add_argument('--key', required=True, type=Path, help='发布私钥')
    variant = sub.add_parser('d05s2c3tv', help='从已签名的 D05S2C3T 1.2.9 制作固定增量虚拟墙版')
    stages = sub.add_parser('d05-ego', help='从 D05S2C3TV 重建虚拟墙对照集合')
    single = sub.add_parser('s203-ego', help='从原单廊右排 203 点重建虚拟墙版 18 号')
    double = sub.add_parser('d07-ego', help='从已签名的 D07 1.3.3 重建虚拟墙版 19 号')
    point = sub.add_parser('point-ego', help='独立签发点云先验版 15～19 号')
    point.add_argument('--source', type=Path, help='15～17 号传 D05S2C3T 原件，18、19 号传 D07 原件')
    for cmd in (variant, stages, single, double, point):
        if cmd not in (single, point):
            cmd.add_argument('source', type=Path)
        cmd.add_argument('output', type=Path)
        cmd.add_argument('--public-key', required=True, type=Path)
        cmd.add_argument('--key', required=True, type=Path)
        cmd.add_argument('--map-dir', required=True, type=Path)
    check = sub.add_parser('verify', help='核对签名与路线')
    check.add_argument('source', type=Path)
    check.add_argument('--public-key', required=True, type=Path)
    check.add_argument('--simulate', action='store_true', help='使用模拟硬件验证单趟派发与收尾')
    zone = sub.add_parser('zone-cache', help='离线构建签名任务的独立起飞区索引，保留原场地缓存')
    zone.add_argument('source', type=Path)
    zone.add_argument('--public-key', required=True, type=Path)
    zone.add_argument('--map-dir', required=True, type=Path)
    for cmd in (pack, check):
        cmd.add_argument('--map-dir', type=Path, help='本地完整场地地图目录，用于静态净空预检')
    args = parser.parse_args()
    try:
        if args.command == 'keygen':
            archive.keygen(args.directory)
            print('生成完成。只分发 publisher.pem 公钥，妥善保管 publisher.key 私钥。')
            return
        if args.command == 'ugv-map':
            from .ugv_map import sign_ugv_map
            if args.output.suffix != '.orangeugvmap':
                raise ValueError('车图交付文件扩展名须为 .orangeugvmap')
            payload = sign_ugv_map(args.map_dir, args.key, args.name, args.version,
                                   args.source_sha256, args.revision_note)
            archive.exclusive(args.output, payload)
            print('已签名桌面车图', args.output, '仅供本地预览，未写入车辆。')
            return
        if args.command == 'map':
            if args.output.suffix != '.orangemap':
                raise ValueError('地图交付文件扩展名须为 .orangemap')
            site = plan.load_site(args.site, validate_routes=False, allow_unbound=True)
            archive.exclusive(args.output, archive.sign_map(site, args.map_dir, args.key, args.rack_data))
            print('已签名桌面地图', args.output, site.uav['map_sha256'])
            return
        if args.command == 'bind-bclear':
            from .registration import binding
            data = binding(args.before, args.after, args.map_id, replace_mnpq=args.replace_mnpq)
            archive.exclusive(args.output, archive.encode(data))
            print('已制作 B-clear 绑定', args.output, '未切图，未部署。')
            return
        if args.command == 'template':
            pace = Pace.parse(read(args.pace)) if args.pace else Pace()
            source = plan.preset(args.profile, pace)
            archive.exclusive(args.output, yaml.safe_dump(source, allow_unicode=True, sort_keys=False).encode())
            print('已导出', args.output)
            return
        if args.command == 'pack':
            if args.output.suffix != '.orangetask':
                raise ValueError('交付文件扩展名须为 .orangetask')
            task = plan.prepare(read(args.source))
            if task['profile'] in plan.LONG_PROFILES.values() or task['profile'] in plan.POINT_PROFILES:
                raise ValueError('该终端任务须使用带完整地图的专用制作入口')
        elif args.command == 'point-ego':
            from .aisle import point_source
            if args.output.suffix != '.orangetask' or args.output.stem not in POINT_RELEASES:
                raise ValueError('点云先验任务文件名须为独立发行代号加 .orangetask')
            original = None
            if args.source:
                with args.source.open('rb') as stream:
                    raw = archive.verify(stream.read(archive.MAX_ARCHIVE+1), args.public_key)
                original = plan.prepare(raw, signed=True)
            task = plan.prepare(point_source(args.output.stem, original))
        elif args.command == 's203-ego':
            from .aisle import single_source
            if args.output.name != S203E18+'.orangetask':
                raise ValueError('18 号使用独立文件 '+S203E18+'.orangetask')
            task = plan.prepare(single_source())
        else:
            with args.source.open('rb') as stream:
                raw = archive.verify(stream.read(archive.MAX_ARCHIVE+1), args.public_key)
            if args.command == 'd05-ego' or (args.command == 'verify' and raw.get('format') == 'd05-ego-v1'):
                from .aisle import EGO_FILE, EGO_TITLES, ego_suite, suite_release
                issue = args.command == 'd05-ego'
                suite = ego_suite(plan.prepare(raw, signed=True)) if issue else raw
                for code in EGO_TITLES:
                    item = plan.prepare(suite_release(suite, code), signed=True)
                    result = plan.compile_plan(item, args.map_dir)
                    print(item['name'], '· 计划', result['planId'])
                    if not issue and args.simulate:
                        from .simulate import simulate
                        simulated = simulate(result, photos=True)
                        print('隔离模拟', simulated['progress'], '点，模拟照片', simulated['photos']['saved'], '张')
                if issue:
                    if args.output.name != EGO_FILE:
                        raise ValueError('D05 阶段集合须使用 '+EGO_FILE)
                    payload = archive.sign(suite, args.key)
                    if archive.verify(payload, args.public_key) != suite:
                        raise ValueError('D05 阶段集合回读不一致')
                    archive.exclusive(args.output, payload)
                print('D05 阶段集合核对完成，板端实际加载与动作另验')
                return
            task = plan.prepare(raw, signed=True)
            if args.command == 'd07-ego':
                from .aisle import double_source
                if args.output.name != D07E19+'.orangetask':
                    raise ValueError('19 号使用独立文件 '+D07E19+'.orangetask')
                task = plan.prepare(double_source(task))
            if args.command == 'd05s2c3tv':
                from .aisle import d05_virtual
                if args.output.name != 'D05S2C3TV.orangetask':
                    raise ValueError('虚拟墙版使用独立文件 D05S2C3TV.orangetask')
                task = d05_virtual(task)
        if args.command == 'zone-cache':
            from import_route import build
            from .aisle import code_for
            from uav_relocalization import cache, settings
            from uav_relocalization.matching import MapModel
            site = plan.task_site(task, allow_unbound=True)
            _, selected = build(task)
            chosen = plan.flight_site(site, selected['ugvTrack'])
            if not code_for(task) or not chosen.uav.get('reloc_zone_cache'):
                raise ValueError('仅支持已登记独立起飞区的终端任务')
            chosen.verify_localization(args.map_dir)
            cfg = settings.load(chosen.reloc_config, zone_center_xy_m=chosen.uav['reloc_center_xy_m'],
                                zone_center_z_m=chosen.uav['reloc_center_z_m'])
            model = MapModel(args.map_dir, cfg, zone_cache=True)
            chosen.verify_localization(args.map_dir, check_cache=True)
            print('独立重定位缓存已核验', cache.cache_path(args.map_dir, zone_cache=True), model.key)
            return
        result = plan.compile_plan(task, args.map_dir)
        if args.command in ('pack', 'd05s2c3tv', 's203-ego', 'd07-ego', 'point-ego'):
            payload = archive.sign(task, args.key)
            if args.command != 'pack' and archive.verify(payload, args.public_key) != task:
                raise ValueError('任务签名回读不一致')
            archive.exclusive(args.output, payload)
            print('已签名', args.output)
        count = sum(len(s['targets']) for s in task['stations'])
        print(task['name'], task['version'], len(task['stations']), '站', count, '点')
        print('执行计划', result['planId'])
        if (task['profile'].startswith('aisle-virtual') or
                (task['profile'] in plan.EGO_PROFILES.values() and task['profile'] not in plan.POINT_PROFILES)):
            print('几何预检通过，EGO 与设备就绪另验' if args.map_dir else '几何预检通过，未核验定位地图、EGO 和设备状态')
        else:
            print('完整地图静态预检通过，现场动态条件另验' if args.map_dir else '仅校验配置，未加载地图检查净空')
        if plan.task_site(task, allow_unbound=True).ugv['map_id'] is None:
            print('本机没有 M65 新地图绑定。仅可离线核验，设备计划会另行绑定实际车图 ID。')
        if args.command == 'verify' and args.simulate:
            from .simulate import simulate
            from .aisle import POINT_D05, code_for
            simulated = simulate(result, photos=code_for(task) in POINT_D05)
            print(f"隔离模拟通过，单次派发并收尾，完成 {simulated['progress']} 点。未访问设备。")
    except (ValueError, TypeError, KeyError, OSError, RuntimeError, OverflowError, yaml.YAMLError) as exc:
        parser.exit(1, f'任务制作失败 · {exc}\n')


if __name__ == '__main__':
    main()
