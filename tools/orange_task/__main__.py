"""python3 -B -m tools.orange_task --help"""
import argparse
from pathlib import Path

import yaml

from . import archive, plan
from map_manager.validator import read
from tools.uav.mn_pace import Pace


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
            raw = read(args.source)
        else:
            with args.source.open('rb') as stream:
                raw = archive.verify(stream.read(archive.MAX_ARCHIVE+1), args.public_key)
        if args.command == 'zone-cache':
            from .aisle import code_for
            from uav_relocalization import cache, settings
            from uav_relocalization.matching import MapModel
            _, selected, site = plan.compile_details(raw)
            chosen = plan.flight_site(site, selected['ugvTrack'])
            if not code_for(raw) or not chosen.uav.get('reloc_zone_cache'):
                raise ValueError('仅支持已登记独立起飞区的终端任务')
            chosen.verify_localization(args.map_dir)
            cfg = settings.load(chosen.reloc_config, zone_center_xy_m=chosen.uav['reloc_center_xy_m'],
                                zone_center_z_m=chosen.uav['reloc_center_z_m'])
            model = MapModel(args.map_dir, cfg, zone_cache=True)
            chosen.verify_localization(args.map_dir, check_cache=True)
            print('独立重定位缓存已核验', cache.cache_path(args.map_dir, zone_cache=True), model.key)
            return
        result, _, site = plan.compile_details(raw, args.map_dir, signed=args.command == 'verify')
        task = result['task']
        if args.command == 'pack':
            archive.exclusive(args.output, archive.sign(task, args.key))
            print('已签名', args.output)
        count = sum(len(s['targets']) for s in task['stations'])
        print(task['name'], task['version'], len(task['stations']), '站', count, '点')
        print('执行计划', result['planId'])
        if task['profile'].startswith('aisle-virtual'):
            print('几何预检通过，EGO 与设备就绪另验' if args.map_dir else '几何预检通过，未核验定位地图、EGO 和设备状态')
        else:
            print('完整地图静态预检通过，现场动态条件另验' if args.map_dir else '仅校验配置，未加载地图检查净空')
        if site.ugv['map_id'] is None:
            print('本机没有 M65 新地图绑定。仅可离线核验，设备计划会另行绑定实际车图 ID。')
        if args.command == 'verify' and args.simulate:
            from .simulate import simulate
            simulated = simulate(result)
            print(f"隔离模拟通过，单次派发并收尾，完成 {simulated['progress']} 点。未访问设备。")
    except (ValueError, TypeError, KeyError, OSError, RuntimeError, OverflowError, yaml.YAMLError) as exc:
        parser.exit(1, f'任务制作失败 · {exc}\n')


if __name__ == '__main__':
    main()
