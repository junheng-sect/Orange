"""按底座绑定的用途校验地图资源，校验完成后才能发布场地配置。"""
import os
import re

from .site import MN_LEVEL, MONITOR_SITES, ROOT, load_site
from .validator import read


def verified_site(args):
    imported = bool(os.getenv('ORANGE_IMPORT_DIGEST'))
    site = load_site(args.site, validate_routes=not imported)
    if args.signature and args.signature != site.signature:
        raise ValueError('场地配置与底座不一致')
    folder = args.mapping or site.mapping
    if args.level_roundtrip:
        if (imported or args.virtual_walls_sha256 is not None
                or args.site != MN_LEVEL or os.getenv('ORANGE_SITE') != MN_LEVEL
                or not re.fullmatch('[0-9a-f]{32}', args.session)
                or not args.signature or os.getenv('ORANGE_SITE_SIGNATURE') != args.signature
                or 'roundtrip' not in site.paths):
            raise ValueError('调平地面往返须绑定单走廊地面会话，禁止混用巡检资源')
        site.verify_localization(folder, check_cache=True)
    elif args.virtual_walls_sha256 is not None:
        from .virtual_walls import load
        if not imported or site.site_id not in MONITOR_SITES:
            raise ValueError('虚拟墙仅支持签名巡检')
        binding = read(ROOT/'config/monitor'/(site.site_id+'.yaml'))['virtual_walls']
        if binding['sha256'] != args.virtual_walls_sha256:
            raise ValueError('场地虚拟墙版本与底座不一致')
        site.verify_localization(folder)
        load(binding, site)
    else:
        site.verify_map(folder)
    return site
