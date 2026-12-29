import argparse
import json
import os
from pathlib import Path
import sys
import time
import numpy as np


def ensure_ros_env(entry):
    # Source setups only to obtain Python dependencies; never overwrite ROS network variables.
    try:import rosbag  # noqa: F401
    except ImportError:
        if os.environ.get('UAV_RELOC_ENV')=='1':raise
        package = Path(__file__).resolve().parents[2]
        workspace = next(parent.parent for parent in package.parents if parent.name == "src")
        setup = str(workspace / "devel/setup.bash")
        command=('reloc_entry="$0"; reloc_setup="$1"; shift; reloc_args=("$@"); set --; '
                 'source /opt/ros/noetic/setup.bash && source "$reloc_setup" && export UAV_RELOC_ENV=1 '
                 '&& exec python3 "$reloc_entry" "${reloc_args[@]}"')
        os.execvp('bash',['bash','-c',command,entry,setup]+sys.argv[1:])


def main(entry=None):
    if entry:ensure_ros_env(entry)
    from .settings import load
    from .matching import MapModel
    from .session import BagSession,run_once
    from .offline import startup
    p=argparse.ArgumentParser(description='一次性SE3全局重定位（室内小图；室外大图按起飞区裁图），双静止窗口确认，不接飞控')
    p.add_argument('--level-session', default='', help=argparse.SUPPRESS)
    p.add_argument('--map',required=True);p.add_argument('--config',default='')
    p.add_argument('--zone-center-xy-m', type=float, nargs=2, metavar=('X', 'Y'),
                   help='裁图及起飞区中心，单位 m，使用原始 uav_map 坐标')
    p.add_argument('--zone-center-z-m', type=float, metavar='Z',
                   help='起飞区高度中心，原始 uav_map 坐标（m），默认 0，仅用于验收匹配结果')
    p.add_argument('--zone-cache', action='store_true', help='使用独立起飞区的重定位缓存，保留默认索引')
    p.add_argument('--bag',default='');p.add_argument('--at',type=float,default=1.)
    p.add_argument('--eval',action='store_true');p.add_argument('--startup-eval',action='store_true')
    p.add_argument('--step',type=float,default=5.);p.add_argument('--yaw-perturb',action='store_true')
    p.add_argument('--window',type=float,default=None);p.add_argument('--tries',type=int,default=None)
    p.add_argument('--search-workers', type=int, choices=(1, 2, 4), help='启用粗细搜索及候选并行')
    p.add_argument('--pipeline', action='store_true', help='巡检并行启动与双静止窗口缓冲')
    p.add_argument('--still-timeout',type=float,default=None)
    p.add_argument('--out',default='');p.add_argument('--save',default=os.path.expanduser('~/test_data/reloc'))
    import rospy
    args=p.parse_args(rospy.myargv()[1:])
    if args.zone_cache and (args.zone_center_xy_m is None or args.zone_center_z_m is None):
        p.error('独立起飞区需要完整的 XY 和 Z 中心')
    if args.level_session:
        import re
        if args.bag or not re.fullmatch('[0-9a-f]{32}', args.level_session):
            p.error('调平模式需使用受管底座的实时会话')
        from map_manager.site import BCLEAR, MONITOR_SITES, load_site
        name = os.environ.get('ORANGE_SITE', 'mn_four_level')
        if name not in MONITOR_SITES or (name == BCLEAR and not os.getenv('ORANGE_IMPORT_DIGEST')):
            p.error('调平会话场地与签名任务不符')
        site = load_site(name, validate_routes=not os.getenv('ORANGE_IMPORT_DIGEST'))
        if os.environ.get('ORANGE_SITE_SIGNATURE', site.signature) != site.signature:
            p.error('调平会话标定已变更')
        if Path(args.map).expanduser().resolve() != site.mapping.resolve():
            p.error('调平会话机图不符')
    if args.at<0 or args.step<=0 or args.eval and args.startup_eval:p.error('invalid time/evaluation arguments')
    if (args.eval or args.startup_eval or args.yaw_perturb) and not args.bag:p.error('offline options require --bag')
    args.map=os.path.abspath(os.path.expanduser(args.map));args.startup_started=time.monotonic()
    try:
        cfg=load(args.config or None,dict(window=args.window,tries=args.tries,timeout=args.still_timeout),
                 zone_center_xy_m=args.zone_center_xy_m, zone_center_z_m=args.zone_center_z_m)
        if args.zone_center_xy_m is not None or args.zone_center_z_m is not None:
            print('重定位中心 uav_map (%.3f, %.3f) m，水平半径 %.2f m，原图 Z 中心 %+.3f m，容差 ±%.2f m' %
                  (*cfg.get('zone_center_xy_m', (0., 0.)), cfg['zone_radius'],
                   cfg.get('zone_center_z_m', 0.), cfg['zone_height']), flush=True)
        M=MapModel(args.map,cfg,zone_cache=args.zone_cache,
                   require_cache=args.zone_cache and bool(args.level_session))
        if args.search_workers:
            M.configure_search(args.search_workers)
        print('地图 %d 点%s，载入 %.2fs，cache=%s'%(len(M.P),'（起飞区 %g m 内裁图，起飞圆柱 r=%g m）'%(cfg['crop_radius'],cfg['zone_radius']) if cfg['crop_radius'] else '',M.load_s,M.cache_hit),flush=True)
        if not args.bag:
            from .runtime import online
            return online(M,args)
        S=BagSession(os.path.expanduser(args.bag))
        try:
            if args.startup_eval:
                result=startup(M,S,args.at,pipeline=args.pipeline);print(json.dumps(result,ensure_ascii=False),flush=True);ok=result['ok']
            else:
                results=[];rng=np.random.RandomState(0)
                times=np.arange(args.at,S.dur-cfg['window'],args.step) if args.eval else [args.at]
                for t in times:
                    r=run_once(M,S,float(t),cfg['window'],float(rng.uniform(-np.pi,np.pi)) if args.yaw_perturb else 0.)
                    results.append(r);print('t=%.1f %s fitness=%.3f degen=%.3f tilt=%.2f rmse=%.4f %.2fs %s'%
                        (t,'可信' if r['ok'] else '拒绝',r.get('fitness',0),r.get('degen',0),r.get('tilt_deg',0),r.get('rmse',1),r['secs'],r['why']),flush=True)
                ok=bool(results) and (any(r['ok'] for r in results) if args.eval else results[-1]['ok'])
                result=dict(schema_version=2,map=args.map,bag=args.bag,window=cfg['window'],results=results,
                            summary=dict(trusted=sum(r['ok'] for r in results),total=len(results),
                                         median_s=float(np.median([r['secs'] for r in results])) if results else None))
                print(json.dumps(result['summary']),flush=True)
            if args.out:
                os.makedirs(os.path.dirname(os.path.abspath(args.out)),exist_ok=True)
                with open(args.out,'w') as f:json.dump(result,f,ensure_ascii=False,indent=2)
            return 0 if ok else 1
        finally:S.close()
    except (ValueError,OSError,KeyError) as exc:
        print('[ERROR] '+str(exc),file=sys.stderr);return 3
