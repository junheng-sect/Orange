"""启动时校验一次场地并发布锁存配置。状态回调不做磁盘操作。"""
import argparse
import json
import math
import os
from pathlib import Path
import threading
import time

import rospy
from std_msgs.msg import String
from ugv_bridge.msg import UGVStatus
from orange_gates import DIGEST, LIMITS
from map_manager.msg import SiteConfig, FrameStatus, MapStatus
from .site import load_site
from .manager import current, decide


def transform(out, cfg):
    out.translation.x, out.translation.y, out.translation.z = (cfg[k] for k in 'xyz')
    a = math.radians(cfg['yaw_deg'])/2
    out.rotation.z, out.rotation.w = math.sin(a), math.cos(a)


class Manager:
    def __init__(self, args):
        site = self.site = load_site(args.site, validate_routes=not os.getenv('ORANGE_IMPORT_DIGEST'))
        point_sha = getattr(args, 'inspection_prior_sha256', None)
        if point_sha is not None:
            from .site import inspection_prior
            if not os.getenv('ORANGE_IMPORT_DIGEST') or getattr(args, 'virtual_walls_sha256', None):
                raise ValueError('点云先验仅支持独立绑定的签名巡检')
            selected = inspection_prior(site, point_sha)
            selected.verify_map(args.mapping or site.mapping)
        elif getattr(args, 'virtual_walls_sha256', None):
            from .virtual_walls import load
            from .site import ROOT, MONITOR_SITES
            from .validator import read
            if not os.getenv('ORANGE_IMPORT_DIGEST') or site.site_id not in MONITOR_SITES:
                raise ValueError('虚拟墙仅支持签名巡检')
            binding = read(ROOT/'config/monitor'/(site.site_id+'.yaml'))['virtual_walls']
            if binding['sha256'] != args.virtual_walls_sha256:
                raise ValueError('场地虚拟墙版本与底座不一致')
            site.verify_localization(args.mapping or site.mapping)
            load(binding, site)
        else:
            site.verify_map(args.mapping or site.mapping)
        if args.signature and args.signature != site.signature:
            raise ValueError('场地配置与底座不一致')
        # 常驻 Master 保留上一趟参数。只在校验成功后发布本趟指纹，清掉另一种先验。
        rospy.set_param('~virtual_walls_active_sha256', getattr(args, 'virtual_walls_sha256', None) or '')
        rospy.set_param('~prior_grid_active_sha256', point_sha or '')
        self.identity = dict(session_id=args.session, site_id=site.site_id,
                             site_signature=site.signature, thresholds_sha256=DIGEST)
        cfg = SiteConfig(**self.identity)
        cfg.header.stamp, cfg.header.frame_id = rospy.Time.now(), 'map'
        cfg.has_ugv_map = bool(site.ugv)
        cfg.uav_map_id, cfg.uav_map_sha256 = site.uav['map_id'], site.uav['map_sha256']
        transform(cfg.map_from_uav_map, site.uav['map_from_uav_map'])
        if site.ugv:
            cfg.ugv_map_id, cfg.ugv_floor_id = site.ugv['map_id'], site.ugv['floor_id']
            cfg.ugv_base_height = site.ugv['ugv_base_height']
            transform(cfg.map_from_ugv_map, site.ugv['map_from_ugv_map'])
        self.cfg = cfg
        # 只在首次握手前注入。重发快照不会重载 C++ 进程的门限。
        rospy.set_param('/tf_bridge/limits', dict(session_id=args.session, signature=site.signature,
            thresholds_sha256=DIGEST, localization=dict(LIMITS['localization']),
            stale_s=LIMITS['bridge']['stale_s']))
        self.lock, self.last = threading.Lock(), None
        self.ugv = self.frames = None
        self.uav = {}
        self.at = {}
        self.config = rospy.Publisher('/map/site_config', SiteConfig, queue_size=1, latch=True)
        self.status = rospy.Publisher('/map/status', MapStatus, queue_size=2)
        self.config.publish(cfg)
        self.subs = [rospy.Subscriber('/map/frame_status', FrameStatus, self.receive, 'frames', queue_size=1),
                     rospy.Subscriber('/uav_reloc/status', String, self.receive, 'uav', queue_size=1)]
        if site.ugv:
            self.subs.append(rospy.Subscriber('/ugv/status', UGVStatus, self.receive, 'ugv', queue_size=1))
        self.timer = rospy.Timer(rospy.Duration(.5), self.report)

    def receive(self, msg, key):
        if key == 'frames' and any(getattr(msg,k) != v for k,v in self.identity.items()):
            return
        if key == 'uav':
            try:
                msg = json.loads(msg.data)
                if not isinstance(msg,dict) or type(msg.get('stamp')) not in (int,float):
                    msg = {}
            except ValueError:
                msg = {}
        with self.lock:
            setattr(self,key,msg)
            self.at[key] = time.monotonic()
            self.publish(False)

    def report(self, event):
        with self.lock:
            self.publish(True)

    def publish(self, force):
        now, wall = rospy.Time.now(), time.monotonic()
        limits = LIMITS['localization']
        def fresh(key, stamp, ttl):
            return (wall-self.at.get(key,-math.inf) <= ttl and
                    current(stamp.to_sec(),now.to_sec(),ttl,limits['future_s']))
        ugv, uav, frames = self.ugv, self.uav, self.frames
        msg = MapStatus(**self.identity)
        msg.header.stamp, msg.header.frame_id = now, 'map'
        msg.has_ugv_map = self.cfg.has_ugv_map
        msg.expected_uav_map = self.cfg.uav_map_id
        msg.expected_ugv_map_id, msg.expected_ugv_floor_id = self.cfg.ugv_map_id, self.cfg.ugv_floor_id
        if ugv:
            msg.actual_ugv_map_id, msg.actual_ugv_floor_id = ugv.map_id, ugv.floor_id
            msg.ugv_status_stamp, msg.connection_gen = ugv.header.stamp, ugv.connection_gen
        msg.actual_uav_map = str(uav.get('map',''))
        stamp = uav.get('stamp',0)
        if 0 < stamp < 2**32:
            msg.uav_status_stamp = rospy.Time.from_sec(stamp)
        if frames:
            msg.frame_status_stamp = frames.header.stamp
            if not fresh('frames', frames.header.stamp, LIMITS['bridge']['stale_s']):
                frames = None
        result = decide(self.site, frames, ugv, uav,
                        fresh('ugv',msg.ugv_status_stamp,LIMITS['bridge']['stale_s']),
                        fresh('uav',msg.uav_status_stamp,limits['reloc_status_s']))
        msg.ugv_ready, msg.uav_ready, msg.ready, msg.why = result
        key = (result,msg.actual_ugv_map_id,msg.actual_ugv_floor_id,msg.actual_uav_map,msg.connection_gen)
        if force or key != self.last:
            self.status.publish(msg)
            self.last = key


def main():
    parser = argparse.ArgumentParser()
    prior = parser.add_mutually_exclusive_group()
    prior.add_argument('--virtual-walls-sha256')
    prior.add_argument('--inspection-prior-sha256')
    parser.add_argument('--site')
    parser.add_argument('--session', required=True)
    parser.add_argument('--signature')
    parser.add_argument('--mapping', type=Path)
    rospy.init_node('map_manager')
    manager = Manager(parser.parse_args(rospy.myargv()[1:]))
    rospy.spin()
