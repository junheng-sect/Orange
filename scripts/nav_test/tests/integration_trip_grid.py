#!/usr/bin/env python3
"""Run only on an empty loopback ROS master. Exercise two real GridMap processes."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from urllib.parse import urlparse

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mission_sdk.trip_grid import TripGrid
from nav_forward import path_of


def wait(predicate, seconds=6.):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.04)
    raise AssertionError('fixture condition timed out')


def main():
    uri = urlparse(os.environ['ROS_MASTER_URI'])
    if uri.hostname != '127.0.0.1' or uri.port in (None, 11311):
        raise RuntimeError('private loopback master required')
    rospy.init_node('trip_grid_fixture')
    if rospy.get_published_topics() and any(t.startswith(('/mavros/', '/drone_nav/')) for t,_ in rospy.get_published_topics()):
        raise RuntimeError('fixture needs an unused private master')
    folder = Path(tempfile.mkdtemp(prefix='test5-trip-grid-'))
    map_id = str(folder)
    payload = bytes([1]) * 80**3
    sha = '0'*64
    grid = folder/'prior_grid.bin'
    grid.write_bytes(('EGO_PRIOR_1 drone_map 0.05 -2 -2 -1 80 80 80 ' + sha + ' ' +
                      hashlib.sha256(payload).hexdigest() + (' '+sha)*4+'\n').encode()+payload)
    rospy.set_param('/drone_nav/config',dict(map_id=map_id, bounds_min=[-1.5,-1.5,-.2],
                    bounds_max=[1.5,1.5,2.5],body_half_extent=[.27,.27,.15]))
    rospy.set_param('/drone_0_ego_planner_node/grid_map',dict(prior_grid_file=str(grid),
        prior_map_sha256=sha,resolution=.1, map_size_x=4.,map_size_y=4.,map_size_z=4.,
        ground_height=-1., virtual_ceil_height=3., local_update_range_x=2., local_update_range_y=2.,
        local_update_range_z=3., max_ray_length=4.5,min_ray_length=.1,frame_id='drone_odom',
        skip_pixel=2, p_hit=.98,p_miss=.35,p_min=.12,p_max=.9,p_occ=.8,odom_depth_timeout=.5))
    result=rospy.Publisher('/drone_reloc/result',String,queue_size=1,latch=True)
    result.publish(json.dumps(dict(map=map_id,confirmed=True)))
    loc=rospy.Publisher('/drone_reloc/status',String,queue_size=1)
    tf=tf2_ros.TransformBroadcaster()
    od=rospy.Publisher('/drone_nav/sensor_odom',Odometry,queue_size=2)
    cloud=rospy.Publisher('/drone_nav/cloud',PointCloud2,queue_size=2)
    fc=rospy.Publisher('/mavros/state',State,queue_size=1)
    ext=rospy.Publisher('/mavros/extended_state',ExtendedState,queue_size=1)
    scenario=dict(cloud='clear',armed=False,landed=True)
    old=rospy.Time.now()-rospy.Duration(1.)
    def tick(_):
        stamp=rospy.Time.now()
        loc.publish(json.dumps(dict(state='LOCALIZED',valid=True)))
        tr=TransformStamped(header=Header(stamp=stamp,frame_id='drone_map'),child_frame_id='drone_odom')
        tr.transform.rotation.w=1.
        tf.sendTransform(tr)
        fc.publish(State(header=Header(stamp=stamp),connected=True,armed=scenario['armed']))
        ext.publish(ExtendedState(header=Header(stamp=stamp),landed_state=1 if scenario['landed'] else 2))
        if scenario['cloud']=='old':
            stamp=old
        header=Header(stamp=stamp,frame_id='drone_odom')
        pose=Odometry(header=header)
        pose.pose.pose.position.x=-1.
        pose.pose.pose.position.z=.5
        pose.pose.pose.orientation.w=1.
        od.publish(pose)
        pts=[(1.4,y,.9) for y in (-.3,-.1,.1,.3)]
        if scenario['cloud']=='box':
            pts.append((0.,0.,.7))
        if scenario['cloud']=='away':
            pts=[(-1.4,0.,.7)]
        cloud.publish(create_cloud_xyz32(header,pts))

    timer=rospy.Timer(rospy.Duration(.05),tick)
    path=path_of([[0.,0.,.7],[.20,0.,.7],[.8,0.,.7]])
    first=TripGrid(map_id,folder)
    second=TripGrid(map_id,folder)
    try:
        scenario['cloud']='old'
        first.start(lambda:None)
        time.sleep(.6)
        assert not first.entry(path).valid
        scenario['cloud']='away'
        wait(lambda:first.path(path).valid)
        assert not first.entry(path).valid, 'unrelated fresh rays accepted'
        scenario['cloud']='clear'
        wait(lambda:first.entry(path).valid)
        scenario['cloud']='box'
        wait(lambda:'occupied' in first.entry(path).reason)
        first.close()
        wait(lambda:first.process.poll()==0)
        assert cloud.get_num_connections()==0
        print('PASS 地面退出与间隔冻结、旧帧和无关新帧拦截、起飞前新障碍拒绝')
        time.sleep(.3)
        scenario['cloud']='clear'
        second.start(lambda:None)
        wait(lambda:second.entry(path).valid)
        scenario.update(armed=True,landed=False)
        time.sleep(.3)
        second.close()
        scenario['cloud']='box'
        wait(lambda:'occupied' in second.path(path).reason)
        scenario.update(armed=False,landed=False)
        time.sleep(.35)
        assert second.process.poll() is None
        scenario.update(armed=True,landed=True)
        time.sleep(.35)
        assert second.process.poll() is None
        scenario.update(armed=False,landed=True)
        wait(lambda:second.process.poll()==0)
        print('PASS 新趟恢复先验、空中退出继续处理新障碍、着地且上锁回收')
    finally:
        scenario.update(armed=False,landed=True)
        for session in (first,second):
            session.close()
            if session.process is not None and session.process.poll() is None:
                session.process.wait(timeout=5.)
        timer.shutdown()
    print('Fixture:', folder)


if __name__=='__main__':
    main()
