"""断网容器合成反馈，检查升降同列专用档位、重规划及普通段恢复。"""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace


def main(output, port, mode, level, velocity_only):
    if (not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']
            or os.environ.get('ROS_MASTER_URI') != f'http://127.0.0.1:{port}'):
        raise SystemExit('只允许断网 Noetic 容器内的回环测试')
    import rospy
    from geometry_msgs.msg import PoseStamped, Point
    from std_msgs.msg import String
    from traj_utils.msg import Bspline
    from test_uav import Loopback, C
    from inspection_pace import verify_profiles
    from mn_pace import Pace, current
    from math_util import xyz, Spline
    import numpy as np
    pace = Pace(mode, int(level), current().ugv_level, velocity_only == 'true')
    rows = []

    def synthetic(pub, goal, state, until, trace):
        history, events = [], []
        rospy.Subscriber('/uav/_ego/bspline', Bspline, history.append)
        rospy.Subscriber('/uav/pace_status', String, lambda msg: events.append(json.loads(msg.data)))
        regular = pub['/uav/goal']
        row = (rospy.Publisher('/uav/row_goal', PoseStamped, queue_size=1)
               if pace.mode != 'standard' else regular)
        timed = None
        until(lambda: row.get_num_connections() and rospy.has_param('/uav_ego/row_profile'))
        verify_profiles(SimpleNamespace(**pace.follow_config(vars(C))), pace, rospy.get_param)
        # D05 左、右排各一次升降。另用长段触发重规划，最后同高度差的普通段须回到原档。
        legs = [(.76, row), (-.76, row), (1.52, row), (-1.52, row), (.76, regular)]
        if pace.d05s2c3:
            legs[:0] = [(.73, row), (-.73, row)]
        if pace.d05s2c3t:
            timed = rospy.Publisher('/uav/row_timed_goal', PoseStamped, queue_size=1)
            until(timed.get_num_connections)
            # 同样距离的中间点与末点分路，长段检查换轨后重建连续证据。
            legs[:-1] = [(dz, timed) for dz, _ in legs[:-1]] + [(.76, row), (-.76, row)]
        for dz, channel in legs:
            z = round(trace[-1][2], 3)
            goal.pose.position = Point(0., 0., z+dz)
            history.clear()
            events.clear()
            now = goal.header.stamp = rospy.Time.now()
            channel.publish(goal)
            state('MOVING')
            state('HOVER')
            elapsed = (rospy.Time.now()-now).to_sec()
            assert abs(trace[-1][2]-z-dz) < .01 and history
            curves = []
            for h in history:
                assert h.start_time >= now and h.order == 3
                curves.append(dict(start=h.start_time.to_sec()-history[0].start_time.to_sec(),
                                   knots=list(h.knots), points=[xyz(p).tolist() for p in h.pos_pts]))
            c = Spline(curves[-1]['points'], curves[-1]['knots'])
            duration = curves[-1]['start']+c.duration
            assert elapsed >= duration
            if channel is not regular:
                until(lambda: any(e['event']=='row_arrived' for e in events), 2.)
                assert events[-1]['event']=='row_arrived'
                if channel is timed:
                    arrived = events[-1]
                    assert arrived['goal_stamp'] == [now.secs, now.nsecs]
                    assert arrived['observed_s'] >= C.settle_s and arrived['after_s'] > 0.
                    if abs(dz) < 1.:
                        assert arrived['after_s'] < C.settle_s, arrived
                elif pace.shadow or pace.d05s2c3:
                    assert events[-1]['after_s'] >= C.settle_s
                if pace.d05s2c3:
                    if abs(dz) == 1.52:
                        assert len(curves) >= 2 and duration < 7., (dz, duration, len(curves))
                    else:
                        assert duration < 4., (dz, duration)
            else:
                assert not events and duration > 4.
            print('ROW', dz, 'spline', duration, 'elapsed', elapsed, 'events', events, flush=True)
            rows.append(dict(dz=dz, duration=duration, elapsed=elapsed, curves=curves, events=list(events),
                             timed=channel is timed))
        assert '/mavros/setpoint_raw/local' not in dict(rospy.get_published_topics())
        assert np.isclose(rows[-1]['duration'], 4.82085, atol=.01)
    Loopback('test_preview').preview(synthetic, master_port=int(port))
    Path(output).write_text(json.dumps(dict(pace=pace.as_dict(), rows=rows), allow_nan=False))


if __name__ == '__main__':
    main(*sys.argv[1:])
