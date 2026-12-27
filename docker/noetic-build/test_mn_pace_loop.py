"""断网容器合成反馈，检查升降同列专用档位、重规划及普通段恢复。"""
import json
import os
from pathlib import Path
import sys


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
    from mn_pace import Pace
    from math_util import xyz, Spline
    import numpy as np
    pace = Pace(mode, int(level), 0, velocity_only == 'true')
    rows = []

    def synthetic(pub, goal, state, until, trace):
        history, events = [], []
        rospy.Subscriber('/uav/_ego/bspline', Bspline, history.append)
        rospy.Subscriber('/uav/pace_status', String, lambda msg: events.append(json.loads(msg.data)))
        regular = pub['/uav/goal']
        row = (rospy.Publisher('/uav/row_goal', PoseStamped, queue_size=1)
               if pace.mode != 'standard' else regular)
        until(lambda: row.get_num_connections() and rospy.has_param('/uav_ego/row_profile'))
        verify_profiles(C, pace, rospy.get_param)
        for dz, channel in ((.76, row), (-.76, row), (1.52, row), (-1.52, row), (.76, regular)):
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
                if pace.shadow:
                    assert events[-1]['after_s'] >= C.settle_s
            else:
                assert not events and duration > 4.
            print('ROW', dz, 'spline', duration, 'elapsed', elapsed, 'events', events, flush=True)
            rows.append(dict(dz=dz, duration=duration, elapsed=elapsed, curves=curves, events=list(events)))
        assert '/mavros/setpoint_raw/local' not in dict(rospy.get_published_topics())
        assert np.isclose(rows[-1]['duration'], 4.82085, atol=.01)
    Loopback('test_preview').preview(synthetic, master_port=int(port))
    Path(output).write_text(json.dumps(dict(pace=pace.as_dict(), rows=rows), allow_nan=False))


if __name__ == '__main__':
    main(*sys.argv[1:])
