#!/usr/bin/env bash
# Only run in the isolated Noetic test container. Never launch a vehicle session.
set -eo pipefail
cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.."
python3 -B - <<'PY'
from roslaunch.config import load_config_default

def camera(path, args):
    config = load_config_default([(path, args)], 11311, verbose=False)
    nodes = [(n.package, n.type, n.name, n.namespace, n.args, n.remap_args) for n in config.nodes]
    return nodes, {name: p.value for name, p in config.params.items()}

for args in ([], ['save_dir:=/tmp/scan', 'save_frames:=failed', 'pose_topic:=/uav/_scan/pose']):
    new = camera('tools/uav/tether_scan_camera.launch', args)
    assert new == camera('scripts/nav_test/tether_scan_camera.launch', args)
    assert new[1]['/barcode_reader_camera/pose_topic'] == (
        '/uav/_scan/pose' if args else '/tether_test4/target_tag_pose')
PY

# Exclude the complete checkout and its catkin devel overlay, including stale modules.
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cp -a --parents config tools/uav tools/ugv tools/winch/winch.yaml \
    scripts/{fusion.sh,flight_profile.py,preflight_probe.py} \
    src/navigation/orange_gates src/localization/car_bridge \
    src/perception/barcode_reader_camera/config/layouts/qr_top_tag_bottom.yaml "$work"
cd "$work"
export PYTHONPATH="/opt/ros/noetic/lib/python3/dist-packages:$work/src/localization/car_bridge/src"
export ROS_PACKAGE_PATH=/opt/ros/noetic/share
bash -n tools/uav/missions/manual_car.sh
bash tools/uav/missions/manual_flight.sh --dry-run
for mission in shelf_scan test5 test6 test7; do
    python3 -B "tools/uav/missions/mission_$mission.py" --dry-run
done
python3 -B tools/ugv/deploy.py --help
python3 -B -m unittest discover -s tools/uav -p 'test_*.py'
python3 -B - <<'PY'
from pathlib import Path
from types import SimpleNamespace
import sys
from unittest.mock import Mock, patch
import rospy

sys.path[:0] = ['scripts', 'tools/uav/missions']
import preflight_probe as probe
import mission_test5 as straight
from mission_test6 import legs
from tools.ugv.clearance import check_corridor
from tools.ugv.robot_ssh import RobotSshClient, parse_car_endpoint
from tools.ugv.ugv_client import UGVClient

assert straight.UGVClient is UGVClient
assert parse_car_endpoint('ws://example.org:9091/') == ('example.org', 9091)
assert RobotSshClient('example.org').url == 'ws://example.org:9090'
out, back = legs(6)
assert len(out) == len(back) == 70 and out[-1] == back[0]
assert len(legs(7)[0]) == 31
assert check_corridor((0, 0, 0), (1, 0, 0), 1) == 1

# Run the worker's deferred ROS message import and one real path conversion.
grid = straight.Corridor()
check = Mock(return_value=SimpleNamespace(valid=True, reason=''))
grid.calls = {'entry': check}
grid.request = 'entry', [(0, 0, 1), (1, 0, 1)]
with patch.object(rospy.Time, 'now', return_value=rospy.Time(1)), \
        patch.object(grid.done, 'wait', side_effect=lambda _: grid.done.set()):
    grid.worker()
assert grid.result[2], grid.result
path = check.call_args.args[0]
assert path.header.frame_id == 'drone_odom'
assert [p.pose.position.x for p in path.poses] == [0, 1]
assert all(p.header == path.header and p.pose.orientation.w == 1 for p in path.poses)

assert '"$DIR/preflight_probe.py" fusion' in Path('scripts/fusion.sh').read_text()
argv = ['probe', 'fusion', '--no-mavros', '--roscore-active', '--roscore-unit', 'core',
        '--mavros-unit', 'mavros', '--mavros-pid', '', '--ev-mode', 'odom', '/laserMapping']
with patch.object(sys, 'argv', argv), patch('rospkg.RosPack'), \
        patch.object(probe, 'system_state', return_value=(object(), set(), set())), \
        patch.object(probe, 'param', return_value=False):
    assert probe.main() is None
PY
