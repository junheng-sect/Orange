#!/usr/bin/env bash
# Only run in the isolated Noetic test container. Never launch a vehicle session.
set -eo pipefail
cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.."
ROS_PACKAGE_PATH="$PWD/scripts:$ROS_PACKAGE_PATH" python3 -B - <<'PY'
import sys
from pathlib import Path
from unittest.mock import patch
from roslaunch.config import load_config_default

def camera(path, args):
    config = load_config_default([(path, args)], 11311, verbose=False)
    nodes = [(n.package, n.type, n.name, n.namespace, n.args, n.remap_args) for n in config.nodes]
    return nodes, {name: p.value for name, p in config.params.items()}

for args in ([], ['save_dir:=/tmp/scan', 'save_frames:=failed', 'pose_topic:=/uav/_scan/pose']):
    new = camera('tools/uav/tether_scan_camera.launch', args)
    assert new[0] and any(node[0] == 'barcode_reader_camera' for node in new[0])
    assert new[1]['/barcode_reader_camera/pose_topic'] == (
        '/uav/_scan/pose')

# A full devel overlay can conceal stale imports, including optional message imports.
class RejectLegacy:
    def find_spec(self, fullname, path=None, target=None):
        if fullname in {'orange_gates.events', 'orange_gates.policy', 'orange_gates.legacy'}:
            raise AssertionError(fullname)
        if fullname.split('.')[0] in {'uav_navigation', 'tether_winch_control', 'nav_test'} or fullname == 'scripts.nav_test':
            raise AssertionError(fullname)

sys.meta_path.insert(0, RejectLegacy())
sys.path.insert(0, 'tools/warehouse_monitor')
import monitor
import console_session
import console_hardware
import p2_landing
import roof_feed
assert monitor.CameraScanTelemetry is console_hardware.CameraScanTelemetry
with patch('rospy.Subscriber') as subscribe, patch('rospy.Timer'):
    monitor.Monitor(Path('/tmp/maps')).subscribe()
    topics = {call.args[0] for call in subscribe.call_args_list}
    assert {'/winch/duty', '/winch/state', '/winch/endpoints', '/uav/_ego/bspline'} <= topics
    assert not any(t.startswith(('/tether_winch_control/', '/ugv_motion/', '/uav_nav/')) for t in topics)
aux = load_config_default(['scripts/launch/fusion_aux.launch'], 11311, verbose=False)
assert [node.name for node in aux.nodes] == ['rc_bag_recorder']
PY

bash scripts/fusion.sh --no-winch --help >/dev/null
for option in --winch --winch-ugv --winch-high-duty; do
    # --help guarantees that even a regression cannot start the fusion stack.
    code=0
    bash scripts/fusion.sh "$option" --help 2>/dev/null || code=$?
    test "$code" = 2
done
python3 -B -m unittest discover -s tools/warehouse_monitor -p test_board_uav_adapter.py

# Exclude the complete checkout and its catkin devel overlay, including stale modules.
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cp -a --parents config tools/uav tools/ugv tools/winch/winch.yaml \
    tools/orange_task/{__init__,aisle,archive,plan,profiles}.py \
    tools/warehouse_monitor/{recording_status,console_protocol,import_route,tether_tracks}.py \
    tools/warehouse_monitor/tasks.json \
    src/localization/uav_mapping/src \
    scripts/rc_record/{recording_registry.py,profiles} \
    scripts/{fusion.sh,flight_profile.py,preflight_probe.py} \
    src/navigation/orange_gates src/drivers/ugv_bridge src/localization/map_manager src/localization/uav_relocalization/config \
    src/perception/barcode_reader_camera/config/layouts/qr_top_tag_bottom.yaml "$work"
cd "$work"
export PYTHONPATH="/opt/ros/noetic/lib/python3/dist-packages:$work/src/drivers/ugv_bridge/src"
export ROS_PACKAGE_PATH=/opt/ros/noetic/share
bash -n tools/uav/missions/manual_ugv.sh
bash tools/uav/missions/manual_flight.sh --dry-run
for mission in test7; do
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
from mission_test7 import load_plan
from tools.ugv.clearance import check_corridor
from tools.ugv.robot_ssh import RobotSshClient, parse_ugv_endpoint
from tools.ugv.ugv_client import UGVClient

assert len(load_plan().ugv_legs[0]) == 31
assert parse_ugv_endpoint('ws://example.org:9091/') == ('example.org', 9091)
assert RobotSshClient('example.org').url == 'ws://example.org:9090'
assert check_corridor((0, 0, 0), (1, 0, 0), 1) == 1


assert '"$DIR/preflight_probe.py" fusion' in Path('scripts/fusion.sh').read_text()
argv = ['probe', 'fusion', '--no-mavros', '--roscore-active', '--roscore-unit', 'core',
        '--mavros-unit', 'mavros', '--mavros-pid', '', '--ev-mode', 'odom', '/laserMapping']
with patch.object(sys, 'argv', argv), patch('rospkg.RosPack'), \
        patch.object(probe, 'system_state', return_value=(object(), set(), set())), \
        patch.object(probe, 'param', return_value=False):
    assert probe.main() is None
PY
