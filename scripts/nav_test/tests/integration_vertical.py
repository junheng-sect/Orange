"""Exercise the vertical runner over loopback ROS with a mock FCU and no hardware."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import rospy
import yaml
from mavros_msgs.msg import ParamValue
from mavros_msgs.srv import ParamGet, ParamGetResponse
from std_msgs.msg import Bool
from traj_utils.srv import CheckTrajectoryResponse
from integration_outdoor_full import Fixture, nav
from nav_indoor_takeoff_land import VerticalFlight

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from preflight_probe import write_config
from vertical_profile import MAP, TASK


class VerticalFixture(Fixture):
    climb_height = .65
    tether = None

    @property
    def ground_level(self):
        return -.101126 if self.scenario in ('platform_030', 'platform_050') else 0.

    def estimator_at_rest(self):
        if self.ground_level < 0 and self.climb_timer is not None and self.land_timer is None:
            return time.monotonic() - self.climb_timer < 1.1
        return super().estimator_at_rest()

    def publish(self):
        phase = self.runner.s.phase if self.runner else None
        if self.scenario == 'drift' and phase == 'TAKEOFF' and self.landed == 2:
            self.position[0] += .20
        if self.scenario == 'landing_drift' and phase == 'LANDING':
            self.position[1] += .20
        if self.scenario == 'takeover' and phase == 'HOVER':
            self.mode = 'POSCTL'
        if self.scenario == 'normal' and self.land_timer is not None and self.land_state == 'TOUCHED':
            # Exercise the runner when it samples a latched trigger after touchdown.
            self.vertical_status['land_press_source'] = 'near_ground_slowdown'
        if self.tether:
            self.tether.publish(phase, self.position[2])
        super().publish()

    def check(self, req):
        if self.scenario == 'early_arm':
            self.armed = True
            time.sleep(.15)
        if self.scenario == 'map_occupied':
            return CheckTrajectoryResponse(valid=False, reason='occupied footprint')
        return super().check(req)


def verify_launch_reload(directory):
    # Apply the parameters roslaunch will upload, with both launches sharing one master.
    profile = Path(__file__).resolve().parents[1] / 'indoor_fly_nav.yaml'
    for name, height, expected in (
            (TASK, .73, (.73, True, -.20, .20)),
            ('test_indoor6', .5, (.50, False, .1, .10)),
            ('legacy', 1., (1., False, .1, .10))):
        path = directory / (name + '.yaml')
        doc = yaml.safe_load(profile.read_text())
        write_config(doc, Path(doc['config']['map_id']).expanduser(), False, path, name, height, .20)
        params = yaml.safe_load(subprocess.check_output([
            'roslaunch', '--dump-params', 'drone_navigation', 'navigation.launch', 'config:=' + str(path)], text=True))
        for key in ('takeoff_height', 'vertical_test_guard', 'bounds_min', 'vertical_test_land_vel'):
            full = '/drone_nav/config/' + key
            rospy.set_param(full, params[full])
        assert (rospy.get_param('/drone_nav/config/takeoff_height'),
                rospy.get_param('/drone_nav/config/vertical_test_guard'),
                rospy.get_param('/drone_nav/config/bounds_min')[2],
                rospy.get_param('/drone_nav/config/vertical_test_land_vel')) == expected, name


def main(out, scenario):
    assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:11452'
    rospy.init_node('vertical_fixture')
    if scenario == 'normal':
        out.mkdir(parents=True, exist_ok=True)
        verify_launch_reload(out)
    fixture = VerticalFixture()
    fixture.reset(scenario)
    fixture.map_id = MAP
    fixture.position[:2] = [.38, -.12]
    fixture.yaw = .35
    height = 1.8 if scenario == 'height_limit' else fixture.climb_height
    land_vel = .15 if scenario in ('normal', 'speed_mismatch') else .10
    fixture.vertical_status = dict(vertical_test_height=height,
                                   land_press_source=None,
                                   vertical_test_land_vel=.10 if scenario == 'speed_mismatch' else land_vel)
    if fixture.ground_level < 0:
        height = .30 if scenario == 'platform_030' else .50
        with fixture.lock:
            fixture.position[2] = fixture.ground_level
            # The base fixture's climb_height is the endpoint in local coordinates.
            fixture.climb_height = fixture.ground_level + height
        fixture.vertical_status['vertical_test_height'] = height
    out.mkdir(parents=True, exist_ok=True)
    if scenario.startswith('tether_'):
        os.environ['ORANGE_WINCH_STATE_DIR'] = str(out/'authority')
        from vertical_tether_fixture import TetherFixture
        fixture.tether = TetherFixture(out, scenario)
    cfg = rospy.get_param('/drone_nav/config')
    cfg['map_id'] = MAP
    write_config({'config': cfg}, Path(MAP), False, out/'navigation.resolved.yaml', TASK, height, land_vel)
    rospy.set_param('/drone_nav/config', cfg)
    if scenario == 'normal':
        rospy.Service('/mavros/param/get', ParamGet,
                      lambda req: ParamGetResponse(req.param_id == 'MPC_TKO_RAMP_T', ParamValue(real=1.2)))
    permits = []
    subscription = rospy.Subscriber('/drone_nav/vertical_test_permit', Bool, lambda m: permits.append(m.data))
    args = SimpleNamespace(tether_fixed=bool(fixture.tether), preview=False, out=str(out), height=height, delay=1., land_vel=land_vel,
                           hover=0. if scenario=='zero' else .3)

    class Runner(VerticalFlight):
        def __init__(self, *services):
            super().__init__(*services)
            fixture.runner = self

    try:
        with patch.object(rospy, 'init_node'), patch.object(nav, 'PREFLIGHT_MAP_TIMEOUT', 1.5):
            code = nav.run_full(args, Runner, TASK)
        flight = json.loads(next(out.glob('flight_*.json')).read_text())
        goal = json.loads(next(out.glob('goal_*.json')).read_text())
        success = scenario in ('normal','zero','platform_030','platform_050','tether_normal')
        assert (code == 0) == success, (scenario, flight.get('reason'))
        assert flight['end'] == goal['end'] == ('SUCCEEDED' if success else 'ABORTED')
        assert not goal['legs'] and not fixture.goals
        assert flight['parameters'] == dict(height=height, hover=args.hover, delay=1., land_vel=land_vel)
        assert flight['MPC_TKO_RAMP_T'] == (1.2 if scenario == 'normal' else None)
        if success:
            assert [p['phase'] for p in flight['phases']] == [
                'PREFLIGHT','WAIT_ARM','COUNTDOWN','OFFBOARD_ENTRY','TAKEOFF','HOVER','LAND_REQUEST','LANDING','DONE']
            assert flight['hover_end_wall'] - flight['hover_start_wall'] >= args.hover
            assert len(flight['preflight_checks']) == 1 and flight['landing_states']
            assert flight['home_odom'][:2] == [.38,-.12]
            for phase in ('preflight', 'armed'):
                endpoint = flight[phase + '_takeoff_endpoint']
                assert abs(endpoint['home_odom_z'] - fixture.ground_level) < 1e-6
                assert abs(endpoint['relative_height_m'] - height) < 1e-6
            assert abs(flight['takeoff_stable_relative_height_m'] - height) < 1e-6
            assert flight['touchdown_disarmed']['landed'] == 1 and not flight['touchdown_disarmed']['armed']
            expected_source = 'near_ground_slowdown' if scenario == 'normal' else None
            assert flight['touchdown_disarmed']['land_press_source'] == expected_source
            assert any(s['state']['land_press_source'] == expected_source for s in flight['landing_states'])
            assert flight['takeoff_request_wall'] < flight['hover_start_wall'] < flight['land_request_wall']
        else:
            deadline = time.monotonic()+1.
            while False not in permits and time.monotonic()<deadline:
                time.sleep(.02)
            assert False in permits
            why = dict(early_arm='解锁', map_unknown='预检等待', map_occupied='occupied', height_limit='限高',
                       tether_manual='手动接管', tether_before_takeoff='绞盘', tether_tcp_loss='绞盘', tether_silent='绞盘',
                       drift='水平偏移', takeover='模式', stale_landing='断流', landing_drift='水平偏移',
                       speed_mismatch='任务 0.15，配置 0.15，网关 0.1')[scenario]
            assert why in flight['reason'], flight['reason']
        airborne = success or scenario in ('tether_manual','tether_tcp_loss','tether_silent','drift','takeover','stale_landing','landing_drift')
        assert fixture.takeoff_count == int(airborne)
        assert fixture.land_count == int(success or scenario in ('stale_landing','landing_drift','tether_silent'))
        assert len(fixture.requests) == int(airborne)
        if fixture.tether:
            fixture.tether.verify()
        print('PASS vertical ' + scenario, flush=True)
    finally:
        subscription.unregister()
        fixture.close()
        if fixture.tether:
            fixture.tether.close()
        fixture.server.action_server.stop()
        rospy.signal_shutdown('vertical scenario complete')


if __name__ == '__main__':
    main(Path(sys.argv[1]), sys.argv[2])
