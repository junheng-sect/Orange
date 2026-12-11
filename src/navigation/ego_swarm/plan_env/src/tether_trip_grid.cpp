// A test5 process owns one fresh GridMap. Its parent's pipe closes even on SIGKILL.
// If the trip terminates airborne, keep fusing until PX4 reports landed AND disarmed.
#include <plan_env/grid_map.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/State.h>
#include <poll.h>
#include <unistd.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "tether_trip_grid");
  ros::NodeHandle node("~");
  ros::NodeHandle planner("/drone_0_ego_planner_node");
  std::string map, prior;
  if (argc != 2 ||
      !node.getParam("/drone_nav/config/map_id", map) || map != argv[1] ||
      !planner.getParam("grid_map/prior_grid_file", prior)) {
    ROS_ERROR("trip map and resident planner configuration do not match");
    return 1;
  }
  GridMap grid;
  grid.initMap(node, planner, true);
  ros::WallTime state_at, landed_at;
  bool disarmed=false, landed=false;
  auto state = node.subscribe<mavros_msgs::State>("/mavros/state", 1,
    [&](const mavros_msgs::State::ConstPtr& m) {
      const double age = (ros::Time::now() - m->header.stamp).toSec();
      disarmed = m->connected && !m->armed && age >= -.05 && age < 2.;
      state_at = ros::WallTime::now();
    });
  auto ext = node.subscribe<mavros_msgs::ExtendedState>("/mavros/extended_state", 1,
    [&](const mavros_msgs::ExtendedState::ConstPtr& m) {
      const double age = (ros::Time::now() - m->header.stamp).toSec();
      landed = m->landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND && age >= -.05 && age < 1.;
      landed_at = ros::WallTime::now();
    });
  ros::WallTime released;
  auto owner = node.createWallTimer(ros::WallDuration(.1), [&](const ros::WallTimerEvent&) {
    pollfd pipe{STDIN_FILENO, POLLIN, 0};
    if (poll(&pipe, 1, 0) <= 0 || !(pipe.revents & (POLLHUP|POLLERR))) return;
    const auto now = ros::WallTime::now();
    if (released.isZero()) released = now;
    if (state_at <= released || landed_at <= released) return;
    if (disarmed && landed && (now-state_at).toSec()<2. && (now-landed_at).toSec()<1.) {
      ROS_INFO("trip ended on ground; closing occupancy grid");
      ros::shutdown();
    }
  });
  ROS_INFO_STREAM("trip grid started for " << map << ", prior=" << prior);
  ros::spin();
}
