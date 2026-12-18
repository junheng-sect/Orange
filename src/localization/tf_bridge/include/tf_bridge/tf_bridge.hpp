#pragma once
#include "tf_bridge/transforms.hpp"
#include "tf_bridge/validity.hpp"
#include <atomic>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <map_manager/FrameStatus.h>
#include <map_manager/SiteConfig.h>
#include <ugv_bridge/UGVStatus.h>
#include <tf_bridge/ToUGV.h>
#include <tf_bridge/ToUAV.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>

namespace tf_bridge {
class Bridge {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Bridge();
  void run();
 private:
  using Pose = geometry_msgs::PoseStamped;
  using Config = map_manager::SiteConfig;
  using Health = ugv_bridge::UGVStatus;
  void configure(const Config::ConstPtr&);
  void health(const Health::ConstPtr&);
  void reloc(const std_msgs::String::ConstPtr&);
  void vehicle(const Pose::ConstPtr&);
  void aircraft(const Pose::ConstPtr&);
  void velocity(const nav_msgs::Odometry::ConstPtr&);
  void status(bool force=false);
  bool convert(const std::vector<Pose>&, const Rigid&, const std::string&,
               std::vector<Pose>&, std::string&);
  bool toUGV(ToUGV::Request&, ToUGV::Response&);
  bool toUAV(ToUAV::Request&, ToUAV::Response&);

  ros::CallbackQueue services_;
  ros::NodeHandle nh_, slow_;
  ros::Timer heartbeat_;
  ros::ServiceServer to_ugv_, to_uav_;
  ros::Subscriber config_sub_, ugv_sub_, uav_sub_, odom_sub_, health_sub_, reloc_sub_;
  ros::Publisher status_pub_, ugv_pub_, uav_pub_, twist_pub_;
  tf2_ros::StaticTransformBroadcaster fixed_;
  tf2_ros::TransformBroadcaster moving_;
  std::string session_, signature_, digest_;
  Limits limits_{};
  std::atomic<bool> conflict_{false};
  Config::ConstPtr config_;
  Rigid ugv_, uav_;
  Health health_;
  ros::Time reloc_stamp_, ugv_after_, uav_after_;
  geometry_msgs::Quaternion heading_;
  map_manager::FrameStatus out_;
  bool ugv_ok_=false, uav_ok_=false;
  std::string previous_, twist_error_;
};
}
