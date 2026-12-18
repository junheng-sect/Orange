#pragma once
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Twist.h>

namespace tf_bridge {
using Rigid = Eigen::Isometry3d;
Rigid fromTransform(const geometry_msgs::Transform& transform);
geometry_msgs::Pose apply(const Rigid& map_from_local, const geometry_msgs::Pose& pose);
geometry_msgs::Pose planar(const geometry_msgs::Pose& pose, double height);
geometry_msgs::Twist rotate(const geometry_msgs::Quaternion& heading, const geometry_msgs::Twist& twist);
}
