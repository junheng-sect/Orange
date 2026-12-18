#include "tf_bridge/transforms.hpp"
#include <cmath>
#include <stdexcept>

namespace tf_bridge {
namespace {
Eigen::Quaterniond unit(const geometry_msgs::Quaternion& q) {
  Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
  if (!std::isfinite(r.norm()) || r.norm() == 0) throw std::invalid_argument("无效四元数");
  return r.normalized();
}

template<class V> Eigen::Vector3d vector(const V& v) {
  Eigen::Vector3d p(v.x, v.y, v.z);
  if (!p.allFinite()) throw std::invalid_argument("非有限位置或速度");
  return p;
}

template<class V> void assign(V& v, const Eigen::Vector3d& p) {
  if (!p.allFinite()) throw std::invalid_argument("变换结果非有限");
  v.x=p.x(); v.y=p.y(); v.z=p.z();
}

geometry_msgs::Pose pose(const Eigen::Vector3d& p, const Eigen::Quaterniond& q) {
  geometry_msgs::Pose out;
  assign(out.position,p);
  out.orientation.x=q.x(); out.orientation.y=q.y();
  out.orientation.z=q.z(); out.orientation.w=q.w();
  return out;
}
}

Rigid fromTransform(const geometry_msgs::Transform& transform) {
  Rigid out = Rigid::Identity();
  out.linear() = unit(transform.rotation).toRotationMatrix();
  out.translation() = vector(transform.translation);
  return out;
}

geometry_msgs::Pose apply(const Rigid& t, const geometry_msgs::Pose& in) {
  return pose(t*vector(in.position), Eigen::Quaterniond(t.linear())*unit(in.orientation));
}

geometry_msgs::Pose planar(const geometry_msgs::Pose& in, double height) {
  auto p = vector(in.position);
  p.z() = height;
  const auto r = unit(in.orientation).toRotationMatrix();
  const double heading = std::atan2(r(1,0),r(0,0));
  return pose(p, Eigen::Quaterniond(Eigen::AngleAxisd(heading,Eigen::Vector3d::UnitZ())));
}

geometry_msgs::Twist rotate(const geometry_msgs::Quaternion& heading, const geometry_msgs::Twist& in) {
  const auto r = unit(heading).toRotationMatrix();
  geometry_msgs::Twist out;
  assign(out.linear,r*vector(in.linear));
  assign(out.angular,r*vector(in.angular));
  return out;
}
}
