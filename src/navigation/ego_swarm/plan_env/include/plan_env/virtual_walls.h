#pragma once
#include <plan_env/prior_grid.h>
#include <map>

namespace plan_env {
// Immutable surveyed volumes in rack-aligned coordinates. The file digest
// binds the axes and extrinsics to the task verified by map_manager.
class VirtualWalls {
 public:
  VirtualWalls(const std::string& path, const std::string& expected_sha,
               const std::string& map_id, const std::string& map_sha);
  void align(const Eigen::Isometry3d& map_from_odom, double resolution);
  PriorCell classify(const Eigen::Vector3d& center_odom) const;
  std::string wallId(const Eigen::Vector3d& center) const;
  bool clearBox(const Eigen::Vector3d& center,const Eigen::Vector3d& pad) const;
  const std::string& digest() const { return digest_; }

 private:
  using Box = Eigen::AlignedBox3d;
  std::vector<Box> walls_, rooms_;
  std::vector<std::string> ids_;
  struct Bin {std::vector<size_t> walls,rooms;};
  std::map<std::pair<int,int>,Bin> bins_;
  const Bin* bucket(const Eigen::Vector3d& p) const;
  std::string digest_;
  Eigen::Isometry3d axes_ = Eigen::Isometry3d::Identity(), from_odom_;
  Eigen::Vector3d pad_;
};
}
