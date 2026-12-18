#pragma once
#include <ros/time.h>
namespace tf_bridge {
struct Limits {
  double future, pose, status, reloc;
  bool fresh(const ros::Time& stamp, double ttl) const {
    const auto age = (ros::Time::now()-stamp).toSec();
    return !stamp.isZero() && age >= -future && age <= ttl;
  }
};
}
