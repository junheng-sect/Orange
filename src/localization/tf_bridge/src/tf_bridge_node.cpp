#include "tf_bridge/tf_bridge.hpp"
int main(int argc, char** argv) {
  ros::init(argc,argv,"tf_bridge");
  try {
    tf_bridge::Bridge bridge;
    bridge.run();
    return 0;
  } catch (const std::exception& e) {
    ROS_FATAL("坐标桥初始化失败 %s",e.what());
    return 1;
  }
}
