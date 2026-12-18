# 10 Hz 保活，stamp 为本帧发布时间，frame_id 必须为 car_base。
std_msgs/Header header
geometry_msgs/Vector3 offset  # 相对车体系原点的三维偏移，m
uint8 YAW_CAR_RELATIVE=0
uint8 YAW_MAP_FIXED=1
uint8 yaw_mode
float64 yaw_rad              # 相对车头偏航或 map 绝对航向，rad
string lease_id              # 每段使用新的 UUID hex，停止后不可复用
