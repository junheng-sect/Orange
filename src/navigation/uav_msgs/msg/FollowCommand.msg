# 10 Hz 保活，stamp 为本帧发布时间，frame_id 必须为 ugv_base。
std_msgs/Header header
geometry_msgs/Vector3 offset  # XY 为车体系起飞点偏置，Z 为目标相对 ugv_base 的地图高度，m
float64 roof_z_m             # 起飞控制点相对 ugv_base 的地图高度，m；与目标高度之差用于竖直投影
uint8 YAW_UGV_RELATIVE=0
uint8 YAW_MAP_FIXED=1
uint8 yaw_mode
float64 yaw_rad              # 相对车头偏航或 map 绝对航向，rad
string lease_id              # 每段使用新的 UUID hex，停止后不可复用
