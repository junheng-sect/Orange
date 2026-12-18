# tf_bridge

C++14、Eigen、tf2_ros、JsonCpp。由底座在收到当前会话的场地快照后启动。无地图文件读写，无运动指令。坐标服务走独立回调队列，实时输入在同一队列中串行更新。服务线程只读冻结外参。

| 输入 | 输出 | 约定 |
|---|---|---|
| /ugv/pose | /ugv/pose_map | ugv_map 中的 XY 与 yaw，Z 使用 ugv_base_height |
| /ugv/odom | /ugv/twist_map | 要求 M65 的 `child_frame_id` 为 `base_footprint`，只旋转同一车体参考点的线速度和角速度，保留轮速时间戳 |
| /uav_reloc/pose | /uav/pose_map | uav_map 下的 uav_base 转到 map，保留完整姿态和源戳 |

只发布 map → uav_map、可选的 map → ugv_map 静态边及 ugv_map → ugv_base 动态边。uav_reloc 独占 uav_map → uav_odom。无车图时不创建 UGV 数据订阅和发布。地图错配、换代、失联后清除相关配对，收到同一会话的冲突配置后拒绝继续工作。TF 缓存本身不证明数据有效。

同一会话的首份配置若缺少身份字段、签名不符或外参无效，坐标桥持续在 `/map/frame_status` 报告 `configured=false` 和原因，不注册转换服务。修正配置后需重启底座。轮速坐标系错误仅使轮速失效，收到合规的新样本后恢复。随动端在坐标桥心跳过期时清空配对缓存，恢复后需重新收到有效车姿和轮速。

/map/to_ugv 和 /map/to_uav 接受 map 下的 PoseStamped 数组，返回对应地图帧的数组。空数组、坐标系不匹配、无车图请求车端变换、非有限值或无效旋转均整批拒绝。服务成功仅说明几何变换可用。

## 雷达安装链路

FAST-LIO 输出 camera_init 下雷达 IMU 的位置与姿态。重力桥按左乘重力对齐、右乘安装旋转得到机体姿态。重定位从同一原始里程计独立计算，随后由本节点只应用场地外参。uav_base 与雷达 IMU 共原点。飞行控制在 uav_control 处按 lever_body 补偿位置及切向速度，车载绞盘使用 uav_base。不要在本节点重复应用安装角或杆臂。
