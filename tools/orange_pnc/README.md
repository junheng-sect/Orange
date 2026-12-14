# OrangePNC 车端模块

取自 `orange-pnc@93377fe` 的固定路线控制器及其必要依赖。主仓保留当前 test6、test7 对接和停车凭证。运行门限由 [thresholds.yaml](../../config/thresholds.yaml) 提供，修改后需要重新构建。

## 离线验证

在仓库根目录运行。此构建只编译控制器测试和回放程序。

```bash
out=$(mktemp -d)
cmake -S tools/orange_pnc -B "$out"
cmake --build "$out" -j2
ctest --test-dir "$out" --output-on-failure
python3 -B tools/orange_pnc/test_bundle.py
```

`threshold_header.py` 读取 orange_gates 校验后的快照。构建目录中的 thresholds.hpp 与安装包内的头文件均由此生成。安装包同时绑定车图、固定转场路径和 thresholds_sha256。板端按版本检查二进制和 site.json 的摘要，车端每次状态回显配置摘要。缺失或不一致须在地面重新核验，旧版只允许释放既有进程。

运行中循环间隔超过 60 ms 只计 0304。控制和应答超时共用 500 ms。输出线程独立置零并锁存，过期后不能被迟到更新复活。该变动延长了可能持续输出旧速度的时间。障碍、定位、控制权竞争、人工急停和驾驶模式检查独立有效。已触发 HELD 后必须重新确认停稳、清障并由现场人员明确请求恢复。

本机离线编译与模拟车不能替代 M65 Melodic 编译、驱动验证或停车距离实测。

## 下深度相机与空扫描

M65 的 HP60C 下路由原厂驱动发布 `/ascamera_hp60c/depth0/points`，投影为 `/camera01_scan`。正常有限测距直接参加避障。扫描的 361 格全部为正无穷时，OrangePNC 在独立的 ROS 回调队列处理点云，使用消息时刻的 TF 变换至 `base_footprint`，按纳秒时间戳精确配对。驱动消息的 `range_max` 不能代表原厂投影截断距离。

- 高度 0.15–1.10 m 内，整个投影扇区没有水平距离 ≤1.50 m 的点，且正前 ±20° 内按角格中心选取的每格均有至少 100 个远点，才能确认为有效空帧。具体键见 [0704 速查](../../doc/错误码与告警速查.md)。空帧只清除下路旧障碍，其他传感器独立判定。
- 控制线程只消费有界队列中的摘要。配对期间沿用仍有效的旧证据，按原采集时间计算 0.25 s 有效期。过期、错帧或迟到的旧结果不能清除更新的障碍。坏帧、近障矛盾或覆盖不足时拒绝放行，已进入 HELD 仍须停稳、清障并显式恢复。
- 查看 `/orange_pnc/status.lower_depth` 和每段报告的同名字段。`fresh` 反映当前有效性，`state` 显示配对或判定状态，`verified_empty` 为累计验证次数。`last_failure` 保留最近一次失败，结合 `rejected`、`missed`、`drops` 的增量判断是否仍在发生。另有最弱角格点数 `min_bin_points`、单帧和峰值耗时 `cloud_ms`、`peak_ms`。上路无帧时双深度模式仍会报告 `camera_scan`。
- 监护模式允许未接入深度的初始状态。一旦收到下路扫描，即使首帧尚未核验成功，也不能以未接入为由跳过检查。

在隔离的 Noetic 容器中，另开空的回环 ROS Master 并指定非默认端口。下面的测试只使用私有模拟点云话题，注入 TF 延迟并检查真实回调队列、旧证据过期和恢复。

```bash
export ROS_MASTER_URI=http://127.0.0.1:11675 ROS_HOSTNAME=127.0.0.1
out=$(mktemp -d)
python3 -B tools/orange_pnc/threshold_header.py "$out/thresholds.hpp"
g++ -O2 -std=c++14 -I"$out" tools/orange_pnc/test_lower_camera_ros.cpp \
  $(pkg-config --cflags --libs roscpp tf2_ros tf2_geometry_msgs) -o "$out/roscam"
timeout 10s "$out/roscam"
```
