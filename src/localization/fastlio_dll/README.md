# FAST-LIO2 + DLL

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

在 ROS Noetic 上为现有 FAST-LIO2 约 10 Hz 的里程计叠加地图纠偏。配准核心采用 [DLL 固定版本](https://github.com/robotics-upo/dll/tree/04623521a21e809f8b695d65a141387fb9b1a2f9) 的距离场与四自由度优化，使用原地图坐标建立 0.10 m 网格。

## 新版自动任务

test4～7 使用[同一个观察进程管理器](../../../tools/uav/dll_observer.py)，经主定位确认后以低优先级启动。固定和车载手飞关闭。室内沿用 `config/indoor.yaml`。网页任务在本趟目录写入 `dll.log`、地图与配置指纹 `dll_observer.json`，启动失败时检查 `dll_unavailable.txt`。终端独立任务的观察目录位于 `~/test_data/nav_test/`，由标记的 `run` 字段定位。

原重定位节点独占 `drone_map → drone_odom`。DLL 不修改外部定位、EGO 输入、READY 或中止条件。监控按同一帧比较主定位与 DLL，切换趟次时仅复用同图已确认初值。失锁和退出时对照值不可用，CH6 主录包继续。轻量包增加 `/dll_localization/pose`、`/dll_localization/correction`、`/dll_localization/status` 和 `/nav_test/observer`。原始点云需独立采集。

## 手持 A → B → A 的单包两组对照

1. 在 A 标记机体位置和朝向，飞控保持上锁，通道 6 先拨到关闭位。从电脑执行：
   ```bash
   ssh -t orange 'cd ~/catkin_ws && exec ./scripts/nav_test12.sh --no-dll'
   ```
2. 室外重定位确认后拨通道 6 开包，看到「录包中」后在 A 静止至少 20 秒。手持到 B 放稳 10 秒；按标记放回 A，再静止 10 秒。关闭通道 6，看到「已封包」后按 Ctrl+C 收尾。B 和沿途应在共用子图内。选能看到两个朝向的固定墙面的 B 点。
3. 在板端用实际 bag 路径运行，输出目录须是新目录：
   ```bash
   bag="$HOME/test_data/nav_test/<时间>_test12/<录制文件>.bag"
   "$ORANGE_ROOT/src/localization/fastlio_dll/scripts/replay_aba.sh" "$bag" "${bag%.bag}_aba"
   ```
   入口默认用 11 月 5 日室外原图计算 A 的双窗口初值，校验同源地图哈希后用截图裁图完整回放 DLL。原始 FAST-LIO2 的局部轨迹乘以固定的 A 初值作为基线。已有 CSV 的 `fixed_map_*` 字段使用首个 DLL 校正，两组评分使用 `odom_*` 重新计算。在线重定位时间与离线初值时间分别记录。

`aba.json` 记录输入哈希、各传感器时段和断流、共同初值、静止窗口、ICP 五个初值及配准质量，以及两组在 B 刚放稳、B 末段、返回 A 的 XYZ 差、水平误差、有符号高度差和三维距离。B 的前后窗口各 1 秒，参考使用中间 4 秒原始扫描，先依 FAST-LIO 标定转到雷达 IMU 原点。原始观测仅在已测地图体积和室外量程内评分。回 A 用各自出发和返回静止段的中位位置相减。每个窗口都报告同一批预期扫描及有效帧数，DLL 仅采纳 TRACKING 状态。定位缺帧、B 静止段缺失或 ICP 共识/几何质量不足时，对应读数为空，保留其余可用项；完整报告退出码 0，部分报告退出码 2。

时间标注相对包中第一帧原始雷达。记录的本地里程计仅用于识别静止段和传播粗略朝向。B 的默认 ICP 粗位置来自仅按 A 对齐的本地里程计，五种扰动检验局部收敛；独立地标粗值可用 `--b-hint X Y Z IMU_YAW_DEG` 指定（`drone_map` 中的雷达 IMU 原点和航向）。多个中途停顿时，用 `--b-at 秒数` 指认 B 停顿内的时刻。上述参数也可加在完整回放命令的末尾。已有回放可单独重算，例如：

```bash
source "$ORANGE_ROOT"/devel/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$ORANGE_ROOT"/src/localization/fastlio_dll/scripts/analyze_aba.py \
  "${bag%.bag}_aba" --b-at 85 --output "${bag%.bag}_aba/aba_review.json"
```

B 参考衡量先验图内的一致性。初值、同一地图的系统误差和重复场景会影响结论。

## 独立室外手飞对照

在 Orange 根目录使用 `scripts/nav_test12.sh --dry-run` 检查配置。去掉 `--dry-run` 后按原有流程确认地面状态，通道 6 低位待命。默认录制原始雷达、IMU、主定位和 DLL 对照，`--no-dll` 仅关掉对照。`tmux attach -t nav12` 接回会话。着地上锁后关闭通道 6 并等待封包，Ctrl+C 收尾。独立录包器为 `rosrun fastlio_dll record_outdoor_dll`。

回放脚本从同一原始包重新生成 FAST-LIO 里程计和静态 TF，再用原重定位算法得到已确认的 A 点初值。共同初值保存在 `common_seed.json`，历史对照目录可直接读取原初值。输出目录须为新目录，分析不读取其他算法的轨迹。

## 室外裁图

截图选区存放于 `$HOME/test_data/mapping/20261105_114605_outdoor_screenshot_roi`。先把截图的透视边界投影到地图参考地面，再按所得 XY 多边形和原高度带筛选 PCD，保留选中点的原始密度。相机反推和裁图边界分别保存在 `roi_source.json` 和 `manifest.json`。`prepare_outdoor_map.py --xy-polygon` 可复现裁图。

该裁图单独做起飞区粗定位时出现候选歧义。此次离线 DLL 性能回放使用同一历史包在同源原图坐标下已经确认的初值。回放脚本只在初值文件明确声明 `reuse_same_source_map_frame` 且两个子图记录的原图 PCD 及元数据哈希一致时接受这种复用。

```bash
root="$HOME/test_data/fastlio_dll/20261117"
ws="$ORANGE_ROOT"
source "$ws/devel/setup.bash"
DLL_REPLAY_CONFIG="$ws/src/localization/fastlio_dll/config/outdoor_large_field.yaml" DLL_STARTUP_TIMEOUT=240 \
  "$ws/src/localization/fastlio_dll/scripts/replay.sh" \
  "$HOME/test_data/mapping/20261105_114605_outdoor/raw.bag" \
  "$HOME/test_data/mapping/20261105_114605_outdoor_screenshot_roi" \
  "$root/screenshot_roi_replay_$(date +%Y%m%d_%H%M%S)" \
  "$root/screenshot_roi_trial/dll_seed.json"
```

10 cm 距离场预算为 1280 MiB。`summary.json` 包含从读取 PCD 到距离场完成的时间、配准耗时分项以及局部里程计帧间隔。收包间隔使用 1× 回放时的 ROS 时钟。

## 实机旁路录包

按原有方式启动 FAST-LIO2、重力桥及同一地图的 `drone_reloc`。在香橙派另开终端，加载当前 Orange 检出。

```bash
source "$ORANGE_ROOT/devel/setup.bash"
source "$ORANGE_ROOT/scripts/ros_net.sh"
rosrun fastlio_dll record_observation.sh \
  "$HOME/test_data/mapping/20261021_110311_indoor" \
  "$HOME/test_data/fastlio_dll/flight_$(date +%Y%m%d_%H%M%S)"
```

录包可以在重定位确认之前启动。起飞前保持静止，用下列命令查看 DLL，等状态变为 `TRACKING`。结束时在录包终端按 Ctrl+C，等待 `observation.bag` 写完，一起保留 `map.sha256` 和 `rosparams.yaml`。原始雷达会占用约 4 MB/s。

```bash
rostopic echo /dll_localization/status
```

`observe.launch` 也可单独启动旁路节点，传入绝对路径 `map_dir:=...`。使用独立裁图时，再用 `legacy_map_dir:=...` 指向原重定位地图。节点在建场前验证裁图清单中的原图 PCD、原图元数据、裁图 PCD 和裁图元数据 SHA-256。旁路只从同一原重定位节点发出的已确认结果、健康状态和匹配的实时 TF 接收初值。它检查初值时间晚于本次重力对齐，固定 TF 重置或原定位失效后清掉旧会话的输出。TF 由原重定位节点发布，DLL 结果通过独立话题录制。

飞行包可用 `python3 "$ORANGE_ROOT/src/localization/fastlio_dll/scripts/summarize_replay.py" <录制目录>` 导出按时间戳匹配的 XYZ 和航向差。原定位与 DLL 使用同一个局部姿态参考点。差值反映两种估计的变化。

## 香橙派回放

在已编译的 Orange 工作空间执行。依赖 FAST-LIO、重力桥、重定位和建图工具。

```bash
source /opt/ros/noetic/setup.bash
source "$ORANGE_ROOT/devel/setup.bash"
rosrun fastlio_dll replay.sh "$bag" "$map" "$output"
```

输出目录须是新目录。默认用回环地址的 ROS master（11471，可用 `DLL_REPLAY_PORT` 指定另一个端口）。脚本只播放 `/livox/lidar` 和 `/livox/imu`，重力桥以 `send_to_mavros=false` 运行。脚本默认调用现有重定位程序计算初值，也可把同一 bag 和地图的重定位 JSON 作为第四个参数复用。

结果包括 `result.bag`、`trajectory.csv`、`candidates.csv` 和 `summary.json`。轨迹 CSV 中的 `fixed_map_*` 用第一条被 DLL 接受的校正投影全程局部轨迹，便于与持续纠偏在同一坐标下比较。输入 SHA-256、初值和日志也保存在结果目录。

验证旁路和录包入口时，在 `replay.sh` 的第一个参数加 `--observe`。它会使用同包同地图的离线初值，在独立 master 上模拟旧重定位接口，注入错地图和旧会话初值，再提交有效结果。bag、统计和验收结果位于输出目录的 `observer/` 子目录。

## 接口与坐标

| 接口 | 数据 |
|---|---|
| 输入 `/Odometry`、`/cloud_registered_body` | 按扫描结束时间精确配对，点云已去畸变，使用雷达 IMU 原点 |
| 输入 `/tf_static` | 复用重力桥发布的 `drone_odom→camera_init` |
| 输入 `/fastlio/odom_world` | 沿用约 10 Hz 本地输出及既有 `drone_base` 语义 |
| 输入 `/dll_localization/seed` | `TransformStamped`，当前局部会话的 `drone_map→drone_odom` 初值，可替换启动初值 |
| 输出 `/dll_localization/pose` | `PoseStamped`，地图坐标下的 `drone_base` 位姿，位置仍为雷达 IMU 原点 |
| 输出 `/dll_localization/correction` 和 `/tf` | `drone_map→drone_odom`，使用校正生效时的本地位姿时间戳 |
| 输出 `/dll_localization/status` | `DiagnosticArray`，候选测量、最后接受和生效时间、质量指标与拒绝原因 |

局部姿态与点云沿用已有安装角和激光—IMU 外参，飞控继续负责现有 EV 杆臂补偿。DLL 以当帧雷达 IMU 为 yaw 旋转支点，只估计位置与航向。局部里程计下一帧起采用已接受的校正。初次定位和恢复需要三帧一致的结果。连续拒绝或校正超龄时先保留上一次校正，进入有限范围搜索。搜索失败后，状态进入 `WAITING_FOR_SEED`。恢复诊断时一并查看校正龄期。

普通回放由 DLL 发布 `drone_map→drone_odom`。旁路模式的 `correction` 只作为对照数据，且初值只来自原重定位。回放使用一组新的节点和 master。
