# RC 开关触发录包（rc_record）

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

> 位置：`"$ORANGE_ROOT"/scripts/rc_record/`（属于 Orange 仓库）。
> 融合快速启动：`cd "$ORANGE_ROOT"/scripts && ./fusion.sh`
> —— 本录包节点在附属组 `launch/fusion_aux.launch` 里（节点退出自动重启，不连带定位核心），
> 用 `RC_BAG_PREFIX`/`RC_BAG_DIR` 把包名前缀（默认 `noprop`）与输出目录传进来。
> 逐项体检入口：`./start_handheld_test.sh`（会 ping 雷达、核对飞控参数、测频）。
> 两个入口共用同一把锁，互相排斥。下面的说明也可单独手动启动。

`bag_recorder_node.py`：把遥控器某个通道（默认**通道 6**）当录包开关，拨到触发位就开一个
标准 ROS1 bag，离开触发位后再保留 1 s 尾巴关包。配合飞控 `SDLOG_MODE=3`（AUX1）可以做到
**一个开关同时开始/停止 bag 与 ulog**。

直接用 rosbag Python API 写包（不 fork `rosbag record`），策略抽成不依赖 ROS 的纯模块，
bag 名用六位序号 + 状态文件，崩溃最多留空号、绝不复用编号。

## 文件

| 文件 | 说明 |
|---|---|
| `bag_recorder_node.py` | 节点本体：订阅 `/mavros/rc/in` 判定触发，写 bag，发布状态 |
| `rc_record_policy.py` | 纯策略状态机（去抖 / 尾巴 / 防半截包），无 ROS 依赖，可离线测 |
| `sequence_allocator.py` | 六位序号 bag 路径分配（锁 + 原子写 + fsync） |
| `rc_record.yaml` | CH6 参数、目录、前缀和兼容旧录包器的话题清单 |
| `profiles/*.yaml`、`recording_registry.py` | 共用话题、专题依赖、消息类型、诊断频率与任务规则 |
| `start_rc_record.sh` | 启动包装：加载 yaml + `exec python3 bag_recorder_node.py`；也是 launch 里的 `<node type>` |
| `package.xml` | 仅用于让 rospack/roslaunch 定位本目录（不参与 catkin 构建，见文末备注） |
| `test_rc_record_policy.py` | 策略与序号分配器的离线测试（27 项断言） |
| `test_rc_record_e2e.sh` | 端到端测试：隔离 Master + 假 RC/位姿/control_mode 发布器，自动翻转开关验收发，并检查 latch 话题开包补写 |

## 与飞控 ulog 配对（关键）

飞控侧这条链路已经就绪：`RC_MAP_AUX1 = 6`（AUX1 已经映射到通道 6）。
PX4 logger 在 `SDLOG_MODE=3` 下的判据是源码里的
`desired_state = (manual_control_setpoint.aux1 > 0.3f)`，而 `aux1` 由 PWM 归一化
（1000→−1、1500→0、2000→+1），**约等于 PWM > 1650 µs 才是「记录位」**。

所以：

- 本节点默认 `active_high: true`、`rc_threshold: 1650`，与 ulog 同向 —— 开关拨到
  **PWM 大的那一侧**，bag 与 ulog 一起开始；离开则一起停。
- `SDLOG_MODE` 是 **reboot_required** 参数，改完要重启飞控才生效：

```bash
rosservice call /mavros/param/set "{param_id: 'SDLOG_MODE', value: {integer: 3, real: 0.0}}"
# 或 QGC 里把 SD Logging 的 Logging Mode 设成 "while manual input AUX1 >30%"
```

- 若你的遥控器上该开关「拨下」输出的是低电平，ulog 不会开始。两个选择：
  1. 用拨上去的那一侧当录制位（推荐，改遥控器习惯而已）；
  2. 在遥控器里把该通道**反向**（这样拨下 = 高电平），本节点不需改动；
  3. 只想让 bag 单独触发、不在乎 ulog，则设 `active_high: false`
     （但此时 bag 与 ulog 不同步，本节点的启动日志会显示 `active_high=low`）。

**先确认极性**（起飞前必做，一次就够）：

```bash
rostopic echo /mavros/rc/in    # 看 channels[5]（通道 6）在两个位置各是多少 us
```

节点自己也会在 PWM 变化 ≥25 µs 时限频打印 `通道 6 PWM=xxxx us -> 触发=True/False`，
直接看它的日志就能对照出来。

## 用法

```bash
cd "$ORANGE_ROOT"/scripts/rc_record

# 1) 先有 ROS Master：由一键脚本拉起 MAVROS（或手动 roslaunch mavros px4.launch）
# 2) 前台启动录包节点
./start_rc_record.sh

# 临时覆盖输出（不改 yaml）
RC_BAG_PREFIX=handheld RC_BAG_DIR=~/test_data/bags ./start_rc_record.sh

# 一体化（推荐）：MAVROS + 雷达/FAST-LIO + 本节点一起起，默认前缀 noprop
cd "$ORANGE_ROOT"/scripts && ./fusion.sh
# 逐项体检版（ping 雷达 / 核对飞控参数 / 测频 / 等 EKF）：
cd "$ORANGE_ROOT"/scripts && ./start_handheld_test.sh
```

状态话题（便于在另一个终端观察）：

```bash
rostopic echo /rc_record/status      # state=REC/IDLE bags=N last=<当前包> rc_valid=... healthy=...
rostopic echo /rc_record/bag_path    # latched："OPEN <path>" / "CLOSED <path>"
rostopic echo -n 1 /rc_record/health # 实时接收、写入计数和封包验收状态
```

产出：`~/test_data/bags/handheld_000001.bag`、`000002`、… 序号状态文件
`~/test_data/bags/.handheld_sequence`（与今天的 `20260919_*.bag` 等时间戳命名的包不冲突）。

## 按分析专题录包

新版任务使用 [rc_record_simple.yaml](../../tools/uav/rc_record_simple.yaml)。精简主包选取 `/ugv/goal`、`/ugv/path`、`/ugv/stop`、`/ugv/state`、`/ugv/loc_score`、`/ugv/status` 和 `/ugv/motor_lock`。主包补录 /map/site_config、/map/status、/map/frame_status、/uav/pose_map、/ugv/pose、/ugv/odom。车端变换结果为 `/ugv/pose_map` 与 `/ugv/twist_map`。命令只在实际发布时写入，test7 等待本趟开包后再归位。默认录包和专题选择均不会订阅旧控制节点的话题。历史消息类型和诊断规则保留在 profiles，供 Bag Review 与归档分析读取。

默认不设置 `RC_RECORD_SECTIONS`，保持完整的日常轻量清单。需要收窄时，可在 Bag Review 勾选专题，点「录包清单」复制变量。在仓库根目录可先运行以下**离线预览**，不需要 ROS 或板端。

```bash
python3 scripts/rc_record/recording_registry.py --prefix uav_test7 --sections position velocity lambda
python3 scripts/rc_record/recording_registry.py --sections lambda --json
```

在板端将 `RC_RECORD_SECTIONS=position,velocity,lambda` 放在原录包器启动命令前，或在启动底座录包模块前导出同名环境变量。也支持 ROS 私有参数 `~record_sections` 的字符串或列表。当前 3 项组合订阅 10 个话题，含飞控状态、着地和时间同步。只选 `lambda` 订阅 6 项。订阅范围在录包器启动时确定，任务切换只改变新段的目录、前缀和质量检查规则。已经启动的常驻节点不会被网页修改。恢复默认时取消环境变量并在任务结束后按原流程重新启动录包器。

- 自定义 `RC_RECORD_CONFIG` 中显式的 `topics` 优先，其次是环境变量，再次为 ROS 专题参数。自动任务的 DLL 随本趟启停，点云开关独立生效。专题选择不会开启原始、导航、配准点云，也不会控制车包或飞控记录。
- 原有 `rc_record.yaml` 兼容旧启动方式，扩展话题请改 [共用配置](profiles/README.md)。消息类须已在板端生成。选择只影响本次启动的 CH6 机包，其他独立采集脚本沿用原规则。
- 每次开包固定本段的专题、规则和配置 SHA-256，写入两份 JSON。Bag Review 对照版本和实际输入提示差异。缺项仅告警，不改变控制逻辑。

## 录包质量与实验快照

在监控页点 `recorder` 或本趟的「录包配对」查看。CH6 的启停、去抖和尾录规则不变，检查只告警，不改变任务或飞控状态。飞机端开包时直接写最终的 `.bag` 文件名。以当前会话的活动路径、心跳和 `OPEN`、`CLOSED`、`CLOSE_FAILED` 判定状态，不能仅凭文件名确认收尾。切换会话时如果已有活动包，下一次开包才进入新目录。

录制前和录制中，节点约每秒发布一份 `/rc_record/health`（`std_msgs/String` JSON）。发布者连接、最近 4 秒接收频率和实际写入是三种不同证据。开包重置段内计数，关包冻结，静态补写计入写入数。频率按录包器收到消息时的单调时钟计算。状态流中断或首批样本不足时页面会提示。

每段由独立低优先级进程在原包旁生成两个文件。例如 `tether_test5_000001.bag` 对应以下记录，同目录连录也不会共用结果。

| 文件 | 记录内容 |
|---|---|
| `tether_test5_000001.recording_quality.json` | 包大小、SHA-256、时长、写入与读回数量、平均频率、最长间隔、首尾缺口、重复时间戳、异常详情 |
| `tether_test5_000001.experiment_config.json` | 开包时间、当时检出的 Git 提交与工作区状态、录制配置、ROS 参数、地图 ID、可用的先验地图哈希、同任务且时间相交的唯一一份 flight JSON 中的任务参数 |

参数快照读取开包时的 ROS 参数服务器，包含 FAST-LIO、导航等已配置项。仅保存 MAVROS 缓存中现有的部分数值参数，不主动从飞控拉取参数。缺失、不可用或匹配不唯一时写入 `notes`，飞控版本和记录时的飞控参数优先核对配对 ULog。Git 状态描述开包时的检出，无法证明所有常驻节点都已重启到该版本。快照不复制私有配置或未提交的源码。

巡检任务准备时，底座把进程已加载的门限值和指纹写入 `flight_*.json` 的 `thresholds`。MN 和导入巡检另存 `inspection_profile`，含标准档或实验档、升降与随动的速度和加速度倍率、车档。首站专用车档仅描述进站。逐站目标、悬停覆盖和回撤顺序以 `track` 为准。留档异常记录在 `parameter_notes`，原任务校验仍独立执行。

`uav_mn_four*` 开包时，审计进程额外各读一次 `/uav/pace_profile`、`/uav_ego/row_profile`、`/uav/loaded_config`、`/uav_ego/grid_map` 和 `/map_manager/virtual_walls_active_sha256`。白名单包括节点档位、规划限值、降落策略、控制边界、栅格几何、增量及滚动状态、地图管理与 EGO 各自加载的虚拟墙指纹。回读值用于对照当时配置，不能说明某段实际速度或车辆动作。缺少回读时不从现有工程补值，不增加飞控、车端或绞盘查询。

封包后读回索引、数据记录并解码必录的轻量消息。检查与录制使用不同进程，同一份脚本启动的检查串行读盘。按 [recording_quality.py](recording_quality.py) 的任务规则核对必录项，明确要求录制的原始雷达、导航或配准点云也会检查。只有持续观测到已解锁 OFFBOARD 至少 2 秒才检查实际目标覆盖，按整包统计写入和读回条数。

- `bad` 表示必录项缺失、写入或读回失败、计数不符等。
- `warn` 表示采样过慢、间隔超过诊断频率下限对应的三个周期、首尾缺口超过 0.5 秒和两个周期中的较大值，或有重复时间戳。
- `ok` 表示本次录包规则通过。它不能排除所有原始载荷位错误，也不证明实际飞行成功。录制器优先按非零消息头写入时间，间隔异常可能来自源时间戳。

等待封包检查结束后再复制结果。机包、M65 回传和 ULog 配对独立核验。异常断电可能导致索引或检查文件缺失。此流程不修改旧包，也不负责从飞控取回 ULog。仅涉及这里的 CH6 录包器，其他独立录制程序沿用各自的规则。

## 参数（`rc_record.yaml`，命令行也可用 `_name:=value` 覆盖）

| 参数 | 默认 | 说明 |
|---|---|---|
| `rc_topic` | `/mavros/rc/in` | 触发源话题 |
| `rc_channel` | `6` | 1-based，与飞控 `RC_MAP_AUX1` 一致 |
| `rc_threshold` | `1650` | µs 阈值 |
| `active_high` | `true` | true: PWM ≥ 阈值触发；false: PWM ≤ 阈值触发 |
| `confirm_samples` | `3` | 连续 N 拍一致才认账（去抖，20 Hz 下约 0.15 s） |
| `release_tail_s` | `1.0` | 松手后继续录的尾巴；期间重新拨下则继续同一个包 |
| `rc_warn_timeout_s` | `5.0` | 多久收不到 RC 就告警 |
| `stop_on_rc_loss` | `false` | false: 丢遥控也不截断正在录的包 |
| `bag_directory` / `bag_prefix` | `~/test_data/bags` / `handheld` | 输出位置与包名前缀 |
| `record_raw_cloud` | `false` | true 额外录 `/livox/lidar`（约 +5 MB/s，需先 source devel） |
| `record_nav_cloud` | `false` | 开启后录制 `/uav/_ego/cloud`，可用 `RC_RECORD_NAV_CLOUD=true` 覆盖。显式列入 `topics` 也会录制。 |
| `record_registered_cloud` | `false` | true 额外录 `/cloud_registered`（约 +3 MB/s）；可用 `RC_RECORD_REGISTERED_CLOUD=true` 覆盖 |
| `status_rate` | `2.0` | `/rc_record/status` 频率 |
| `topics` | 见 yaml | 录制话题；类型必须在共用 profiles 中登记，否则启动时跳过并报错 |
| `latched_topics` | 见 yaml | 只在变化时发布的 latch 话题：平时缓存最新一条，开包时先补写当前值（时间记为开包时刻）；须同时在 `topics` 里 |

`/fastlio/velocity`、`/cloud_registered` 的标准消息类型不依赖导航包构建。
`/cloud_registered` 默认不订阅、不录制；需要时启用 `record_registered_cloud`，
或在自定义 `topics` 中显式指定。导航状态、轨迹和 TF 的默认清单见 yaml；
`/tf_static` 与重定位结果在开包时补写缓存值。

## 控制话题记录

旧版标记控制包已退役。默认列表保留三个历史控制话题，便于与飞控设定值对照复盘进场及到位读码过程。

| 话题 | 类型 | 内容 |
|---|---|---|
| `/front_marker_control/control_mode` | `std_msgs/String` | 状态机阶段 ALIGN / YAW_SAMPLING / POSE_ALIGNING / POS_HOLD / RETREAT，只在变化时发布（latch） |
| `/front_marker_control/status` | `std_msgs/String` | 状态文本（门控原因、目标、采样统计），变化时和定时发布 |
| `/front_marker_control/position_error` | `geometry_msgs/Vector3Stamped` | 视觉位置误差（机体系） |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 实际发给飞控的 setpoint（20 Hz，门控不通过时为零速度） |

`control_mode` 只在变化时发布，开包前收到的那一条录不进包，所以它在 `latched_topics` 里：
节点平时缓存最新一条，开包时先补写一条当前值，包里第一条就是开包时刻所处的阶段。
控制节点没跑时这些话题没有消息，不影响录包。

## 新版车机与 DLL 记录

车载任务记录 `/ugv/pose_map`、`/ugv/twist_map`、`/map/status`、`/ugv/loc_score` 及 `/winch/*`。绞盘 duty 是发送值，不能作为电机实际反馈。历史机包的 `/ugv_motion/status`、`/uav_nav/*`、旧系留任务状态及 `/tether_winch_control/*` 仍按原注册类型解读。

同一录包器复用订阅。自动任务通过 `/nav_test/observer` 标记本趟，将标记和 `/dll_localization/{pose,correction,status}` 写入轻量机包。网页派发时核对任务前缀与目录，终端独立入口保留原有包前缀。手飞不写这四路，自动任务也不默认打开原始雷达。需要重新配准或 ICP 时使用[独立室外对照](../../src/localization/fastlio_dll/README.md)。

## 行为约定

- 只有先看到过「有效且未触发」的电平才允许开包 —— 节点重启/respawn 时若开关已在触发位，
  不会凭空生成半截包，要等你先松开再拨下。
- 去抖 + 尾巴：抖动不会产生碎片包；一次连续的拨下→松手只得到一个包。
- RC 丢失不截断正在录的包（`stop_on_rc_loss: false` 时），链路恢复后照常按松手关包。
- 尾巴到期由 5 Hz 心跳驱动，不依赖 RC 数据，所以丢遥控也不会漏关包。
- 写包失败或开包失败 → 记录为 fatal，停止接受新触发（并 shutdown 节点），不会静默丢数据。
- 收到 SIGINT（Ctrl+C / start_handheld.sh 收尾）会正常 close 包写索引。
- bag 内消息时间戳优先用 `header.stamp`（与 `rosbag record` 同口径），无 header 的用接收时刻。

## 验证

```bash
python3 test_rc_record_policy.py     # 纯逻辑，27 项断言
python3 -B -m unittest discover -s . -p 'test_recording_*.py'  # 离线 rosbags 和板端 rosbag 分别覆盖
./test_rc_record_e2e.sh              # 隔离 Master + 假 RC，验证真的开/关包
```

E2E 脚本会在临时目录里用 `channels[5] = 1000/2000/1000/2000/1000` 的脚本翻转开关，
期望得到 **2 个** bag，各含 pose 和 WinchStatus 消息且都已正常收尾（无残留 `.bag.active`）；
`control_mode` 只在开包前发过（ALIGN，两个包之间又发 POS_HOLD），每个包里应正好有开包时补写的那一条。
换端口跑：`./test_rc_record_e2e.sh 11378`（避免和别的 Master 撞）。

## 备注

- 这仍然不是 catkin 包：不在 `src/` 下，不参与 `catkin build`，也不产出任何可执行文件。
  为了能进 `launch/fusion_aux.launch` 的 `<node>`（ROS1 要求 `pkg` 能被 rospack 找到、`type`
  是包目录里的可执行文件），目录里放了一个**仅用于定位**的 `package.xml`，`type` 直接
  复用 `start_rc_record.sh`。代价是启动前要把 `scripts/` 加进 `ROS_PACKAGE_PATH`：
  `fusion.sh` 里已经做了，手动 `roslaunch` 时要自己 `export`，否则报
  `cannot find package rc_record`。
- 触发与 ulog 都依赖飞控能收到 RC（`COM_RC_IN_MODE=3` 已开）。若遥控器没绑，
  `/mavros/rc/in` 不会有数据，节点会告警「收不到 RC 数据」且不录任何包。
