# 三档系留绕线器控制

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

根据 MID360S 定位判断无人机与固定出线点的距离变化，通过 TCP 向绕线器发送
`DUTY=<整数>#`。电机始终向收线方向施力，DUTY 越大力矩越大；放线由无人机拉动。
本包不控制飞机，不发送飞行设定值。

## 固定起飞点手飞

飞机静置在起飞点，线盘周围留出空间，在板端执行：

```bash
~/catkin_ws/scripts/tether_fixed_test.sh --flight
```

固定锚点入口在 TCP 连通、飞控状态新鲜且已连接上锁后，默认以 DUTY 220 预收 2.5 秒，约每 0.8 秒补发。显式传入较低的 `--high-duty` 时，预收也受该值限制。预收结束发送 0，静置 0.5 秒再启动 FAST-LIO。预收期间飞控解锁、状态失效、TCP 异常、Ctrl+C 或 SIGTERM 均会中止，并尝试写入 0。归零写入失败会中止定位启动；设备没有张力或归零执行回读。用 `--no-prewind` 可跳过预收，mock 模式也跳过。通道 6 录包，降落上锁后 Ctrl+C 退出。

## 移动小车锚点

在板端仓库根目录运行。首先参考 [car_bridge 标定说明](../../localization/car_bridge/README.md) 选定地图对。真实模式读取 `WINCH_HOST`、`WINCH_PORT` 或板端私有 `tools/car_web/winch.local.json`，也可在仓库私有 `.env` 中设置这两个变量。地址为设备的数字 IPv4，端口默认 8080。缺少地址时，脚本在启动定位或发送命令前报错。

| 入口 | 用途 |
|---|---|
| `./scripts/tether_car_test.sh --handheld --mock` | 手持联调，保留实机阈值与档位，绞盘传输使用 mock |
| `./scripts/tether_car_test.sh --handheld` | 手持联调并连接真实绞盘，收到第一帧定位前也会尝试发送回落值 0 |
| `./scripts/tether_car_test.sh --flight` | 独立手飞，默认上锁态以 DUTY 220 预紧 2.5 秒（回 0 静置 0.5 秒）后再启动 fusion 和通道 6 录包，着地上锁后 Ctrl+C；`--no-prewind` 可跳过预紧 |
| `./scripts/tether_car_test.sh --attach --mock` | 接入另一个任务的定位核心，核对地图和车桥实际加载的外参，按需补启重定位或车桥；去掉 `--mock` 使用真实绞盘 |

可覆盖 `--map`、`--map-frame`、`--reloc-config`、`--winch-config` 和 `--car <主机>:9090`。交互终端使用 tmux 会话 `tether_car`，默认按固定起飞点同款分步骤事件方式输出（加 `--verbose` 可恢复每秒打印坐标与速度），每次日志和连续 bag 位于 `~/test_data/tether_car_test/<启动时间>/`。`--no-record` 关闭连续 bag，flight 的 RC 录包仍由通道 6 控制。接入模式退出只收尾本次创建的进程。

`anchor_mode:=car` 对应 `config/winch_car.yaml`。地图地面为零，车定位原点高 0.20 m，车体出线偏移为 [0, 0, 0.20] m，因此出线口在 `map` 系中高 0.40 m。机端挂点默认取重定位的雷达 IMU 原点。控制器按无人机时间在相邻车位姿间插值，最大间隔 0.30 s；平移线性插值，车体航向沿最短弧插值。车数据使用板端接收时间，网络延迟仍会影响同步精度。

对 0.4 s 内至少 4 个距离样本拟合斜率。按下方相同门限逐级收线，距锚点 0.10 m 内保持 LOW。时间配对中断、机车定位失效、静态外参变化或 TCP 出错都会触发回落 0。处理原因后运行 `rosservice call /tether_winch_control/set_enabled true` 显式恢复。启动等待、故障原因以及最后一次 TCP 写入均可在 `/tether_winch_control/status` 查看。

`/tether_winch_control/endpoints` 为 `geometry_msgs/PoseArray`，帧名 `map`，时间取本次计算的无人机帧；前两个位置依次是车端出线口、机端挂点，姿态字段为单位四元数。联合页在板端联动期间从这两个位置画线。终端、连续录包和通道 6 bag 使用同一组话题。

现场依次验证两位置静态误差、mock 双动、真实绞盘手推和低空双动。单独移动车、单独移动飞机、双方相向和同向同速都要观察；在 mock 阶段断开车数据，检查 1.5 s 内进入 FAULT 并保持锁存。几何距离衡量端点直线间距，实际放线长度与张力需现场观察。

## 参数

日常修改 `config/winch.yaml`，保存后重启绕线器节点生效；没有运行时热更新。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `auto_enable` | `true` | 启动后定位与通信就绪时自动启用；设为 false 恢复手动启用 |
| `transport` | `tcp` | 实机 TCP；`mock` 不产生网络流量 |
| `controller.low_duty` | 0 | 放线、静止、等距离横移时的低档 |
| `controller.mid_duty` | 130 | 慢收 |
| `controller.high_duty` | 140 | 中收 |
| `controller.slack_enter_m` | 0.15 m | LOW 期间端点斜距从最大值缩短这么多即进入 MID；设为 0 关闭该入口 |
| `controller.slack_retract_sec` | 1.0 s | 松线触发后的收线保持时间，不延迟安全早退 |
| `controller.slack_abort_depart_speed_mps` | +0.03 m/s | 达到该拉远速度立即中止松线收线 |
| `controller.fallback_duty` | 0 | 启动禁用、故障、停用和正常退出时的输出 |
| `tcp.host` / `tcp.port` | 板端配置 / 8080 | 设备 IPv4 地址、端口 |
| `tcp.timeout_sec` | 0.5 秒 | 分别限制连接和发送；允许大于 0、不超过 5 秒 |
| `tcp.resend_sec` | 1 秒 | 稳定档位的重发间隔，最小 0.05 秒 |
| `odom_topic` | `/fastlio/odom_world` | `nav_msgs/Odometry` |
| `controller.frame_id` / `child_frame_id` | `drone_odom` / `drone_base` | 严格检查消息坐标系 |
| `controller.anchor` | `[0, 0, 0]` | 固定出线点在当次 drone_odom 坐标系中的坐标（米） |
| `controller.attachment_offset` | `[0, 0, 0]` | 雷达 IMU 到挂线点的偏移，按机体轴表达（米） |

四个 DUTY 均必须是 **0～500 的整数**，拒绝浮点数、布尔值、越界值，且要求
`low_duty < mid_duty <= high_duty`。这是设备原始指令值，不是 0～1 比例，也不是测量力矩。
允许配置 0 不代表本包已验证设备 DUTY=0 时的机械行为。

MID360S 的重力对齐桥接输出姿态对应机体，但位置基点仍是雷达 IMU。
`anchor` 必须按本次定位原点填写，不能默认 FAST-LIO 原点就在绕线器出线点。
FAST-LIO 重启或重定位后，需要核对坐标再启用；零偏移仅适用于实际几何关系符合时。
挂线点位置计算为 `p_odom + R(orientation) * attachment_offset`。

## 判定与异常行为

固定和移动锚点都启用累计松线判定。速度条件未触发而斜距已缩短 0.15 m 时，状态为 `MID`，原因是 `accumulated slack`。此时保持收线 1 s，期间进入近锚区或达到拉远速度门限会立即回 LOW；快速靠近仍可按原条件升 HIGH。保持期满，径向速度仍低于 −0.02 m/s 时继续按速度收线，否则回 LOW。退出收线时从当前距离重新累计，不会因同一段缩短量反复触发。

使用源时间戳窗口内的距离最小二乘拟合计算径向速度，不读取 `Odometry.twist`。
固定锚点窗口 0.30 秒、至少 3 帧。径向速度低于 −0.05 m/s 持续 0.15 秒后由 LOW 进入 MID。进入 MID 后，低于 −0.13 m/s 再持续 0.15 秒才升到 HIGH。速度回到 −0.10 m/s 及以上时 HIGH 降到 MID，回到 −0.02 m/s 及以上时直接回 LOW。距出线点不超过 0.10 m 时直接回 LOW。
定位超时默认 0.5 秒；时间戳异常、帧错误、位置跳变、无效四元数和样本不足均锁定故障。
跳变上限为 `position_jump_slack_m + max_position_speed_mps * dt`，默认 0.05 米和 3 m/s。
源数据和接收年龄都被检查；看门狗使用墙钟线程，ROS `/clock` 停止也会检测接收超时。
拟合窗口及迟滞会产生切换延迟，距离是几何间距，不是实际放线长度或张力。

| 状态 | 自动目标 | TCP 行为 |
| --- | --- | --- |
| DISABLED | 无 | 发送 fallback_duty |
| MANUAL | 无 | 桌面独占，板端暂停所有写入 |
| LOW | low_duty | 发送低档 |
| MID | mid_duty | 发送慢收档 |
| HIGH | high_duty | 发送中收档 |
| FAULT | 无，保持锁定 | 尝试发送 fallback_duty |

默认 `auto_enable: true`：板端持有控制权时，**TCP 模式启动即发送 fallback_duty**，等待足够新鲜定位及
TCP 写入成功后，自动进入 LOW，随后按距离变化切换，无需调用启用服务。
首次启用前若定位或网络暂未就绪，会持续等待恢复；首次自动启用后不再自动重试启用。
运行期间故障仍保持锁定，可排查后重启节点或调用启用服务恢复。
显式调用停用服务会取消尚未完成的启动自动启用，也不会立即被自动打开。
通信失败锁定故障，即使里程计继续到达，也只重试低档，直到通信恢复并人工重新启用。
正常退出在发送线程结束前进行一次有超时限制的 fallback 发送；强制杀进程、断电或
网络中断时无法保证低档送达，设备可能保持上一条指令。设备端看门狗不在本次实现范围内。

## TCP 协议和状态

**手动操作使用网页接管入口。** 设备接收的帧形如 `DUTY=130#`。

使用 Python 标准库 socket，无需运行 shell 或安装 nc。每条命令新建连接，发送 ASCII
文本，不带换行，随后关闭写端并关闭连接。不等待或解释设备应答。
独立线程只保留最新目标，变化时立即唤醒，稳定时周期重发；连接期间目标被替换则放弃
旧值，不积压历史指令。已开始发送的单条指令无法撤回，后续发送使用最新值。
退出低档与在途发送串行执行，不会在最终低档之后补发高档。

- 启停服务：`/tether_winch_control/set_enabled`，`std_srvs/SetBool`。
- 状态话题：`/tether_winch_control/status`，`WinchStatus`，默认 20 Hz。
- `target_duty` 表示自动控制目标；DISABLED/FAULT 时 `command_valid=false`、目标为 NaN，
  此时实际发送策略由 `fallback_duty` 决定。
- `last_sent_duty`、`last_send_time` 是最近成功 socket 写入值及 Unix 墙钟时间，初始为 NaN/0。
  `communication_error` 是最新通信错误，成功写入后清空；清空不解除 FAULT。
- 没有设备执行回报：`hardware_feedback_valid=false`，`applied_duty=NaN`。
  服务返回成功只代表接受启停请求，不代表电机已执行。mock 的发送状态始终 NaN/0。

## 板端运行

先确认 MID360S 正常发布定位。本 launch 只启动绕线器，不启动或重启雷达。
首次启动前修改 anchor 和 attachment_offset。以下实机命令启动即发送低档：

```bash
ssh orange
source /opt/ros/noetic/setup.bash
cd "$ORANGE_ROOT"
catkin build tether_winch_control
source "$ORANGE_ROOT"/devel/setup.bash
source "$ORANGE_ROOT"/scripts/ros_net.sh
roslaunch tether_winch_control tether_winch.launch
```

另一个板端终端：

```bash
source /opt/ros/noetic/setup.bash
source "$ORANGE_ROOT"/devel/setup.bash
source "$ORANGE_ROOT"/scripts/ros_net.sh
rostopic echo /tether_winch_control/status
# 默认自动启用，无需以下启用命令；它保留用于故障恢复或 auto_enable=false：
rosservice call /tether_winch_control/set_enabled 'data: true'
rosservice call /tether_winch_control/set_enabled 'data: false'
```

观察定位判断而不发送网络命令：

```bash
roslaunch tether_winch_control tether_winch.launch simulation_values:=true
```

`simulation_values:=true` 明确覆盖 transport 为 mock；仍需外部定位。

## 自动验证（不连接真实绕线器）

板端执行：

```bash
source /opt/ros/noetic/setup.bash
source "$ORANGE_ROOT"/devel/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s "$ORANGE_ROOT"/src/drivers/tether_winch_control/test -v
cd "$ORANGE_ROOT"
catkin run_tests tether_winch_control
catkin_test_results build/tether_winch_control/test_results
```

单元测试使用 localhost 随机端口。rostest 使用隔离的 ROS Master 和 localhost:18080，
注入 drone_odom/drone_base 里程计，验证实际 YAML、状态、服务、掉定位、错误帧、TCP 中断恢复、
人工重新启用和正常退出。测试不使用硬件 IP；请保持本机测试端口 18080 空闲。

无需 ROS 的轨迹模拟：

```bash
PYTHONPATH="$ORANGE_ROOT"/src/drivers/tether_winch_control/src \
python3 "$ORANGE_ROOT"/src/drivers/tether_winch_control/scripts/simulate_winch \
  --low-duty 0 --mid-duty 130 --high-duty 140 --csv /tmp/tether_winch_trace.csv
```

模拟只使用 mock，命令行参数独立于 YAML。构建和自动测试不能替代设备通信、实际力矩、
温升及飞行测试。本包没有张力、电流或放线长度反馈。


### 网页手动接管

真实 TCP 发送、预收和关闭时的最后一次写入都经过同一个板端文件锁。控制权及交接版本保存在板端用户的 `~/.local/state/orange-winch/authority.json`。电脑经 SSH 确认板端让权后直接控制设备。节点保持发布遥测，`mode=MANUAL` 时板端停止写入。此时 `set_enabled` 无法恢复自动；在接管页面点「归还板端」，电脑先写零。有自动节点时由节点检查输入和 TCP 后从 LOW 开始；没有自动节点时只归还控制权，之后启动的任务按原流程预检、预收。TCP 节点从启动到关闭持有 controller.lock，使归还操作能区分这两种情况。
