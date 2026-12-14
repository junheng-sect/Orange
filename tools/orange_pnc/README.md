# M65 指定路径控制与空车对照

车载程序 `orange_pnc` 使用 ROS Melodic 和厂家 `map_msgs`，按车图 `map` 坐标跟踪有序的前进路径。程序独立构建，保留原厂二进制、回充、定位和单点导航。Orange Pi 侧 `car_motion` 默认仍为 `vendor`。车端实测采用 `field.py` 直连，适配器通过隔离 Noetic 单测。尚未做载机、系留随动或真实障碍物验收。

## 算法与适用条件

- 轮距 0.455 m，轮径 0.170 m。差速底盘接收线速度与角速度，由原驱动完成轮速换算。对参考折线用局部弧长窗口投影，沿参考航向求有符号横偏和航向差，按弧长计算曲率。角速度由曲率前馈和误差反馈得到。转弯预留四分之一角速度给纠偏，按剩余弧长和实测余滚提前制动。控制周期目标 20 ms。
- 给定路径保留到终点。单段 2 到 1000 点，相邻 5 至 100 mm，正向速度不超过 0.15 m/s，角速度上限不超过 0.40 rad/s。test6 首点及 Q、P 停车保留 5 cm、5° 要求，两段保留同一上层行车租约。
- test7 仅在全部 `point_name` 匹配 `site.json` 中的 `scan_transfer.track_id` 且每个固定点匹配后启用转场策略。保留 10 cm、30° 运行走廊、停车与制动保护。正常制动后连续静止 2 s 即到站，不做末端调头或精度补位。两站实际偏差由板端记录。
- 使用车体外接圆及 10 cm 净空，预检包括地图、未知栅格、整段激光和起姿。运行时检查剩余路径、当前和候选指令的制动轨迹。虚拟墙清单非空、读取失败、地图不符均拒绝启动。实测地图由 `tether_test6.json` 的 ID、楼层、栅格摘要、原点和分辨率绑定。
- 默认需要两路深度扫描和激光。仅在空车、无挂载或拖缆、现场确认全高度净空、有实体急停人员的实验区，才可显式选择 `--supervised-laser-only`。约 20 cm 高的水平激光看不到全部障碍。曾经收到数据的深度源断流仍中止。
- 只在 `/robot_driver` 发布的 `/navi_cmd_vel` 上识别驱动对近期指令的回传、受限平滑和衰减。其他速度源、原厂活动目标、地图变化、定位或反馈失效、控制循环超时和外部停止会中止。同步发布者识别是运行监视，底盘未提供可验证的硬件独占锁。测试时禁止其他操作者发车。
- 障碍触发 `HELD` 并发零。清障满两秒且停稳后显式请求恢复。单段总超时 45 s，含停等。故障不自动继续。上位心跳每次回显递增序号，超时 0.30 s。车端独立输出线程检查控制更新间隔，超过 0.11 s 置零。进程完全失效时仍依赖底盘超时、现场人员和实体急停。

## 离线验证

从本工具目录运行。按本机环境设置 `SIM_WS` 指向 Orange-Sim 根目录，`LOG_ANALYSIS_DIR` 指向实验主库。复用 2026-12-07 的固定 S 线和 2026-12-12 的 ABC 栅格对照。模型是 Orange-Sim 的 DriveResponse 与 WheelFeedback，未运行三维 Gazebo 或真实节点。

```bash
build="$(mktemp -d)"
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build"
ctest --test-dir "$build" --output-on-failure
python3 -B simulate.py --sim "$SIM_WS" --outputs "$LOG_ANALYSIS_DIR/outputs" --binary "$build/pnc_replay" --out "$build/scenarios"
g++ -std=c++14 -O2 obstacle_replay.cpp -o "$build/guard"
python3 -B obstacle_replay.py --sim "$SIM_WS" --binary "$build/guard" --out "$build/obstacle"
```

test7 直线模拟可单独执行 `python3 -B simulate.py --scan-transfer --sim "$SIM_WS" --binary "$build/pnc_replay" --out "$build/test7"`，无需历史包。

## 车端安装与回退

地面确认 M65 和板端没有活动控制会话后，执行 `python3 -B deploy.py install --pin-board orange`。安装动作仅编译、测试、核对版本并在板端登记二进制摘要，不启动控制器。板端适配器须同步绑定该发布包版本和站点摘要。未安装新版本时旧版只能准备 test6，禁止旧版执行 test7。

从本工具目录执行，设置 `CAR_ROSBRIDGE_URL`，仅在可信网络使用。安装通过仓库已有 `/robot_ssh` 接口传输校验过的源码，由车端普通账号在 `~/.local/share/orange_pnc` 独立构建。每版保留源码、构建日志和二进制，按压缩包 SHA-256 前 16 位命名。不开机自启。

```bash
python3 -B deploy.py install
python3 -B deploy.py shadow
python3 -B deploy.py status
```

启动行依次为 PID、进程起始时钟、会话 key 和版本。观测模式不发布速度。只读预检可用 `python3 -B field.py --mode check --out "$NEW_DIRECTORY"`，结果目录必须尚不存在。先停止任务并复核静止，再用 `python3 -B deploy.py stop --key "$KEY"` 退出对应进程。退出校验 PID、启动时钟、程序路径和 key。若状态为 `other_activity` 或停车未确认，保留中止记录，独立确认厂家活动状态、导航结束和底盘静止，禁止通过重启清除活动标志来发车。

车端 `drive` 显式启用输出，每次启动生成新 key。使用 `car_motion.launch` 时显式指定 `path_backend:=orange pnc_key:="$KEY"`。切回 `path_backend:=vendor` 前须结束任务、确认停稳并退出车端自研进程。禁止行驶中热切换。实验版没有修改常驻服务、默认任务或网页。

| 接口 | 语义 |
|---|---|
| `/orange_pnc/path` | 与厂家相同的 `map_msgs/PoseEntryList`，每点 session_id 相同，由本次 key 和一次性后缀组成 |
| `/orange_pnc/status` | `std_msgs/String` JSON，含 id、seq、drive、ready、state、reason、stopped、s、cross 等，ready 为空表示输入检查通过 |
| `/orange_pnc/heartbeat` | `std_msgs/String`，会话 ID 和最近状态序号，用空格分隔 |
| `/orange_pnc/resume`、`/orange_pnc/stop` | 前者要求当前会话 ID，后者接受停止请求 |
| `/car_motion/resume_path` | 上层 `std_srvs/Trigger`，仅 orange 后端可用，复核租约与净空后请求恢复 |
| `/car_motion/stop`、`/navi_stop` | 保留上层停止和厂家停止通道，车端收到停止后禁止继续发非零速度 |

## 对照与复算

每个 `field.py` 进程仅跑一段。正式数据目录按 `{orange,vendor}{1,2,3}main-{PBCQ,QDAP}` 命名。两端控制使用相同 70 点、速度字段和测试场地，原厂按需补转。轨迹行驶横偏 10 cm、切向航向差 30°，独立监视器的指令保护为 0.18 m/s 和 0.55 rad/s，实测速度保护为 0.20 m/s 和 0.55 rad/s。超限中止，不自动补跑。原厂导航会在客户端掉线后独立运行，现场须能直接停止底盘。

`python3 -B verify.py "$EXPERIMENT"` 复核原始遥测、路径回显和停稳。用 `python3 -B compare.py "$EXPERIMENT"` 生成 PNG、交互 HTML、CSV 和 JSON。轨迹按各半圈共同覆盖段每厘米取首次到达坐标。完整走过路径而在补转中止的试次只进入贴线统计。完成率、停站和时间单独报告。用时为两次派发至到站复核时长之和，包含必要补转，排除段间重新预检和额外停车观察。位置由同一车载定位给出。

算法参考 [差速路径跟踪与限速](https://robotik.informatik.uni-wuerzburg.de/telematics/download/icra2007/PathFollowingTalk.pdf)、[曲率调速](https://arxiv.org/abs/2305.20026) 和 [碰撞监视](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)。
