# Orange

Orange 是 Orange Pi 5 Max 上的 ROS 1 Noetic 工作空间，用于仓库无人机的激光惯性定位、先验地图导航和货架扫码。板端连接 MID-360S、相机与 PX4，Ubuntu 开发机通过 Docker 编译和测试。工作空间按功能分目录组织 ROS 包。

## 当前调试入口

本轮现场测试于 2026-12-31 结束。标签 `field-20261231` 保存板端运行代码、配置及合并后的回归测试和说明。各阶段的实飞覆盖和中止情况以逐趟记录为准。私有签名任务、实测地图和本机配置单独保存。

车机调试完成前只用 SSH 终端，暂停 Monitor 桌面端、网页端、安装包和任务分发开发。沿用公共底座及已有任务，未实飞的改动只在本地提交。板端上线后先核对现场基线，在隔离目录完成验证，地面检查通过后再由飞手决定是否实飞。

在板端仓库根目录运行。以下命令都不启动车辆或飞机。

```bash
./patrol --list                # 支持的组合
./patrol D05                   # 默认只预检 15 号点云增量版
./patrol D05 --simulate        # 模拟巡检和拍照
./patrol D05 --ego virtual     # 旧固定增量虚拟墙版的预检
./patrol D05 --ego column      # 已飞拍照版的预检
./patrol D05 --stage 14        # 14 号独立对照，现场点云任务从 15 号开始
./patrol D05 --stage 14 --simulate  # 单独模拟这一项，不接真实设备
./patrol S203 --stage 18       # 双廊第一廊右排 203 点预检
./patrol D07 --stage 19        # 第一廊左进右出 406 点预检
```

| 路线 | 默认速度与计时 | 拍照 | EGO |
| --- | --- | --- | --- |
| D05 · 56 点 | S2/C3，分段计时 | 开 | 15 号点云先验和固定增量 |
| D06 · 58 点 | 仅首段进站提速，无分段计时 | 关 | 原先验和柱状膨胀 |
| D07 · 406 点 | K 点出发，标准速度，无分段计时 | 关 | 原先验和柱状膨胀 |

**点云任务按 15 → 16 → 18 → 19 逐项验收。** 17 号仅保留预检和隔离模拟，已关闭现场启动。14 至 17 号共用 D05 第一走廊 8 站 56 点和 M65 原图补洞 39 格版，逐点拍照。18、19 号全程关闭拍照和扫码。六项均采用 S2/C3、分段计时，每列首末点悬停 1 秒，中间点 0.5 秒，保留下降收线补停。每趟只选一个阶段，不与单项开关混用。先核对板端实际模式和设备，再由飞手决定是否进行本项实飞。上一项未通过时停止推进，不自动切换或重试。

| 阶段 | 无人机静态先验 | 膨胀 | 水平窗口 | 地图线程 |
| --- | --- | --- | --- | --- |
| 14 | 虚拟墙 | 柱状 | 固定 40 × 17 m | 串行 |
| 15 | 双廊点云 | 增量 | 固定 40 × 17 m | 串行 |
| 16 | 双廊点云 | 增量 | 滚动 16 × 16 m | 串行 |
| 17 · 仅离线 | 双廊点云 | 增量 | 滚动 16 × 16 m | 并发 |
| 18 · S203 | 双廊点云 | 增量 | 滚动 16 × 16 m，85 层 | 串行 |
| 19 · D07 | 双廊点云 | 增量 | 滚动 16 × 16 m，85 层 | 串行 |

18 号沿用 15、16 号的第一廊起点和朝向，车头朝入口 K。从右排 D1R-B11-C01 扫到 D1R-B01-C03，末列沿原列回降六段后返顶。19 号先用原厂 App 到双廊入口 K，结束原厂导航。第 175 点后逐层回降再跨 B10，203 到 204 点在端墙低位换排，406 点后再次逐层回降返顶。回降均不计点。预检命令加 `--simulate` 可单独模拟。原 `--points 203` 和不指定阶段的 `./patrol D07` 仍选用原版路线及先验。

**现场净空**　15 至 19 号沿用实飞路线的点云先验、机体与系留检查。地面检查车图占用、未知格及车体扫掠范围。14 号保留[结构墙](tools/rack_inspection/README.md#结构墙与车图核验)对照。随车换列和转弯的 `FOLLOWING` 没有独立的空中实时点云轨迹检查，二维车载激光不能覆盖全部高度。必须事先核实地面、上空、突出货物和绳路净空。

15 至 17 号由实飞计时版 D05S2C3T 派生。15 至 19 号使用双廊 B-clear 和 `prior_grid_rack.bin`。核对计划、地图管理和 EGO 的点云先验指纹一致。18、19 号现场使用串行签名版 S203P18 1.0.3 和 D07P19 1.3.6，启用输出前仍核对本趟准备快照、签名和底座会话。并发开关及回读均须为 false，缺失或错配禁止派发。模式回读见归档参数表，地图计时见本趟 `modules.log`。并发提交耗时 `commit_ms` 单列，不能直接把其分位数加到 `cloud_update_ms` 上。

默认值见 [config/patrol.yaml](config/patrol.yaml)。单趟可指定 `--speed standard|s2c3|approach`、`--timing` 或 `--no-timing`、`--photos` 或 `--no-photos`、`--ego incremental|virtual|column`。覆盖只影响本趟。点云增量版 D05 固定拍照，关闭拍照须显式选其他支持该组合的任务。切到标准 D05 可用 `./patrol D05 --speed standard --no-timing --no-photos --ego column`。只选已有完整任务，未支持的组合、缺少任务、签名或地图不匹配均停止。无需每次签发。M65 继续用双廊深端补洞 39 格的车图。

**只有明确加入 `--run` 才正式启动。底座通过检查会自动收线，开包后会自动发车。** 先在地面确认车停稳、飞机着地上锁、POSCTL、CH6 低位、定位、EGO 实际模式、相机、录包及车机与绳路净空。保持人工解锁和接管。断线先用 `./patrol --status`，再用 `./patrol --attach` 接回原趟，勿重发。回退须先结束原趟，在地面核对回退配置。

**飞后在 Ubuntu 上按趟归档**。确认着地上锁、停车、绞盘关闭、录包和底座均退出，挂载 KIOXIA。在同一版本的仓库根目录操作，SSH 别名可用 `--host` 覆盖本机配置。

```bash
./patrol archive --list
./patrol archive --run "$ID"       # 填入列表中的唯一编号，分段时逐包选取
./patrol params show "$TRIP"       # 已归档目录，按需重建参数表
./patrol params diff "$BASE" "$TRIP"
```

归档只读取板端已有副本，不直连飞控。巡检归档自动生成 `参数表.md`，区分选用配置、开包回读和整趟拍照结果，缺失证据标为未知。退出码 3 表示仍有待补项。照片原件和清单另行核对，多个分段的整趟照片数不能累加。

## 已有监控工具（暂缓开发）

**Orange Monitor 1.3**　桌面应用在 [Orange-Monitor 私有仓库](https://github.com/junheng-sect/Orange-Monitor) 独立维护，本版先交付 Ubuntu x64。实机工作台与离线练习共用选图和任务界面。V2 地图包含三维货架和静态点云，仍可导入 V1 地图。Orange 负责制作和签发地图与只读任务、板端预检与执行。现场人员可分别导入签名地图和任务，离线核对后再预览板端返回的计划，逐趟确认下发。见[任务制作、接口与验收](tools/orange_task/README.md)。支持 MN 单走廊和双走廊 B-clear 第一走廊。B-clear 需单独注册及绑定车图，保留原 mnpq 驻车场地。实机验收独立进行。

## 系统架构

```mermaid
flowchart LR
    lidar["MID-360S 点云与 IMU"] --> lio["FAST-LIO2"]
    lio --> bridge["重力对齐里程计"]
    bridge --> nav["tools/uav + EGO"]
    bridge -->|外部视觉估计| mavros["MAVROS / PX4"]
    lidar --> bag["建图原始 bag"]
    bag --> mapping["离线 Voxel-SLAM"]
    mapping --> prior["先验点云地图"]
    prior --> reloc["uav_relocalization"]
    lio --> reloc
    reloc -->|地图与里程计坐标变换| nav
    lio --> dll["fastlio_dll 只读旁路"]
    bridge --> dll
    reloc -->|确认初值| dll
    dll --> view["网页对照与 CH6 轻量录包"]
    trip["test7"] --> nav
    trip -->|按趟启停| dll
    sites["config/sites"] --> mm["map_manager"]
    mm -->|场地快照| tf["tf_bridge"]
    reloc --> tf
    tf -->|车姿与车速| nav
    tf -->|车机位姿| winch
    tf -->|转换状态| mm
    mm -->|场地就绪| trip
    ugvbridge --> tf
    trip -->|test7 · /ugv/*| ugvbridge["ugv_bridge.service"]
    ugvbridge <-->|rosbridge| ugv["M65"]
    trip --> winch["tools/winch"]
    nav --> preview["设定值预览"]
    nav -->|启用实机输出后| mavros
```

- **任务与安全**　[新版任务](tools/uav/missions/)配合 [UGV](tools/ugv/) 和 [winch](tools/winch/) 使用。运行日志直接说明原因，重复告警按阶段和指标汇总。参见[统一门限](config/thresholds.yaml)。修改门限后需在地面重载相关进程。
- **漂移对照**　test7 按趟异步启动 [fastlio_dll](src/localization/fastlio_dll/README.md)，固定和车载手飞均关闭。重定位节点独占 uav_map → uav_odom，联合标定由 tf_bridge 发布。DLL 失锁、地图不匹配或进程退出时，网页提示不可用，主定位和安全检查照常运行。
- **定位与导航**　`livox_ros_driver2` 提供点云和 IMU。FAST-LIO2 输出 `/Odometry` 和配准点云，重力桥输出 `/fastlio/odom_world`。重定位用先验地图确认一次 `uav_map → uav_odom` 变换，导航据此把地图航点转换到局部规划坐标系。导航默认发布到 `/uav/setpoint_preview`。[建图说明](src/localization/uav_mapping/README.md) · [重定位说明](src/localization/uav_relocalization/README.md) · [UAV 接口](tools/uav/uav_client.py)
- **视觉巡检**　OV13855 的一路图像用于估计 AprilTag 位姿，另一路全分辨率图像用于读码。双车位巡检使用[扫码相机入口](tools/uav/tether_scan_camera.launch)与[相机外参](config/ov13855_camera_tf.yaml)。[相机驱动](src/drivers/ov13855_cam/README.md) · [相机读码](src/perception/barcode_reader_camera/README.md)
- **板端与地面端**　板端开机启动 `roscore.service`、`mavros.service` 和 [`ugv_bridge.service`](src/drivers/ugv_bridge/README.md)，定位、采集和巡检入口位于 `scripts/`。Ubuntu 和 macOS 通过 SSH 遥测隧道在网页查看地图、点云、轨迹和飞控状态。板端的网络与设备参数按本机配置填写。[板端配置](AGENTS.md#入口与本机配置) · [仓库监控](tools/warehouse_monitor/README.md)
- **离线轨迹回放**　手动运行 `tools/warehouse_replay/warehouse-replay`，在[本机 8768](http://127.0.0.1:8768/) 选择历史实验或拖入主包查看三维轨迹。[回放说明](tools/warehouse_replay/README.md)
- **离线飞行复盘**　运行 `tools/bag_review/bag-review`，在本机上传 ROS1 bag 或选择归档实验，查看位置速度跟踪、FAST-LIO 退化、PX4 控制响应与车机协同图表。[Orange Bag Review](tools/bag_review/README.md)

用 [桌面发布脚本](scripts/package_desktop.py) 分别生成独立运行目录。例如在仓库根执行 `python3 -B scripts/package_desktop.py monitor dist/monitor`。回放和 Bag Review 分别使用 `replay dist/replay`、`review dist/review`。输出目录须尚不存在。各包自行配置依赖和私有环境，主站归档时无需启动离线工具。安装三个工具的依赖后，执行 `python3 -B -m unittest scripts.test_desktop_packages` 可用临时端口和合成录包验证三份发布包能独立启停。

## 多场地运行

[场地库与迁移说明](src/localization/map_manager/README.md) · [坐标变换与失效规则](src/localization/tf_bridge/README.md)

在「底座与任务 → 运行场地」选择已配对的机图、车图、楼层、标定和路线。车载底座启动时复核实际车图，错图须单独确认切换。运行期间场地锁定。「实时态势 → 显示地图」可以独立浏览历史版本，点击「返回运行地图」可恢复跟随。

固定手飞无需场地。室内场地支持车载手飞与 test7，室外场地暂供网页预览，纯无人机定位仍使用终端。历史任务只存于 archive，不参与在线运行。

## 使用流程：从建图到巡检

完成板端编译与网络配置后，典型的单机先验地图巡检按以下四步进行：

### 1. 采集与离线建图（板端）

仅有局域网 Wi-Fi 时，在板端用 `./scripts/map_offline.sh handheld` 手持建图，或用 `./scripts/map_offline.sh flight` 手飞建图。可加 `--no-build` 只录包，SSH 断线重连后用 `attach` 接回。[无外网建图操作](src/localization/uav_mapping/README.md#仅有局域网-wi-fi-时建图)

手持采集时，等待终端提示 FAST-LIO2 初始化完成后覆盖作业区域并回到起点按 `Ctrl+C`。程序会自动停止录包，默认离线运行 Voxel-SLAM（含回环与全局 BA）、去人并拼图，在 `~/test_data/mapping/<时间>_<名称>/` 下生成 `map_world.pcd`、`meta.json` 和 `preview.png`。[建图说明](src/localization/uav_mapping/README.md)

```bash
source /opt/ros/noetic/setup.bash && source devel/setup.bash
rosrun uav_mapping build_map --name warehouse      # 实机采集并自动离线建图
# 若已有飞扫录制的 raw.bag，也可直接离线重建：
rosrun uav_mapping build_map --bag raw.bag
```

### 2. 同步地图与预览巡检点（电脑端）

在 macOS 或 Ubuntu 上独立运行[空地控制台](tools/warehouse_monitor/README.md)，使用[实时态势](http://localhost:8765/)、[底座与任务](http://localhost:8765/stack)和 [M65 小车控制台](http://localhost:8765/ugv)。局域网设备可继续使用[独立小车页](tools/ugv_web/README.md)。

```bash
tools/warehouse_monitor/warehouse-monitor --host orange --sync <地图目录名>
tools/warehouse_monitor/warehouse-monitor --host orange
```

在网页「巡检点与路线」中选择观察点 XY、填写高度 Z、机头朝向和停留时间，生成路线检查静态净空与连通性。编辑结果不会改写自动任务。当前任务仍绑定[已标定室内路线](config/routes/indoor_fly/scan.yaml)，还不支持直接执行任意新地图上的航点列表。

### 3. 离线预览（板端或 Noetic 容器）

以下命令只打印既有任务的计划，不启动飞控输出。预览不代替地面设备检查。

```bash
python3 -B tools/uav/missions/mission_test7.py --site indoor_fly --dry-run
```

### 4. 准备、派发与归档

从[底座与任务](tools/warehouse_monitor/README.md#底座与任务双栏控制台)选择固定或车载系留手飞，或在车载底座准备 test7。准备和派发分开确认。test7 在人工解锁前有载机归位动作。[test7](tools/uav/README.md) 每次正式派发先预紧，保持 CH6 低位，等归零和开包提示后再拨高 CH6，确认开包后自动归位 P1。着地上锁并关包后，按控制台说明归档，归档完成后停留在结果页。需要查看历史数据时单独启动离线回放或 Bag Review。

## 编译与测试

### MID-360S IMU 静态标定采集

先断电拆桨，固定电池与线缆。保持上锁，雷达通电热机 10–15 分钟。独立采集会占用雷达，已有定位或建图任务时拒绝启动。板端预检可用 `bash scripts/mid360s_imu_calib.sh --check`，不启动驱动、不录包。现场在电脑终端执行一条命令，按本机 SSH 配置替换别名。

```bash
ssh -t orange "cd ~/catkin_ws && bash scripts/mid360s_imu_calib.sh"
```

按无人机整机六面摆放，保留雷达约 20° 的安装角。用稳固支架托住机架，保持雷达和天线悬空。支撑不稳时停止操作。

1. 等「已开始录包」并确认「已写入」帧数持续增加，正常平放静止 60 秒。
2. 依次整机倒置、机头朝上、机头朝下、左侧朝上、右侧朝上。每面放稳、松手后静止 30 秒。换面不停录，不拨 CH6。
3. 回到起始位置和朝向，再平放静止 60 秒，供首尾对照。按一次 Ctrl+C，等「采集已关闭」再断电。SSH 终端挂断会尝试封包并标记异常。

每次在板端 `~/test_data/imu_calib/<日期_时间>/` 保存 `mid360s_imu_calib.bag`、`recording_quality.json` 和 `driver.log`。仅录制原始 `/livox/imu`（加速度 g，角速度 rad/s）。封包检查核对消息、时间和数量，姿态覆盖与零偏需离线评估。程序不启动 FAST-LIO，不发送飞控、车辆或绞盘指令。

### Ubuntu 开发机与 CI

需要 Git 和 Docker，从仓库根目录运行。第一步联网构建 Ubuntu 20.04 / Noetic Desktop Full 依赖镜像，含 ZXing-C++ 和 AprilTag。随后导出当前提交到临时目录，在仅有回环网络的容器内编译和测试。构建产物和测试日志保存在 `$work`。

```bash
docker build -t orange/noetic-build:noetic docker/noetic-build

work="$(mktemp -d)"
git archive HEAD | tar -x -C "$work"
docker run --rm --pull=never --network none \
  --cap-drop=ALL --security-opt=no-new-privileges \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e GTSAM_JOBS=2 \
  --mount "type=bind,src=$work,dst=/ws" -w /ws \
  --entrypoint /bin/bash orange/noetic-build:noetic -ec \
  'scripts/build.sh -j2 -p1 --no-status && docker/noetic-build/test.sh'
```

GitHub Actions 仅通过 `workflow_dispatch` 手动触发，使用 Ubuntu amd64 runner 执行同一组构建与测试命令。测试入口运行 catkin 注册的单测和 `rostest`，用 `catkin_test_results build` 检查结果，再执行定位、导航、监控、合成录包、无人机与绕线器回归。CI 验收默认包在 amd64 上的离线行为，ARM64 和实机验收在板端进行。[工作流](.github/workflows/noetic.yml) · [测试入口](docker/noetic-build/test.sh) · [依赖版本与构建说明](docker/noetic-build/README.md)

### 已配置 Noetic 的板端

在已安装 Noetic、catkin-tools 和项目依赖的板端检出根目录运行。构建脚本先编译 `third_party/` 中的 Livox-SDK2 与 GTSAM 4.0.3，安装到当前检出的 `.deps/`，随后执行 `catkin build`。

```bash
GTSAM_JOBS=2 scripts/build.sh -j2 -p1 --no-status
source devel/setup.bash
```

## 目录结构

| 目录 | 说明 |
| --- | --- |
| `src/drivers/` | MID-360S 雷达、OV13855 相机及录包消息 |
| `src/localization/` | FAST-LIO2、重力对齐桥、离线先验建图（Voxel-SLAM）、重定位、漂移观测与车机坐标桥 |
| `src/navigation/` | 统一门限与历史记录解码、实机 EGO 规划（`ego_swarm/`） |
| `src/perception/` | AprilTag 位姿估计与相机读码 |
| `config/` | 统一门限、OV13855 机体外参、室内四点航线及 M65 的 test7 路线与栅格 |
| `scripts/` | 构建入口（`build.sh`）、板端常驻服务、室内外导航采集与归档脚本 |
| `tools/` | [无人机控制与任务](tools/uav/)、[小车控制](tools/ugv/)、[绕线器](tools/winch/)、实时控制台（`warehouse_monitor`）、小车网页（`ugv_web`）、离线回放（`warehouse_replay`）、共享地图组件（`warehouse_common`）与分析工具（`bag_review`） |
| `docker/` | Ubuntu / CI 构建测试镜像（`noetic-build`） |
| `third_party/` | 构建期编译并安装到 `.deps/` 的上游依赖（Livox-SDK2、GTSAM 4.0.3） |

各 ROS 包的节点接口、参数与用法见对应包目录内的 `README.md`，ROS 包名以各目录 `package.xml` 为准。
