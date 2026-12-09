# 仓库无人机巡检

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

网页、地图缓存和巡检点库运行在打开浏览器的电脑。实时监看时，该电脑通过 SSH 直接连接 Orange Pi，板端从现有 ROS 节点读取数据。浏览器和板端遥测端口均只监听环回地址，三维视图需要 WebGL 2。

## macOS 直连部署

在 Mac 上运行以下命令。需要 Python 3.11 或更新版本、Git，以及能通过 SSH 公钥登录 Orange Pi 的 Mac 账户。浏览器可用 Safari 或 Chrome。Mac 运行网页和点云处理无需 Ubuntu、Docker 或 ROS。

```bash
git clone --branch orange https://github.com/junheng-sect/Orange.git
cd Orange/tools/warehouse_monitor
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
```

已有仓库时，在 `orange` 分支执行 `git pull --ff-only origin orange`，再进工具目录。

首次连接使用 SSH 别名 `orange` 核对板端指纹。在线监控和地图同步使用公钥登录。桌面端按 `--host`、`ORANGE_SSH_HOST`、`orange` 的顺序选主机。`ORANGE_REMOTE_ROOT` 默认为板端的 `~/orange`，也支持远端绝对路径或相对于远端家目录的路径。两个变量均可写在当前 Orange 检出根目录的私有 `.env`，进程环境优先。地图来自远端登录账户的 `~/test_data/mapping`。

```bash
ssh -o BatchMode=yes orange true
./warehouse-monitor --host orange --sync 20261114_101654_indoor_fly_raw_000001 20261105_114605_outdoor 20261126_204546_indoor_outdoor_clean_air
./warehouse-monitor --host orange
```

打开 [Mac 的 127.0.0.1:8765](http://127.0.0.1:8765/)，保持启动终端打开，Ctrl+C 退出。同步的地图 ID 应与板端当前使用的地图目录一致。Mac 会单独保存地图缓存和巡检点。离线试用可运行 `./warehouse-monitor --offline`，此时无需连接 Orange Pi。

Mac 的飞控状态通过同一条 SSH 隧道读取。默认使用板端环回端口 `8767`，与 Ubuntu 的 `8765` 区分；Mac 浏览器仍打开本机 `8765`。需要其他端口时使用 `--board-port`。板端需部署同一版本的 `tools/warehouse_monitor`，并从同一检出加载 `docker/ros-noetic-rviz/local_view/scripts/drone_status.py`，其只读飞控检查由板端监看进程复用。

## Ubuntu

图形登录后打开 [本机 127.0.0.1:8765](http://127.0.0.1:8765/)。本机以 `warehouse-monitor.service` 常驻时，可用 `journalctl --user -u warehouse-monitor.service` 查日志。飞控状态沿用本机 `drone-status.service`。Linux 也可以用 `--board-status` 改从板端遥测隧道读取。

两个页签在页面可见时都轮询顶部飞控状态。「实时监看」和正在监看的运行任务按需读取三维遥测。使用板端状态源时，飞控状态轮询也会维持 SSH 隧道；最后一次续租满 15 秒后关闭隧道。断线时页面保留，可继续使用本地地图和巡检功能。定位、地图 TF 与数据时间检查通过后，才叠加位姿、点云和航线。

三维视图用左键拖动旋转、Shift + 左键拖动平移、滚轮缩放。

「显示地图」默认选中室内图（11 月 14 日独立飞扫图），也可选室外图（11 月 5 日）或室内+室外图（11 月 26 日清理空中孤立点版）。每项使用该地图 ID 在本机缓存中的最新版本。

联合图可分别勾选「室内」「室外」，并叠加「地面」「环境结构」筛选。在全图或正上方视角只保留室内时，视图会缩放到起点房间。室内范围来自该次点云中实测的墙面、门口、地板和顶棚，边界附近按 `mixed_map_rooms.json` 的包围盒近似划分。

## OV13855 相机

打开页面后，4:3 画框自动显示 OV13855 相机，在「实时监看」和「预设任务」间切换时可连续观看。自动模式在任务产生角点时叠加同帧结果；选择本地识别可在电脑检查 tag36h11 和 QR。扫码重试和全分辨率读码结果附采集时间显示。浏览器切后台或关闭页面后，观看租约最长五秒到期。

板端使用 RKISP 1280×960/15 Hz 和 MPP H.264；独立 SSH 连接只传编码数据和结构化结果。Ubuntu 电脑的视频功能依赖系统 Python 的 OpenCV（含 aruco）、NumPy、PyGObject、GStreamer 的 h264parse 和 avdec_h264。安装对应组件后重启本机监看服务。扫码存图在电脑归档阶段绘制。

## 读码情况

读码面板默认跟随板端最新的室内 test4、test5、test6，显示实验时间（北京时间）、整趟任务状态和各观察点的 Tag、QR 文本、读码结果。下拉选择实验可回看历史，选「跟随最新」恢复自动切换。飞行途中或结束后打开网页都能读取已落盘的结果，板端终端启动的任务也会出现在这里。

电脑通过只读 SSH 获取板端任务目录中的目标记录、流程记录和相机诊断。成功帧按相机帧从 1 开始显示。任务确认读码成功但缺少匹配的相机记录时，帧号显示为「—」。跳过、未尝试和中断单独显示。页面在前台时约每两秒刷新，连接中断时显示上次取得的数据和时间。

## 巡检点与路线预览

选一张本机缓存地图即可离线编辑。常驻服务外也可用 `warehouse-monitor --offline --port 8767` 启动独立离线窗口。在线和离线使用同一份巡检点库，按地图版本分别保存到 `~/.cache/warehouse-monitor/inspection/`。

1. 选择显示地图，打开「巡检点与路线」。新增后输入 Z，再用「地图点选 XY」选通道上的观察位置，也可以直接填 XYZ。观察航向以地图 +X 为 0°，向 +Y 转为正，停留以秒计。
2. 保存、勾选要访问的点，用上下箭头调整顺序。确认巡航 Z，点击「生成路线」。第一站作为预览起点；点位与巡航高度不同，会检查升降段。修改点位或巡航高度后需重新生成。
3. 浅绿色为巡检预览，橙色为板端 EGO 实时轨迹。若某段没有连通通道或端点净空不足，侧栏显示原因，地图保留可预览的部分航段。

预览使用经校验的原始 PCD。按 0.10 m 栅格检查巡航截面，水平预留 0.40 m、垂直预留 0.28 m，并限制在点云覆盖范围内。这是静态几何估计，PCD 没有记录每个空白区域的可见性。预览不调用 EGO 或执行接口，不发送飞行指令。

## 导入新地图或更新版本

地图重建或页面提示「电脑未缓存当前地图版本」时，在电脑上运行：

```bash
warehouse-monitor --sync 20261114_101654_indoor_fly_raw_000001
```

参数是板端 `~/test_data/mapping` 下的地图目录名。已有对应的 `ego-rviz` 本机缓存时，工具校验 SHA-256 后直接复用。缺少匹配的 PCD 时，从板端同步一次。电脑端完成分层降采样，缓存放在 `~/.cache/warehouse-monitor`。同步后刷新网页即可加载新版本。

- 白色机头箭头随姿态更新，优先读取 `/drone_nav/odom`。青色是监看期间的已飞轨迹。
- 紫色是 `/drone_nav/cloud` 的显示采样。橙色是采样后的 EGO B 样条，支持普通目标与连续航段。
- 板端监看启动在 `--telemetry-only` 模式。大地图读取和降采样移到电脑；实时点云发布频率及订阅方式沿用现有监看。

## 地图查看

在巡检或系留页顶部点「地图查看」，或打开[本机地图查看页](http://127.0.0.1:8765/map-viewer)。从下拉框选已同步的地图。左键拖动旋转，Shift 加左键拖动平移，滚轮或触控板双指缩放。点击「全图」复位，点击「正上方」俯视。使用 `warehouse-monitor --offline` 也可以看本机地图。

室内样例默认显示地面、室内陈设和外侧墙，隐藏近侧墙和顶棚。切换地图按该图已有的图层初始化。11 月 14 日飞扫图默认可见 38,272 点；「全部显示」在当前视角恢复全部 48,364 点。左栏还能独立开关已标注的四面墙，整层和逐面开关联动。新图同步后即可查看。

新增标注时，以 `map_world.pcd` 原图核对墙面和室内结构，在 `wall_profiles.json` 中按地图目录名和原始 PCD 的 SHA-256 登记。可用 `layer` 指定整层，用 `bounds` 限定空间范围，或用水平起止点、半宽和 Z 范围描述斜墙，单位为米。同一层的规则按顺序分配，先命中的墙拥有该点。保存配置后重启电脑端服务，已有的轻量缓存即可复用。

## 前端开发

仓库已带构建后的网页文件，普通部署无需 Node.js。修改前端源码后可在本目录用 esbuild 重新打包：

```bash
npm install --no-save --no-package-lock three@0.180.0 esbuild@0.25.12
./node_modules/.bin/esbuild monitor.js --bundle --format=iife --minify --target=es2020 --outfile=web/monitor.js
./node_modules/.bin/esbuild map_viewer.js --bundle --format=iife --minify --target=es2020 --supported:template-literal=false --outfile=web/map_viewer.js
```

## 预设任务下发

打开本机巡检页，在「预设任务」选择任务。带航线的任务需要先加载对应地图。

- **手飞 · FAST-LIO 融合**可直接选择，无需地图。确认后保持机体静止，等待 MID-360S、FAST-LIO2 和重力对齐桥初始化。网页根据 `/fastlio/vision_odom` 的新鲜回显显示位姿和速度的发送状态。飞控侧是否采纳外部定位需查看 PX4 估计器。飞手用遥控器完成起降，着地上锁后点「结束任务并收尾」。此预设使用常驻 MAVROS，不启动重定位、导航或通道 6 录包。网页和 `warehouse-nav` 终端显示状态变化、告警和收尾结果。完整融合日志在任务收尾后归档到板端工作空间的 `logs/fusion/`。

- 室外图 `20261105_114605_outdoor` 提供 test1–12。室内飞扫图 `20261114_101654_indoor_fly_raw_000001` 提供室内 test1–4，采用 `--ev-mode odom`。旧室内图可在折叠的「手工预览」中加载原有点位。
- 「确认任务，等待上电」将请求保存在电脑服务内，最多等待 15 分钟。板端连接后由 `warehouse-nav` tmux 会话等待飞控，确认地面上锁后启动测试。刷新页面或断开 Wi-Fi 不会结束已启动的任务。电脑服务重启会清除未送达请求，板端重启需要重新下发。
- 室外 test6、test10、test11 选中后有独立确认。等「等待遥控解锁」再地面解锁，脚本会切 OFFBOARD 并起飞。带导航的手飞起飞任务按网页提示悬停，等设定值预发送后切 OFFBOARD。
- 室外 test12 全程遥控手飞。原室外重定位确认、FAST-LIO2 与通道 6 录包器就绪后，可拨通道 6，确认录包后静置 20 秒。网页主位姿与已飞轨迹使用 FAST-LIO2 经原重定位对齐到地图的结果。DLL 在旁路匹配先验图，加载、失配和退出只改变对照简表的可用性。落地上锁后关通道 6，确认已封包再点击「结束任务并收尾」。板端可直接执行 `"$ORANGE_ROOT"/scripts/nav_test12.sh`，或加 `--no-dll` 使用原手飞录包入口。
- 室外 **test12 · YWL** 使用同一套手飞和录包流程，地图位姿来自 YWL。板端入口为 `"$ORANGE_ROOT"/scripts/nav_test12.sh --ywl`。YWL 失效时网页回到仍有效的 FAST-LIO2 地图位姿并显示原因。
- 飞行中以遥控器接管。飞控确认着地上锁后，即使模式仍为 OFFBOARD，也可点击「结束任务并收尾」。有录包的任务先关闭通道 6 并等待封包。板端可用 `tmux attach -t warehouse-nav` 查看运行输出，`Ctrl+B D` 分离。导航任务日志在板端 `~/test_data/nav_test`，网页启动的目录名称带有请求 ID 前八位。
- 室内 test3 由飞手起飞悬停，设定值预发送后切 OFFBOARD，从当前位置规划到货架左下拍照点。到点后对准货架，按左下、左上、右上、右下拍摄，每点保存一张全分辨率 PNG 和时间戳、位姿。任务只跑一圈，照片和目标记录在同一板端日志目录。现场确认机体及顶部结构后方可实飞。
- 室内 **test3_1 · 四点 AprilTag 识别** 沿用 test3 航线，每点稳住 1 s 后拍一张全图，并在 2 s 窗口统计 tag36h11。每点每个 ID 在 `apriltag_observations.csv` 占一行，保留图像时间戳、命中帧数及代表帧的机体位姿。终点显示 0–5 的覆盖数、缺失和额外 ID。板端入口 `"$ORANGE_ROOT"/scripts/nav_test_indoor3_1.sh`，支持 `--preview`。
- 室内 test4 沿用四个拍照点。每个观察点识别标签后，按本批最短访问顺序到各标签前方 0.8 m（相机光心）读取 QR，最后返回右下悬停。任务栏显示当前标签和读取结果，图上青绿色编号为本批扫码顺序。板端也可运行 `"$ORANGE_ROOT"/scripts/nav_test_indoor4.sh`。
- 室内 test5 用标签四角和固定纸面朝向拟合中心；观察点和扫码点地图航向 −89.5°，光心停距 0.80 m，机体地图限高 1.70 m。
- 通用巡检预设从 `drone_inspection/missions/*.yaml` 读取。网页按缓存地图的 PCD 指纹筛选，板端在下发和启动时核对任务版本。任务状态和扫码历史支持 `mission_state.json` 与 `scan_results.json`。
- 历史测试的 `tasks.json` 由板端 `python3 build_task_catalog.py` 导出，包含真实纳秒时间戳和 PCD SHA-256。修改预设任务或重建任务绑定的地图后，重新导出目录并同步电脑地图缓存。任务的计划航点、EGO 实时轨迹分别绘制。


## test12 的 DLL 对照差

同一雷达 IMU 原点、同一扫描结束时间、同一重定位会话的 `/dll_localization/pose` 减去 `/drone_reloc/pose`。网页给出水平距离、向上为正的高度差和最短有符号航向差。DLL 只发布分析用的 correction 话题，实机地图 TF 由原重定位节点发布。

在板端用实际封包路径导出，第二个参数指定新目录。

```bash
source "$ORANGE_ROOT"/devel/setup.bash
python3 "$ORANGE_ROOT"/tools/warehouse_monitor/export_dll_drift.py "$bag" "${bag%.bag}_drift"
```

`drift.csv` 保留每个局部里程计帧的时间、有效性、原因和两路位置。差值仅在 TRACKING、校正年龄小于 1.5 秒、原定位与 TF 新鲜并有同帧位姿和校正时填写。`summary.json` 记录配对比例、不可用区间、水平差与绝对高度差/航向差的中位数、P95 和最大值。这些值量度相对先验地图的偏离。存在同源裁图清单时，导出器也用原始静止点云做多初值 ICP，单列各算法相对参考的位置误差；可用 `--icp-map 裁图目录` 指定随包地图。缺少参考或配准失效会在报告中说明。

室内 test3_1 和后续使用 `nav_test_main` 的新带图任务同样显示 DLL 对照差。通用任务在 `/nav_test/observer` 宣告本次会话，导航主位姿和轨迹按原有逻辑显示。室内默认用重定位原图与室内参数；在各任务目录用相同导出命令即可读取通道 6 的原名 bag。轻量包不含原始雷达时仍输出完整逐帧差值和覆盖率。`--record-raw-lidar` 供需要重跑、对静止段求 ICP 的采集使用。

- 室内 **test3_5 · 四点减振对照**在任务面板填写本趟硬度（可留空）。先开通道 6，再人工起飞并切 OFFBOARD；右下保持后接管降落，上锁后关通道 6。视频、四点各三张原图、里程计及事件按 bag 归档。预览和评分命令见仓库的 `scripts/nav_test/README.md`。

### 室内原地起降测试

巡检页选择「室内图 → 预设任务 → 系流test1 · 静止平台原地起降」。填写相对平台的起飞高度（默认 0.70 m，范围 0.30–2.50 m）和降落速度（默认 0.10 m/s，范围 0.10–0.20 m/s）。确认后飞控保持上锁、小车静止，绞盘先预收。等网页提示绞盘和预检就绪，再拨通道 6 录包，在 POSCTL 人工解锁。3 秒后自动起飞，停稳后再悬停 3 秒，原地慢降。板端还会校验起飞终点的地图高度上限 1.70 m。

使用导航网关的任务，在本趟 OFFBOARD 飞行后，飞控确认着地、上锁且仍处于 OFFBOARD 时，网关会请求切回 POSCTL。网页任务终端显示飞控的模式回报。若显示切换未确认，请保持上锁并用遥控器核对模式。关通道 6、等待封包并结束本趟后，即可下发下一趟。空中悬停或飞手已切到其他模式时保留当前模式。

在「室内图」选择「室内原地起降测试」。起飞高度相对本趟起飞位置，默认 0.50 m。连续停稳 2 s 后额外悬停，默认 3 s，再原地慢降。确认框显示本趟起飞高度、悬停时间、解锁倒计时和降落速度。预检通过后拨通道 6 录包，在 POSCTL 地面人工解锁。确认着地上锁后关通道 6，等待封包并在网页收尾。

网页「降落速度」默认为 0.10 m/s，可填 0.10–0.20 m/s。最后 15 cm 继续使用所填速度。进入 `PRESSING` 有两种方式。本趟已从 5 cm 以上向下运动超过 4 cm/s，下降目标到起飞面后，若在参考面上方 5 cm 以内、实测垂速绝对值 ≤4 cm/s 且水平速度 ≤25 cm/s 持续 0.5 s，走快速路径。后备路径在参考面上方 15 cm 以内、垂速绝对值和水平速度均 ≤25 cm/s 持续 3 s 时触发。两条路径均受实测高度下限约束，触发后改发 0.65 m/s 向下速度。可在飞行记录的 `landing_states[].state.land_press_source` 查到 `near_ground_slowdown` 或 `low_slow_hold`。0.50 m 无有效 HTE 的复测目标是从首次下压到飞控实际上锁约 3 s 内，现场观察触地有无弹跳。用配对 bag 和 ULog 核对 `hover_thrust_estimate.valid`、`has_low_throttle`，分别量取首次下压至 PX4 `landed`、`landed` 至实际上锁的时间。

板端也可运行 `scripts/nav_test_indoor_takeoff_land.sh --height 0.50 --hover 3 --delay 3 --land-vel 0.15`。加 `--dry-run` 可离线查看参数。本趟 `navigation.resolved.yaml` 的 `config.vertical_test_land_vel` 和 `flight_*.json` 的 `parameters.land_vel` 记录所选速度，与 bag 同目录。记录中的 `MPC_TKO_RAMP_T` 来自地面只读采样，`null` 表示未读到。

板端命令 `scripts/nav_test_indoor_takeoff_land.sh --tether-fixed` 启用静止平台的固定锚点三挡绞盘。将飞机静置在平台上并保持飞控上锁。默认以 DUTY 220 预收 2.5 s，回 0 并静置 0.5 s 后启动 FAST-LIO。可加 `--no-prewind` 跳过预收。起飞点为固定锚点，飞行中按距离变化选用 0 / 130 / 140，小车保持静止。等终端提示绞盘已就绪，再拨通道 6 开包并人工解锁。飞行中绞盘故障或状态断流时，任务撤销竖直飞行许可，保留外部定位并提示飞手接管。绞盘状态和飞控数据进入同一份通道 6 bag。

## 空地系留联合视图

启动原来的 `warehouse-monitor`，打开 [系留联合](http://127.0.0.1:8765/tether)，或从巡检页顶栏切换。`--offline` 关闭板端遥测、飞控桥接（板端模式）及相机连接，小车和绕线器仍使用各自独立的连接。独立小车控制台继续使用原 8080 端口。

- **同图显示**。从显示地图中选择新室内、旧室内、室外或联合图。网页从本机缓存加载点云，只叠加匹配所选地图版本且定位有效的无人机位姿、飞迹、实时点云与 EGO 路径。双焦视角框选两台设备，室内外/结构图层和车点位可独立开关。
- **地图对齐**。按具体的无人机地图 ID 和小车地图 ID 匹配，依次采用同一车桥发布者的静态 TF 与新鲜地图身份状态、仓库 `map_frame*.yaml` 标定、本机校准。车图或无人机图缺少匹配标定时，面板仍显示车图原生坐标，小车操作继续可用。带地图 ID 的车桥状态需要新版车桥进程。
- **同位校准**。在现场将飞机放到车上已测量的位置，确认两路定位有效。在 **坐标对齐设置** 填写飞机相对车体基准的前、左、上距离及相对航向，点 **机车同位校准并保存** 即完成反解和写入。手填外参时点 **保存本地校准**。XY 为米，Z 向上，航向为度。默认车体基准高 0.20 m，飞机同位参考偏移为前 0、左 0、上 0.35 m。出线点和挂线点采用各自机体系偏移，界面初值需按安装位置实测。**恢复默认** 仅删除当前地图对的本地记录。校准保存于缓存目录的 `tether_alignment.json`，只影响显示。
- **收放与 DUTY**。几何卡片显示两端直线距离、高度差、相对航向和距离变化率。连线的弯曲仅用于示意。板端消息新鲜时显示自动节点模式、目标 DUTY 和节点径向速度；缺少自动遥测时，从两端距离最近 0.5 s 的拟合斜率显示几何趋势。移动锚点模式下，连线与高度差取自板端 `/tether_winch_control/endpoints`，距离、径向速度和最近 TCP 写出取自同一控制节点；数据失效时清空控制几何。TCP 徽章反映桌面到设备的握手结果，最近下发值记录该桌面服务的写入。实际放出线长和电机力矩均无硬件回传。
- **行车操作**。选点位先读取用户点、预览车端规划并显示路径长度，再确认出发。摇杆按住才发速度，松手、页面隐藏或窗口失焦会发零。紧急停止只控制小车。
- **配置**。小车地址优先级为 `--car-ws`（可重复、可逗号分隔）、`CAR_ROSBRIDGE_URLS`、独立小车页的 `config.local.js`、`CAR_HOST`、默认 mDNS 主机。绕线器支持 `--winch-host`、`--winch-port`、`--winch-timeout`，复用 [小车控制台的配置和协议](../car_web/README.md)。仅联合页面的 CSP 放行配置中的小车 WebSocket 来源。
- 两个页面默认共用同一台电脑的手动控制后端。点「手动接管绞盘」并确认板端让权后，选档、按住输出、松手回零。点「归还板端」先回零。任务启动前可归还待命；自动节点运行中由板端复核定位、锚点和通信后恢复收放线。也可用 `warehouse-monitor --car-web-port 8080` 经独立小车控制台转发相同的操作。此模式从本机小车控制台读取设备地址和 TCP 超时；小车控制台停止时，联合面板会显示连接错误。
- **构建**。在本目录运行 `./node_modules/.bin/esbuild tether.js --bundle --format=iife --minify --target=es2020 --supported:template-literal=false --outfile=web/tether.js`。若修改共用的地图渲染源码，还需按上面的命令重新打包 `monitor.js`。
- **验证**。运行 `node --test test_tether_math.mjs`、`python3 -m unittest test_tether_console` 和 `node --test test_tether_ui.cjs`（Chrome、Playwright）。设置 `TETHER_SCREENSHOT` 可保存浏览器测试截图。板端 `test_tether_telemetry.py` 需在已加载工作空间的 ROS Noetic 环境运行。

### 系流 test2 · 飞机先飞，小车跟进

在系留联合页点击「系留 test2」，或在巡检页的室内飞扫图下选择预设任务「系流test2」。填写相对车顶起飞高度（默认 0.70 m）和车机共用前进距离（默认 1 m，最小 0.20 m）。确认框会显示本趟高度、距离和降落速度。

初始车机同向，小车静止，飞机放在车顶预定落脚位置。飞控上锁时绞盘预收，板端检查起飞包络，并向 M65 查询一次路径和净空。地面路线不合格时结束本轮，飞机保持上锁。网页提示预检通过后，拨通道 6 开包，在 POSCTL 人工解锁。飞机升至所填高度，停稳后悬停 3 s，再沿初始车头方向前飞。到点停稳后，板端重新查询路线和净空，通过后才给小车发一个导航目标。

系留 test1 和 test2 的自动绞盘与 FAST-LIO 随定位链路运行。路线被拒、飞手接管或动作程序退出时，健康的绞盘继续按距离变化自动收放线。控制器自己处理输入失效、通信故障和人工禁用。结束飞行并确认着地上锁后，可从网页收尾。

板端使用标定的 M65 地图和本车实测起姿，请求 `/get_plan_movebase`，检查路径方向、长度、地图与激光净空，再向车端 `/move_base_simple/goal` 发送一个 PoseStamped。车辆自行调速。规划横偏允许 8 cm，行驶中横偏超过 10 cm 或车头偏离初始方向超过 15° 会中止。净空检查使用车身外接圆加 10 cm，未知栅格和地图外均拒绝。系留保护使用移动锚点距离变化，任务没有系留线夹角门限。

收到本趟进行中及到达反馈后，核对实测车姿与 `/raw_odom`。线速度 ≤0.01 m/s、角速度 ≤0.03 rad/s，并且车姿连续稳定 2 s 后，按停车车姿旋转和平移起飞时记录的车体落点。飞机水平误差超过 10 cm 时中止，超过 5 cm 且不超过 10 cm 可微调一次，误差 ≤5 cm 且连续停稳 1 s 才允许下降。默认飞机降速 0.10 m/s。中止时撤销飞行许可，尝试 `/navi_stop` 并用新反馈复核。提示「停车未确认」时由现场叫停并确认车辆，重新连接只允许复核及停车。

按现场顺序使用板端入口。

1. `scripts/nav_tether_test2.sh --car-only --distance 1` 按所填距离单独执行车端流程。先移开飞机和系留线，确认前方净空及急停条件。峰值车速、起步到车姿和里程计均进入最终停稳窗口的耗时、实际停车误差和采样序列写入 `~/test_data/nav_test/tether_test2_car/m65_<距离>m_*.json`。与原低速工况用相同起停口径比较，确认停车误差在 10 cm 内后再联飞。
2. `scripts/nav_tether_test2.sh --height 0.70 --distance 1 --land-vel 0.10` 执行联飞。网页与 CLI 使用同一入口。通道 6 bag、动作记录和车端采样位于本趟 `~/test_data/nav_test/*_tether_test2*/`。核对 `flight_*.json` 中的 `parameters.distance`、`m65.confirmed_wall`、`aligned_wall`、`land_request_wall` 及 bag 内的实际下降时序。两个命令加 `--dry-run` 均仅打印配置。
