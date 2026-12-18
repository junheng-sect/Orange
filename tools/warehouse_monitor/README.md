# Orange 空地控制台

| 入口 | 功能 |
| --- | --- |
| [实时态势](http://localhost:8765/) | 空地三维地图、相机、扫码、巡检预览和坐标校准 |
| [底座与任务](http://localhost:8765/stack) | 网页任务派发入口、底座启停、终端、闭环状态与趟次记录 |
| [小车控制台](http://localhost:8765/car) | M65 二维地图、切图、规划、摇杆、重定位与回充 |
| [离线回放](http://localhost:8765/replay) | 从本机实验库选择或拖入主包，在历史点云中回放飞机、小车与系留端点 |
| [独立小车页](http://localhost:8080/) | 单独运行 `car-web` 后，可供同网段设备控车和手动控线 |

主站只监听本机环回地址。Ubuntu 和 Mac 均可独立部署，同时监看同一块 Orange Pi。三维地图需要 WebGL 2。**小车由各浏览器直连，没有跨设备驾驶锁**，现场一次由一人操作。所有连上 M65 的页面都能发送小车停止指令。跨电脑交接前请在原电脑释放点动并核对 OFF 与写零。关闭页面只会结束页面会话。

从完整检出运行板端命令时，可先执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`。桌面发布包不包含完整板端工作空间。

更新桌面发布包时，按仓库原有相对路径同步 `config/`、`scripts/`、`tools/uav/` 和 `tools/ugv/`。航线预览、任务参数和终端入口共用这些文件。切换前运行 `python3 -B tools/warehouse_monitor/check_desktop.py`，并核对两条路线与板端一致。

## 实时遥测与历史回放

新版板端遥测和任务底座从 [tools/uav](../uav/) 加载轨迹数学工具与扫码相机检查。六个网页入口可以在没有 `drone_navigation`、`tether_winch_control` 和 `scripts/nav_test/` 的工作空间运行。实验目录 `~/test_data/nav_test` 和旧 bag 话题仍供归档与回放使用。

- [fusion.sh](../../scripts/fusion.sh) 只管理定位和可选的 CH6 录包。`--no-winch` 保留兼容，旧的 `--winch`、`--winch-car` 和 `--winch-high-duty` 会在启动前报错退出。新版底座单独管理绞盘。
- 8765 实时绞盘状态与端点只读 `/winch/*`，状态过期即清空。8080 保留独立 TCP 点动，地址按 [car_web 配置](../car_web/README.md) 解析。
- 实时轨迹取自 `/uav/odom` 和 `/uav/_ego/bspline`，点云来自 `/uav/_ego/cloud`。旧控制包及旧派发 CLI 已退役，回放仍能解码历史机车状态和绞盘端点。
- 自动任务按趟启停 [DLL](../../src/localization/fastlio_dll/README.md)，两种手飞均关闭。实时态势中的对照面板显示跟踪状态和同帧的水平、高度、航向差。缺帧、失锁或会话不匹配时不沿用上一帧的差值。DLL 不参与任务就绪和中止判定。

## 查看录包质量

在底座页点击 `recorder` 模块查看实时接收情况。任务页或底座任务区点「录包配对」查看本趟录制、必录话题、剩余空间和回传结果。异常项排在前面。录包器心跳过期时页面显示待确认，旧版录包器只能检查索引头和已有车包回传记录。封包后检查写入与读回的计数是否相符，M65 配对结果与 ULog 配对独立。检查结果只供观察，不参与任务放行。

板端需同步 [CH6 录包器](../../scripts/rc_record/README.md#录包质量与实验快照) 和本工具的板端脚本，桌面端同步对应页面。已有常驻进程需要在任务结束后重新加载新代码。

## 重新上电后一键归档

1. 飞完关闭 CH6，等主包封包和 M65 回传收尾，再按平时的方式断电。下次给 Orange Pi 和飞控上电，电脑挂载 KIOXIA。无需启动导航底座或给小车重新上电。
2. 打开 [底座与任务](http://127.0.0.1:8765/stack)，点击「开始归档」。进度在新标签页显示，刷新或重新打开 [归档进度](http://127.0.0.1:8765/archive) 不会重复启动。关闭标签页后本机服务仍会继续处理。点击「取消归档」停止当前批次，下次再按「开始归档」会复用已校验的文件。
3. 完整批次自动进入 [Bag Review](http://127.0.0.1:8769/) 的本批实验列表，勾选专题后再分析。部分成功时可直接复盘已有资料，或用「历史补取」逐趟补齐。建图默认收轻量 RC 包，勾选「含原包」再补取对应的原始点云包。

桌面服务读取本机环境或私有 `.env` 的 `LOG_ANALYSIS_DIR`，指向 KIOXIA 的 `Log analysis` 根目录。写入前检查挂载点、归档标记、Linux 卷 UUID 和可用空间。实验按主包起始北京时间保存到 `log/YYYY-MM-DD/HHMMSS_主包名/`。首次批量操作以前次已配对实验为界，旧记录从历史补取。后续按实验身份跨日增量收集，板端目录为 `~/test_data/nav_test`、`bags` 和 `mapping`。每趟先核验主包和可用附件，保留设备原件，不自动修复损坏的 bag。

如需直连，在开始归档前把飞控 USB 数据线接到运行 `warehouse-monitor` 的电脑，关闭占用飞控串口的程序。飞机包和车包仍从 Orange Pi 读取。已配对的 ULog 和能通过校验的板端副本会直接复用。需要从飞控 SD 卡补取时，桌面服务优先通过唯一可用的 PX4 FMU USB 串口读取。未检测到飞控、有多个候选端口、串口不可用、缺少本机依赖或未收到初始心跳时，自动改走板端常驻 MAVROS。两种链路共用只读 MAVFTP。连上飞控后本批不再切换链路，中断后用「历史补取」重试。

归档页的「PX4 飞控」显示当前链路及回退原因。新配对的实验在 `manifest.json` 的 `pairing.transport` 记录 `usb`、`mavros` 或 `board_copy`，在历史列表中分别显示「本机 USB」「板端 MAVROS」「板端副本」。旧记录没有来源字段时留空。查看历史不会打开 USB 串口。

归档与 ULog 配对、车包配对、录包质量分别显示。阶段一快照缺失时标为未提供，车包只能从板端已回传的副本补取。飞控离线、解锁或心跳过期时停止飞控传输。先按日志 UTC 文件名筛选起始时间前后 5 秒的候选，再核验设备 CRC32、SHA-256 和原始 TIMESYNC 起止窗口。缺少可靠对时、文件损坏或候选不唯一时不自动配对。单份 ULog 读取上限为 256 MiB。

发布桌面工具时随附仓库的 `scripts/flight_archive/`，桌面 Python 需要 `rosbags`、`pyulog`，USB 直连还需要 `pyserial`、`pymavlink` 和串口访问权限。板端 Python 需要 `pymavlink`。本机需配置 SSH 公钥和已核验的主机密钥。仅在显式操作时通过 SSH 运行只读采集脚本，无需安装板端常驻归档服务。Bag Review 可独立安装为 `~/.local/bin/bag-review`。离线预览禁用归档。回归测试在仓库根执行 `python3 -B -m unittest discover -s scripts/flight_archive -t .`，网页模拟测试执行 `node --test tools/warehouse_monitor/test_archive_ui.cjs`。

## macOS 直连部署

Mac 需要 Python 3.11 或更新版本、SSH 公钥登录及能访问设备的网络。可使用 Safari 或 Chrome。Mac 直接连接 Orange Pi、M65 和绕线器，无需 Ubuntu 在线，也无需本机安装 ROS、Docker 或 systemd。

使用同一版本的 Orange 仓库或桌面发布包，进入 `tools/warehouse_monitor`。若要观看相机，安装 [GStreamer](https://formulae.brew.sh/formula/gstreamer)、[PyGObject](https://formulae.brew.sh/formula/pygobject3) 和 [OpenCV contrib](https://pypi.org/project/opencv-contrib-python-headless/)。使用与 Homebrew 的 gi 绑定匹配的 Python 创建虚拟环境，避免同时安装多个 cv2 包。

```bash
brew install python gstreamer pygobject3
"$(brew --prefix)/bin/python3" -m venv --system-site-packages .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt opencv-contrib-python-headless
python3 -B check_desktop.py
```

自检只检查资源、依赖及配置解析，不能证明 SSH、TCP 或实机就绪。若不使用相机，仅需 `requirements.txt` 中的 Python 依赖。每台电脑分别配置以下连接。

1. 确认 SSH 别名 `orange` 指向同一个板端账号。桌面按 `--host`、`ORANGE_SSH_HOST`、`orange` 的顺序选主机。在检出或解压目录根部私有 `.env` 中填写 `ORANGE_REMOTE_ROOT="~/catkin_ws"`，以实际板端路径为准。省略该字段的兼容默认值为 `~/orange`。
2. 按[小车端点配置](../car_web/README.md#rosbridge-端点配置)准备私有 `tools/car_web/config.local.js`。Mac 浏览器必须能直达 M65。主站只使用板端绞盘配置。
3. 用下述命令同步所需地图，再启动主站。地图来自远端登录账户的 `~/test_data/mapping`，两台电脑分别保存缓存、巡检点及本地显示校准。

```bash
ssh -o BatchMode=yes orange true
./warehouse-monitor --host orange --sync 20261114_101654_indoor_fly_raw_000001 20261105_114605_outdoor 20261126_204546_indoor_outdoor_clean_air
./warehouse-monitor --host orange
```

打开 [Mac 的 127.0.0.1:8765](http://127.0.0.1:8765/)，保持启动终端打开，Ctrl+C 退出。同步的地图 ID 应与板端当前使用的地图目录一致。Mac 会单独保存地图缓存和巡检点。离线试用可运行 `./warehouse-monitor --offline`，此时无需连接 Orange Pi。

Mac 和 Ubuntu 通过 SSH 遥测隧道读取飞控状态，默认板端环回端口分别为 `8767` 和 `8765`。两者本机均打开 `8765`。多台同系统电脑同时使用时，给每台分配不同的 `--board-port`。板端需有兼容的监控、任务、底座和绞盘话题接口。飞控状态桥 [drone_status.py](drone_status.py) 与板端 `monitor.py` 一起发布。桌面入口仍接受 `--board-status`，在线模式默认启用。

## Ubuntu

图形登录后打开 [本机 127.0.0.1:8765](http://127.0.0.1:8765/)。本机以 `warehouse-monitor.service` 常驻时，可用 `journalctl --user -u warehouse-monitor.service` 查日志。无需本机 ROS 或 Docker。页面通过同源 `/drone-status` 读取板端 `/status`，隧道断开时显示状态桥不可用，恢复连接后自动刷新。

三个实时视图共用飞控、底座、任务及小车状态。页面在前台时按需读取遥测，飞控轮询也会维持 SSH 隧道。停止续租 15 秒后隧道关闭。定位、地图版本、TF 和时效检查通过后才会叠加无人机位姿和实时轨迹。

三维视图用左键拖动旋转、Shift + 左键拖动平移、滚轮缩放。

「显示地图」列出本机所有已同步的版本，优先显示 11 月 14 日室内图。同 ID 的不同版本可独立选择。

联合图可分别勾选「室内」「室外」，并叠加「地面」「环境结构」筛选。在全图或正上方视角只保留室内时，视图会缩放到起点房间。室内范围来自该次点云中实测的墙面、门口、地板和顶棚，边界附近按 `mixed_map_rooms.json` 的包围盒近似划分。

## 离线回放

在 Ubuntu 或 Mac 的本机浏览器打开 [离线回放](http://localhost:8765/replay)。页面只访问本机回放接口，不启动设备连接、发送控制指令或依赖其他复盘服务。切回实时标签才可操作实机。进入回放不会取消板端正在执行的任务。需要同时监看实机时可保留原窗口。

1. 确保已安装本目录 `requirements.txt` 的依赖，包括 `rosbags`。只做离线回放可用 `./warehouse-monitor --offline`，无需 ROS、SSH 连接或相机环境。
2. 在环境变量或仓库根目录私有 `.env` 设置 `LOG_ANALYSIS_DIR`，指向包含 `log` 子目录的实验库根目录。含空格的路径用双引号包裹。环境变量优先。首次设置后重启本机服务，挂载同一路径的实验盘后点「刷新」即可。
3. 点「选择实验」，按日期、任务或文件名筛选。列表只索引 `log/YYYY-MM-DD/<实验 ID>/manifest.json`，支持旧版 `bag_reference`。列表中显示清单登记的配套记录，打开时再校验 SHA-256。缺失、校验失败或不唯一的配套文件会跳过并提示。也可直接拖入一个已封包的 ROS1 bag v2。单文件只有在哈希唯一匹配归档时才补充飞行和航点记录。
4. 打开后在首个可用位置暂停。点播放或按空格，左右方向键按无人机采样逐帧查看，只有车姿时按车姿步进。可拖动进度、循环、切换 0.1–8 倍速，点击时间轴或「事件」定位。图层可隐藏车机、目标、起降标记和各面墙，打开「未来轨迹」查看全程。
5. 「数据来源」可查看源话题、坐标系与文件哈希。飞控离地和着地取 `/mavros/extended_state` 状态变化，阶段和固定目标取当趟 `flight_*.json`、`goal_*.json`。金色虚线连接固定航点，新版读取 `/uav/goal`、`/uav/follow_target` 和 `/winch/endpoints`，兼容旧 `/drone_nav/roof_follow_command` 及旧端点。速度为相邻位姿差分估计。系留线取录包端点，间距和夹角按两点直线计算，弯曲仅为示意。

位姿优先使用 `/uav/pose`、`/uav/odom`，兼容 `/drone_nav/odom`。降级到 `/drone_reloc/pose` 或 `/fastlio/odom_world` 时参考点可能不同。主包 `/car/pose` 已按板端时钟记录，和系留端点一起经当趟静态 TF 转入点云坐标系。只读主包，不拼接车端单独录制的包。缺一端时只显示另一端，采样断档、定位失效和变换切换处不连线。

优先复用已同步的点云，再查找实验库 `log/orange/test_data/mapping/<地图 ID>/` 的 `map_world.pcd` 和 `meta.json`。重定位指纹包含配置及元数据，与 PCD 的 SHA-256 分开核对。版本未核验时可手动选图。已知冲突版本不可选。缺少可信变换时仅在原坐标系显示轨迹。

原始文件只读。上传文件在本机分块写入并于解析后清理，精简轨迹与历史点云分别缓存于 `~/.cache/warehouse-monitor/replay/` 和 `replay-maps/`。缓存含位置信息，按实验数据管理。

## OV13855 相机

首次打开「相机与读码」后，4:3 画框自动显示 OV13855 相机，切换站内 Tab 保留同一观看会话。自动模式在任务产生角点时叠加同帧结果；选择本地识别可在电脑检查 tag36h11 和 QR。扫码重试和全分辨率读码结果附采集时间显示。浏览器切后台或关闭页面后，观看租约最长五秒到期。

板端使用 RKISP 1280×960/15 Hz 和 MPP H.264；独立 SSH 连接只传编码数据和结构化结果。Ubuntu 电脑的视频功能依赖系统 Python 的 OpenCV（含 aruco）、NumPy、PyGObject、GStreamer 的 h264parse 和 avdec_h264。安装对应组件后重启本机监看服务。扫码存图在电脑归档阶段绘制。

## 读码情况

读码面板默认跟随板端最新的 `~/test_data/uav_scan/<时间>/scan_result.json` 或旧导航记录，显示实验时间（北京时间）、整趟任务状态和各观察点的 Tag、QR 文本、读码结果。下拉选择实验可回看历史，选「跟随最新」恢复自动切换。飞行途中或结束后打开网页都能读取已落盘的结果，板端终端启动的任务也会出现在这里。

电脑通过只读 SSH 获取板端任务目录中的目标记录、流程记录和相机诊断。成功帧按相机帧从 1 开始显示。任务确认读码成功但缺少匹配的相机记录时，帧号显示为「—」。跳过、未尝试和中断单独显示。页面在前台时约每两秒刷新，连接中断时显示上次取得的数据和时间。

## 巡检点与路线预览

选一张本机缓存地图即可离线编辑。常驻服务外也可用 `warehouse-monitor --offline --port 8767` 启动独立离线窗口。在线和离线使用同一份巡检点库，按地图版本分别保存到 `~/.cache/warehouse-monitor/inspection/`。

1. 选择显示地图，打开「图层 → 巡检点与路线」。新增后输入 Z，再用「地图点选 XY」选通道上的观察位置，也可以直接填 XYZ。观察航向以地图 +X 为 0°，向 +Y 转为正，停留以秒计。
2. 保存、勾选要访问的点，用上下箭头调整顺序。确认巡航 Z，点击「生成路线」。第一站作为预览起点；点位与巡航高度不同，会检查升降段。修改点位或巡航高度后需重新生成。
3. 浅绿色为巡检预览，橙色为板端 EGO 实时轨迹。若某段没有连通通道或端点净空不足，侧栏显示原因，地图保留可预览的部分航段。

预览使用经校验的原始 PCD。按 0.10 m 栅格检查巡航截面，水平预留 0.40 m、垂直预留 0.28 m，并限制在点云覆盖范围内。这是静态几何估计，PCD 没有记录每个空白区域的可见性。预览不调用 EGO 或执行接口，不发送飞行指令。

## 导入新地图或更新版本

地图重建或页面提示「电脑未缓存当前地图版本」时，在电脑上运行：

```bash
warehouse-monitor --sync 20261114_101654_indoor_fly_raw_000001
```

参数是板端 `~/test_data/mapping` 下的地图目录名。电脑端将原图保存在 `~/.cache/warehouse-monitor/maps/<地图目录名>/map_world.pcd`，SHA-256 匹配时直接复用。缺少匹配的 PCD 时，从板端同步一次并校验，再分层降采样。旧版本若只有显示缓存，重新执行一次 `--sync` 即可补齐巡检预览所需的原图。同步后刷新网页即可加载新版本。

- 白色机头箭头随姿态更新，优先读取 `/uav/odom`。青色是监看期间的已飞轨迹。
- 紫色是 `/uav/_ego/cloud` 的显示采样。橙色是采样后的 EGO B 样条，支持普通目标与连续航段。
- 板端监看启动在 `--telemetry-only` 模式。大地图读取和降采样移到电脑；实时点云发布频率及订阅方式沿用现有监看。

## 地图查看

在「实时态势」选择「图层」，或打开[图层面板](http://127.0.0.1:8765/?panel=layers)。用 `?map=` 指定完整版本或地图 ID。切换地图会撤除不匹配的实时叠加。点击「全图」复位，点击「正上方」俯视。

室内样例默认显示地面、室内陈设和外侧墙，隐藏近侧墙和顶棚。切换地图按该图已有的图层初始化。11 月 14 日飞扫图默认可见 38,272 点；「全部显示」在当前视角恢复全部 48,364 点。左栏还能独立开关已标注的四面墙，整层和逐面开关联动。新图同步后即可查看。

新增标注时，以 `map_world.pcd` 原图核对墙面和室内结构，在 `wall_profiles.json` 中按地图目录名和原始 PCD 的 SHA-256 登记。可用 `layer` 指定整层，用 `bounds` 限定空间范围，或用水平起止点、半宽和 Z 范围描述斜墙，单位为米。同一层的规则按顺序分配，先命中的墙拥有该点。保存配置后重启电脑端服务，已有的轻量缓存即可复用。

## 前端开发

仓库随附编译好的网页，普通部署无需 Node.js。修改 `console.html`、场景与任务片段、小车 HTML 或各视图模块后，在本目录执行下面两条命令。构建会复用小车原始模板，生成 `web/index.html`、`web/monitor.js` 以及独立回放入口 `web/replay.html`、`web/replay.js`，CSS 与小车脚本直接提供。

```bash
npm install --no-save --no-package-lock three@0.180.0 esbuild@0.25.12
python3 -B build_web.py
```

## 底座与任务双栏控制台

在任意页面顶栏点击「底座与任务」，或直接打开 [http://127.0.0.1:8765/stack](http://127.0.0.1:8765/stack)。桌面上左栏控制底座，右栏派发任务。小屏或矮窗通过「底座」「任务」「终端」切换。

车载底座依赖板端 [常驻 UGV 车桥](../../src/drivers/ugv_bridge/README.md)。网页仅提供固定系留手飞、车载系留手飞、test4、test5、test6、test7。历史实验从「离线回放」查看。旧链接、旧任务 ID、旧控制器选项和旧表单参数不能派发。刷新后按板端会话和趟次 ID 恢复状态，SSH 断开后只查询回执。

「底座操作终端」在启动时逐步显示正在等待的反馈和已通过的检查。启动完成后显示模块状态变化、CH6 开关包、告警和错误，正常的雷达探测、状态推送与周期汇总留在原始日志。重复告警按 `warnings.print_interval_s` 汇总。终端保留本次底座最近 100 条事件，停止后仍可回看，下次启动重新开始。「清空」仅影响当前页面。板端原始日志位于 `~/.cache/warehouse-monitor/uav/<去掉连字符的 boot_id>/base.log`，同一次开机下次启动底座前如需保留请先另存。启动进度只供查看，任务和手动操作仍需各自的就绪检查。

1. 选择固定或车载底座。确认后启动定位、CH6 录包器和对应锚点的绞盘。车载底座还管理 UGV、车桥及室内重定位。**检查通过后会自动收线**，准备期间请保持着地上锁和现场净空。
2. 选择任务，点「准备本趟」。自动任务加载本趟 UAV、EGO 和先验栅格，test4、7 同时准备相机。手飞保持人工控制。准备期间 CH6 保持低位，等网页回读录包目录和任务状态。
3. 复核路线和只读参数，再确认派发。**test6 会先预紧再发车归位 P，test7 每次正式派发会先预紧，归零静置后等待 CH6 开包，再载机归位 P1，均在人工解锁前动车**。须有人监护急停。小车遇障停车后可能自行恢复行驶。test7 预紧期间保持 CH6 低位，等待开包提示，保持上锁，拨高 CH6 后主包一经确认小车即自动归位 P1。归位后保持 CH6 高位，等待人工解锁提示。其他任务沿用原开包时机。自动任务在 POSCTL 人工解锁后倒计时 3 s。
4. 着地上锁后拨低 CH6，手飞点「结束本趟」。核对停车、关包和绞盘 OFF 写零。自动任务释放本趟 UAV、EGO、相机、DLL 及专属栅格，保留基础定位、车桥和录包器。停用底座只回收本次启动的程序。取消后若状态未知，请现场确认停车及飞手接管，保持定位运行。

| 任务 | 车机行为 |
|---|---|
| test4 | 车静止，起飞 0.50 m，四点扫码，返顶慢降 |
| test5 | 起飞 0.70 m，沿当前车头直行 1 m，不归位，保留专属净空检查 |
| test6 | 起飞 0.70 m，车顶随动 P → Q → P |
| test7 | 起飞 0.70 m，两站扫码、随车转场、P2 精准返顶 |

任务接口依次为 `/task/prepare` 和 `/task/submit`，两次携带同一请求 ID、底座会话、地图和任务版本。板端控制入口为 `console_rpc.py`，仅显式启动时创建 `warehouse-uav` 会话。与终端共用启动逻辑及占用锁。终端独立运行的任务可以监看，网页不能接管。

网页通过 `/recorder/set_session` 切至本趟目录 `~/test_data/nav_test/<时间>_<任务>_<请求短码>`。使用 `uav_test4` 到 `uav_test7`、`uav_manual_fixed` 和 `uav_manual_car` 前缀。任务文件记录地图、阶段、路线及扫码会话。没有独立车包时只展示机包。终端保留原有前缀。

## 空地系留联合视图

- **同图显示**。从显示地图中选择新室内、旧室内、室外或联合图。网页从本机缓存加载点云，只叠加匹配所选地图版本且定位有效的无人机位姿、飞迹、实时点云与 EGO 路径。双焦视角框选两台设备，室内外/结构图层和车点位可独立开关。
- **地图对齐**。按具体的无人机地图 ID 和小车地图 ID 匹配，依次采用同一车桥发布者的静态 TF 与新鲜地图身份状态、仓库 `map_frame*.yaml` 标定、本机校准。车图或无人机图缺少匹配标定时，面板仍显示车图原生坐标，小车操作继续可用。带地图 ID 的车桥状态需要新版车桥进程。
- **同位校准**。在现场将飞机放到车上已测量的位置，确认两路定位有效。在 **坐标对齐设置** 填写飞机相对车体基准的前、左、上距离及相对航向，点 **机车同位校准并保存** 即完成反解和写入。手填外参时点 **保存本地校准**。XY 为米，Z 向上，航向为度。默认车体基准高 0.20 m，飞机同位参考偏移为前 0、左 0、上 0.35 m。出线点和挂线点采用各自机体系偏移，界面初值需按安装位置实测。**恢复默认** 仅删除当前地图对的本地记录。校准保存于缓存目录的 `tether_alignment.json`，只影响显示。
- **收放与 DUTY**。车载端点来自 `/winch/endpoints`，固定锚点只显示距离。档位、最近 TCP 写出和距离分别取 `/winch/state`、`/winch/duty` 和 `/winch/distance`。写出值 −1 显示失败，设备没有物理执行反馈。
- **手动控线**。主站通过板端 `/winch/mode` 和 `/winch/manual_duty` 控制。空闲、着地上锁、停车确认后先点「切至 OFF」，核对写零再按住输出。松手、失焦或切页后保持 OFF，需要明确恢复 AUTO。独立 8080 使用自己的 TCP 直连，不能与主站同时控线。
- **行车操作**。点选目标或已存点位，用 `/get_plan_movebase` 预览并核对路径，通过 `/ugv/path` 发送。车端须已有 UGV 运行。主站停车发送 `/ugv/stop` 并保留厂商停车，送出后仍需核对实测车速。联飞占用时只允许停车。独立 8080 仍使用自身协议。
- **配置**。主站从 `--car-ws`（可重复、可逗号分隔）、进程环境 `CAR_ROSBRIDGE_URLS` 或 `CAR_ROSBRIDGE_URL`、小车私有 `config.local.js` 读取候选地址。没有候选时使用进程环境 `CAR_HOST`、仓库私有 `.env` 的 `CAR_ROSBRIDGE_URL` 或默认 mDNS 主机。主站 `?ws=` 仅允许选择已配置地址。三条主站路由都只向浏览器开放这些 WebSocket 来源。
- **验证**。在本目录执行 `python3 -B -m unittest test_console_session test_console_http test_tether_console test_scan_records test_replay_bag` 和 `node --test --test-concurrency=1 test_*.cjs test_*.mjs`。ROS 回环仅在隔离的 Noetic 环境中执行。模拟测试不覆盖真实设备动作。
