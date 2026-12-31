# Orange 空地控制台

| 入口 | 功能 |
| --- | --- |
| [实时态势](http://localhost:8765/) | 空地三维地图、相机、扫码、巡检预览和坐标校准 |
| [底座与任务](http://localhost:8765/stack) | 网页任务派发入口、底座启停、终端、闭环状态与趟次记录 |
| [小车控制台](http://localhost:8765/ugv) | M65 二维地图、切图、规划、摇杆、重定位与回充 |
| [独立小车页](http://localhost:8080/) | 单独运行 `ugv-web` 后，可供同网段设备控车和手动控线 |

主站只监听本机环回地址。Ubuntu 和 Mac 均可独立部署，同时监看同一块 Orange Pi。三维地图需要 WebGL 2。**小车由各浏览器直连，没有跨设备驾驶锁**，现场一次由一人操作。所有连上 M65 的页面都能发送小车停止指令。跨电脑交接前请在原电脑释放点动并核对 OFF 与写零。关闭页面只会结束页面会话。

从完整检出运行板端命令时，可先执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`。桌面发布包不包含完整板端工作空间。

## 独立发布

在完整仓库根目录执行以下命令，输出目录须尚不存在。将新目录作为单独的桌面版本保管。发布脚本只打包已经构建的网页和运行所需文件，保留相对路径，不读取本机私有配置，也不切换已运行的服务。

```bash
python3 -B scripts/package_desktop.py monitor dist/monitor
python3 -B dist/monitor/tools/warehouse_monitor/check_desktop.py
dist/monitor/tools/warehouse_monitor/warehouse-monitor --offline --port 8767
```

清单见 [package_desktop.py](../../scripts/package_desktop.py) 的 `monitor` 项。首次部署按下文在发布目录根配置私有 `.env`。切换前核对场地、栅格和车轨与板端一致。板端以后从完整仓库同步监控代码时也需要同版本的 `tools/warehouse_common/`。桌面包不能当作板端工作空间使用。

主站只提供三个实时视图和归档页。`--offline` 可浏览缓存地图、编辑巡检点和预览路线。历史轨迹请单独运行 [warehouse-replay](../warehouse_replay/README.md)。旧路径 `/replay` 返回 HTTP 410 和启动说明。

## 实时遥测

板端遥测和任务底座从 [tools/uav](../uav/) 加载轨迹数学工具与扫码相机检查。已有实验目录 `~/test_data/nav_test` 仍供归档服务使用。

- [fusion.sh](../../scripts/fusion.sh) 只管理定位和可选的 CH6 录包。`--no-winch` 保留兼容，旧的 `--winch`、`--winch-ugv` 和 `--winch-high-duty` 会在启动前报错退出。新版底座单独管理绞盘。
- 8765 实时绞盘状态与端点只读 `/winch/*`，状态过期即清空。8080 保留独立 TCP 点动，地址按 [ugv_web 配置](../ugv_web/README.md) 解析。
- 实时轨迹取自 `/uav/odom` 和 `/uav/_ego/bspline`，点云来自 `/uav/_ego/cloud`。
- 自动任务按趟启停 [DLL](../../src/localization/fastlio_dll/README.md)，两种手飞均关闭。实时态势中的对照面板显示跟踪状态和同帧的水平、高度、航向差。缺帧、失锁或会话不匹配时不沿用上一帧的差值。DLL 不参与任务就绪和中止判定。

## MN 调平巡检

**右排整面 203 点** 仅在单走廊调平场地用标准档执行。点 1 载机进 S29，右排 R29-02 起，逐列往返 02 至 08 行，28 次换列共 28.56 m，至 R01-08 完成。S01 停车后沿原列依次降至 07、06、05、04、03、02 行，再精准返顶慢降。六段回收只记录 `RETURN_ROW`，不重复计点。初悬 3 秒，每点悬停 1 秒，不拍照、不扫码。

车图为单走廊，机图为 `1224_MN_single_aisle_leveled`。203 点使用同一原包全量射线生成的 `prior_grid_203.bin`，与 28、70 点原先验分开核验。用 [203 点配置](../../config/routes/mn_follow/level/four_203.yaml) 核对指纹。EGO 栅格 40 × 17 × 7 m，X 中心 10 m。准备和派发时核对柱状膨胀已启用、实际层数为 70。以下预览需传入包含专用先验和重定位缓存的机图目录。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --points 203 --level-ev --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
```

需要重建专用先验时，在已加载工作区的隔离 Noetic 环境使用不含目标文件的同名地图副本。指定原始单走廊建图包，生成后自动核对目标指纹和名义通道。

```bash
python3 -B -m tools.uav.missions.four_route --site mn_four_level --points 203 --map-dir "$MAP_COPY/1224_MN_single_aisle_leveled" --build-203-from "$RAW_BAG"
```

仅车载终端在 `mn_four_level` 上显式传入 `--level-ev` 时，8、20、28、40、56、70 点巡检采用调平外部位姿。这六项省略此参数时仍按原定位方式运行。新增[隔行隔列 15、42 点](../uav/README.md#右排隔行隔列巡检)仅接受调平场地与调平外部定位，普通底座和网页均不可派发。以下命令只做预览和隔离模拟。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --points 8 --level-ev --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --points 8 --level-ev --simulate
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --points 15 --level-ev --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --points 42 --level-ev --simulate
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --route left8 --level-ev --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --route rl16 --level-ev --simulate
```

[左排和同走廊双面巡检](../uav/README.md#左排和同走廊双面巡检)使用 `--route left8`、`left20`、`left28`、`rl16` 或 `rl56`，须同时指定 `--site mn_four_level --level-ev`。仅终端可选，与 `--points`、`--roundtrip` 互斥。`--points 56` 仍为右排低空 56 点，`--route rl56` 为右 28 接左 28。断线时先核对 `--status`，再单独用 `--attach` 接回原趟，勿重发启动命令。

每趟独立初始化。确认本次重定位解后，重力桥才发布调平里程计和带协方差的 MAVROS 位姿。底座复核首帧会话，任务绑定趟次、地图和派发版本。此模式不向飞控发送外部速度。终端确认外部定位已经发送，实际融合需独立验证。

实机须经现场确认。核对调平提示，保持着地上锁。按本趟提示拨高 CH6，开包确认后小车自动归位首站（原右排 S29、左排 L29、双面 R29）。仅在终端显示实时有效的人工解锁提示时由飞手在 POSCTL 操作。终端巡检均不拍照、不扫码。着地上锁、停车、绞盘 OFF 并写零后拨低 CH6。按终端提示收尾，断电前核对本趟 bag、任务 JSON、进度、配置快照与封包质量报告。报告中的 `level_ev_missing` 只供关包后核对调平观测，不能代替飞行验收。

### MN 15、56、42 点提速对照

**提速仅限指定终端任务，实机动态待验。** 使用调平右排 `--site mn_four_level --level-ev` 和 `--points 15`、`56` 或 `42`。不拍照、不扫码。默认 `--pace standard` 沿用原有流程及版本。提速命令必须显式选档。其他路线、网页入口和地面往返不接入此实验。

| `--pace` | 对照内容 | 起飞后悬停 | 每点额外悬停 |
| --- | --- | --- | --- |
| `standard` | 原版基线 | 3 秒 | 1 秒 |
| `shadow` | 旁路计时，沿用原有动作与判据 | 3 秒 | 1 秒 |
| `timing` | 中间站停稳证据重叠、同列升降提前累计稳定时间、缩短额外悬停 | 3 秒 | 0.5 秒 |
| `motion` | 在 timing 上叠加连续进站和车机动作衔接 | 3 秒 | 0.5 秒 |
| `fast` | 在 motion 上叠加指定速度档位 | 3 秒 | 0.5 秒 |

`fast` 可传 `--uav-speed-level 0～4` 和 `--ugv-speed-level 0～4`，两者默认均为 0。S0～S4 表示同列升降速度与加速度按原值的 1、1.25、1.5、1.75、2 倍对照。C0～C4 对应 0.30、0.35、0.40、0.45、0.60 m/s，联调时小车目标加速度使用同档数值，单位 m/s²。追加 `--velocity-only` 保留原加速度。S4/C4 使用 `--pace fast --uav-speed-level 4 --ugv-speed-level 4`。随动速度和加速度限幅随 C 档等比缩放，C4 为 0.90 m/s 和 0.80 m/s²。仅调速度时加速度仍按原值。C1 至 C4 超出车体实测标定范围，模型结果不能证明实车的制动距离、跟随精度或绳路安全。

车桥只在指定调平巡检会话中按档位启动 M65，普通车令沿用原参数。提速前须检查车桥版本、车端回执和 EGO 配置。无法核对时拒绝启动或发车。旧命令不选择提速档。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --level-ev --points 15 --pace shadow --preview
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --level-ev --points 56 --pace timing --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --level-ev --points 42 --pace motion --simulate
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --level-ev --points 15 --pace fast --uav-speed-level 4 --ugv-speed-level 1 --simulate
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --level-ev --points 15 --pace fast --uav-speed-level 4 --velocity-only --preview
```

`--preview` 检查任务版本、档位、悬停时间和坐标。传入 `--map-dir` 后另查地图、先验、重定位缓存和名义通道。`--simulate` 在交互终端用临时会话模拟任务派发及回执，看到「底座继续运行」后按一次 Ctrl+C，等「已关闭底座」。该命令仅核对终端流程，输出进度的间隔不能用来估算车机运动耗时。

每趟仅绑定一套提速参数。任务版本、准备和派发请求、趟次记录均携带该配置。`--status` 与 `--attach` 均不能附加提速参数。接回只接受原来的会话、趟次、版本和档位，不会重新派发。隔离模拟退出时清理临时会话，不能通过实机入口接回模拟任务。

## MN 局域网启动与断线接回

`mn_four` 和 `mn_four_level` 场地的车载底座启动定位时复用 `fusion.sh --allow-unsynced-clock`。启动只检查一次 chrony，跳过最长 60 秒的对时等待。定位、车桥、录包等就绪检查仍然有效。未同步时使用板端本地时间，跳过本次飞控 RTC 校时，bag 和 ULog 的日期可能不准。运行期间仍冻结 chronyd，正常收尾后恢复。

在底座关闭、有外网时核对板端时间。电脑先连现场路由器的局域网，确认 SSH 能直连板端，再断开路由器的 WAN 上联。保持路由器、香橙派、小车和绞盘供电。板端断电重启后重新核对时间。不要在定位运行时强制校时或切换车机网络。

以下命令使用局域网 SSH 别名 `orange`。断线后先确认现场状态。仅查询用第一条，接回原趟用第二条。

```bash
ssh orange "cd ~/catkin_ws && python3 -B tools/warehouse_monitor/mn_four.py --status"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --attach"
```

`--attach` 只接回本次开机的 MN 终端会话，自动核对场地、定位模式和趟次，不启动底座、不准备或派发任务。底座未运行会直接退出。若提示终端已打开，先核实旧终端是否仍在线，保留文件锁。切勿将原启动命令当作查询或收尾命令，底座已关时它会新建一趟。

已派发的任务不因笔记本 SSH 断开自动停止。仅接回不会推进尚未派发的任务。若终端断线时正在等待解锁，保持上锁。要结束任务，在确认着地上锁后按一次 Ctrl+C，按本趟提示关包，核实停车、绞盘 OFF 和写零，等到“已关闭底座”。飞行中或着地上锁未确认时，Ctrl+C 不会取消巡检，也不排队等落地执行。遇险由飞手接管并现场核实停车。车机局域网断开时，不能依靠远程指令保证停车。

## MN 载机长距离往返

命令行和原网页共用地面任务 `uav_mn_roundtrip`。下面是仓库根目录下的离线预览和隔离模拟，均不连接设备。模拟用压缩时间展示五次采样，不会生成实测数据。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip --preview
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip --simulate
```

预览时可追加 `--map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"` 核对点云和重定位缓存。省略 `--site` 默认原图 `mn_four`。地面往返与 `--points` 互斥，不使用飞行任务的三帧策略、预紧或解锁流程。

**仅在板端已部署、地面检查通过并获得当次动车授权后使用实机入口。** 在交互终端（远程用 `ssh -t`）进入板端工作空间后，运行 `python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip`。核对显示的场地和地图 2。命令会启动底座，绞盘先切入 AUTO，随后自动准备地面任务并确认 OFF、写零，再派发一次。全程固定飞机、着地上锁，仅按本趟提示拨高 CH6。确认停车和最后静止采样完成后按提示拨低 CH6。看到「底座继续运行」后按一次 Ctrl+C，等「已关闭底座」。

执行中 Ctrl+C 请求取消并收尾。SSH 断线时先现场确认状态，再用 [`--status` 查询和 `--attach` 接回](#mn-局域网启动与断线接回)。断线、停车未确认时不能靠重发保证停车，遇险现场急停。

### 调平位姿接入 PX4 的上锁载机实验

仅终端显式使用 `--site mn_four_level --roundtrip --level-ev`。**实验路线名义单程 20 m，往返 40 m。** 按 [往返任务配置](../../config/routes/mn_follow/roundtrip.yaml) 中的 `level_ev_one_way_m`，从车图点 1 沿原走廊直线选取固定折返点，现场须单独核实该处转向净空。返回目标和朝向仍按实测起点锁定，实际距离会随起始车位略有变化。省略 `--level-ev` 时保留原重力对齐输出和单程 27.76 m 的 XZ 对照路线。场地管理仍会核对默认 prior_grid.bin。先用下面两条命令验证点云、默认先验、重定位缓存和终端流程。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip --level-ev --preview --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
python3 -B tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip --level-ev --simulate
```

部署后先核实机图、缓存和重编译后的重力桥，确认飞控着地上锁、飞机固定、小车停在地图 2 点 1 并朝向第 1 列。检查绳路、全程和两端转向净空，安排现场急停监护。仅在已获本次动车授权时使用下列交互命令。

```bash
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --roundtrip --level-ev"
```

1. 保持 CH6 低位。重定位确认前不向 MAVROS 输出位姿。核对调平实验提示、场地和外部定位已发送。底座仍会自动收线，准备地面往返时切回 OFF 并核对写零。
2. **仅按本趟拨高提示操作 CH6。** 录包确认且静止采样后自动发车。全程上锁，五个停稳窗口各 5 秒，遇障取消，不自动续走。
3. 确认已停车并收到最后关包提示再拨低 CH6。等本趟结束后按一次 Ctrl+C 关闭底座。执行中 Ctrl+C 会请求取消。网络中断不保证停车，现场确认后用 `--status` 查询、`--attach` 接回。
4. 该底座只接受一次地面往返。更换实验模式或再次初始化须在上锁停车、关包和底座关闭后进行。无飞行控制、解锁、EGO 或 OFFBOARD 输出。禁止用此实验底座接飞行任务。

录包和复盘保留旧入口。新趟以 `flight_uav_mn_roundtrip.json` 的 `level_ev` 标识模式，复盘时对照原始、调平、实际 EV 和 PX4，检查首帧与会话、同戳变换、五段静置和直行。缺少可选观测时标记不完整。仅用有配对清单、SHA-256 和 TIMESYNC 窗口的 ULog 计算融合标志、创新及复位，需安装 pyulog。bag 时差包含记录开销，不能用来认定 EKF2 融合延迟。新观测不改变行车判据。

### 原网页入口与共用录包流程

在 `mn_four` 右侧选「地面测试 · 载机长距离往返」。M65 地图 2 的点 1 为停车位，入口端两排第 1 列之间为折返点。车轨预览的角度是驶入朝向。点 1 仅作预览和车头方向参考，起步前锁定实测停车位作为返回目标。请先在点 1 附近停稳，固定无人机、全程保持着地上锁，核实绳路、两端转向净空并安排现场急停监护。

1. 车载底座正常启动后会切到 AUTO。保持 CH6 低位，点击「准备本趟」切到 OFF，确认零输出后再派发。此任务不预紧，不启动 UAV 飞行控制与 EGO。
2. 看到开包提示后拨高 CH6。确认本趟新包及关键位置数据在写入后，静止采样 5 秒，自动连续行驶约 27.76 m。到达第 1 列后停稳 5 秒，原地掉头，再停稳 5 秒。沿原路开回点 1，停稳 5 秒，原地恢复出发时的朝向，再静止 5 秒。按界面提示拨低 CH6，核对停车、封包和写入质量。
3. 单程不设总超时。提前拨低 CH6 或取消后请求停车，遇障取消，均不自动续走。断网时板端不能保证停车指令送达，若显示停车未确认须现场核查。反馈正常但迟迟未到站时需人工介入。
4. 主包前缀 `uav_mn_roundtrip`。用 `progress.jsonl` 区分两段直行、两次转向和五段静止。比较 `/fastlio/odom_world` 与 `/mavros/local_position/odom` 前，按消息时间同步，将雷达 IMU 位置换算到相同的机体参考点。保留 `/ugv/pose`、`/ugv/odom` 与专用路线回执，不依赖飞行控制节点的 `/uav/odom`。PX4 可融合外部位姿，两路差值不能直接作为绝对定位误差。

### 同包 XZ 复核

在 Ubuntu 上对已归档的单趟实验执行。依赖 Python、rosbags、NumPy、SciPy、pandas、PyYAML、Matplotlib 和中文字体。将 `TRIP` 指向含主包、同名质量及实验快照、`flight_uav_mn_roundtrip.json` 和 `progress.jsonl` 的目录。输出目录须为新目录。

```bash
python3 -B tools/analyze_mn_roundtrip.py "$TRIP" --out "$OUTPUT"
```

程序从实验库的 `log/` 上级或 `LOG_ANALYSIS_DIR` 查找调平机图和 12 月 20 日基准趟 6c19cead。独立目录可显式提供 `--map-dir` 和 `--history`。地面任务通常没有飞行控制器配置，核对 `lever_body` 并按需用 `--control-config` 指定本趟 YAML。默认优先趟内 `uav.yaml`，基准趟优先其归档配置，其余回退到工作区配置并提示。

输出高度与斜率图、沿程偏差与往返对比图、逐帧和分段 CSV、中文总结。分析新趟时另画历史对比图。正 X 固定由实测起点指向第 1 列。去回程分别扣除本段起点的静态偏置，转向单独统计。Z 以出发前静置为零。给定一次定位变换，在两套原生机图间用调平旋转或其逆矩阵换算，再分别应用车机外参。未重跑对照图 ICP，不能由此得出实物绝对精度。

## 查看录包质量

在底座页点击 `recorder` 模块查看实时接收情况。任务页或底座任务区点「录包配对」查看本趟录制、必录话题、剩余空间和回传结果。异常项排在前面。录包器心跳过期时页面显示待确认，旧版录包器只能检查索引头和已有车包回传记录。封包后检查写入与读回的计数是否相符，M65 配对结果与 ULog 配对独立。检查结果只供观察，不参与任务放行。

板端需同步 [CH6 录包器](../../scripts/rc_record/README.md#录包质量与实验快照) 和本工具的板端脚本，桌面端同步对应页面。已有常驻进程需要在任务结束后重新加载新代码。

## 重新上电后一键归档

1. 飞完关闭 CH6，等主包封包和 M65 回传收尾，再按平时的方式断电。下次给 Orange Pi 和飞控上电，电脑挂载 KIOXIA。无需启动导航底座或给小车重新上电。
2. 打开 [底座与任务](http://127.0.0.1:8765/stack)，点击「开始归档」。进度在新标签页显示，刷新或重新打开 [归档进度](http://127.0.0.1:8765/archive) 不会重复启动。关闭标签页后本机服务仍会继续处理。点击「取消归档」停止当前批次，下次再按「开始归档」会复用已校验的文件。
3. 完成后留在结果页查看保存目录、各趟配对和质量。部分成功时用「历史补取」逐趟补齐。建图默认收轻量 RC 包，勾选「含原包」再补取对应的原始点云包。

桌面服务读取本机环境或私有 `.env` 的 `LOG_ANALYSIS_DIR`，指向 KIOXIA 的 `Log analysis` 根目录。写入前检查挂载点、归档标记、Linux 卷 UUID 和可用空间。实验按主包起始北京时间保存到 `log/YYYY-MM-DD/HHMMSS_主包名/`。首次批量操作以前次已配对实验为界，旧记录从历史补取。后续按实验身份跨日增量收集，板端目录为 `~/test_data/nav_test`、`bags` 和 `mapping`。每趟先核验主包和可用附件，保留设备原件，不自动修复损坏的 bag。

如需直连，在开始归档前把飞控 USB 数据线接到运行 `warehouse-monitor` 的电脑，关闭占用飞控串口的程序。飞机包和车包仍从 Orange Pi 读取。已配对的 ULog 和能通过校验的板端副本会直接复用。需要从飞控 SD 卡补取时，桌面服务优先通过唯一可用的 PX4 FMU USB 串口读取。未检测到飞控、有多个候选端口、串口不可用、缺少本机依赖或未收到初始心跳时，自动改走板端常驻 MAVROS。两种链路共用只读 MAVFTP。连上飞控后本批不再切换链路，中断后用「历史补取」重试。

归档页的「PX4 飞控」显示当前链路及回退原因。新配对的实验在 `manifest.json` 的 `pairing.transport` 记录 `usb`、`mavros` 或 `board_copy`，在历史列表中分别显示「本机 USB」「板端 MAVROS」「板端副本」。旧记录没有来源字段时留空。查看历史不会打开 USB 串口。

归档与 ULog 配对、车包配对、录包质量分别显示。阶段一快照缺失时标为未提供，车包只能从板端已回传的副本补取。飞控离线、解锁或心跳过期时停止飞控传输。先按日志 UTC 文件名筛选起始时间前后 5 秒的候选，再核验设备 CRC32、SHA-256 和原始 TIMESYNC 起止窗口。缺少可靠对时、文件损坏或候选不唯一时不自动配对。单份 ULog 读取上限为 256 MiB。

发布桌面工具时随附仓库的 `scripts/flight_archive/`，桌面 Python 需要 `rosbags`、`pyulog`，USB 直连还需要 `pyserial`、`pymavlink` 和串口访问权限。板端 Python 需要 `pymavlink`。本机需配置 SSH 公钥和已核验的主机密钥。仅在显式操作时通过 SSH 运行只读采集脚本，无需安装板端常驻归档服务。离线预览禁用归档。回归测试在仓库根执行 `python3 -B -m unittest discover -s scripts/flight_archive -t .`，网页模拟测试执行 `node --test tools/warehouse_monitor/test_archive_ui.cjs`。

### 巡检参数表与对比

电脑一键归档或历史补取 `uav_mn_four*` 和 `uav_test7` 后，在本趟目录生成 `参数表.md`。无需另开服务或改变 CH6 操作。每个主包按自己的清单取值。中止任务也保留已有记录，表中航线是计划，实际进度看任务记录。门限保存准备时进程加载的原值，档位、控制配置与开包时的节点回读分列。缺失内容保留为未知，不套用当前默认值。未提交改动只记录状态和数量。

15 至 19 号检查点云先验文件名、任务摘要、地图管理和 EGO 实际指纹与阶段模式。使用虚拟墙时，分别查看任务中的车图栅格与虚拟墙指纹、地图管理和 EGO 开包时的虚拟墙指纹，以及 EGO 的增量模式、层数、滚动与并发开关。记录缺失或指纹不一致会在表中提示。逐点拍照任务另列整趟计划数、已保存、缺拍、写盘失败及未到达数量。统计取自任务收尾时的 `flight.photos`，多个 CH6 分段共享同一份整趟统计，不能累加。归档参数表不复制或校验照片原件，照片质量和完整性仍须核对 `photos/manifest.json` 与 PNG。

历史实验按需生成。在仓库或 monitor 发布目录根运行，`BASE` 和 `TARGET` 分别指向带有 `manifest.json` 的基准和目标实验目录。

```bash
python3 -m scripts.flight_archive.params show "$TARGET"
python3 -m scripts.flight_archive.params diff "$BASE" "$TARGET"
```

对比表保存在目标目录，文件名为 `参数对比_<基准趟次前八位>.md`。旧记录缺趟次号时改用实验 ID 摘要。地图或标定不同、无法确认时跳过航点坐标对比。两条命令只读取归档清单和经校验的小附件，不访问设备、解析大包或提取 PX4 参数。表格为可重新生成的文件，不进入原始清单，已手工修改的同名文件会保留。生成失败可在本地重试，不影响原包归档。

启用完整记录需板端底座和录包审计更新到对应版本，电脑使用包含上述命令的 monitor 包。旧版归档仍可查看已有字段，缺失附件需从本趟原件补取。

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
2. 按[小车端点配置](../ugv_web/README.md#rosbridge-端点配置)准备私有 `tools/ugv_web/config.local.js`。Mac 浏览器必须能直达 M65。主站只使用板端绞盘配置。
3. 用下述命令同步所需地图，再启动主站。地图来自远端登录账户的 `~/test_data/mapping`，两台电脑分别保存缓存、巡检点及本地显示校准。

```bash
ssh -o BatchMode=yes orange true
./warehouse-monitor --host orange --sync 20261114_101654_indoor_fly_raw_000001 20261105_114605_outdoor 20261126_204546_indoor_outdoor_clean_air
./warehouse-monitor --host orange
```

打开 [Mac 的 127.0.0.1:8765](http://127.0.0.1:8765/)，保持启动终端打开，Ctrl+C 退出。同步的地图 ID 应与板端当前使用的地图目录一致。Mac 会单独保存地图缓存和巡检点。离线试用可运行 `./warehouse-monitor --offline`，此时无需连接 Orange Pi。

Mac 和 Ubuntu 通过 SSH 遥测隧道读取飞控状态，默认板端环回端口分别为 `8767` 和 `8765`。两者本机均打开 `8765`。多台同系统电脑同时使用时，给每台分配不同的 `--board-port`。板端需有兼容的监控、任务、底座和绞盘话题接口。飞控状态桥 [uav_status.py](uav_status.py) 与板端 `monitor.py` 一起发布。桌面入口仍接受 `--board-status`，在线模式默认启用。

Mac 使用板端 `8767` 时，重连会先核对环回监听地址、进程用户、工作空间和只读参数。端口空闲时按原流程启动遥测，已有匹配进程时直接复用，其他占用会拒绝接入。原监听退出后，前台页面会重新连接。复用通道沿用页面的 15 秒租期，退出时不结束原进程。此功能只处理遥测连接，不重发控制动作，也不分配独占控制权。Windows 的 WSL 启动包仍使用板端 `8765`。

## Ubuntu

图形登录后打开 [本机 127.0.0.1:8765](http://127.0.0.1:8765/)。本机以 `warehouse-monitor.service` 常驻时，可用 `journalctl --user -u warehouse-monitor.service` 查日志。无需本机 ROS 或 Docker。页面通过同源 `/uav-status` 读取板端 `/status`，隧道断开时显示状态桥不可用，恢复连接后自动刷新。

三个实时视图共用飞控、底座、任务及小车状态。页面在前台时按需读取遥测，飞控轮询也会维持 SSH 隧道。停止续租 15 秒后隧道关闭。定位、地图版本、TF 和时效检查通过后才会叠加无人机位姿和实时轨迹。

三维视图用左键拖动旋转、Shift + 左键拖动平移、滚轮缩放。

「显示地图」列出本机所有已同步版本。在线默认跟随已启动的车载场地，无运行场地时优先显示 11 月 14 日室内图。手动选图、打开指定地图链接或预览路线会暂停跟随。点击「返回运行地图」恢复跟随。浏览不会加载设备地图或切换车图。地图版本不符时隐藏实时叠加，仍可查看所选版本的图层、巡检点和静态预览。

联合图可分别勾选「室内」「室外」，并叠加「地面」「环境结构」筛选。在全图或正上方视角只保留室内时，视图会缩放到起点房间。室内范围来自该次点云中实测的墙面、门口、地板和顶棚，边界附近按 `tools/warehouse_common/mixed_map_rooms.json` 的包围盒近似划分。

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

[12 月 19 日仓库图](http://localhost:8765/?map=20261219_105647_warehouse&panel=layers) 默认聚焦主通道的两侧货架。从入口朝端墙看，左侧为蓝色，右侧为橙色。两侧货架、通道地面、其余地面、周边货架与墙体、顶棚与高处结构均可独立开关。「全部显示」恢复整张地图，「只看货架」恢复默认图层和视角。显示范围按原始点云的货架轴和空间边界近似划分，仅对地图 ID 和 PCD 的 SHA-256 均匹配的版本生效，不影响原图、定位或巡检路线计算。

MN 走廊在本机缓存中有两份独立的配准图，分别对应 M65 的[地图2](http://localhost:8765/?map=20261219_105647_warehouse_m65_2&panel=layers) 和[原车图「仓库」](http://localhost:8765/?map=20261219_105647_warehouse_m65&panel=layers)。两图共用楼层，各以本图保存的「初始点」地面为原点。+X 沿初始航向，+Y 向左，+Z 向上。两图的原点和航向有差异，巡检点坐标不可直接混用。

配准俯视中，橙色为车图占据格中心，蓝色为无人机近地截面，两层均投影到 Z=0。可切换「初始点近景」和「只看货架」。原图、设备运行地图和任务场地保持独立。

副本目录内的 `registration.json` 记录原图指纹和两套原生坐标到初始点坐标的变换。`ugv_home.yaml` 与 `ugv_home.pgm` 配套使用。副本仅用于本地查看，不能用板端原图的 `--sync` 命令生成。版本或车图改变时需重新配准。

室内样例默认显示地面、室内陈设和外侧墙，隐藏近侧墙和顶棚。切换地图按该图已有的图层初始化。11 月 14 日飞扫图默认可见 38,272 点；「全部显示」在当前视角恢复全部 48,364 点。左栏还能独立开关已标注的四面墙，整层和逐面开关联动。新图同步后即可查看。

新增标注时，以 `map_world.pcd` 原图核对墙面和室内结构，在 `tools/warehouse_common/wall_profiles.json` 中按地图目录名和原始 PCD 的 SHA-256 登记。可用 `layer` 指定整层，用 `bounds` 限定空间范围，或用水平起止点、半宽和 Z 范围描述斜墙，单位为米。同一层的规则按顺序分配，先命中的墙拥有该点。保存配置后重启电脑端服务，已有的轻量缓存即可复用。

## 前端开发

仓库随附编译好的网页，普通部署无需 Node.js。修改 `console.html`、场景与任务片段、小车 HTML 或各视图模块后，在完整检出仓库的本目录执行下面两条命令。构建复用小车模板，只生成本工具的 `web/index.html` 和 `web/monitor.js`。修改共享三维组件时，需分别构建两个工具。

```bash
npm install --prefix .. --no-save --no-package-lock three@0.180.0 esbuild@0.25.12
python3 -B build_web.py
```

## 运行场地与配对切图

在「底座与任务」选择运行场地。选择只改变当前标签页的预览，刷新保留选择，初次使用取进程环境变量 `ORANGE_SITE` 或默认 `indoor_fly`。启动、运行及停止中的受管底座锁定场地，其他标签页自动显示同一会话。切换前先安全停止底座。

| 场地 | 地图和能力 |
|---|---|
| `indoor_fly` | 室内机图、M65 车图和楼层、联合标定、31 点车轨。支持车载手飞和 test7 |
| `mn_point1` | MN 走廊「地图2」与仓库原图。小车事先停在点1，全程驻车，车载底座只提供系留手飞 |
| `mn_follow` | 同一对地图，点 1 车顶起飞、离地 2.5 m、随车直行 2 m、停稳降回车顶。见[操作与接管](../uav/README.md#mn-走廊点-1-短程跟随) |
| `mn_four` | MN 右排四站 8/28 点在 S26 返顶，十站 20 点在 S20 返顶，二十站 40 点在 S10 返顶。点 1 仅作预览参考，按实测车位和航向转向驶入 S29，停稳后切 AUTO。见[右排运动验证](../uav/README.md#mn-右排四站、十站与二十站运动验证) |
| `outdoor` | 仅预览机图，纯机定位继续从终端启动 |
| 固定系留 | 任何场地均可单独选择，跳过场地地图和车图检查 |

1. 在场地卡片核对机图版本、车图 ID、楼层、配对和路线。使用「查看地图」或「预览路线」检查本机缓存。配置或缓存无效时，先核对版本并同步地图。
2. 车载模式从板端常驻车桥 `/ugv/status` 回读当前车图。未知或过期时等待刷新。已匹配则直接确认启动。错图时须明确确认「切换车图并启动底座」，核对当前与目标地图及楼层。**底座检查通过后会自动收线**，请先确认现场净空、着地上锁和停车。
3. 板端复核场地签名、任务版本、机图指纹、车桥连接和停车证据。每次启动最多请求一次 `/ugv/set_map`。等实际车图、楼层及定位通过，再继续机端重定位和联合检查。启动失败时查看底座终端及实车回读。已经切换的车图保留，不自动重试或反向切图。
4. 主站小车页在车载底座占用或板端状态未知时禁止切图，急停和状态回读保留。此限制只覆盖主站页面。独立 8080 和其他直连设备仍能发送指令，现场避免同时操作。

### 通过 SSH 完全手飞或固定系留手飞

在 Windows PowerShell 或 CMD 中使用 OpenSSH，两条命令二选一。下列示例使用 SSH 别名 `orange`，也可以将 `orange` 替换为 `-p 端口 用户名@板端地址`。启动前保持着地上锁、CH6 低位。

**完全手飞**只运行 [fusion.sh](../../scripts/fusion.sh)，保留 CH6 录包，不启动绞盘。

```powershell
ssh -t orange "cd ~/catkin_ws && TERM=xterm-256color tmux new-session -A -s hand_free ./scripts/fusion.sh"
```

确认「桥接已输出里程计」后，另行核对飞控定位状态。着地上锁，拨低 CH6，等待关包后按 Ctrl+C 停止。SSH 断开后用 `ssh -t orange "TERM=xterm-256color tmux attach -t hand_free"` 接回原会话。

**仅模拟固定系留终端**时使用下方命令。保留 `--simulate`，在临时目录运行网页任务状态机和模拟硬件，不连接实机控制接口。等「模拟手飞已就绪」后按一次 Ctrl+C，看到「【模拟】 已关闭底座」即完成终端测试。

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -B tools/warehouse_monitor/manual_fixed.py --simulate"
```

**固定系留实机手飞**使用网页同一套板端控制接口，自动启动固定底座、准备并派发一趟 `uav_manual_fixed`。无需打开网页或输入后续指令。**执行前须确认无人机着地上锁、CH6 低位、绞盘和系留线周围净空。底座检查通过后就会自动收线。**

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -B tools/warehouse_monitor/manual_fixed.py"
```

1. 等终端显示「固定系留手飞已就绪，绞盘 AUTO」。核对飞控定位状态，拨高 CH6 录包。解锁、起降均由飞手控制。
2. 着地上锁、拨低 CH6 并等关包后，按一次 **Ctrl+C**。终端自动结束本趟并停用底座。板端核对着地上锁、绞盘 OFF、写零和关包，等出现「已关闭底座」再断电。

SSH 断开时板端会话仍可运行。脚本名后加 `--status` 只查状态。若原会话仍在运行，可重新执行启动命令接回该趟。**底座已停止时，再执行启动命令会开始新一趟。** 不接管网页另行启动的底座或任务。

### 双走廊终端

D05S2C3 1.2.8 和 D05S2C3T 1.2.9 均有实飞记录。D05S2C3T 启用逐点拍照的实飞中已核对 56/56 张照片。D05、D06 的标准版 1.2.7 仅按新图同步发行摘要，沿用各自 1.2.1 的站位与航点，换图重签后尚未实飞。

四份终端任务均绑定[双走廊 B-clear 深端局部补洞版](../orange_task/README.md#双走廊深端局部补洞版)。车图只封中排货架深端的 39 格，保留原图其余像素。D05、D05S2C3、D05S2C3T 和 D06 从第一廊原起始区独立启动。操作员先在 M65 选择双走廊，核对实际位置和朝向，确认停车、飞机着地上锁、POSCTL、CH6 低位、监护及绳路净空。**以下为正式启动命令，底座通过检查会自动收线，开包确认后会自动发车。** 每次只选一条，示例使用已配置的板端 SSH 别名。仅核对路线时，在引号内的任务名后加 `--preview`，隔离模拟加 `--simulate`。

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05S2C3"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05S2C3T"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D06"
```

- D05 为第一廊端墙换排，8 站 56 点，名义载机进站 1.76 m。低位换排时右转、直行约 0.714 m，再右转。D06 从第一廊右排经出口跨至第二廊左排，10 站 58 点，含 K-A、K-B 两个过渡点，跨廊联合图 Z 为 1.20 m，K-A 至 K-B 约 4.64 m。四份任务均采用 V4，车机共用 XY，正拍光心距架面 1.000 m。
- **开包确认后会自动发车**。D06 载机进站约 25 m，直线速度上限 0.60 m/s，加速度上限 0.30 m/s²，转向前视时间 0.50 s。实车制动和跟踪须现场验证。仅第一条三姿态进站指令使用专用车档。停车后恢复标准参数，所有空中随车段均使用普通两姿态车令，车速上限 0.30 m/s。四份任务均初悬 3 秒，默认不拍照，不扫码。D05S2C3T 及下文独立虚拟墙候选版可按趟开启逐点拍照。除 [D05S2C3T 的中间点](#d05s2c3t-分段计时实验)外，每点悬停 1 秒。
- 底座检查通过会自动收线。按当前有效提示拨高 CH6，首站停稳且绞盘 AUTO 已确认后，仅在终端实时提示有效时人工解锁。空中异常由飞手切回 POSCTL 接管。断线先用 `--status` 确认原趟，再用 `--attach` 接回，不重发。确认停车、着地上锁、绞盘 OFF 和写零，按提示拨低 CH6 关包，看到“底座继续运行”后按一次 Ctrl+C，等待关闭回执。
- 部署时须核对相应终端版和配套发行摘要，D05、D06 为 1.2.7，D05S2C3 为 1.2.8，D05S2C3T 为 1.2.9。任务文件按任务名安装至 `~/.config/orange-task/terminal/`，如 `D05.orangetask`，信任同目录上层的发布公钥。发行摘要见 [aisle.py](../orange_task/aisle.py)。上线时同步车桥、M65 车控和规划器。启动复核原 ID 绑定、车端三件套、Cartographer 参数及发布的整幅栅格，不自动切图。D06 要求受管车端独立进程和匹配的档位回执。静态预检及隔离模拟不替代现场定位、制动和净空验收。

### D05S2C3 车机提速实验

[实验件 1.2.8](../orange_task/README.md#双走廊终端任务版本) 与 D05 1.2.7 共用 8 站 56 点。完整保留每站首点、1 秒到位确认、逐点 1 秒悬停、起降、绕线器与障碍停车逻辑。仅站内 24 上、24 下使用 S2，EGO 的 Z 轴速度和加速度上限约 0.433 m/s、0.433 m/s²。普通段恢复标准参数。水平随动上限为 0.675 m/s、0.60 m/s²。

车端独占进程 `d05c3` 保留两步进站和端墙三步换面，11 条双姿态车令仍走 `/ugv/mn_roof_path`。8 段直行上限 0.45 m/s、0.45 m/s²，原地转向保持 0.60 rad/s。每段核对 `/ugv/mn_pace_state` 的实际档位、门限摘要、时效和车令号，仍需原同号到站回执与连续停稳。

上线时同步编译板端 EGO、更新车桥服务和任务工具、安装 M65 控制器，将 `D05S2C3.orangetask` 放入现有终端任务目录。先做以下无动作检查。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3 --preview
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3 --simulate
```

实车制动、停车偏差、障碍停车和绳路需另行现场验证。正式入口为 `--aisle D05S2C3`，会启动底座并在开包确认后自动发车。监护加减速随动、下降松绳及上升拉拽，异常按原流程停止和接管。回退须等停车、着地上锁、绞盘关闭、底座和实验车端进程退出后，下一趟选 `--aisle D05`。不在运行中切档。

### D05S2C3T 分段计时实验

[1.2.9 终端任务](../orange_task/README.md#双走廊终端任务版本) 沿用 1.2.8 的速度、航点、车顶随动路径、实测连接段净空和绕线器参数。先在板端用以下两个无动作入口检查。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3T --preview
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3T --simulate
```

- 仅 40 个站内中间点使用 `/uav/row_timed_goal`。连续合格定位可从轨迹尾段累计，完整轨迹和结束后新帧仍为必需。每列首末点额外悬停 1 秒，中间点 0.5 秒。下降时未收到本点新的 LOW 和零 duty 就补至 1 秒，异常照常中止。命令回读无法证明绳索张力。
- 车端独占档 `d05c3t` 核对实际停稳参数。地面两步进站保留原等待。9 个空中车段用车端停稳确认和对应车令的正式回执，到站后新车姿、轮速和站位合格才继续。车姿越界时暂停派发，连续三帧超限中止，已开始下一点时仍监护。
- 6 次普通换列可复用列末稳定证据，退出随动后制动并核对租约、车令和下一点航向。短段按距离微调，大偏差保留 EGO。端墙三步逐段复核。复盘查看 `/uav/pace_status`、`/ugv/mn_pace_state`、`POINT_DONE.winch_extended` 和 `STATION.departure_reused`。
- 正式入口 `--aisle D05S2C3T` 会启动底座，开包确认后自动发车。须先核查现场制动、定位、飞行和绳路净空，保持人工解锁和接管。停车、着地上锁、绞盘关闭、原会话及车端进程退出后，下一趟可选 `--aisle D05S2C3` 或 `--aisle D05` 回退。

#### D05S2C3T 可选逐点拍照

仅限签名终端任务 D05S2C3T 和 D05S2C3TV。原命令默认关闭拍照，使用 `--attach` 接回时沿用本趟选择。桌面网关和旧网页 20 点拍照入口保持原行为。

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05S2C3T --photos --preview"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05S2C3T --photos --simulate"
```

预览只验签并检查地图。模拟使用虚拟相机和临时目录，逐张解码核对 56 张 PNG，退出后清理。现场使用下面的入口，**CH6 开包并通过拍照自检后自动发车**。

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --aisle D05S2C3T --photos"
```

- 准备时检查相机、共享内存和可写目录。开包后用本趟最短的 0.5 秒窗口重新取帧并复核保存条件。自检图不保存，失败时不发车，按终端提示关包收尾。
- 准备阶段确认采集或写盘进程退出时，直接禁止发车并收尾。请从本趟 `modules.log` 的第一条异常查起。采集和写盘进程各自阻塞等待请求，飞行端始终非阻塞发送。地面回归覆盖了 ROS 订阅改变默认套接字超时后，后台进程在两次请求间空闲等待的情况。
- 到位时按原窗口取第一张有效灰度新帧，分辨率 4224×3136。不等待保存，不补拍，不扫码。下降收线保护补停时仍只拍一次。相机使用映射到 ROS 时间的采集 PTS，不能据此推断曝光时刻。
- 原图占用 8 个共享槽，约 101 MiB，驱动、传输和编码开销另计。满槽或失流记缺拍。每张编码后检查写入后可用容量，低于 `photos.min_free_bytes`（2 GiB）、空间读取失败或写盘异常时停止新增照片，飞行流程继续。预留检查无法限制其他进程的并发写入。
- 终端与 `--status` 显示进度。接管后停止新请求，已交给保存进程的图像继续落盘。确认停车、着地上锁、绞盘 OFF 和写零、CH6 关包、照片保存结果再断电。
- 板端本趟目录的 `photos/001_点位名.png` 等文件和 `photos/manifest.json` 按点对应。`stamp_ns` 与 `received_ns` 分别为帧时间与接收时间，`actual` 来自悬停末尾的 `POINT_DONE`。中途接管时可能没有末位姿。核对 `missed`、`write_failed`、`not_reached` 和 `error`。没有把原图写进 bag，也没有变更一键归档范围。
- 地面更新须同时安装相机驱动、任务端和全局门限，编译 `ov13855_cam`、`orange_gates`，重载车桥及使用门限的进程。实机无动作验证见[独立相机与预览检查](../../docker/noetic-build/test_mn_photo_ground.py)。

### D05S2C3TV 固定窗口增量与虚拟墙实验

结构墙版 1.2.11 使用 D05S2C3T 1.2.9 的全部 8 站、56 点、悬停时间、档位和逐点拍照流程。两份任务各自独立验签，原命令继续选择柱状膨胀。新任务单独选择双廊虚拟墙和固定窗口增量膨胀。保留原定位地图、实时点云和小车补洞图。地面车轨必须同时通过原栅格和墙体检查。

在已安装候选件的隔离目录内可做以下验证。两个入口均不启动设备。

```bash
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3TV --photos --preview
python3 -B tools/warehouse_monitor/mn_four.py --aisle D05S2C3TV --photos --simulate
```

板端另用隔离 Master 关闭控制输出，确认地图管理和 EGO 虚拟墙指纹均匹配，增量已启用且为 85 层，未加载旧空中先验，滚动和并发均关闭。核对真实相机、录包、重定位结果、车机位置及绳路净空后再决定是否实飞。正式入口会自动收线，开包后可自动发车。飞手保持人工解锁和接管。中止或断线勿重发。切回原版须先完成原趟收尾，核实车停稳、着地上锁、绞盘关闭和底座退出，重启后核对原先验与柱状回读。飞后检查[按趟参数表](#巡检参数表与对比)及照片原件。

### 点云先验分阶段与整面巡检

在仓库根目录使用 [SSH 调试入口](../../README.md#当前调试入口)。14 号继续使用结构墙。15、16 号为 D05 固定增量和串行滑窗增量，开启逐点拍照。17 号仅保留离线对照，16 号验收通过后按 18、19 号顺序推进。`./patrol D05` 默认预检 15 号。原计时版通过 `--ego column` 选择，旧虚拟墙固定增量版通过 `--ego virtual` 选择。18、19 号各自独立验签，禁止添加拍照或提速覆盖参数，记录分段计时和实际模式。仅在地面确认任务、车图、定位、飞手监护和净空后，按现场单逐趟决定是否实飞。

| 仅预检 | 原车图和启动区 | 预期点序 | 降落策略 |
|---|---|---|---|
| `./patrol S203 --stage 18` | 双廊 B-clear、15/16 号起点，车头朝 K | 右排 D1R-B11-C01 至 D1R-B01-C03，203 点，末站六段回降 | `standard` |
| `./patrol D07 --stage 19` | 双廊补洞图、K 点 | 左排 203 点后低位换面，右排 203 点，第 175、406 点各有六段回降 | `standard` |

两条整面路线都须确认地图管理和 EGO 加载同一份任务点云先验，未混用结构墙，启用增量、滚动窗口 16 × 16 m，并发配置与实际回读均为关闭。18、19 号均为 85 层，使用不同的起点和重定位区。小车必须通过车图占用和未知格检查。随动期间没有独立的空中实时点云轨迹检查，二维激光无法确认全部高度。飞前现场复核临时障碍、顶部、货物和绳路，清障后禁止自动续走。

### MN 右排终端单趟实飞

右排载机任务的激光确认帧数保存在 `stationPolicy.obstacle_frames`。每段发车、转向、车旁及前方路径统一连续命中 3 帧才停车取消，前两帧不刹车。准备和派发均核对 M65 回执，见[车桥接口](../../src/drivers/ugv_bridge/README.md#右排载机行车)。请同时更新板端车桥与 M65 控制器。主包记录专用车轨和连续命中计数，未记录原始激光。

右排任务将站位策略写入任务版本和 `flight_*.json` 的 `stationPolicy`。所有首末站及旧 8、20、28 点中间站为 5 cm，15、40、42、56、70、203 点中间站为 8 cm。XY 和 3° 航向各自连续 3 帧超限才中止。空中中止后底座继续监护绞盘，核实停车与悬停并由飞手接管。界面区分 AUTO、定位保护、写出失败与 OFF。反馈过期时现场核实，严禁另一入口同时控线。更新时需在地面同步桌面、底座、任务及全局门限，重新加载后核对版本。

Windows PowerShell 和 CMD 使用 OpenSSH。以下命令中的 `orange` 是板端 SSH 别名，也可换为 `-p 端口 用户名@板端地址`。**实飞前确认小车停稳、无人机着地上锁、POSCTL 和 CH6 低位。实测车位至 S29 的转向范围、全程航线、车顶及绳路均需净空，安排现场急停监护。** 一次只执行一行，勿同时从网页操作。

```powershell
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 8"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 20"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 28"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 40"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 70"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --points 56"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --points 15 --level-ev"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --points 42 --level-ev"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --site mn_four_level --points 203 --level-ev"
```

[终端入口](mn_four.py) 默认使用 `mn_four` 的车载底座。8 点和 28 点在 S26 返顶，20 点和 70 点在 S20 返顶，40 点在 S10 返顶。56 点仅使用调平场地 `mn_four_level`，在 S02 返顶。15 点在 S21 第 07 行返顶，42 点在 S03 第 03 行返顶。203 点在 S01 低位返顶。15、42、56、70、203 点仅限终端，网页不列出这些任务，也不接受其准备或派发请求。右排终端任务均不拍照、不扫码，标准档每点悬停 1 秒。20 点准备和派发均携带 `capturePhotos=false`，不启动相机或缓存照片。网页独立派发 20 点时默认拍照。详见[飞行范围与接管](../uav/README.md#mn-右排四站、十站与二十站运动验证)。

1. 命令自动核对车图、楼层和车桥代次，不自动切图。检查通过后绞盘自动收线，随后准备、派发并预紧。保持上锁、CH6 低位，等开包提示再拨高 CH6。**本趟开包确认后小车会在无人机解锁前自动转向并驶向 S29。**
2. S29 停稳后保持 CH6 高位，只在终端当前显示「实时有效」并确认现场状态时于 POSCTL 人工解锁。倒计时 3 秒后起飞。提示过期、断线或画面冻结时保持上锁。
3. 返顶后确认着地上锁、停车、绞盘 OFF 与写零，拨低 CH6 关包。出现「底座继续运行」后按一次 **Ctrl+C**，等「已关闭底座」再断电。提前按键会阻止尚未派发的任务继续推进，已有任务仅在板端确认着地上锁后才取消。空中或状态不明时按键无取消作用，需按既有飞手接管流程处理。
4. SSH 断开不会停止已派发的任务。先用 `--status` 查状态，再用 [`--attach` 接回原趟](#mn-局域网启动与断线接回)。**底座已停止时重跑点数命令会开始新的一趟。** 状态未知时核对现场，禁止重复派发。

只读查询和隔离模拟可使用以下命令。模拟时可将 8 改为 20、28、40 或 70，56 点需同时指定 `--site mn_four_level`，15、42、203 点需同时指定 `--site mn_four_level --level-ev`。保持 `--simulate`，等模拟结束提示后按 Ctrl+C。模拟使用临时目录和模拟硬件，不访问真实控制接口。

```powershell
ssh orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --status"
ssh -t orange "cd ~/catkin_ws && python3 -uB tools/warehouse_monitor/mn_four.py --points 8 --simulate"
```

### MN 走廊点1驻车手飞

先将 M65 停在「地图2」的「点1」，无人机放在车上，保持着陆上锁、CH6 低位，确认绞盘和系留线周围净空。网页选择「MN 走廊 · 点1驻车」和「车载系留」，使用「车载系留手飞」。**底座检查通过后绞盘即进入 AUTO**，靠近时自动收线，拉远时释放收线力。主站受管车载底座不开放行车控制，任务不派发归位、导航或扫码。独立遥控端仍需现场避免操作。

也可从开发机单独启动终端手飞，和网页底座二选一。命令只核对车图，不自动切换。

```bash
ssh -t orange 'cd ~/catkin_ws && bash tools/uav/missions/manual_ugv.sh --site mn_point1'
```

核对终端显示的车机端点、重定位成功和车载自动收线提示。CH6 拨高录包，结束时确认着陆上锁、停车，拨低 CH6 等待关包，终端模式按 Ctrl+C 退出。已有 `hand_ugv` 会话时命令只接回原会话，须核对场地。

### 配置与接口

[场地 YAML](../../config/sites) 绑定机图、重定位配置、车图和楼层、标定、独立栅格及路线。`tasks.json` 登记机图的显示缓存 key 和 PCD 指纹。更换地图后重新核验标定与车轨。仅同步点云不会自动创建可派发场地。构建桌面包时按场地引用收集公开的 `config/routes/` 和重定位参数文件，地图与本机配置独立保存。

- `GET /api/sites` 列出场地、缓存、配对、任务及配置错误。`GET /tasks?siteId=indoor_fly` 读取指定目录，省略查询参数读取默认场地。
- `GET /api/stack` 返回运行场地、会话、期望与实际机图、车图、楼层、车桥连接代次和切图状态。地图身份匹配后仍须等待联合定位和底座就绪。
- 车载 `POST /api/stack/up` 携带 `siteId`、`siteSignature`、`siteRevision`、`observedMap`（`mapId`、`floorId`、`generation`）及显式布尔值 `switchMap`。切图目标仅取板端场地配置。准备和派发都复核当前会话和路线版本。
- 桌面和板端使用 `orange-console-3`。先在地面结束旧会话，再成套发布并刷新页面。遇到版本不一致先核对两端，回退时恢复同版本的桌面包和板端检出。

## 底座与任务双栏控制台

在任意页面顶栏点击「底座与任务」，或直接打开 [http://127.0.0.1:8765/stack](http://127.0.0.1:8765/stack)。桌面上左栏控制底座，右栏派发任务。小屏或矮窗通过「底座」「任务」「终端」切换。

车载底座依赖板端 [常驻 UGV 车桥](../../src/drivers/ugv_bridge/README.md)。网页提供固定系留手飞、车载系留手飞、test7、点 1 自动跟随和四站测试。旧链接、旧任务 ID、旧控制器选项和旧表单参数不能派发。刷新后按板端会话和趟次 ID 恢复状态，SSH 断开后只查询回执。

「底座操作终端」在启动时逐步显示正在等待的反馈和已通过的检查。启动完成后显示模块状态变化、CH6 开关包、告警和错误，正常的雷达探测、状态推送与周期汇总留在原始日志。重复告警按 `warnings.print_interval_s` 汇总。终端保留本次底座最近 100 条事件，停止后仍可回看，下次启动重新开始。「清空」仅影响当前页面。板端原始日志位于 `~/.cache/warehouse-monitor/uav/<去掉连字符的 boot_id>/base.log`，同一次开机下次启动底座前如需保留请先另存。启动进度只供查看，任务和手动操作仍需各自的就绪检查。

1. 选择固定或车载底座。确认后启动定位、CH6 录包器和对应锚点的绞盘。车载底座还管理 UGV、车桥及室内重定位。**检查通过后会自动收线**，准备期间请保持着地上锁和现场净空。
2. 选择任务，点「准备本趟」。自动任务加载本趟 UAV、EGO 和先验栅格，test7 同时准备相机。手飞保持人工控制。准备期间 CH6 保持低位，等网页回读录包目录和任务状态。
3. 复核路线和只读参数，再确认派发。**test7 每次正式派发会先预紧，归零静置后等待 CH6 开包，再载机归位 P1，在人工解锁前动车**。须有人监护急停。小车遇障停车后可能自行恢复行驶。test7 预紧期间保持 CH6 低位，等待开包提示，保持上锁，拨高 CH6 后主包一经确认小车即自动归位 P1。归位后保持 CH6 高位，等待人工解锁提示。自动任务在 POSCTL 人工解锁后倒计时 3 s。
4. 着地上锁后拨低 CH6，手飞点「结束本趟」。核对停车、关包和绞盘 OFF 写零。自动任务释放本趟 UAV、EGO、相机、DLL，保留基础定位、车桥和录包器。停用底座只回收本次启动的程序。取消后若状态未知，请现场确认停车及飞手接管，保持定位运行。

| 任务 | 车机行为 |
|---|---|
| test7 | 起飞 0.70 m，两站扫码、随车转场、P2 精准返顶 |
| 右排测试 | `/stack?siteId=mn_four`，默认 8 点离地 1.33 / 2.09 m，28 点离地 1.33–5.89 m。选择「右排低空 20 点」可预览 S29 至 S20 的 9 次换列，离地 1.33 / 2.09 m，随车共 9.18 m。低空 40 点从 S29 至 S10，19 段共 19.38 m，自动降落仅允许快速和深度兜底下压，需飞手监护。切换任务同步更新预览和换列高度。每点悬停 1 秒，均不扫码。仅低空 20 点各取一张全分辨率灰度图，缺拍继续。着地上锁并关包后查看已保存张数，再断电。照片及清单仅保存在本趟板端 `photos/` 目录。开包后自动发车，遇障取消，不自动续走 |
| 点 1 自动 | `/stack?siteId=mn_follow`，点 1 起飞后单段直行 2 m |

任务接口依次为 `/task/prepare` 和 `/task/submit`，两次携带同一请求 ID、底座会话、地图和任务版本。板端控制入口为 `console_rpc.py`，仅显式启动时创建 `warehouse-uav` 会话。与终端共用启动逻辑及占用锁。终端独立运行的任务可以监看，网页不能接管。

网页通过 `/recorder/set_session` 切至本趟目录 `~/test_data/nav_test/<时间>_<任务>_<请求短码>`。使用 `uav_mn_four`、`uav_mn_four_28`、`uav_mn_four_20`、`uav_mn_four_40`、`uav_mn_follow`、`uav_test7`、`uav_manual_fixed` 和 `uav_manual_ugv` 前缀。任务文件记录地图、阶段、路线及扫码会话。没有独立车包时只展示机包。终端任务同样按任务 ID 命名，15、42、56、70、203 点分别使用 `uav_mn_four_15`、`uav_mn_four_42`、`uav_mn_four_56`、`uav_mn_four_70`、`uav_mn_four_203`。

## 空地系留联合视图

- **同图显示**。从显示地图中选择新室内、旧室内、室外或联合图。网页从本机缓存加载点云，只叠加匹配所选地图版本且定位有效的无人机位姿、飞迹、实时点云与 EGO 路径。双焦视角框选两台设备，室内外/结构图层和车点位可独立开关。
- **地图对齐**。车载运行时只采用当前会话中核验的板端 TF 和地图状态。浏览时按机图版本、车图、楼层及场地签名匹配仓库标定，避免相同地图对覆盖其他场地的外参。本机校准仅用于辅助显示。车图或无人机图缺少匹配标定时，面板仍显示车图原生坐标，小车操作继续可用。带地图 ID 的车桥状态需要新版车桥进程。
- **同位校准**。在现场将飞机放到车上已测量的位置，确认两路定位有效。在 **坐标对齐设置** 填写飞机相对车体基准的前、左、上距离及相对航向，点 **机车同位校准并保存** 即完成反解和写入。手填外参时点 **保存本地校准**。XY 为米，Z 向上，航向为度。默认车体基准高 0.20 m，飞机同位参考偏移为前 0、左 0、上 0.35 m。出线点和挂线点采用各自机体系偏移，界面初值需按安装位置实测。**恢复默认** 仅删除当前地图对的本地记录。校准保存于缓存目录的 `tether_alignment.json`，只影响显示。
- **收放与 DUTY**。车载端点来自 `/winch/endpoints`，固定锚点只显示距离。档位、最近 TCP 写出和距离分别取 `/winch/state`、`/winch/duty` 和 `/winch/distance`。写出值 −1 显示失败，设备没有物理执行反馈。
- **手动控线**。主站通过板端 `/winch/mode` 和 `/winch/manual_duty` 控制。空闲、着地上锁、停车确认后先点「切至 OFF」，核对写零再按住输出。松手、失焦或切页后保持 OFF，需要明确恢复 AUTO。独立 8080 使用自己的 TCP 直连，不能与主站同时控线。
- **行车操作**。点选目标或已存点位，用 `/get_plan_movebase` 预览并核对路径，通过 `/ugv/path` 发送。车端须已有 UGV 运行。主站停车发送 `/ugv/stop` 并保留厂商停车，送出后仍需核对实测车速。联飞占用时只允许停车。独立 8080 仍使用自身协议。
- **配置**。主站从 `--ugv-ws`（可重复、可逗号分隔）、进程环境 `UGV_ROSBRIDGE_URLS` 或 `UGV_ROSBRIDGE_URL`、小车私有 `config.local.js` 读取候选地址。没有候选时使用进程环境 `UGV_HOST`、仓库私有 `.env` 的 `UGV_ROSBRIDGE_URL` 或默认 mDNS 主机。主站 `?ws=` 仅允许选择已配置地址。三条主站路由都只向浏览器开放这些 WebSocket 来源。
- **验证**。在本目录执行 `python3 -B -m unittest test_sites test_console_session test_console_http test_tether_console test_scan_records test_archive_service` 和 `node --test --test-concurrency=1 test_*.cjs test_*.mjs`。ROS 回环仅在隔离的 Noetic 环境中执行。模拟测试不覆盖真实设备动作。
