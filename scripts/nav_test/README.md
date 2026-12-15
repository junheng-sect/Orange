# 导航实飞测试

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

## 监护测试与共用起降

运行门限见 [config/thresholds.yaml](../../config/thresholds.yaml)。测试前在地面完成配置更新并重载相关底座，核对网关、任务及 car_motion 的 `error_policy_version=4` 和 `thresholds_sha256`。具体路线、设备标定、地图和硬件协议仍在原配置中。配置只在启动时加载。旧记录保存历史版本的判据。

`tether_test2` 至 `tether_test7` 和两个车顶 SDK 示例共用 [drone_flight_skills](../../src/navigation/drone_flight_skills/README.md)。重新对准只重做降落段，保留本趟停车状态。原地起降和室内外普通慢降不执行车顶复飞，独立 `AUTO.LAND` 仍由飞控完成。

默认对准要求水平误差 ≤5 cm 并连续停稳 1 s。记录首次慢降实测位置及航向。已确认位置下降后偏心超过 8 cm，先复核车辆、网关会话和双路高度，再请求暂停。高度必须均高于车顶 20 cm，收到同一会话新鲜的 `PAUSED` 并停稳后才允许规划回位。返回段必须整段通过净空检查。复核首次位置、实时靶心、航向、速度和锚定结果后再次下降。最多重试三次，共四次下降。最后一次偏心也先尝试暂停，允许悬停时等待接管。低高度、下压、触地、暂停未确认或接管后禁止自动复飞。

V4 任务结束后可在 `flight_*.json` 中查看 `fault_summary` 和 `state_events`，分别核对故障告警、人工接管和实际重试。精度偏差在飞后根据采样分析。编号及触发条件见[错误码与告警速查](../../doc/错误码与告警速查.md)。

WARN 不等于动作成功。缺少动作依据时等待可用输入，重新验证后再推进。0718 小车障碍停等与到站严格区分，0703 表示车端制动净距为负，不能据此授权降落。人工接管后不自动抢回控制权。

### 系留 test7 双车位精扫

在 `/stack?task=tether_test7` 选择带相机的 `tether_scan_base`。需要包含 test7 的网关和车端节点。旧底座升级后须重新启动相应模块。CLI 沿用 test6 的入口形式。先在仓库根目录离线核对，以下两条命令都不会连接设备。

```bash
./scripts/nav_tether_test7.sh --dry-run
./scripts/nav_tether_test7.sh --dry-run --car-only
```

| M65 工位 | X (m) | Y (m) | 车头方向 | 无人机动作 |
|---|---:|---:|---:|---|
| P1 左站 | 1.3204 | 0.6447 | 179.19° | 起飞、左下、左上、回车顶上方 |
| P2 右站 | 0.4205 | 0.6574 | 179.19° | 右上、右下、返回本车位降落 |

车位固定在 10.21 车图，绑定栅格、车机标定与飞行地图指纹。`src/navigation/car_motion/config/tether_test7.json` 的 `shelf_edge_xy` 是历史点云估计的连续横梁前沿，车中心到这条线的垂距为 1.00 m。现场须复核前沿和低位突出物、载机归位路径、整条系留线及急停条件。若有出入，停止本次验收，重新标定并更新路线版本。禁止按当前车姿临时平移路线。

**准备控制器。** 原厂导航负责归位 P1，OrangePNC 只跟踪 P1 → P2。控制器与 test6 共用同一车图和程序，`pnc.supported_track_ids` 列出支持的路线。仅在上一趟停车锚点与租约都已释放、底座未重启且模式一致时复用已准备的进程。每趟重新核对路线、模式及车图，生成新租约和路径会话。在底座控制区选择 OrangePNC 后点击「启动底座」。变更模式用「切换控制器」，在停稳后先释放再准备。准备不会发车，派发不会自动准备。

**以下入口会实际动车。** 经现场确认后先移开无人机和系留线，在底座区选择 OrangePNC、空车、激光＋下深度并准备。经单独授权后用 `./scripts/nav_tether_test7.sh --car-only` 验证空车自动归位和 P1 → P2 停车。每条命令只跑一趟，分别核对三趟 `car_track.json` 的起终点误差。再做载机上锁归位检查。失联不能保证车辆自行停止。

**载机。** 着地上锁、小车停稳后选择「载机 · 激光＋下深度」（默认 `lower`）或「载机 · 监护纯激光」（`laser`）。后者允许 M65 无深度相机，须人工核对全高度净空、系留线及急停监护。下深度缺帧时不会自动降级。两种模式均须在归位前完成无人机扫码会话、相机与服务检查。通过后相机或服务断流、解码失败、录包或保存异常只记录并继续固定航线。网页派发绑定 `pncMode`，CLI 可用 `--pnc-mode laser` 或 `--pnc-mode lower` 核对已准备的模式，省略时采用本趟归位预检确认的载机模式。

正式任务通过网页派发，或在同一底座上执行 `./scripts/nav_tether_test7.sh`，两者只选一个。允许 `--scan-save-frames off|failed|all`，默认关闭。飞机和车头同向，保持着地上锁和 POSCTL，确认后小车可能立即归位。初始位置决定是否执行原厂归位。两站确认有效报到和连续停稳 2 s 后，记录标称位置、航向误差和剩余路径，超过 5 cm、5° 也直接推进，不补位。原厂提前报到筛选和转场运行走廊 10 cm、30° 保护独立生效。只在本趟网页就绪时人工解锁，通道 6 录包可选。解锁 3 s 后升至车顶上方 0.70 m，再悬停 3 s。

- 两站停车时由 EGO 飞往固定观察点。地图下排 Z=0.95 m、上排 Z=1.35 m，朝货架 −89.5°，每点观察 3 s。沿用 test4 全视野标签规划及 0.80 m 光心停距。按家族和 ID 全程去重，普通失败在原地取新帧补一次。空观察点也记录到访。任务完成与成功读码数分别统计。
- 左上精扫后退出读码位，回实测车顶上方。地面预览票不能发车。重新核验直线和实时空中栅格、确认网关随动指令流并对准后，按 31 个点直行 0.900 m，速度字段 0.15 m/s、0.40 rad/s。50 Hz `shaped-pva` 按实测车顶移动，机头朝架，地图高度维持 1.35 m。转场期间保留车体横偏、切向误差、车顶水平跟随误差、机头朝向与高度偏差的采样，飞后在 Bag Review 分析精度。这些精度偏差不单独触发运行期告警。净空和限高仍实时检查。
- 仅在正式转场发送一次 `/orange_pnc/path`，收到完整回显后才应答心跳。可恢复的 `HELD` 保留随动、监视与租约。现场确认清障后由操作员显式请求 `/car_motion/resume_path`，服务仍核对当前会话、停稳和净空。明确拒绝或请求结果不明时等待人工处置，禁止自动重发、厂家补位或自动下降。
- P2 确认本段实际运动、路径回显、同会话到达和停稳后，固定本趟实测车姿。此后偏移超过 30 mm 或 3° 即失去停稳及下降许可。退出随动后重新交给 EGO。右下完成后等高回 P2 车顶、恢复起飞相对航向，锚定停稳 1 s 后以 0.10 m/s 慢降。偏移重试也使用 P2 的首次下降位置。着地上锁并确认 POSCTL 后释放停车占用，不返回 P1。

板端地面装参使用 `/drone_nav/configure_scan_run`，复用 `ConfigureRun`。同一趟只允许一次随动。车端 `PrepareMotion` 增加 `scan_start`、`scan_transfer`、`scan_release`，执行仍走 `/car_motion/execute_prepared`。通道 6 录入 `/tether_test7/status`，趟次目录保存 `flight_*.json`、`goal_*.json` 和 `barcode/`。每个标签的 `attempts` 保存各次解码结果。联飞查 `m65.legs[0]`，空车查 `car_track.json` 的转场阶段。结束后确认飞控着地上锁、车辆停稳，需要关闭底座或切换模式时由底座操作释放 OrangePNC。

离线验收用 `test_tether_scan_sync.py` 和 `test_tether_scan_retry.py` 覆盖完整模拟任务与补扫。在空的回环私有 ROS Master 上运行 `scripts/nav_test/tests/integration_tether_scan_sync.py`，分别设置 `FIXTURE_PNC_MODE=car_lower`、`car`、`laser`、`lower`，以模拟 M65、合成飞控状态和预览网关检查空车、转场、降落交接和遇障双停。此测试不验证实际飞行动力学、物理线缆或相机成像。

### 系留 test6 固定跑道随动

使用 `tether_test2_base`，网页选择 `tether_test6`。`src/navigation/car_motion/config/tether_test6.json` 采用 `tether_test6-grid-PQ-v2`，两段直线各 0.30 m，两端左转半径 0.40 m，全长约 3.113 m。以下使用 M65 原生车图坐标。

| 车图位置 | X (m) | Y (m) | 车头方向 | 动作 |
|---|---:|---:|---:|---|
| P | 1.149 | 0.712 | 35° | 归位、起飞、最终停车和降落 |
| B | 1.272 | 0.798 | 35° | 进入第一段半圆 |
| C | 0.813 | 1.454 | 215° | 出弯继续直行 |
| Q | 0.691 | 1.368 | 215° | 中途停车、复核、再出发 |
| D | 0.568 | 1.282 | 215° | 进入第二段半圆 |
| A | 1.027 | 0.626 | 35° | 出弯继续直行回 P |

**控制器准备。** 板端 car_motion 使用[同仓 OrangePNC](../../tools/orange_pnc/README.md) 的车端 Melodic 程序，安装包版本以 `car_motion.orange_path.VERSION` 为准。车端只读取站点配置的楼层、地图 ID 和栅格指纹。实际轨迹来自板端 v2。准备时核对已安装程序和站点文件的 SHA-256，任何不符都需先在地面处理。安装和准备分离，页面不会安装或重编程序。会话凭证仅由板端保管，禁止在任务中重启 car_motion 或切换模式。

**空车验收。** 先用 `./scripts/nav_tether_test6.sh --dry-run --car-only` 离线核对。实测前移开无人机和拖缆，现场确认全高度净空、急停人员及独占控制。在底座区选择 OrangePNC、空车、激光＋下深度，点击「启动底座」。可显式选「监护纯激光」。纯激光不能排除高处障碍。经单独授权后在板端执行 `./scripts/nav_tether_test6.sh --car-only`，每次一圈。逐趟核对三次 `car_track.json` 中的停车误差、路径偏差、角速度和激光距离。停车并结束任务后点击「释放」。空车结果不能替代载机和实飞验收。

**载机准备。** 先在地面单独核对上锁归位，再单独安排联飞。确认着地上锁、小车停稳，选择载机模式并点击「启动底座」或「切换控制器」。准备不发车，派发也不启动控制器。两种载机模式均要求有效定位、`/scan` 和控制权。旧路线版本、车图不符、虚拟墙未核验、其他控制源活动或不具备本趟许可时保持上锁。

- 「载机 · 激光＋下深度」为默认选项，要求 `/camera01_scan`，缺帧不自动降级。
- 「载机 · 监护纯激光」允许下深度初始未接入。下路一旦收到扫描，就须持续提供新鲜有效证据。下路全为正无穷时，只有通过[同帧点云复核](../../tools/orange_pnc/README.md#下深度相机与空扫描)才算有效。小车水平扫描不能覆盖全部高度，准备和派发前需核对全高度净空、系留线和现场急停监护。无人机与车端 07 类避障保护 及心跳监视保持有效。

网页请求用 `pncMode` 区分两种载机模式（`lower`、`laser`），控制器状态用 `pnc.mode` 标识，整圈报告用 `pnc_mode` 记录。空车模式 `car_lower` 和 `car` 不能作为载机准备。切换模式需在地面释放后重新准备。

**归位与起飞。** 无人机同向放在车顶，飞控 POSCTL 着地上锁，绞盘保持自动。确认派发后小车可能立即移动。到 P 的归位路径按厂家规划检查，载机高度额外检查静态先验、实时点云和机车相对位姿。到 P 的位置误差须在 5 cm 内、航向误差在 5° 内并连续停稳 2 s。通过本趟车图、地面激光和空中栅格预检后，网页才提示拨通道 6 录包和遥控器人工解锁。提示消失时保持上锁。

**随动和停车。** 解锁 3 s 后起飞至车顶上方 0.70 m，悬停 3 s，再次检查整圈后发车。仅 `track_lap` 下发两条 `/orange_pnc/path`，依次为 P→B→C→Q 和 Q→D→A→P，各 70 点，共用 Q（索引 69）。速度字段 0.15 m/s 和 0.40 rad/s。每段独立会话，完整路径回显后才回复递增心跳。确认本段跟踪、实际运动、到达、站点和静止证据。每站 5 cm、5° 内停稳 2 s，剩余路径不超过 5 cm。车端自行完成对向，失败禁止切换原厂补位。Q 站不降落，保持随动并在发出返程前复查净空。回 P 后飞机对准实测车顶落点，5 cm 内连续 1 s 后慢降。确认着地上锁和 POSCTL 后释放本趟停车锚点。

地面速度、初始航向差和车顶投影不合格分别记 0830、0831、0832（F01），继续采样，合格后继续同一趟。发车前对准超时记 0814/D27，继续等待连续对准。起飞条件未通过时撤销就绪，已忽略的解锁不能因后续净空恢复而生效。发车前复核不通过时保持悬停，净空恢复后重新核验路线。控制请求被拒或结果不明时保持监护，等待人工处置，不自动重发。具体判据及现场排查见[系留 test6 的阶段判读](../../doc/错误码与告警速查.md#系留-test6-的阶段判读)。空车和联飞记录都保存本趟门限快照与故障汇总。

沿用 PrepareMotion 服务和 GoTo 动作。`track_start`、`track_lap`、`track_release` 的 distance 均传整圈总长，归位实际路程另记。地面预检和正式发车使用同趟不同序号的租约。两个半圈共用一个 `track_lap` 动作和心跳，等待解锁期间继续监视停车、心跳与净空。机头随车转向，shaped-pva 航向指令限速 30°/s。小车标称到站精度保留飞后分析，飞机水平跟随与适用模式下的相对航向超限分别记录 0843、0844。路径进度复核、到站确认和实时净空检查仍生效。断链后不能假定 M65 已停车，重连仅补停，现场须保留急停条件。车身和机体检查不能证明整条系留线无障碍。

空车记录的 `stages` 和联飞记录的 `m65` 中，整圈报告的 `legs` 保存两段回显、终点复核、横偏峰值、角速度峰值、最近激光量程及车端制动间隙。通道 6 机包兼录 `/tether_test6/status`。默认录包进程首次记录 test6 时额外录 `/drone_nav/cloud`，成功封包且同时写入点云及随动指令后结束该次加录。重启录包进程后重新计次。自定义话题、专题和显式点云开关优先。

**停等与释放。** 车端 `HELD` 时保持停车，确认障碍已清除且仍处于本段、租约有效、现场人员同意后，才可由板端调用 `/car_motion/resume_path`（`std_srvs/Trigger`）请求恢复，车端还会独立复核。已确认的 ERROR、任务取消和车端故障不能通过该接口续跑。结束任务、释放停车锚点、确认停车后，在停止底座前点击「释放」。只允许退出与本次凭证、PID、启动时钟和可执行文件一致的进程。

### 系留 test5 车机同步前进

`test5` 附着 `tether_test2_base`，车顶起飞 0.70 m 后悬停 3 s。默认 `path` 模式通过 `/custom_path` 一次下发 31 个点组成的 1 m 直线，线速度字段为 0.15 m/s。`goal` 模式给 M65 一次 1 m 前方目标点，使用厂家导航速度。网页 `/stack?task=tether_test5` 可选择这两种模式。

```bash
./scripts/nav_tether_test5.sh --dry-run --car-mode path
./scripts/nav_tether_test5.sh --dry-run --car-mode goal
./scripts/nav_tether_test5.sh --dry-run --car-mode goal --follow-profile legacy-pva
```

摆车、放好飞机并退出走廊后，再派发本趟任务。test5 在地面预检时单独创建一张 EGO 净空栅格，读取底座核验过的先验及当前重定位，独立融合随后收到的同步点云和雷达里程计。使用仅实时栅格配置时从未知空间开始。解锁前和发起飞请求前都检查整条预定走廊，并检查巡航起点和前 0.20 m 的本趟观测。至少收到三帧有效点云，首段各采样点的膨胀包络内须有两个不同 XY 格列近期收到自由射线；近期窗口沿用底座的点云超时参数。全程沿用原有占用、未知空间和膨胀判定。随动预测与制动段查询同一张本趟栅格。

任务退出后，栅格进程等到飞控新鲜确认着地且上锁才关闭。下趟从独立栅格开始。共享规划器继续供其他任务使用，test5 的节点名记录在 flight JSON 的 `grid_namespace`，节点输出保存在任务目录的 `trip_grid.log`。

飞机端默认使用 `shaped-pva`。轮速用于在两帧车定位之间推算车顶，位置修正逐步生效；120 ms 参考速度响应生成连续的加速度前馈。前向净空检查同时采样参考运动和制动段。

`--follow-profile legacy-pva` 回到原有随动；`legacy-pv` 保留旧位置、速度参考并忽略三轴加速度前馈，仅用于对照。配置在本趟进入随动时由网关锁定，任务核对回显后才发车。更换 `SetRoofFollow` 服务版本后须构建 `drone_navigation` 并启动新版网关。

现场在底座就绪后移除 `--dry-run` 运行。车停止在起点且飞机已有经净空检查的随动输出后才发车。巡航时网关接收基于 `/car/pose` 和 `/car/twist` 的位置与速度参考，按飞控位置反馈对准车顶。巡航 XY 误差写入本趟 `flight_*.json`。车辆或空中走廊受阻、净空检查失效、定位超时或其他运行守卫触发时请求车停、飞机刹停。现场确认线缆扫掠区域。

M65 到 B 并连续停稳 2 s 后，飞机对准实际停车车顶。锚定后连续 1 s 保持水平误差 ≤5 cm 和速度 ≤0.10 m/s，再以 0.10 m/s 请求慢降。中止后由飞手接管。复盘时先查任务 JSON 的 `first_fault`、`gateway_first_follow_cancel` 和 `car_abort_stop`，再比对机包里的 `/car/twist`、`/drone_nav/roof_follow_command`、`/drone_nav/cancel` 和网关状态。

飞行记录中的 `landing_anchor` 保存每次成功锚定的 `drone_odom` XY、航向和应用偏差，`landing_attempts` 保存每次下降及偏差、暂停、回位信息。`/drone_nav/gateway_status` 回显 `hold_anchored` 和 `hold_anchor_offset_m`。使用新版需先构建 `drone_navigation` 生成 `PauseLanding` 和 `AnchorHold` 服务，再启动新版底座。

## test indoor 1：室内前进 1 m

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test_indoor1.sh --ev-mode odom
```

使用旧室内地图 `~/test_data/mapping/20261021_110311_indoor`、
`drone_relocalization/config/indoor.yaml` 和 `car_bridge/config/map_frame.yaml`。
飞机静置完成两个窗口的重定位确认，等“导航就绪”后，通道 6 开始录包，人工定点起飞并悬停。
低空测试可将导航 z 稳定在约 0.5～0.6 m（最低允许 0.40 m；此值不是测距离地高度）。
手动切入 OFFBOARD，原地保持 3 s 后冻结当前位置、高度与水平机头方向，再沿此方向前进 1 m。
保持高度与航向，到点稳定后记录 5 s 保持，随后继续悬停。

**每次重新切入 OFFBOARD 都从当时位置再次向前 1 m，不自动返回。**
启动时已在 OFFBOARD 不触发；倒计时内切出取消；飞行或取消期间的模式边沿不会意外触发下一轮。
接管、输入失效、重定位失效、TF 重置或 action 失败均终止本轮。
结束时切回定点、人工降落、上锁，再 Ctrl+C；SSH 断开后 `tmux attach -t nav` 恢复终端。

- 独立 `indoor_nav.yaml`：三维速度/加速度上限 0.5 m/s、0.5 m/s²；EGO 单轴上限约 0.289。
- 机体半包络 0.27/0.27/0.15 m，膨胀 0.4/0.3 m，`allow_unknown_above=false`。
  旧地图用于重定位；实时点云用于路径检查，整段直线和实际样条都要通过检查。
  未知、占据和范围外均拒绝，不因室内盲区而放宽检查。
- `drone_odom` 范围 `[-3,-3,0.1]～[3,3,2.5] m`，起点/终点距边界至少 0.30 m，
  即起点高度需在 0.40～2.20 m。低空下界单独下调，机体包络、碰撞和未知区域检查保持开启。
  多次前进接近边界时拒绝本轮目标；高度不是测距离地高度。
- 到点：位置误差 ≤0.15 m、速度 ≤0.1 m/s、航向误差 ≤5°，连续满足 1 s。
- 记录在 `~/test_data/nav_test/<时间>_test_indoor1/`：`test_indoor1_*.bag`、
  `goal_test_indoor1_*.json`、重定位结果与各节点日志。可用下文 `analyze_sequence.py` 分析 bag 和目标 JSON。

预览命令如下，导航不会向飞控发送设定值；仍需真实定位/重定位输入，按回车后需手持移动到点。
**室内预览沿用实飞包络**，不会套用旧室外预览的小膨胀。

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test_indoor1.sh --preview --ev-mode odom

# 独立 localhost Master + 合成观测，验证 EGO/任务层/执行器/预览网关，不连接常驻 Master
bash "$ORANGE_ROOT"/scripts/nav_test/tests/run_indoor1_isolated.sh
```

实现验证与实飞验收边界见 `INDOOR1_VALIDATION.md`。以上入口均需先结束其他导航测试。

## test indoor 2：固定机头的 0.5 m 方形

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test_indoor2.sh --ev-mode odom
```

沿用室内1的地图、两次重定位确认、低空配置、限速和包络。等“导航就绪”后通道 6 开始录包，
人工定点起飞悬停，手动切入 OFFBOARD，保持 3 s 后冻结本轮起点、高度和航向。
全程机头朝向不变，依次前 0.5 m、右 0.5 m、后 0.5 m、左 0.5 m 回起点。
**每个点稳定到达后再保持 2 s**，包括最后返回起点；一圈后继续悬停，切回定点再切 OFFBOARD 才重跑。
启动时已经 OFFBOARD 不触发，接管或故障立即终止本圈，不续飞剩余航段。

四个航点相对本轮起始机头方向一次算好（前为 x 正、左为 y 正）：
`(0.5,0)` → `(0.5,-0.5)` → `(0,-0.5)` → `(0,0)`。
出发前预检整圈起点和航点的边界余量，每段出发前检查当前位置到目标的整段直线，实际样条继续检查。
未知、占据或越界会拒绝本段；本测试不放宽室内未知区域或机体检查。

- 最低允许导航 z 仍为 0.40 m，低空测试可在导航 z 约 0.5～0.6 m 悬停；这是导航坐标，不是测距离地高度。
- 到点标准仍为位置误差 ≤0.15 m、速度 ≤0.1 m/s、航向误差 ≤5°，连续满足 1 s，然后再保持 2 s。
- 记录目录 `~/test_data/nav_test/<时间>_test_indoor2/`，bag 为 `test_indoor2_*.bag`，
  目标为 `goal_test_indoor2_*.json`，其中 `side_m=0.5`、`hold_s=2.0`；可用 `analyze_sequence.py` 分析。
- 室内1仍前进 1 m 并保持 5 s；旧室外 test2 仍为 1 m 方形、每点保持 5 s。

预览沿用相同室内包络，仍需手持/模拟状态按目标移动到点：

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test_indoor2.sh --preview --ev-mode odom

# 独立 localhost:11442，合成导航 z=0.50 m，不连接实机 Master 或发送飞控设定值
bash "$ORANGE_ROOT"/scripts/nav_test/tests/run_indoor2_isolated.sh
```

现场结束时人工切回定点、降落、上锁，再 Ctrl+C。验证记录见 `INDOOR2_VALIDATION.md`。


## 室内 test3_1 四点 AprilTag 识别

板端在同一个 Orange 检出中构建相机、视觉消息、定位和规划器。导航入口从该检出加载 `devel/setup.bash`。

从本仓库根目录运行以下命令可复现合成四点测试。脚本使用独立 ROS master 和预览网关，自行生成图像、标签、占据观测及里程计。默认加载脚本所在 Orange 检出的 `devel/setup.bash`，验证其他检出时可用 `INDOOR_ORANGE_SETUP` 指定已构建的 Orange 环境。

```bash
./scripts/nav_test/tests/run_indoor3_1_isolated.sh
```

默认结果存入 `~/test_data/nav_indoor3_1_validation/<时间>/`。四点产生四张 PNG，样例 CSV 为八行，覆盖 ID 0–5，另列 ID 7。故障和回归模式分别为 `dropout`、`stop`、`photo`，例如 `./scripts/nav_test/tests/run_indoor3_1_isolated.sh "$(mktemp -d)" --mode dropout`。

现场手持预览使用 `./scripts/nav_test_indoor3_1.sh --preview`，实飞入口为 `./scripts/nav_test_indoor3_1.sh`。两者都需要板端已归档的飞扫图 `20261114_101654_indoor_fly_raw_000001` 及匹配的 `prior_grid.bin`。任务复用 test3 的左下、左上、右上、右下四点，每点稳住 1 秒，采样 2 秒。任务目录中的 `apriltag_observations.csv` 按观察点和 ID 记录时间戳、帧数、同步位姿及照片。结束后右下悬停，飞手接管降落。

### 同架次双相机 test3_2

在板端运行 `"$ORANGE_ROOT"/scripts/nav_test_indoor3_2.sh`，手持预览加 `--preview`。沿用上述四点、原图拍照与每点 2 秒观察窗口。上方 OV13855 用 1280×960、15 Hz 检测，下方 OV9281 用 USB MJPEG 1280×800、30 Hz 和对应内参。两路均检测 tag36h11。

`apriltag_observations.csv` 每行对应一个点位、一台相机和一个 ID。按 `camera`、`waypoint`、`id` 对照，用 `seen_frames / window_frames` 比较各自的命中率。每点各保存一张原始灰度 PNG，包括零命中点。上相机示例为 `01_左下.png`（4224×3136），下相机为 `01_左下_ov9281.png`（1280×800）。以下相机在同窗内最接近上相机图像时间戳的一帧配对。`photo_file` 和 `photo_stamp_ns` 对应本行相机。JSON 的 `legs[].photos` 记录双方的文件、时间戳和坐标系，`photo_delta_ms` 为两个消息时间戳差的绝对值（毫秒）。任务 JSON 的 `legs[].observation.cameras` 也记录零命中点的帧数、ID 和最大帧间隔，`coverage` 给出各自的 0–5 覆盖情况。任何一路在窗口内出现超过 0.5 秒的间隙，都保存窗口统计并沿用任务断流处理。

### test3_3 · OV13855 锁定 Tag 1 与扫码

板端执行 `"$ORANGE_ROOT"/scripts/nav_test_indoor3_3.sh`，手持预览加 `--preview`。人工起飞悬停，将 Tag 1 放入 OV13855 视野后切入 OFFBOARD。五秒搜索期内沿用原低速、多帧位姿及法线一致性检查；锁定后，目标为 OV13855 光心沿 Tag 1 中心外法线向外 0.80 m，地图航向 −89.5°。锁定与控制点换算共用 `ov13855_camera_tf.yaml` 中的平移和旋转。

稳定到位后只使用随后两秒内的新帧。1280×960 检测给出 Tag 1 位姿，4224×3136 灰度原图配对容差为 10 ms。按货签版式从 Tag 上方裁切 QR，首次读到配置正文（默认 `BOX-01`）立即结束；其他正文继续尝试，超时后悬停。切出 OFFBOARD 取消当前轮，切出后再切入才开始下一轮。

每轮 `round_NNN/round.json` 保留相机外参、目标光心位置、锁定诊断、每次解码的双时间戳、斜距 `range_m`、光轴深度 `depth_m`、正文与策略。到位窗口内的首次有效 Tag 1 视觉测距另存为 `arrival_range_m` 和 `arrival_depth_m`，缺少有效观测时留空。PNG 对应命中帧、最后尝试帧或最后有效原图。`rounds.csv` 区分成功、超时、断流和中断，`success_rates.json` 按相机参与的有效扫描轮次统计。可以汇总旧双摄轮次。

每轮的锁定诊断从 OV13855 搜索开始，到锁定、超时或中断结束。飞完先看任务目录的 `rounds.csv`：`lock_reason` 是本轮锁定结果的中文说明，`round_reason` 记录整轮停止原因。`lock_survey_frames`、`lock_tag1_frames`、`lock_pose_frames` 分别为有效检测帧、看到 ID 1 的帧和报告了其位姿的帧，均按图像源时间戳去重，包括等待悬停时收到的帧。`lock_candidate_frames` 是整轮通过单帧筛选的帧数，`lock_max_window_frames` 是同一个 0.5 s 判定窗口内的最高值，`lock_max_stable_s` 是最长连续低速时间。老记录没有锁定诊断的列留空。

`round_NNN/round.json` 的 `lock.frames` 保留每帧的时间戳、可见性、位姿数、是否进入悬停判定窗口及最终筛选结果。`no_pose` 表示视觉节点识别出 ID 1 但没有发布该 ID 的位姿。逐帧结果还区分位姿重复、重投影误差、里程计对时、无效位姿、深度、朝向和纸面倾斜。`lock.windows` 逐次记录实际参与多帧判定的源时间戳，以及帧数不足、位置分散、法线分散或锁定结果；时间窗可重叠。位置离散的数值为相对中位数的最大偏移（m），法线离散为相对平均法线的最大角度（°）。`lock.dropped_messages` 单列坐标系、家族、时间戳等入口校验失败的消息。任务日志每轮打印一行锁定结论。

## test7：室外全局航点（drone_map 绝对坐标）

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test7.sh
# 自定义航点（可重复 --point，按给出顺序飞）；--hold 改每点保持秒数
./nav_test7.sh --point "0,0,1,0" --point "1.5,0,1.5,90" --hold 5
```

与 test2/4/5/indoor 的区别：**航点直接按 `drone_map` 绝对坐标发**，不再按“当前位姿 + 偏移”算。
任务层 `/drone_nav/execute_route` 本来就只收 `drone_map` 帧，所以这里把绝对点原样交给它，
只为了边界检查和记录反算一次 `drone_odom`。默认用室外链（`20261105_114605_outdoor` + `outdoor.yaml`
`map_frame_outdoor.yaml` + `outdoor_nav.yaml`）。

默认航点（`drone_map`，m，第四个数是偏航角 °），每个点稳定到达后保持 3 s：
`(0,0,1,0)` → `(2,0,1,0)` → `(2,-2,1,0)` → `(0,-2,1,0)` → `(0,0,1,0)`。

- **z 的语义**：`drone_map` 原点 = 建图/重定位启动时机体（雷达 IMU）所在位置，也就是飞机停在地面时的
  机体高度，不是地面海拔；`z=1` 表示机体离地约 1 m（腿和桨保在机体下方约 0.15 m）。`car_bridge` 的
  `map` 帧把地面定在 z=0，比它低 0.151 m（`map_frame_outdoor.yaml`，照室内抄的假设值，未实测）。
- 启动横幅打印当前位置（`drone_map` 与 `drone_odom` 两套）、首点距离、每个点换算后的 odom 坐标；
  首点离当前位置超过 `--max-start-offset`（默认 2 m）直接拒绝，防止拿错地图或原点。
- **首点已在脚下就不发**：离当前位置 <0.2 m 且航向差 ≤5° 时只保持 `--hold` 秒。任务层明确拒绝
  离当前位置 <0.2 m 的新目标（原地转向只在“重复同一终点”时放行），而人工起飞点通常就在首点正下方；
  若 <0.2 m 但航向差 >5°，脚本报错并拒绝，需要先挪开或改点。
- 拒绝条件：相邻航点 <0.2 m、航点换算到 `drone_odom` 后越过边界（`outdoor_nav.yaml` 的
  `[-3,-3,0.4]~[3,3,2.5]` 加 0.30 m 余量，即 x/y 在 ±2.7 m、z 在 0.70~2.20 m）、目标足迹未知/被占
  （`--check-segments` 时查整段直线）、地图变换重置、输入/重定位失效、执行器或网关故障。
- 到点判据由任务层给：位置误差 ≤0.15 m、速度 ≤0.1 m/s、航向误差 ≤5°，连续满足 1 s；到点后保持
  `--hold` 秒再 `prepare` 下一段。
- 每点单独一次 action；记录在 `~/test_data/nav_test/<时间>_test7/goal_test7_*.json`，含
  `goals_map`/`goals_odom`、每段发送/到达/保持时间、终点误差；跳过的段记为 `SKIPPED_AT_POINT`。
- 接管、上锁、故障或 Ctrl+C 立即终止本轮，不续飞剩余航点；不自动解锁、起飞或降落。

预览（导航不发飞控，需手持按目标移动）：

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test7.sh --preview --ev-mode odom

# 离线单测：绝对点、反变换、每点保持、已在点上跳过、拒绝条件（不需要 master/飞控）
cd "$ORANGE_ROOT"/scripts/nav_test/tests && python3 -m unittest -v test_nav_global
```

## test8：全局航点 + 段前转向（机头朝前进方向）

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test8.sh
./nav_test8.sh --hold 3          # 每个"前进"段到点后再停 3 s 观察
```

和 test7 同一条路线、同一条室外链，区别只在航向：**每一段都先把机头转到该段的前进方向，再飞这一段**，
也就是"前进 → 原地转 → 前进 → 原地转"。实现上不是改执行器，而是把每个拐点拆成两个目标：

- **前进**：下一拐点的位置 + 该段连线方向作为航向。执行器在平移期间锁住这个航向，所以机头与前进方向一致。
- **原地转向**：与刚完成的终点**完全相同的位置** + 下一段方向，走任务层“重复同一终点”的放行条件
  （位置 1 μm 内、实际误差 ≤0.15 m、速度 ≤0.1 m/s）；执行器按导航配置的 `yaw_rate_deg` 逐 tick 步进。

默认路线（`drone_map` 绝对坐标，与 test7 相同；方括号是自动算出的机头方向）：
`(0,0,1)` → `(2,0,1)[0°]` → `(2,-2,1)[-90°]` → `(0,-2,1)[180°]` → `(0,0,1)[+90°]`。
第 4 个字段（航向）在 test8 里被忽略，只用位置。

- 转向速率来自导航配置：test8 默认 `outdoor_nav_yaw45.yaml`（`yaw_rate_deg: 45`，**转 90° 约 2 s**），
  其余限速/包络/边界/起飞高度与 `outdoor_nav.yaml` 完全一致；test7 仍用 30°/s。
- **第一段转不了**：任务层不接受首目标的原地转向，所以起飞后机头要大致对着首段方向
  （默认路线是 `map +x`，即建图时的机头方向）；偏了只会让第一段轻微侧飞，第二段起就完全对齐。
- 起飞前仍要升到 **0.70 m 以上**（边界 z_min 0.40 + 余量 0.30），否则发目标前就会被预检拒绝。
- 默认不保持（`--hold 0`）：转向段转完立刻前进；`--hold S` 只对“前进”段生效。
- 记录在 `~/test_data/nav_test/<时间>_test8/goal_test8_*.json`，`legs` 里每个目标的 `direction` 标明是
  "前进 #i→#j，机头 X°"还是"原地转向到 X°（±Δ°）"，并带发送、到达、保持时间与终点误差。

**原地转向在本项目是第一次上实飞**：隔离测试里（test5 的 90° 原地转向）转向漂移 7.7 mm、无异常，
但实飞的推力、地面效应和 LIO/PX4 航向残差还没验证过；第一次跑建议低空、空旷、留足余量，并盯住转向时的位置漂移。

```bash
# 预览（导航不发飞控，手持按目标移动/转向）
cd "$ORANGE_ROOT"/scripts
./nav_test8.sh --preview --ev-mode odom

# 离线单测：前进/转向展开、航向=前进方向、转向段不保持、共线路线不转向、180° 掉头
cd "$ORANGE_ROOT"/scripts/nav_test/tests && python3 -m unittest -v test_nav_turn
```

## test9：竖直矩形（1 m ↔ 3 m）

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test9.sh                    # 默认路线，每点停 3 s
./nav_test9.sh --hold 0           # 到点就飞，不停
./nav_test9.sh --point "2,0,1" --point "2,-2,2"   # 自定义（3 个数=只管位置）
```

默认路线在 **x=2 平面上的 2 m × 2 m 竖直矩形**，全程机头保持进入本轮时的朝向：
`(2,0,1)` → `(2,-2,1)` → `(2,-2,3)` → `(2,0,3)` → `(2,0,1)`
（先在 1 m 沿 −y 飞 2 m → 竖直爬到 3 m → 沿 +y 飞 2 m → 竖直降回 1 m）。

- **必须用 `nav_test/outdoor_nav_z3.yaml`**（脚本默认）：它只把 z 上界从 2.5 抬到 3.5，配合
  `goal_boundary_margin 0.30` 允许航点到 **3.20 m**；用默认 `outdoor_nav.yaml`（上界 2.20 m）时
  z=3 的两个点会在发目标前被边界预检拒掉。竖直限速仍是 `max_vel_z 0.3`，2 m 爬升约 8 s。
- `--point` 支持 3 个数（`x,y,z`，航向保持）或 4 个数（`x,y,z,yaw_deg`，给目标航向），test7 那种写法照样能用。
- `--max-start-offset` 默认 **3 m**（首点 (2,0,1) 离起飞点约 2 m，用默认 2 m 会贴边界）。
- 起飞前升到 0.70 m 以上；到点判据同其它测试（位置 ≤0.15 m、速度 ≤0.1 m/s、航向 ≤5° 连续 1 s）。
- 记录在 `~/test_data/nav_test/<时间>_test9/goal_test9_*.json`（`--record-prefix test9`；
  json 里的 `test` 字段仍是 test7——两者共用同一个 runner）。
- **风险**：3 m 高度上雷达往上只看到 +52°，头顶是未知格，靠 `allow_unknown_above: true` 当空闲放行；
  室外要留意头顶树枝/电线（看不见就不会被发现），并确认 3 m 附近没有障碍。竖直爬升只靠 LIO/PX4 高度，
  本机没装测距仪。

```bash
# 预览（导航不发飞控，手持按目标移动）
cd "$ORANGE_ROOT"/scripts
./nav_test9.sh --preview --ev-mode odom

# 离线单测（含"test9 路线需要 z3 配置""省略航向时保持机头"两项）
cd "$ORANGE_ROOT"/scripts/nav_test/tests && python3 -m unittest -v test_nav_global
```

## 其他航段测试

所有入口都先运行定位、重定位和导航；等待“导航就绪”以后，人工定点起飞并悬停。
通道 6 控制录包。切入 OFFBOARD 后等待 3 s，冻结本轮位置、水平机头方向和高度。
启动时已经处于 OFFBOARD 不触发；一轮结束后必须切回定点再切 OFFBOARD 才重跑。

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test4.sh --ev-mode odom
# test4 收尾以后再运行 test5，二者不能同时运行
./nav_test5.sh --ev-mode odom
```

- test4：前进 2 m、返回、前进 4 m、返回；各点保持 5 s，高度和航向不变。
  4 m 单程只发一个目标，由 EGO 在 3 m 规划视距内生成中间轨迹并连续重规划。
- test5：升高 0.5 m、降回；前进 1 m 同时升高 0.5 m、斜着返回；在起点依次左转 90°、180°、270°、360°。
  平移时保持起始航向，原地转向限 10°/s。各点稳定到达以后再保持 5 s。
- 到点：位置误差 ≤0.15 m，速度 ≤0.1 m/s，yaw 误差 ≤5°，连续满足 1 s。
- test4 默认 `outdoor_nav_long.yaml`（水平 ±5 m）；test5 和旧测试默认 `outdoor_nav.yaml`（±3 m）。
  两者 z 范围均为 drone_odom 0.4～2.5 m，航点与起点需要距各边界至少 0.30 m。
  因此 test5 的 z₀ 需位于 0.70～1.70 m。高度是控制参考点坐标，不是测距离地高度。
- test2、test4、test5 会在首段发送前检查整轮航点的边界余量。任务层再次检查提交的所有航点。
  `goal_boundary_margin` 为有限非负数，旧配置缺省 0。
- test5 每段出发前检查当前位置到目标的路径。未知格、占据和范围外均拒绝；不放宽实飞包络。
  检查通过只说明当时的直线路径可用，实际样条还会由执行器持续检查。
- 原地转向只能承接上一段已经完成的终点，位置相同（1 μm 数值容差）、实际误差 ≤0.15 m 且速度 ≤0.1 m/s。
  新短距离移动不因此放行；原地转向仍使用 EGO 新轨迹代次、执行器地图租约和网关保护。
  任务层明确拒绝不足 0.2 m 且不满足上述锚点条件的目标，避免到点容差在没有轨迹时误报成功。
  EGO 用现有 arrived/cancel 通知同步正常到点，兼容两种到达顺序；执行器可暂存先于目标回调到达的有效样条，
  仅在 0.3 s 内、起始时间戳匹配本次目标时采用，并继续执行地图检查。取消会清除暂存。

test4 前需清空整个飞行范围，包括停放车辆。起飞点应靠近启动 fusion 时的原点；边界预检拒绝时先看输出坐标与余量。
任意接管或故障都停止本轮，不会续飞剩余航段；不自动清除真正的执行器故障，必要时落地收尾后重启测试。

预览入口如下（定位和地图仍需实物/模拟输入；脚本不会自动模拟飞机移动）：

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test4.sh --preview --ev-mode odom
./nav_test5.sh --preview --ev-mode odom
```

旧室外预览沿用较小膨胀，供手持操作；室内入口和下面独立验收均使用实飞膨胀 0.4/0.3 m、机体半包络 0.27/0.27/0.15 m。

接管时用遥控器切回定点。正常结束后人工降落、上锁，再按 Ctrl+C 收尾。Ctrl+C 可停止任务发送，但飞机仍解锁时会保留外部定位链路。
SSH 断开可用 `tmux attach -t nav` 返回；不要在另一终端重复启动测试。

## 离线验证和分析

在板端运行，均使用独立 localhost Master，不连接常驻 Master、不发布真实 MAVROS 设定值：

```bash
bash "$ORANGE_ROOT"/scripts/nav_test/tests/run_sequence_isolated.sh
bash "$ORANGE_ROOT"/scripts/nav_test/tests/run_climb_replay.sh \
  ~/test_data/nav_test/20261107_134510_test2/test2_000001.bag \
  ~/test_data/nav45_validation/climb_replay
```

每轮记录位于 `~/test_data/nav_test/<时间>_test4/` 或 `_test5/`，包括日志、RC 触发 bag、`goal_test4_*.json` / `goal_test5_*.json`。
目标 JSON 保存 drone_odom/drone_map 坐标、航向、每段发送/到达时间、终点位置/高度误差及保持区间。

```bash
source /opt/ros/noetic/setup.bash
source "$ORANGE_ROOT"/devel/setup.bash
python3 "$ORANGE_ROOT"/scripts/nav_test/analyze_sequence.py \
  /绝对路径/test4_000001.bag /绝对路径/goal_test4_时间.json --out /绝对路径/analysis
```

输出 `summary.json`、`legs.csv`：按执行器接受的轨迹 id 统计重规划（不含首次），同一时刻对比换轨 Δp/Δv/Δa，记录峰值速度/加速度、终点误差和耗时。
航向段统计指令转向时间、位置漂移、保持误差和 LIO/PX4 航向残差；航向残差使用任务前两秒估算静态坐标偏置，不能替代网关的精确同步对齐。
同时报告竖直跟踪 RMS/峰值和实际相邻指令的连续性余量。执行器的连续性阈值是 4 cm 加上时间间隔允许的位移，
不能把同一时刻两条样条的差值直接等同于相邻指令跳变。
缺失数据输出 null。推力、电机输出和物理爬升跟踪须结合匹配的 ULog。

爬升回放使用完整起飞过程的历史观测，不向未飞过的高度补造观测；历史未知格拒绝须保留为限制。
合成理想跟踪、历史观测覆盖和真实飞行验收分别报告。

## test10：室外完整起降与三轴综合测试（仅一圈，预计 70–90 s）

**人工解锁 → 自动起飞 → 六段航线 → OFFBOARD 慢速下降（0.1 m/s）→ 近地速度下压 → 确认着地后普通上锁**。不自动解锁，不切 OFFBOARD 重跑，不抢回飞手接管的模式，也不切 `AUTO.LAND`（PX4 自带降落速度由 `MPC_LAND_SPEED` 决定，实测 0.4 m/s，太快）。沿用 test8 的 `outdoor_nav_yaw45.yaml`，不改变 test7/8/9 的路线、PX4 参数或包络。

### 路线

`drone_map` **绝对**坐标，m；yaw 为度，0° 朝建图时 +x，正方向向左。z=0 是原点处着地机体高度，并非独立地面海拔测量。起点须在 map 原点附近（水平 ≤0.30 m，z ±0.10 m），机头偏离 map 0° ≤10°；不会把路线偷偷平移或旋转。

|阶段|目标 `(x,y,z,yaw°)`|动作|额外保持|
|---|---|---|---|
|起飞|原地升到约 1 m|人工解锁后等 3 s，自动切 OFFBOARD 起飞|实测稳定 2 s|
|1|`(2,0,1,-90)`|前进 2 m，到点后右转 90°|0 s|
|2|`(2,-2,1,-90)`|机头朝前沿 −y 前进 2 m|0 s|
|3|`(2,-2,2,0)`|原地上升 1 m，到点后左转 90°|1 s|
|4|`(0,-2,2,0)`|保持机头后退 2 m|0 s|
|5|`(0,-2,1,0)`|原地下降 1 m|1 s|
|6|`(0,0,1,0)`|保持机头向左侧飞 2 m，返回|2 s|
|降落|返回点原地|`/drone_nav/land`：OFFBOARD 里按 0.1 m/s 下降，近地低/慢连续3 s后以0.35 m/s Z速度下压最多5 s；新鲜PX4着地后普通上锁|等飞控确认|

水平 8 m、范围 2×2 m、航线高度 1–2 m。yaw **45°/s**，上升竖直 **0.3 m/s、0.3 m/s²**，水平限速/加速度均为 1.0；降落主段 **0.1 m/s**、近地稳定后的短时下压 **0.35 m/s**（慢降网关参数 `~land_vel`，默认 0.1，允许 0~0.5）；不扩大边界。test10 会检查这些配置值，改用不匹配的 `--nav-config` 将拒绝，不能用它偷偷提高速度或起飞高度。

**先移动，到点稳定后再转 yaw，不是边飞边转。** 两次转向嵌入移动目标的终点航向，省去额外转向 action 和 prepare。到点判据仍为位置 ≤0.15 m、速度 ≤0.1 m/s、航向 ≤5°，连续 1 s。预计解锁至落地上锁 70–90 s（不含每段最多额外 10 s 的目标观测等待；1 m 以 0.1 m/s 下降约 10 s，加 prepare→READY 1 s 和自动上锁 2 s），仅供安排实验；风况、重规划、等待和接管会改变用时。

### 板端命令与现场操作

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test10.sh --dry-run             # 只打印，不初始化 ROS、不启动链路、不写运行记录
./nav_test10.sh --delay 3             # 实飞：必须有飞手在场，脚本不自动解锁
```

1. 对应室外地图 `20261105_114605_outdoor` 场地，飞机原点附近上锁，机头朝 map +x。启动时已经解锁或在空中不触发。等待「导航就绪」和「预检通过」。 启动时若仍是 ALTCTL 等模式，会保持地面上锁等待，明确提示遥控器切到 POSCTL（定点）；模式及输入连续稳定 2 s 后自动继续包络预检，无需重启。启动等待总共最多 60 s；等待期间任何一次解锁都会取消本轮，即使随后又上锁也不继续。必须等「预检通过」后再解锁。
   导航 READY 只代表输入新鲜。地面严格检查起飞终点：未知/地图未更新时每 0.5 s 重查，最多 10 s；后续目标若仅为未知，记录为 deferred，留到该段出发前核验，不在地面一直等整条路线的观测。后续已知占据/越界仍在地面拒绝；预检期间解锁、移动超过 5 cm、状态故障或 RPC 超时立即退出。看到「起飞预检通过」才人工解锁。flight JSON 的 preflight_checks/deferred_ground_targets 保留原始 valid=false 与原因，绝不把 deferred 当成已知空闲。
   起飞稳定后，每段出发前严格检查该目标包络：未知则保持当前悬停点，每 0.5 s 重查、最多 10 s，期间不发本段目标；仍未知则终止本轮，保持点位并由飞手接管。占据/越界立即终止。通过后原有发目标前复查、EGO 实际轨迹和执行器剩余轨迹检查继续生效。leg_coverage_checks 记录每段核验结果。等待期间模式/定位/数据流守卫继续工作，悬停偏移超过 0.15 m 或速度超过 0.15 m/s 会终止。
2. **通道 6 开录包，然后 POSCTL 地面人工解锁**。脚本只接受本轮待命期间看到的解锁边沿，3 s 后切 OFFBOARD 自动起飞。不必再人工起飞或切 OFFBOARD。
3. `takeoff=DONE` **不等于实测到高**：实测相对高度和 map 高度均在 1 m ±0.10 m、速度 ≤0.1 m/s、飞控报在空中，连续 2 s，才开始平移。变换在解锁前冻结，全程监视，不能起飞后重取而掩盖重置。
4. 6 段全部成功且返回稳定，降落预检通过，才重新 `prepare` 并调用 `/drone_nav/land`。保持OFFBOARD与XY/yaw，上段0.1 m/s；实测高度≤地面参考上方15 cm、|vz|≤0.20 m/s、水平速度≤0.25 m/s连续3 s后进入PRESSING，以0.35 m/s垂直速度下压（忽略Z位置，最多5 s），不在人工高度终点零速悬停。原地面下10 cm位置字段限幅保留；到位置限幅时继续慢降，最多再等2 s进入接地/下压条件；速度控制期间位置字段仅诊断，实测达到地面下10 cm则停止。只有新鲜PX4着地确认才TOUCHED并冻结目标、速度归零；随后每秒最多一次普通disarm(value=False)，最多5 s，确认实际上锁后DONE。低高度/低速度或服务ACK均不算成功；始终不报着地、着地不上锁、模式接管、反馈/定位异常分别终止。整体降落监视40 s仍保留，不切AUTO.LAND、不自动解锁、不强制上锁。
5. 着地上锁后**先拨回通道 6 停录包，再走近拿飞机，最后 Ctrl+C 收尾**。链路不会自动拆掉，常驻 roscore/MAVROS 不起停；重新实验需要明确重新启动脚本，不因模式切换重跑。

人员建议距航线至少 4 m，落点平整无障碍，上方无树枝/电线。`allow_unknown_above=true` 仍然**不能保证避让头顶障碍**。全程飞手可用模式开关或推杆接管；如果模式开关本来仍停在定点，需先拨走再拨回。**Ctrl+C 不是降落操作，也不应空中强制上锁。**

接管、断流、地图重置、异常网关/执行器故障及超时永久结束本轮，即使状态恢复也不续飞，不另行返航或自动降落。起飞/航段最多 20 s；慢速降落监视最多 40 s（1 m 约 10 s，加准备与上锁）。下降由网关独占设定值流：退出 OFFBOARD、网关故障或 READY 丢失即停止下降并原地减速保持，不续降、不补发；落地上锁后 PX4 报 const_pos 属于地面正常状态。故障后定位链路保留，须飞手安全处置。

### 记录与预览

`~/test_data/nav_test/<时间>_test10/` 中保存 RC bag、`nav_test.log`、`goal_test10_*.json` 和 `flight_test10_*.json`。完整流程记录保存各阶段时间、地图变换、状态、结束原因；goal 的 `legs[].phases` 按实际位置/航向与执行器状态标记 `MOTION / TURN / SETTLING / HOLD`，分析时不要把第 1/3 段整段都算成纯平移或纯 yaw。阶段切分是遥测判别，精确角速度/漂移仍用 bag/ulg 对齐复核。

```bash
cd "$ORANGE_ROOT"/scripts
./nav_test10.sh --preview
```

预览仅测试空中六段，不测试自动起飞/降落，不创建起降或切模式服务代理；要求网关 `real_output=false`。预览膨胀与实飞相同（0.40/0.30 m），手持从约 `(0,0,1)` 开始按目标移动、转向。预览成功不能当作实飞或自动起降验收。

### 离线验证

```bash
source /opt/ros/noetic/setup.bash
source "$ORANGE_ROOT"/devel/setup.bash
cd "$ORANGE_ROOT"/scripts/nav_test/tests
PYTHONDONTWRITEBYTECODE=1 python3 -B -m unittest discover -p 'test_nav_*.py'
./run_outdoor_full_isolated.sh
```

隔离集成使用全新 localhost:11443 Master、模拟 FCU/导航服务/action，拒绝连接已占用端口，不启动 fusion/EGO/MAVROS，不创建解锁服务或飞控设定值发布者。覆盖正常全流程、DONE 但高度未到、错误起点/yaw、启动已解锁、接管/输入故障恢复、地图重置、状态断流、航段超时、慢速降落被拒、着地未上锁。故障场景只在测试进程内缩短部分截止时间，正常流程沿用正式稳定门槛。它验证时序、守卫和 ROS 投递，不证明真实飞控、规划动力学或地图安全。

现场验收仍需一轮完整起降、六段成功、双向 yaw 正确、无非预期模式切换或 failsafe；结合 bag/ulg 评估水平/竖直误差、转向漂移和落点偏差。融合 odom 不是独立位置/高度真值。

ROS 服务单次等待上限 2 s，并受起飞/航段/降落阶段的剩余时间约束；等待期间安全守卫继续工作，超时或通信异常立即结束本轮、不重发不确定的请求。ROS 不能撤回已投递的请求：若切模式/起飞请求响应卡住，飞控仍可能已执行或稍后执行该**已发出的一次请求**，飞手须检查实际模式并接管；脚本不会自动补发或续飞。隔离验证另覆盖服务响应卡住的情况。

### 降落末段验证（2026-11-13）

普通降落 40 s 未完成时告警并继续监视，不强制上锁，不自动重试降落。着地后普通上锁允许按1 s间隔请求（最多5 s），上锁RPC异步执行，不能阻断设定值流。flight JSON 的 landing_states/stop_state 增记Z速度模式、实际指令vz和上锁请求次数/结果；超时区分未检测到着地与着地后未上锁。默认bag保留 /mavros/extended_state 和 /mavros/estimator_status。

后续实飞20261113_164142表明，上一版“位置到地面下10 cm后速度归零并等2 s”仍未得到PX4着地确认。因此旧修复只作为历史验证，不再代表当前末段逻辑。现参考 [land_with_tracking_v2](https://github.com/junheng-sect/ROS2PUBLIC/blob/rasip_pi/src/land_with_tracking_v2/land_with_tracking_v2/land_with_tracking_v2_node.py) 的持续速度下压与普通disarm；本项目仍仅允许在新鲜PX4着地后请求上锁。

真实网关专项隔离验证：`bash "$ORANGE_ROOT"/src/navigation/drone_navigation/test/run_landing_isolated.sh /tmp/landing_validation`（仅模拟FCU与预览输出）。本次bag固定输入回归工具为同目录 `replay_landing.py`。14:00旧批次缺少原始着地/估计器话题；16:41新批次已具备这些原始输入。当前使用16:41批次的真实着地/估计器/模式/位置记录验证：不误报TOUCHED、不在空中请求上锁，并能进入Z速度下压。固定历史输入不会响应新控制，不能证明实机会落地。当前完整证据见 `~/test_data/nav10_validation/20261113_velocity_press_fix/`；旧版验证留作历史。

### 新建带图任务的 DLL 旁路

新脚本使用唯一的 `TEST_NAME`，载入 `nav_test/common.sh` 并调用 `nav_test_main "$@"`，即可继承通道 6 的轻量对照录包和 DLL 旁路。室内 test3_1 已走这个入口。已有 test1–11、室内 test1–4 保留各自原有配置；室外 test12 继续走专用入口。

用 `--show-dll-config` 可以在启动前核对当前任务的默认策略；命令只打印配置。导航就绪后，任务用本次重定位地图启动 DLL。已知大室外图选用经同源哈希校验的裁图。网页同时保留原导航主位姿与 DLL 对照栏。目录中的 `dll.log`、`dll_observer.json` 和配置副本用于复盘。对照量是同一扫描时刻的 DLL 减 FAST-LIO2，不写入生产 TF。

默认按原有设置录包，并增加两路地图位姿、校正、状态与会话信息。需要雷达原始数据以便重跑或静止检查点 ICP 时，在本次命令末尾加 `--record-raw-lidar`；只用原定位可加 `--no-dll`。通用录包导出：`python3 "$ORANGE_ROOT"/tools/warehouse_monitor/export_dll_drift.py "$bag" "${bag%.bag}_drift"`（先加载板端当前检出的 devel 环境）。四点观察的短停可以作同帧差值分析；ICP 工具只为满足其静止时长和几何质量条件的窗口出参考值。

### 运行日志与按需采集

任务启动后，`nav_test.log` 记录实时子进程日志所在的 `/dev/shm` 目录。导航、定位、相机和 ROS 日志在收尾时写回实验目录，fusion 的带时间文件和逐秒监控 CSV 写回工作空间的 `logs/fusion/`。提前断电会丢失尚在内存中的日志。归档失败时，终端会给出保留副本的位置。

室内 test4、test5、test6 默认保存扫码结果和命中帧号。要保存图像，使用 `--scan-save-frames failed` 或 `--scan-save-frames all`。加 `--capture-waypoints` 同时采集定点原图。需要用实时障碍点云重放 EGO 时，在使用公共导航入口的任务上加 `--record-nav-cloud`。

## 室内 test5 固定纸面四点扫码

板端运行 `"$ORANGE_ROOT"/scripts/nav_test_indoor5.sh`，手持预览加 `--preview`。四个观察点沿用室内 test4，地图航向 −89.5°。货签竖直正放，外法线沿机头反方向。OV13855 在 1280×960 图上检测四角，由同帧机体姿态、相机外参和 43.7 mm 黑框拟合中心位置；扫码时使用固定纸面将 QR 区域投影到全分辨率图。机体控制点的候选高度和运行高度上限均为 1.70 m，光心距纸面中心 0.80 m。

test5 的 EGO 三维规划上限为 0.40 m/s、0.40 m/s²，执行器和网关的三维保护上限为 0.50 m/s、0.50 m/s²。

通道 6 录制 `test_indoor5_*.bag`。任务 JSON 含每张观测的角点与拟合误差、各批次的候选高度和访问顺序、到达航段、实际 QR 正文，以及 `tag_counts` 的发现、通过预检、到达、读对数量。普通未读到会继续下一张；飞手切出 OFFBOARD 后结束本圈。

在私有 master 上，`scripts/nav_test/tests/run_indoor4_isolated.sh --indoor5` 验证六签任务与实发 action，`scripts/nav_test/tests/run_indoor5_replay.sh <历史实验目录> <回放输出目录>` 可复核 11 月 20 日 16:49 室内 test4 的四张照片和三张扫码命中原图。

## 室内 test3_5 四点减振对照

在板端工作空间根目录运行 `./scripts/nav_test_indoor3_5.sh --damper-deg 20`。手持预览加 `--preview`。网页选择“室内 test3_5 · 四点减振对照”也可填写硬度；留空记录为“未标注”。等室内重定位、相机和录像器就绪，起飞前拨下 Channel 6。人工起飞悬停后切 OFFBOARD，依次经过左下、左上、右上、右下，右下保持，由飞手接管、落地上锁，再关 Channel 6、等封存、收尾。一趟的实际时长由航线执行和遥控录制区间决定。

沿用 `indoor3_route.yaml` 的四点、航向和限高，任务规划速度和加速度各为 0.40，单位分别为 m/s 和 m/s²。全程写 1280×960、15 fps 无损灰度 MKV、逐帧时间戳和定位 bag。每段按导航里程计源时间跟踪末次持续进入半径 0.15 m 的时刻 t0，确认停稳后保留该次进入的采样。t0 后 2、3、4 秒各选一张最接近的 4224×3136 原图；100 ms 内无有效帧标缺失。各点目标、确认时间、离开时间、照片及实测里程计写入目标记录；第四点的接管以 bag 中 OFFBOARD 切出为准。提前关通道或重开会分段保存，未配对的照片有空帧号。

按正常 `import-flight-experiment --list --date YYYY-MM-DD` 和 `--run YYYY-MM-DD/实验ID` 导入。在装有 Python 3、OpenCV contrib、NumPy 和 FFmpeg 的电脑上运行 `python3 tools/score_indoor3_5.py "$RUN" "$OUT"`，其中 RUN 为含 manifest.json 的归档目录，OUT 为分析目录。输出逐帧目标与光流 CSV、12 张原图的独立结果、原速回放和中文报告。同一 OpenCV 字典和解码器用于各硬度。纸边测量定位于左纸边及顶部胶带，背景对比度不足时缺测；保留检测帧，短时漏检最多按光流追踪 0.25 秒，另在整帧尝试读出正确 QR。刹停为 [t0, t0+1.5 s)，稳态为 [t0+1.5 s, t0+5 s)。分母包含未检出预期标签的有效帧，分别列出缺录、里程计超差与无法估计的余振。连续三帧的横竖边缘宽度和光流抖动均恢复至该点稳态 P95 内，才报告恢复时间。

隔离地面验收使用 `scripts/nav_test/tests/run_indoor3_1_isolated.sh "$NEW_EVIDENCE_DIR" --mode damper_ground`，须占用空闲的真实 OV13855；使用单独 master、模拟 RC 和无飞控输出的网关。结果清单保留“地面相机+模拟航线”标记。合成相机测试可选 `damper` 或 `damper_stop`。

## 室内 test6 自动起降巡检

板端运行 `scripts/nav_test_indoor6.sh`。在本次选定的起飞位置地面上锁启动，进入 POSCTL 后等待预检通过。通道 6 开录，遥控器人工解锁，3 秒后程序切 OFFBOARD 并在原位爬升 0.50 m。停稳后执行室内 test5 的四点观察和分批扫码。右下观察点完成后，以该点地图高度 0.480 m 返回本次起飞 XY；停稳后按网关 0.10 m/s 慢降，近地沿用下压、着地确认及普通上锁。等高返航的最大高度偏差记录在本趟 JSON 的 `return_max_z_error_m`，供飞后分析。巡检地图限高仍生效。通道 6 关闭后再收尾。飞手切出 OFFBOARD 或链路异常会终止本轮。

起飞停稳要求飞控相对高度和地图高度各自距预计值不超过 0.10 m，导航速度不超过 0.10 m/s，且 `drone_odom` 实测 z 达到 `bounds_min[2] + goal_boundary_margin`（当前 0.400 m）。这些条件与网关 DONE、飞控在空中须同时持续 2 s。中途跌破门槛会重新计时，起飞请求起算 20 s 超时则告警并继续监视。进入巡检前仍核验实测点的六面边界。

`--preview` 使用同一巡检航线，以开始预览的位置标记返航 XY，手持/模拟走完空中段。实飞的 goal JSON 记录观察、扫码和航段，flight JSON 记录起降阶段、地面原点与返航误差。地图高度和相对起飞地面的爬升高度分别记录。
