# Orange Monitor 1.3 地图和任务交付

开发机将各趟的车站和航点写成独立 YAML，分别签发为 `.orangetask`。同一场地共用一份 `.orangemap`。现场使用 Orange Monitor 发布包看地图、预览和操作，无需仓库访问权限、ROS、WSL 或 Python。桌面应用由 [Orange-Monitor 私有仓库](https://github.com/junheng-sect/Orange-Monitor) 独立构建和发布。任务签发工具和板端网关保留在 Orange，通过 V1 任务文件和网关协议与桌面应用配合。板端按实际部署使用 `mn_four_level` 或 `mnpq_bclear_level`。旧 `mnpq_level` 标定已归档，不能用于原 ID 替换后的双走廊。相同能力范围内换路线只需重发任务文件。

## 在开发机生成任务

从 Orange 仓库根运行。Python 依赖见 [requirements.txt](requirements.txt)。只读任务的签发私钥与 SSH 登录密钥分开保管。新发布者仅首次生成密钥，已有密钥直接使用。私钥文件只有所有者可读写，存储时未加口令。

```bash
KEYS="$HOME/.config/orange-task-author"
python3 -B -m tools.orange_task keygen "$KEYS"
```

用 [example.yaml](example.yaml) 做一次离线演练。以下命令不会访问设备，输出文件须尚不存在。

```bash
python3 -B -m tools.orange_task pack tools/orange_task/example.yaml mn-demo.orangetask --key "$KEYS/publisher.key"
python3 -B -m tools.orange_task verify mn-demo.orangetask --public-key "$KEYS/publisher.pem" --simulate
```

有完整机图时在 `pack` 或 `verify` 后追加 `--map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"`。程序复核点云、专用先验、重定位缓存、车轨、名义机体和系留通道。无图时仅检查数据、坐标、模板和版本。`--simulate` 使用真实会话状态机与模拟硬件，压缩时间，只覆盖单趟准备、派发、进度和关闭。示例为虚拟演练路线，不能凭此认定实机可飞。

制作新任务可以先导出现有路线，修改后重新签发。

```bash
python3 -B -m tools.orange_task template uav_mn_four_56 route.yaml
python3 -B -m tools.orange_task pack route.yaml route-v1.orangetask --key "$KEYS/publisher.key" --map-dir "$MAP_ROOT/1224_MN_single_aisle_leveled"
```

- `id`、`version`、`name` 都是字符串，同一任务改动后更新版本。站名和航点名分别唯一。历史模板的 `site` 为 `mn_four_level`，独立巡检可以使用对应的受支持场地，`frame` 固定为 `map`。车站填写 `x`、`y` 和 `yaw_deg`，每站至少一个 `targets` 条目，逐点指定 `xyz`、`yaw_deg`、`hover_s`。米、度、秒。联合地图 +X 为 0°、逆时针为正，Z 为联合图绝对高度。
- `profile` 选择已部署的车图栅格、机图先验、规划窗口、站位和降落策略，不能覆盖运行门限。可用项见 `python3 -B -m tools.orange_task template --help`。模板后缀用于定位既有部署配置，实际站数和航点数按文件确定。选择与目标区域、高度和现场验证相符的配置。
- 新路线使用标准速度。原有调平右排 15、56、42 点提速实验，可给 `template` 追加 `--pace pace.yaml`，其中包含 `mode`、`uav_level`、`ugv_level`、`velocity_only` 四项，见 [Pace](../uav/mn_pace.py)。改动原版任一站、航点、顺序、朝向或悬停时间后，必须去掉 `pace`。现场不提供调速，不拍照、不扫码。
- 每趟从小车实测位置驶向第一站，车停稳后逐点巡检。换站时先回到车顶随动位，沿用上一站末点高度，按需要转向、直行、对正。最后一站精准返顶。点位间仍需满足车侧通道、局部规划窗口、机体和系留约束。V1 没有独立的车机并行路径编排功能。

## 版本和静态资源

`siteRevision` 只绑定场地签名、标定和地图版本。所选路线、速度档、站位策略与门限指纹由任务的 `revision` 绑定。签名包仍使用原格式，每次重新导入都要核对发布者签名、机图和策略版本。旧预览的 `planId` 不可替代本次板端预览。

一次带图编译只读取一次定位点云，同步计算地图摘要与重定位缓存键。栅格文件校验整文件指纹、头部、负载和来源后，几何检查直接读取已校验的体素。虚拟墙在同轮检查中共享同一份已核验模型。准备、派发和任务进程各自复核资源。

## 独立巡检和离线地图

**新双走廊任务选点**　使用[双走廊 V4 点位库](../rack_inspection/README.md#双走廊-v4)的 `航点坐标.csv`。车站与机位共用 XY，正拍光心架距 1 m，双廊的 K-A、K-B 过渡点从同版 `跨廊参考点.csv` 单独读取。按趟核对升降次序、换面位置与高度和完整通道。单走廊点位仍用 V3 简化版。D01–D04 保留原签名路线。D05、D06 使用 V4，Monitor 离线预览版 1.2.0 与终端版 1.2.1 共用站位和航点。D07 1.3.1 仅供终端，已停用 1.2.x 右出左回旧路线。

从 1.1.0 起，签名文件中的 `stations` 完整定义路线和逐点悬停。使用 `aisle-*` 策略时，签发、复验、准备、派发和任务进程只读取对应的场地、静态资源及本次快照，不展开旧路线目录，也不按点数选取航点。旧 `uav_mn_four*` 模板继续支持原有任务。开发端可从 `template` 导出后把 `profile` 换为下表中匹配的策略，再填写目标地图下的坐标、名称、编号和版本。独立策略只用标准速度，不能附带 `pace`。

| profile | 使用场景 |
| --- | --- |
| `aisle-short` | 短距离、低层巡检，使用 PNC 到站策略 |
| `aisle-long` | 连续换列，按场地选择车图范围、先验与规划窗口 |
| `aisle-high` | 七层巡检，独立高位先验与高度窗口 |
| `aisle-scan` | 低层换面，沿用原双面任务站位、规划和返顶策略 |
| `aisle-rack` | 从第一廊进站的库位规划，双廊图支持显式编排 K 通道过渡站 |
| `aisle-rack-second` | 双图第二廊库位规划，从 K 通道对侧独立预检 |
| `aisle-rack-k` | 双廊第一廊入口 K 点朝里，独立重定位缓存，固定窗口沿局部 X 正向平移 3 m |

[单走廊资源](../../config/monitor/mn_four_level.yaml)和[双走廊资源](../../config/monitor/mnpq_bclear_level.yaml)不含巡检站序。双走廊原四种策略只配套第一走廊的任务区，使用 B-clear 与调平机图的全局外参。不可只改 `site` 复制坐标。双走廊专用先验 `prior_grid_mn.bin` 来自该机图原包，使用现有高处射线范围和配套去人索引，边界在 uav_map 下为 (-8.70, -4.00, -1.05) 至 (27.90, 4.00, 6.50) m。默认 `prior_grid.bin` 同时保留。

库位栅格策略默认用于[离线规划与核验](../rack_inspection/README.md)，使用与各自场地配套的 `prior_grid_rack.bin`，需要支持 85 层柱状膨胀的 EGO 和配套启动脚本，并核对实际网格中心、启用状态及层数回读。双廊库位先验包含出口，另两种文件 `prior_grid.bin`、`prior_grid_mn.bin` 不能替代它。任务文件仅绑定资源指纹，导入桌面不会同步板端先验。变更库位先验时，原库位任务需重新预检并签发。普通单廊和双廊短程、换列、高层、换面策略不继承此变更。

跨廊时按经过的实际折点显式加入过渡站，每站至少一个车顶上方低位目标，计入软件航点总数。转场保持出发站离站高度，指定原列下降的车站取下降后高度。不得直接连接货架两侧的站位。需核查完整车轨、机体、系留和局部规划窗口，离线结果不代表板端性能、续航或现场净空。

以下示例在制作机执行，目录变量指向对应的完整机图目录，末级名称为地图 ID。地图签发核验原始点云和场地配置。制作任务时用 `--map-dir` 同时核验配套先验和重定位缓存。

```bash
python3 -B -m tools.orange_task map mn_four_level "$SINGLE_DIR" single.orangemap --key "$KEYS/publisher.key"
python3 -B -m tools.orange_task map mnpq_bclear_level "$DOUBLE_DIR" double.orangemap --key "$KEYS/publisher.key"
python3 -B -m tools.orange_task pack route.yaml route.orangetask --key "$KEYS/publisher.key" --map-dir "$SINGLE_DIR"
python3 -B -m tools.orange_task verify route.orangetask --public-key "$KEYS/publisher.pem" --map-dir "$SINGLE_DIR" --simulate
```

### 带三维货架的地图

Orange Monitor 1.3 支持把三维空货架和点云一起装入一份 V2 地图。先用[货架测量工具](../rack_inspection/README.md)生成两套 `data.json`，令 `RACK_RESULTS` 指向包含 `single_aisle` 和 `double_aisle` 的输出目录。使用与现有任务一致的签发密钥，输出到新文件，保留旧版地图。

```bash
python3 -B -m tools.orange_task map mn_four_level "$SINGLE_DIR" single-v2.orangemap \
  --rack-data "$RACK_RESULTS/single_aisle/data.json" --key "$KEYS/publisher.key"
python3 -B -m tools.orange_task map mnpq_bclear_level "$DOUBLE_DIR" double-v2.orangemap \
  --rack-data "$RACK_RESULTS/double_aisle/data.json" --key "$KEYS/publisher.key"
```

制作端核对测量结果的机图 ID、点云 SHA-256、联合坐标系和外参，标准地图目录中有 `metrics.json` 时还核对测量轴。只提取各跨前架面、立柱和横梁的几何信息，忽略测量报告中的设计航点、预检结果和物料信息。进深、背柱、层板与支撑结构用于示意。画面不参与规划、净空检查或设备控制。只更新显示模型时，原签名任务继续使用。省略 `--rack-data` 仍输出供旧客户端使用的 V1 点云地图。

桌面已预装配套公钥时可直接使用。首次配对或更换发布者时到设置核对。点击地图或任务旁的「＋」分别导入 `.orangemap` 和 `.orangetask`，两种文件都支持多选。选择地图后点选匹配的任务，模型与点云可独立显示。实机派发前须连接设备并取得当前预览。未预装机图时联网预览沿用 SFTP 下载静态点云。导入不会修改设备地图或自动启动。

### 双走廊注册

两种模式都读取维护前后包含 `spiritMaps.json` 的完整车图快照，生成板端独立绑定。命令不连接车端。执行前另行核验全车备份、文件权限和恢复副本。

**新增 ID** 仍要求在原楼层只新增一张图，保留所有旧图及登记关系。完成静态加载、定位和外参验收后使用厂商分配的新 ID。

```bash
python3 -B -m tools.orange_task bind-bclear "$BEFORE" "$AFTER" "$NEW_ID" mnpq_bclear_level.json
```

**原 mnpq 替换** 仅适用于 MN走廊的指定八图基线。单走廊保持激活及默认，仓库保留。只允许目标地图更名为双走廊、清除旧导航点和两个系统点及其引用、匹配原图和 B-clear 的三件套指纹。其余地图文件和登记项必须相同。

```bash
python3 -B -m tools.orange_task bind-bclear --replace-mnpq "$BEFORE" "$AFTER" 1797759159851 mnpq_bclear_level.json
```

将生成文件放在板端 `~/.config/orange-task/mnpq_bclear_level.json`。未绑定时仅允许离线签发和模拟。任务签名保留原资产身份，设备计划使用真实车图 ID。原 ID 替换模式下，联网预览每次通过 M65 只读核对 PGM、PBSTREAM 和 YAML。车端离线或内容不符时拒绝预览。Monitor 网关及通用底座入口仍禁止启动原 ID 双走廊任务。修改绑定标志无法解锁。仅[双走廊终端](../warehouse_monitor/README.md#双走廊终端)可在专用签名、实际加载图及定位复核通过后执行指定路线。原导航点、初始点和充电桩不会恢复或参与进站。

## 入口 K 点

D07 1.3.1 从第一廊入口左排前方 K 点开始。K 点位置、朝向及机图搜索中心分别取自双廊配置的 `start` 与 `reloc_center_m`，绑定进策略摘要。K 点不计入巡检站位。起飞区半径与高度容差不变，局部 X 为 −6.6 至 32.6 m。使用原双廊库位先验和柱状模式。

仅 K 策略允许车站字段 `exit_via`，内容为本列除最后一点外的所有点号，按逆序引用。只允许沿同一 XY、同一航向从高到低逐行回撤。每步复核停稳及实际连接，不产生巡检进度、拍摄或额外悬停。换站与返顶使用回撤后的实际目标高度。当前桌面端不支持这类终端件，不能用旧预览件复现。

在地面维护时，使用已验证的终端件和本地完整机图目录构建独立索引。先设置 `TASK`、`PUBLIC_KEY` 和 `MAP_DIR` 指向相应文件和目录。命令不连接设备。

```bash
python3 -B -m tools.orange_task zone-cache "$TASK" --public-key "$PUBLIC_KEY" --map-dir "$MAP_DIR"
python3 -B -m tools.orange_task verify "$TASK" --public-key "$PUBLIC_KEY" --map-dir "$MAP_DIR" --simulate
```

新文件 `reloc_cache_v2_zone.npz` 与原 `reloc_cache_v2.npz` 共存。预检绑定点云、元数据、重定位配置和中心。受管调平会话加载不到有效独立索引时拒绝启动，不使用旧中心兜底。原厂软件存点与现场重定位需单独验证。

## 首次现场配置

仅在地面、设备空闲时由维护人员更新板端。保留既有版本、地图和标定备份，按现有 Noetic 工作空间流程部署本版 Orange 的板端文件，包含 `config/monitor`、场地、`scripts/fusion.sh`、`map_manager`、`uav_relocalization`、`tools/orange_task`、`tools/warehouse_monitor` 和 `tools/uav` 的联动改动。沿用已有 ROS 环境、车桥、调平地图与配对、已编译工作空间和 tmux。板端系统 Python 要能导入上述依赖，验证命令为 `python3 -B -m tools.orange_task --help`。无须在板端安装 Electron。

1. 把受信发布者的 **publisher.pem 公钥** 放到板端运行用户的 `.config/orange-task/publisher.pem`（相对于用户主目录），并在桌面应用的设备设置中选择同一份公钥。不要将发布私钥加入任务、应用、板端或 Git。
2. 现场电脑使用独立 SSH 凭据，填写设备地址、端口、用户、工作空间和经可信渠道核对的 SSH 主机公钥 SHA256 指纹。SSH 私钥只在本机使用。设备须支持 SFTP。SSH 账号原有的系统访问权限独立于应用的只读任务限制。
3. 连接后导入签名文件。板端返回核对后的路线，桌面按点云指纹同步和缓存地图。离线或未校验视图只能浏览。仅打开文件、连接和预览不会派发任务、启动底座或切图。
4. 开始前现场人员必须明确授权本趟，确认净空、着地上锁、停车、CH6 低位和接管条件。一次确认后沿用现有 MN 单趟流程，启动底座可能自动收线，开包后可能自动发车。只按当下有效的操作提示配合 CH6 和飞手 POSCTL 人工解锁。状态不明时不得根据历史消息操作。
5. 已启动的趟次由板端持有，断线不代表停车或取消。恢复连接后核对原会话和趟次并接回，不重复开始。空中接管沿用原流程。地面收尾需等确认停车、着地上锁、绞盘 OFF 与写零、关包及底座关闭。既有终端的 `--status`、`--attach` 保留，不能同时占用一个单趟操作锁。

若需回退，按原流程先完整结束本趟并关闭底座，保留记录，恢复配套的旧版 Orange 板端代码，改用原终端或旧网页。新任务文件不能由旧执行器加载。

## 文件与接口

`.orangetask` V1 是最大 4 MiB 的未压缩 ZIP，仅包含规范 UTF-8 的 `task.json` 和对其原始字节生成的 64 字节 Ed25519 签名 `signature.ed25519`。制作工具写入版本、机图 SHA、场地与标定签名及所选策略或历史模板指纹。桌面和板端分别验签。执行中不重新解释聊天附件、YAML、脚本或用户提供的命令。

`.orangemap` V1 同样使用固定顺序的未压缩 ZIP，成员为 `map.json`、`signature.ed25519`、`map_world.pcd`。签名覆盖清单原始字节。清单绑定 `schema`、`site`、`siteSignature`、`title`、`mapId`、`mapSha256` 和 `mapFromUavMap`。桌面核对签名、PCD 摘要和格式，拒绝额外成员。地图包不发给板端。

`.orangemap` V2 在上述三个成员之后增加 `rack.json`。清单的 `schema` 为 2，签名同时覆盖 `rackSha256` 字段，即 `rack.json` 原始字节的 SHA-256。模型自身的 `schema` 为 1，重复绑定场地、标定、机图、点云和外参。模型上限为 4 MiB、1,024 跨、8,192 根梁。沿架坐标通过 `XY = origin + R(yawDeg) × [u, v]` 转入联合 `map`，梁柱框为 `[u0, u1, z0, z1]`，Z 已是联合图高度。每面按入口到端墙排列，相邻跨共柱。地图版本变化不影响任务和网关 V1 协议。

桌面经 SSH 启动 `python3 -uB tools/orange_task/gateway.py`，一条长连接使用 UTF-8 JSONL。请求为 `{"id":"…","op":"…","params":{}}`，回复带相同 `id`、`ok` 以及 `data` 或 `error`。异步 `status` 事件使用 `event` 和 `data`。接口版本 1，与旧控制台的内部协议分开。只提供固定操作。

| 操作 | 参数与行为 |
| --- | --- |
| capabilities | 返回协议版本、能力与场地身份。独立巡检需要 `aisle-profiles-v1`。场地可附 `siteSignature` 和不可用原因 `blocked` |
| import | `archive` 为 base64 任务文件。完整预检，返回冻结前的 `planId`、地图库路径及变换、站点、转场和路线版本 |
| start | `planId`、唯一 `requestId`（32 位小写十六进制）、`confirmed=true`。一次性消费当前连接的预览，复验签名与版本，启动独立进程 |
| status | 查看单趟状态、进度、模块、位姿与动态提示。主动回执扣除往返时间，推送不能延长解锁提示 |
| current | `session` 和 `tripId`，只读原趟计划 |
| attach | 相同两项，接回原趟，禁止重发准备或派发 |
| finish | 相同两项，仅本趟操作方在地面请求收尾。空中拒绝，不排队 |
| events | 需 `diagnostics-v1`。按 `session`、`tripId` 和非负整数 `after` 只读补取本趟事件 |

电脑从签名地图或板端取静态 PCD，在本地转换、抽样和绘制。新网关只取必要状态，飞行中不传静态图，不启动旧版点云、相机或视频监看。断开 SSH 不会回收板端底座。话题过期、坐标系不符时位姿留空。实测车姿、起降偏置和动态定位继续由原阶段复核。名义通道校验不证明实际 EGO 绕行或系留线动态净空。

独立巡检使用原车顶巡检执行器的目录前缀，旧模板沿用原 profile 前缀。`import_task.json` 保存本趟完整任务，`flight_*.json` 内的 `import_task`、`import_digest`、`import_preset` 和路线指纹用于区分同模板的不同任务。以这些字段归因，不从文件夹名推断点数。

### 1.3.3 故障和事件记录

`capabilities.features` 中的 `diagnostics-v1` 表示网关能够补取事件。协议版本保持 1，旧的 `logs` 文本列表和控制接口继续可用。只有新版桌面配合新版网关时才有完整的按趟查询能力。未取得会话，例如启动前验签失败时，以当前操作回执为准。

- `status.diagnostics` 为可选摘要。`latest` 是已保存的最后一个事件编号，`errors`、`warnings` 按事件条数统计。`firstError` 固定保留本趟首条明确错误，`lastWarning` 是最近告警。设备恢复、任务中止、人工取消、底座关闭均单独记录，已有的结果和说明保存在 `outcome`、`reason`。
- `events` 首次使用 `after=0`，以后传本机已连续保存的最后一个 `seq`。响应带 `session`、`tripId`、`planId`、`latest`、`events`，每页最多 32 条。核对身份后按序去重，未追上 `latest` 时继续读取。这是独立的只读查询，不经过操作权、底座或控制通道，不延长任何动作许可。
- 事件保留 `seq`、`source`、`level`、`text`，按实有数据提供 `time`、`module`、`phase`、`progress`、`station`、`point`、`code`、`policyVersion` 以及实测、门限、单位、次数和峰值。序号表示采集顺序，跨源时间不能证明因果。没有原始时间的记录由工作台注明本机接收时间。历史记录不重放遥控器动作提示。
- 单趟工作进程在独立线程读取底座滚动事件、确认关联的任务目录内的 `progress.jsonl` 和 `nav_test.log`，以及执行结果。沿用底座的原始等级和告警汇总，保留明确的任务异常及已有错误码，不按测量值重新判级。绞盘写出失败无法单独证明 TCP 超时或设备执行结果。
- 事件与读取位置一起保存在当前系统启动周期的 `monitor-events` 缓存。SSH 断开后单趟进程继续采集，重新连接可补取仍在缓存中的本趟事件，包括已结束的趟次。窗口缺失、日志损坏或保存失败时，`incomplete` 标记记录不完整。底座滚动窗口本身可能已覆盖较早事件，现场排查仍需按原始日志和录包复核。缓存和桌面历史不作为派发、接回或收尾依据。

## 验收

```bash
RACK_RESULTS="$RACK_RESULTS" python3 -B -m unittest tools.orange_task.test_task tools.orange_task.test_aisles tools.orange_task.test_rack tools.orange_task.test_diagnostics
python3 -B -m unittest discover -s tools/warehouse_monitor -p test_import_route.py
```

第二方未授权、重复请求、过期解锁提示、未知坐标系、签名和版本变化、模拟断线与收尾均须单独验证。实机分开做空闲连接与地图、地面受控验收、授权后的单趟验收。性能对照应固定场地、路线、档位和录包方案，分别记录桌面断开与仅状态监看时的板端 CPU、内存、网络、定位频率、规划延迟和控制周期。可选点云和视频尚未接入，后续单列测量。各指标仅供对照，不新增中止门限。
