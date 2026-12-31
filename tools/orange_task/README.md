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
- 新路线使用标准速度。原有调平右排 15、56、42 点提速实验，可给 `template` 追加 `--pace pace.yaml`，其中包含 `mode`、`uav_level`、`ugv_level`、`velocity_only` 四项，见 [Pace](../uav/mn_pace.py)。改动原版任一站、航点、顺序、朝向或悬停时间后，必须去掉 `pace`。现场不提供调速，默认不拍照，不扫码。签名终端任务 D05S2C3T 和 D05S2C3TV 可按趟开启逐点拍照。
- 每趟从小车实测位置驶向第一站，车停稳后逐点巡检。换站时先回到车顶随动位，沿用上一站末点高度，按需要转向、直行、对正。最后一站精准返顶。点位间仍需满足车侧通道、局部规划窗口、机体和系留约束。V1 没有独立的车机并行路径编排功能。

## 独立巡检和离线地图

**新双走廊任务选点**　使用[双走廊 V4 点位库](../rack_inspection/README.md#双走廊-v4)的 `航点坐标.csv`。车站与机位共用 XY，正拍光心架距 1 m，双廊的 K-A、K-B 过渡点从同版 `跨廊参考点.csv` 单独读取。按趟核对升降次序、低位换面和完整通道。单走廊点位仍用 V3 简化版。D01–D04 保留原路线，Monitor 预览版为 1.0.2。D05、D06 使用 V4，Monitor 离线预览版 1.2.6 与终端版 1.2.7 共用站位和航点，只有终端版匹配发行摘要。

从 1.1.0 起，签名文件中的 `stations` 完整定义路线和逐点悬停。使用 `aisle-*` 策略时，签发、复验、准备、派发和任务进程只读取对应的场地、静态资源及本次快照，不按点数选取航点。双廊 18 号从已签名的 D07 原件提取右排 29 站，起点与重定位区沿用 15、16 号。旧 `uav_mn_four*` 模板继续支持原有任务。开发端可从 `template` 导出后把 `profile` 换为下表中匹配的策略，再填写目标地图下的坐标、名称、编号和版本。独立策略使用标准速度，仅 D05S2C3、D05S2C3T 和已登记的 14 至 19 号终端测试件允许固定的 `pace`。

| profile | 使用场景 |
| --- | --- |
| `aisle-short` | 短距离、低层巡检，使用 PNC 到站策略 |
| `aisle-long` | 连续换列，按场地选择车图范围、先验与规划窗口 |
| `aisle-high` | 七层巡检，独立高位先验与高度窗口 |
| `aisle-scan` | 低层换面，沿用原双面任务站位、规划和返顶策略 |
| `aisle-rack` | 从第一廊进站的库位规划，双廊图支持显式编排 K 通道过渡站 |
| `aisle-rack-second` | 双图第二廊库位规划，从 K 通道对侧独立预检 |
| `aisle-virtual`、`aisle-virtual-second` | 地面同时检查库位车图和结构墙，空中采用结构墙与实时感知。第二廊仅供双廊使用 |

[单走廊资源](../../config/monitor/mn_four_level.yaml)和[双走廊资源](../../config/monitor/mnpq_bclear_level.yaml)不含巡检站序。双走廊原四种策略只配套第一走廊的任务区，使用 B-clear 与调平机图的全局外参。不可只改 `site` 复制坐标。双走廊专用先验 `prior_grid_mn.bin` 来自该机图原包，使用现有高处射线范围和配套去人索引，边界在 uav_map 下为 (-8.70, -4.00, -1.05) 至 (27.90, 4.00, 6.50) m。默认 `prior_grid.bin` 同时保留。

两个库位策略默认用于[离线规划与核验](../rack_inspection/README.md)，使用与各自场地配套的 `prior_grid_rack.bin`，需要支持 85 层柱状膨胀的 EGO 和配套启动脚本，并核对实际网格中心、启用状态及层数回读。双廊库位先验包含出口，另两种文件 `prior_grid.bin`、`prior_grid_mn.bin` 不能替代它。任务文件仅绑定资源指纹，导入桌面不会同步板端先验。变更库位先验时，原库位任务需重新预检并签发。普通单廊和双廊短程、换列、高层、换面策略不继承此变更。

跨廊时按经过的实际折点显式加入过渡站，每站至少一个车顶上方低位目标，计入软件航点总数。转场保持出发站末点高度。不得直接连接货架两侧的站位。需核查完整车轨、机体、系留和局部规划窗口，离线结果不代表板端性能、续航或现场净空。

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

桌面已预装配套公钥时可直接使用。在新版 Monitor 的「场地初始化 → 设备设置」核对连接和发布者公钥。在「场地初始化」内打开机图库或任务库，分别导入 `.orangemap` 和 `.orangetask`，两种文件都支持多选。选择地图后点选匹配的任务，模型与点云可独立显示。实机派发前须连接设备并取得当前预览。未预装机图时联网预览沿用 SFTP 下载静态点云。导入不会修改设备地图或自动启动。

### 双走廊终端任务版本

D05 和 D06 的 1.2.7 终端件沿用各自 1.2.1 的站位、航点和悬停策略。换图后只更新了版本号、场地签名和策略摘要。两项标准任务均未在 1.2.7 版本实飞，旧版签名件不能用于新图。

- [D05S2C3 1.2.8](../warehouse_monitor/README.md#d05s2c3-车机提速实验) 从 D05 1.2.7 派生，沿用 `aisle-rack` 与 `prior_grid_rack.bin`，仅站内升降和直行随动提速。
- [D05S2C3T 1.2.9](../warehouse_monitor/README.md#d05s2c3t-分段计时实验) 从 1.2.8 派生。签名任务中的 40 个中间点各悬停 0.5 秒，16 个首末点各悬停 1 秒。逐点拍照按趟选择。

两项提速任务均已实飞。执行端按整包摘要核对任务、地图、档位和悬停配置。通用 `--pace` 入口不能选择这两项实验档。Monitor 仍只允许预览双廊原 ID 任务。

#### 14 号对照与结构墙回退版

由已验签的 D05S2C3T 1.2.9 派生，完整保留站点与计时。独立的 `aisle-rack-virtual` 策略将地面栅格、虚拟墙模型、固定增量模式和规划窗口一并绑定。地面采用补洞栅格及墙体双重检查。空中仅用虚拟墙作为静态先验，并继续融合实时观测。详见[验证步骤](../warehouse_monitor/README.md#d05s2c3tv-固定窗口增量与虚拟墙实验)。

在制作机上使用与原版相同的发布者，指定已安装终端任务的目录、完整双廊机图目录及独立输出目录。私有签名件不入库。

```bash
python3 -B -m tools.orange_task d05s2c3tv "$TERMINAL/D05S2C3T.orangetask" "$OUT/D05S2C3TV.orangetask" \
  --public-key "$KEYS/publisher.pem" --key "$KEYS/publisher.key" --map-dir "$DOUBLE_DIR"
```

14 号仍从 `D05EGO.orangetask` 的旧虚拟墙集合读取，要求三项成员完整且逐项摘要一致。旧 15 号 `D05S2C3TV` 供显式虚拟墙回退。原 `s203-ego` 和 `d07-ego` 制作入口仅重建旧结构墙版本。保留旧集合、签名件、配套代码与墙模型，不可改名替代点云任务。

```bash
python3 -B -m tools.orange_task d05-ego "$OUT/D05S2C3TV.orangetask" "$OUT/D05EGO.orangetask" \
  --public-key "$KEYS/publisher.pem" --key "$KEYS/publisher.key" --map-dir "$DOUBLE_DIR"
```

### 15 至 19 号点云先验任务

现场按 15 → 16 → 18 → 19 验收，17 号仅离线留存。每项使用独立的签名文件，只通过 SSH 终端启动。五项均沿用 S2/C3、分段计时，每列首末点悬停 1 秒，中间点 0.5 秒。下降收线未确认时按原保护补足。地面检查原车图的占用格和未知格，空中使用对应点云先验与实时观测，无需虚拟墙。随车 FOLLOWING 时没有独立的空中实时轨迹复核，现场仍须确认两侧、上方和绳路净空。

| 阶段与发行件 | 规划 | 路线和拍照 |
| --- | --- | --- |
| 15 · D05P15 1.2.12 | 40 × 17 m 固定窗口增量 | 沿用 D05S2C3T 1.2.9 的 56 点，拍照 |
| 16 · D05P16 1.2.12 | 16 × 16 m 滚动窗口增量 | 同 15 号 |
| 17 · D05P17 1.2.12 | 地图并发，仅离线 | 同 15 号 |
| 18 · S203P18 1.0.3 | 串行滚动增量，85 层 | 第一廊原起点，PNC 站位，向入口 K 扫右排共 29 站 203 点，不拍照 |
| 19 · D07P19 1.3.6 | 串行滚动增量，85 层 | 入口 K 独立重定位，PNC 站位，左进右出 58 站 406 点，不拍照 |

新旧 18、19 号沿用文件名，须配套更新签名件和程序。原单廊 18 号 1.0.2 及旧并发版 1.0.1、1.3.5 仅用于历史解码和整套回退。预检计划前缀应为 18 号 `772716b4fb71`、19 号 `40b55d5369d7`。

15～19 号均按双廊 B-clear 补洞车图与 `prior_grid_rack.bin` 预检，均为 85 层。18 号从 D1R-B11-C01 扫到 D1R-B01-C03，末站从 08 行降回 02 行，采用 standard，未使用 K 点起飞区。19 号从 D07 1.3.3 原件派生，在第 175 点后逐行回降再跨过 B10，第 203 至 204 点在端墙低位换排，第 406 点后逐行回降，保留 standard。每次回降六段，均不计入巡检点数。

在制作机指定原发行件目录、空输出目录、已授权发布者密钥及配套完整机图。每次生成时验签原件、复核地图和任务，写出后按阶段再次验签模拟。只交付签名任务和运行所需资源，私钥留在制作机。

```bash
for code in D05P15 D05P16 S203P18 D07P19; do
  case "$code" in
    D05*) src=(--source "$TERMINAL/D05S2C3T.orangetask"); map="$DOUBLE_DIR" ;;
    S203P18|D07P19) src=(--source "$TERMINAL/D07.orangetask"); map="$DOUBLE_DIR" ;;
  esac
  python3 -B -m tools.orange_task point-ego "$OUT/$code.orangetask" "${src[@]}" \
    --public-key "$KEYS/publisher.pem" --key "$KEYS/publisher.key" --map-dir "$map" || break
  python3 -B -m tools.orange_task verify "$OUT/$code.orangetask" \
    --public-key "$KEYS/publisher.pem" --map-dir "$map" --simulate || break
done
```

### 双走廊深端局部补洞版

以 `maps/double_aisle` 下的 B-clear 测量原图为基准，只将中排货架深端缺口的 39 个空闲格改为占据。按 ROS 地图左下角起算，列为 383–385，行为 731–743，均含端点。PGM 文件头及其余像素逐字节保留，地图 ID、PBSTREAM、外参、机图、飞行先验和虚拟墙保持不变。用 [car_grid.py](../rack_inspection/car_grid.py) 的 `gap_pgm` 复算并核对源图指纹，避免整图重新量化。

换图时同步核对原始精度的 YAML、PGM 和定位文件、实际发布的全图、板端绑定及两份车图裁片。复核第二廊回点 1 经入口绕行、充电凹位和桩位进出。车图指纹变化会改变场地和策略摘要，须重新签发 Monitor 地图、D01–D06 预览件及[四份终端件](../warehouse_monitor/README.md#双走廊终端)。旧包只与旧图配套。

维护已有双廊图时，先备份原厂登记和整个地图目录。原厂按指定坐标添加普通导航点时可能重写同图充电桩的记录格式。写后须逐项复核系统点的类型、ID、坐标和原有登记，检查实际规划路径。不要对已有双廊图重做原 mnpq 的首次替换。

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

将生成文件放在板端 `~/.config/orange-task/mnpq_bclear_level.json`。未绑定时仅允许离线签发和模拟。任务签名保留原资产身份，设备计划使用真实车图 ID。原 ID 替换模式下，联网预览每次通过 M65 只读核对 PGM、PBSTREAM 和 YAML。车端离线或内容不符时拒绝预览。Monitor 网关及通用底座入口仍禁止启动原 ID 双走廊任务。修改绑定标志无法解锁。仅[双走廊终端](../warehouse_monitor/README.md#双走廊终端)可在专用签名、实际加载图及定位复核通过后执行指定路线。原导航点、初始点和充电桩不会恢复或参与这两趟进站。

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

### 签发无人车地图

在离线制作机上把复核后的二维栅格和定位文件放到同一目录。提供 `map.pgm`、`map.yaml`、`map.pbstream`，YAML 中的 `image` 使用相对文件名 `map.pgm`。如原图使用车端绝对路径，请在制作副本中调整，保留原始文件。签发使用已有的 Ed25519 发布者密钥，私钥留在制作机。

```bash
python3 -B -m tools.orange_task ugv-map "$UGV_MAP_DIR" measured.orangeugvmap \
    --name "仓库车图" --version 1.0.0 --key "$KEYS/publisher.key"
python3 -B -m tools.orange_task ugv-map "$EDITED_DIR" reviewed.orangeugvmap \
    --name "仓库车图" --version 1.0.1 --key "$KEYS/publisher.key" \
    --source-sha256 "$ORIGINAL_PGM_SHA256" --revision-note "修订导航栅格，保留原定位图"
```

输出文件须尚不存在。修订图必须附上来源摘要和修订说明。无修订说明时签为测量原图，可另附原包摘要。来源字段用于追溯，由制作方核实。签名覆盖清单原始字节，清单绑定三个文件的 SHA-256、名称、版本、来源、尺寸、原点、分辨率及栅格分类参数。固定顺序的无压缩 ZIP 成员为 `map.json`、`signature.ed25519`、`map.pgm`、`map.yaml`、`map.pbstream`。

支持 P5 八位灰度栅格、未旋转原点、六项平面 YAML 和二维 Cartographer v2 定位图。核对定位图结构和分辨率，允许导航栅格有单独修订。签发和验签不能证明几何配准、实车定位或通行条件。Monitor 在「场地初始化 → 车图库」中独立导入和预览，不会注册、覆盖或切换 M65 地图，也不改变 `.orangemap` 和 `.orangetask` 的匹配规则。

### M65 人工驾驶采集接口

JSONL V1 可选能力 `ugv-record-v1`。小车无需新建原厂地图。Monitor 连接 Orange Pi，板端以独立进程调用 [M65 录包器](../../scripts/rc_record/ugv_bag_recorder.py) 在车上记录 `/scan`、`/imu/data`、`/raw_odom`、`/tf`、`/tf_static`。沿用 06 的 30 分钟时限和录包器已有的空间要求。设备预检、起录与结束均不发送车辆运动指令。**先手动停车，再结束录包。**

| 操作 | 参数 | 行为 |
|---|---|---|
| `ugvCaptureCheck` | 空对象 | 检查设备占用、原始传感器、底盘安装变换和两端存储。比手持预检多返回 `vehicle`、`imu`、`odom`、`tf` |
| `ugvCaptureStart` | `id`、`name` | 申请独立采集，确认车端文件持续写入后才报 `recording`。同 ID 不重复开录 |
| `ugvCaptureStatus` | `id` | 空串查当前活动会话，给定 ID 查该次。状态字段沿用手持采集，增加 `odomCount`。路程、平面起点距离来自轮速估算 |
| `ugvCaptureAttach` | `id` | 断线后人工接回原会话，已有操作端时拒绝 |
| `ugvCaptureStop` | `id` | 请求当前会话收尾，等待封包、回传与校验完成 |
| `ugvCaptureRetry` | `id` | 仅在 `unknown` 时核实原录包，或在 `retry` 时重新回传已封包文件。不重开、不自动重发停止 |
| `ugvCaptureHistory` | 空对象 | 按时间倒序列出本入口已结束的记录 |

小车与手持采集、巡检底座互斥，另使用独立录包目录的 `.record.lock`。任一工作台启动采集后，所有连接先前的巡检预检均失效，须重新核验路线。工作进程和原会话独立于 SSH；断线不能作为停车或封包的依据。车端原包在 `/var/tmp/m65_mapping/<时间>_<id>/`，回传期间显示 `pulling`。板端按文件大小和 SHA-256 校验并检查话题及外参，保留 `~/test_data/m65_mapping/<时间>_<id>/newmap.bag` 和 `ugv_bag_meta.json`。会话索引在 `~/.local/share/orange-monitor/ugv-v1/`。可读但异常的记录标为 `partial`，供下载核查。车至板回传失败时保留原件，已封包的文件可以重新拉取；板至电脑的 SFTP 下载支持断点续传。

本机离线回归用 `python3 -B -m unittest tools.orange_task.test_ugv_capture tools.orange_task.test_ugv_map tools.orange_task.test_capture`，使用临时目录、测试密钥和模拟设备。

### 手持采集接口

JSONL V1 可选能力 `handheld-record-v1`。采集不要求预置场地、航线或发布者公钥。独立工作进程复用 [手持只录包流程](../../src/localization/uav_mapping/README.md#orange-monitor-手持采集)。采集占用底座锁与单趟任务锁，启动后所有连接均须重新取得巡检计划。断开 SSH 只释放本连接操作权，采集可以继续。未确认原始包关闭时请勿断电。

| 操作 | 参数 | 返回和行为 |
|---|---|---|
| `captureCheck` | 空对象 | 只读预检，返回 `lidar`、`storage`、`available`、`freeBytes` 和说明 `message` |
| `captureStart` | `id`、`name` | 启动独立会话并返回状态。ID 为客户端生成的 32 位小写十六进制串，同一 ID 不重复开录。空名称使用板端时间 |
| `captureStatus` | `id` | 空串查询活动采集，给定 ID 查询该次状态。无记录返回 null。不会取得控制权 |
| `captureAttach` | `id` | 人工核对后接回当前会话，已有其他操作端时拒绝 |
| `captureStop` | `id` | 只接受当前操作端对应的会话，重复停止不重复发送信号。收到请求后仍需等待终态 |
| `captureHistory` | 空对象 | 按时间倒序返回此入口已结束的记录，排除活动采集和未登记的旧包 |

状态字段包括 `id`、`name`、板端时间 `startedAt`、`phase`、`attached`、`message`、`elapsedS`、`pathM`、`distanceM`、`lidarCount`、`imuCount`、`bytes`、`directory` 和 `files`。未测得的数值为空。正常阶段从 `checking`、`initializing`、`recording` 到 `stopping`。终态为 `saved`、`partial` 或 `failed`。只在最终核验后提供可下载清单，每个条目含文件名、字节数和 SHA-256。下载由桌面通过同一 SSH 连接的 SFTP 完成，网关不接受任意文件路径或命令。

索引保存在板端 `~/.local/share/orange-monitor/handheld-v1/<id>/capture.json`，资料在 `~/test_data/mapping/<时间>_<id>/`。重连先查询原 ID，再人工接回。中断后若录制工作进程已退出且没有完成记录，保留目录并提示核查。历史资料被移动、替换为链接或长度变化时不再提供原清单。

本机隔离检查用 `python3 -B -m unittest tools.orange_task.test_capture`。测试仅使用临时目录、模拟采集进程和模拟底座，不启动 ROS 或设备。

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
