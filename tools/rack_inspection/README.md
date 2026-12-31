# 库位航点 · 双走廊 V4 与单走廊 V3

从两张调平点云量测库位，生成独立 HTML、编号立面图、覆盖图和 CSV。蓝点代表相机光轴落点。工具不连接设备，不签发任务。规划范围、实时 EGO、车机与系留检查沿用各自执行配置。

## 结构墙与车图核验

结构墙沿用单廊 V3、双廊 V4 的实测货架前缘，向通道一次外扩 0.10 m。端墙、入口外界和货架定义永久结构，`rooms` 约束通行区域及其地面、顶面。单廊入口在沿架坐标 u = 29.60 m，双廊包含第一廊、第二廊和入口 K 横向通道。沿架坐标和控制器的局部规划边界各自独立。

通道内的历史回波数量和车图占用仅进入审计报告。生成器不再写入独立的 `cloud*` 或 `grid*` 障碍盒。车辆仍按任务绑定的栅格检查占据格和未知格，飞行中由实时感知更新障碍。清理静态障碍盒后仍需核实现场净空。

在仓库根目录准备 `maps` 内两张配对调平点云和对应的 V3、V4 测量结果。先生成未审核版本，核对两份 `*.audit.json` 中的架面、入口、端墙和顶部，再用相同输入加 `--reviewed` 重建。脚本只写入给定的输出目录。切换时一并更新对应场地的 `virtual_walls.sha256`，复核使用该墙的签名任务和板端实际加载结果。

```bash
python3 -B -m tools.rack_inspection.build_virtual_walls --out dist/structure-review
python3 -B -m unittest tools.rack_inspection.test_structural_walls -v
```

单测对照已配置版本。若测量文件未安装，只有从测量重建的用例跳过，结构和单廊车轨检查仍运行。核对补洞版 B-clear 时用当前任务绑定的车图，测量原图与补洞版指纹不同。

## 双走廊 V4

新双廊任务从 `dist/rack-v4/double_aisle/航点坐标.csv` 选点，图表入口见[单双走廊点位图](../../单双走廊点位图.md)。单廊继续使用 V3 简化版。D05、D06 从 1.2.0 起使用 V4。D01–D04 保留原签名坐标。旧任务的同名站点和行号可能对应不同 XY，复盘需带上点位版本。

在 Orange 根目录运行。输入为下文完整 V3 双廊量测目录，含 `data.json` 和四份点云切片。默认从 `dist/rack-v3/output/double_aisle` 读取，也可从主库指定。使用现有 Python 环境和中文字体，通道核验另需当前 B-clear 机图、库位先验、历史位姿及配准。浏览器复核需要 Node.js 能加载 `playwright-core`。

```bash
set -e
V3="$LOG_ANALYSIS_DIR/outputs/2026-12-27/单双走廊_库位航点_V3/double_aisle"
V4=dist/rack-v4/double_aisle
python3 -B -m tools.rack_inspection.v4 --source "$V3" --out "$V4"
python3 -B -m tools.rack_inspection.verify_routes_v4 --out "$V4"
RACK_V4_RESULTS="$V4" RACK_V4_SOURCE="$V3" python3 -B -m unittest tools.rack_inspection.test_v4 -v
node tools/rack_inspection/check_v4_viewer.cjs "$V4" "$(command -v google-chrome)"
```

- V4 只取 V3 各站沿架坐标，首廊端墙两站已包含向入口的 0.17 m 调整。按每跨实测前架面放置车站和无人机控制点，二者共用 XY，法向架距 1.196 m。按相机外参计算光心和画幅，水平正拍时光心距架 1.000 m。不调用逐点退距补边。
- 每面独立蛇形编号，左排向端墙，右排向入口。固定行 02–08 取自双图调平后的左右排原间距对照，D1L 的 B10 仅留 05–08。完整 ID 如 `D1L-B12-C01-02`。按车站分组读坐标表，车头与机头航向分别取 `车yaw_deg` 和 `yaw_deg`。截取路线时按出发方向和低位衔接重新定升降顺序。
- `跨廊参考点.csv` 的 K-A、K-B 保持沿架 u=25 m，各自对齐 D1R、D2L 的入口车道，联合 map Z=1.20 m。这两点独立于 908 个巡检点。跨廊需从 D1R 02 行到 K-A，停稳升至 1.20 m 后到 K-B，抵达 D2L 首站再降到 02 行。
- 正面覆盖按同跨全部画幅在每个净开口内的并集计算，排除底层和 B10 下方开口。光轴落梁柱或落在底层的点仍保留，`库位` 留空，查看 `光轴落点` 和 `光轴落梁柱.csv`。区域漏拍见 `盲区明细.csv`，点云深度与遮挡候选见 `未入镜回波.csv`。不沿用 V3 的逐格覆盖要求。
- `--step design` 重算设计和覆盖，`--step render` 只重画并导表。通道核验输出单独的 JSON 和失败段 CSV，分开检查各排、端墙低位换面和 K 通道参考段。点位库不定义整仓连续任务，实际路线须单独带图预检。

## 生成 V3 两图

在 Orange 根目录使用 Python 3.12、NumPy、SciPy、Pillow、PyYAML 和 Noto Sans CJK 字体。两图需现用调平点云及其标定。双图第一廊以单图配准复核低梁，配准也用于固定间距对照。下例使用实验主库的 `LOG_ANALYSIS_DIR`。

```bash
set -e
export OPENBLAS_NUM_THREADS=1
SOURCE="$LOG_ANALYSIS_DIR/outputs/2026-12-27/1228_Monitor两图八任务"
REG="$SOURCE/verification/registration.json"
OUT=dist/rack-v3/output
python3 -B -m tools.rack_inspection --registration "$REG" --out "$OUT"
```

- `--map single_aisle` 只算单图，无需配准。只算双图用 `--map double_aisle`。
- `--step measure` 只生成各图的 `data.json`、`checks.json` 及点云切片。`--step render` 直接从上述产物重画。使用独立的 V3 目录，不混入 V2 结果。
- 点云仅用于测量结构和画幅设计。主流程不加载 EGO 验证表、历史位姿或占据先验，不横移、降高或剔除通行证据不足的点。几何结果与历史通行检查分开保存。
- 原 V2 全套输出、脚本及旧版命令位于主库 `outputs/2026-12-27/单双走廊_库位航点_V2/`，按其中的 `source/tools/rack_inspection/README.md` 配套复算。V3 不读取 V2 的预检状态。

## 布局和图例

- S1、D1、D2 分别为单廊、双图第一廊和第二廊。L/R 为从入口面向端墙的左右排。B 跨号从入口起，L 层号从地面起，C 列号从该跨端墙侧起，R 行号从该格下方起。用完整 ID 对应同一拍摄点，图中的数字是本版架面内拍摄顺序。
- 点击蓝点可查编号、车站、XYZ、航向、梁柱边距、光轴和画幅。点选「看全画幅」检查四边。缩放后显示点序。固定间距对照将历史 02 行向上下外推每面 30 列 × 10 行，含原任务未用行列。红十字只标记对照方案的光轴落梁柱位置。
- 按相邻立柱内缘和横梁上下沿量测净开口。两图第一廊左排 B10 最下方开口排除，不参与面积统计，原层号保持。每跨各层共列。按约 20% 重叠和 OV13855 标定画幅确定列数及中层行数。
- 顶格按每跨实际最高梁识别，空位也有两行。首廊左排光轴联合 map Z 为 6.35 和 7.13 m，其余四面为 6.75 和 7.53 m。底格按实测地面加 0.75 m 放置控制点，光心高于控制点 0.053 m，水平正拍。为覆盖边缘或外伸回波，只沿架面法向退距。顶格同列两点共用所需的较大架距。
- 车道距同排架面中值 1.78 m，首廊端墙侧首车站沿用原 0.17 m 前移。按列交替升降，先后访问中层最低和最高点作为进出站端点，反向列顺序相反。底层与顶层只在停车后拍摄。`换站明细.csv` 列出各架面内换站两端，不串联跨排、跨廊动作。
- 车机坐标使用各自场地联合 `map`，长度单位 m，角度单位度。沿架轴 u 向入口递增。用本格自有画幅的矩形并集和不大于 1 cm 的网格分别验证面积、四角、边和接缝。架面向通道 0.285 m 到向架内 0.34 m 的回波另按实际深度和原图畸变复核，架后回波的射线还需穿过本格。相同点云用于设计与复核。实际货物互挡、低层车顶遮挡、姿态、模糊和识读效果须靠实拍验证。

## 附加复核

只从 V3 现有点中选取简化版时运行下列命令。输入为含点云切片和 `data.json` 的完整 V3 结果，输出使用独立新目录。各列顶格保留原较低一行，底层去除，蓝色数字沿用 V3 序号。重新统计非底层正面覆盖率，顶层实际缺口可在交互图勾选「覆盖」查看。

```bash
python3 -B -m tools.rack_inspection.simplify --source "$OUT" --out dist/rack-simple/output
```

## 库位先验与范围复核

双廊库位先验在 `uav_map` 的 X 范围为 -7.5 至 26 m，含出口 K 通道。Y、Z 范围沿用 -1.5 至 8.5 m、-1 至 8.25 m。5 cm 栅格共 24,790,000 格。单廊沿用原范围和建图抽样。用原始建图包在独立目录生成，按需传一种或两种场地的参数。

```bash
PLANNING_MAPS=dist/rack-planning/maps
OPENBLAS_NUM_THREADS=1 python3 -B -m tools.rack_inspection.prior \
  --double-bag "$DOUBLE_BAG" --single-bag "$SINGLE_BAG" --out "$PLANNING_MAPS"
```

双廊按建图抽样步长拆分原始回波。先用原抽样复现轨迹、动态剔除和补充去人索引。其余相位独立执行同一套过滤，并排除原世界坐标系内已剔除的动态格和补充去人格。所有相位共用原时间轴和同一套射线遍历，同一秒内的重复穿越只记一次。保留原射线距离、端点保护、占用优先及未知判定。重建不修改原始点云、默认先验或实时 EGO。

核对生成的 `prior_grid_rack.bin` 与对应场地 `config/monitor` 中的指纹。双廊的两种库位策略共享此资源，旧库位任务需使用其原配套版本，或在新先验上重新预检后签发。旧版 V2 输出和配置仍按存档配套复算。

以下命令只读取已生成的坐标，不参与布局。范围表用六组历史坐标变换核对空间边界。占用检查另用带图的任务预检和 [EGO 实验工具](ego_probe/README.md)。

```bash
V2="$LOG_ANALYSIS_DIR/outputs/2026-12-27/单双走廊_库位航点_V2"
HISTORY="$LOG_ANALYSIS_DIR/outputs/2026-12-25/MN_调平Z复盘"
python3 -B -m tools.rack_inspection.check_original "$SOURCE/sources" "$OUT"
python3 -B -m tools.rack_inspection.compare "$V2" "$OUT"
python3 -B -m tools.rack_inspection.check_bounds --out "$OUT" --history "$HISTORY" \
  --registration "$REG" --planning-maps "$PLANNING_MAPS"
```

## 回归

光学单测另用 OpenCV。浏览器测试需要可加载的 `playwright-core` 和 Chrome。检查桌面及手机宽度、全部库位与光轴命中、底层和顶层画幅、灰色排除区、对照切换及离线访问。

```bash
RACK_V3_RESULTS="$OUT" python3 -B -m unittest tools.rack_inspection.test_design \
  tools.rack_inspection.test_layout.OpticsTest tools.rack_inspection.test_geometry -v
node tools/rack_inspection/check_viewer.cjs "$OUT" "$(command -v google-chrome)"
```

若同时复核 V2 存档，把 `RACK_RESULTS`、`RACK_EGO` 和 `RACK_MAPS` 分别指向旧版数据、EGO 检查表目录和独立地图副本。V3 数据只传给 `RACK_V3_RESULTS`。
