# 库位航点 EGO 离线复核

使用开发机的断网 Noetic 容器。读取两张调平图、库位策略、独立扩展先验和六次历史位姿，逐点调用实际 EGO 的 `check_trajectory`，同时核对局部栅格回读、控制器边界和先验指纹。全程 `enable_output:=false`，无设备或网络挂载，无任务签发。

在仓库根目录运行。使用原 V2 的独立机图副本及[库位规划工具](../README.md)生成的两图 `data.json`。V3 只检查设计点，旧版数据还包括备选视角。需本机已有[离线编译镜像](../../../docker/noetic-build/README.md)。临时编译目录和 EGO 输出目录独立于原始地图和测试任务。

```bash
WORK=$(mktemp -d)
RUN=dist/rack-v3
HISTORY="$LOG_ANALYSIS_DIR/outputs/2026-12-25/MN_调平Z复盘"
REG="$LOG_ANALYSIS_DIR/outputs/2026-12-27/1228_Monitor两图八任务/verification/registration.json"
bash tools/rack_inspection/ego_probe/build.sh "$WORK"
bash tools/rack_inspection/ego_probe/execute.sh "$WORK" "$RUN/output" dist/rack-v2/maps "$HISTORY" "$REG" "$RUN/ego-views"
```

`build.sh` 只复制需要的本地代码和配置，使用容器内的 `/ws` 编译。修改规划代码、任务策略、栅格资源或场地配置后应新建临时目录重编。只变更候选坐标时，可复用同一编译副本。第二步只读挂载已编译的副本、工具和机图，两个独立容器各自用私有 ROS Master 计算一张图。

## 结果与边界

- `ego-views/S` 和 `ego-views/D` 分别存放单走廊、双走廊结果。各自的 `validation.csv` 主视角和每个备选视角各六行，含历史编号、联合图坐标、里程计坐标和原始判定。配套 `meta.json` 包含地图、先验与 CSV 指纹、历史次序及实际栅格参数。复核数据独立保留，V3 布局及出图不读取这些结果。
- 每次变换的 `centers.csv` 包含控制点及机体包络的综合结果。`outside flight volume` 或地图过期会阻止输出汇总。未知、膨胀占用和空闲按原有查询结果保留。最后一组额外检查每排两端和高处主视角的代表性站内线段，收到首条样条、复核两端位置后取消。点级检查和这些段的抽测均未验证全程动态轨迹或设备。
- 使用 0.1 m 网格和柱状膨胀。40 × 17 × 8.5 m 共 578 万格，中心在 `uav_odom` 的 X=10 m，原点仍在网格内。85 层由 128 位柱存储，保持原 XY 和 Z 膨胀范围。偏置、柱状膨胀启用状态和实际层数由 C++ 在分配成功后回读，缺失或不一致时禁止按库位策略派发。
- 真实地图先验提供空间证据。合成里程计和远离通道的一束合成回波维持时间更新，双图采用配准迁移后的历史变换。`summary.json` 记录 EGO 进程峰值内存、更新耗时、状态间隔及抽测段延迟。性能数据仅代表开发机与该稀疏输入，板端实际负载和现场净空仍需独立验证。

## 虚拟墙对照

单廊及双廊第一廊使用 `aisle-virtual`，双廊第二廊使用 `aisle-virtual-second`。模型按各面实测货架前缘极值向通道外扩 0.10 m，仅在生成时计算一次。突出货物不改变架面基准。通道内部的历史回波和车图像素不再投影为永久障碍。地面另核验车图占用和未知格，空中按原实时感知流程处理，随动段不具备独立的空中点云检查。机体旋转包络与 EGO 膨胀各自从控制点计算，不相加。净空盒的边界也可能先于架面限制通行。

在仓库根目录执行。制模读取两张原始点云、实测库位及车图，使用 `dist/rack-v3/output/single_aisle` 和 `dist/rack-v4/double_aisle`。默认输出未审核模型。核对各区顶部、低位回波、车图占用格及残差后才可用 `--reviewed` 重新生成，更新场地文件和绑定指纹后重做验证。常规巡检复用已审核模型。

```bash
python3 -m tools.rack_inspection.build_virtual_walls --out dist/wall-review
python3 -m tools.rack_inspection.compare_virtual --maps "$BASELINE" --history "$HISTORY" --registration "$REG"
VIRTUAL_WALLS=1 bash tools/rack_inspection/ego_probe/execute.sh "$WORK" "$SURVEY" "$ISOLATED" "$HISTORY" "$REG" dist/ego-virtual
python3 tools/rack_inspection/ego_probe/check_virtual.py dist/ego-virtual
```

- `BASELINE` 按 `<aisle>/uav/<map_id>/` 存放完整对照副本，含指纹匹配的旧 `prior_grid_rack.bin`。对照用的旧文件仅供旧策略读取。
- `SURVEY` 下分别放置上述两版的 `single_aisle/data.json` 和 `double_aisle/data.json`。`ISOLATED` 按 `<map_id>/` 放置定位点云、元数据和重定位缓存。保留各场地配置、结构墙与匹配的地面车图裁片。缺少车图时须拒绝车轨预检。
- `*.diff.csv` 按检查项列出任一策略拒绝的区段。进站与相对起飞高度单列于 `separate`，须结合实际起点复核。`projection.csv` 对水平历史变换逐点复算旋转体素外包盒及膨胀邻域，记录命中的一个障碍盒。仅适用于该静态回放，出现未知或额外动态障碍时报告差异。

## 增量地图与滚动窗口

在场地 YAML 的单个巡检策略中设置 `map_backend`，与 `planning` 同级。省略时沿用原模式。通用库位策略可显式选择 `incremental`。点云滚动窗口用于独立签名的 16 至 19 号，普通任务不可用命令行覆盖。虚拟墙继续支持 `rolling`。选择结果进入策略签名，改动后重新生成任务。未完成板端验证时仅用于断网回放。回退时恢复原策略与匹配的原签名任务。

| 模式 | 地图及碰撞查询 |
|---|---|
| column | 原固定窗口，柱状全图膨胀 |
| incremental | 固定窗口，永久墙静态膨胀，其他占用按引用计数更新 |
| rolling | 增量模式，16 m × 16 m 环形窗口，保留任务设定的完整 Z 范围 |
| concurrent | 此探针仅在关闭控制输出时使用滚动窗口与独立地图队列。17 号只作离线对照。当前 18、19 号点云任务使用 rolling，保留签名、模式和会话检查 |

`prior_grid_rack.bin` 中的先验占用仍可被实时空闲射线清除。只有虚拟墙模型的障碍盒属于永久墙。滚动窗口在整数体素格点上移动，移出时丢弃实时证据，折返时，墙版重新查询场地模型，点云版从初始对齐时生成的 0.1 m 只读三态栅格恢复先验。重叠区保留实时融合结果，未知格不会因移窗变为空闲。远端航段在窗口内查融合结果、窗口外查静态先验，未进入窗口的目标在接收回执中带有 `pending_verification`。规划器只交付局部核验后的样条。整段查询服务超窗返回未通过。

断网回放使用上文的变量，工作副本须编译当前版本。每次使用不同的输出目录。三种模式都可运行逐点比对，长航段场景使用指定的单廊历史变换和合成输入。

```bash
export VIRTUAL_WALLS=1
for mode in incremental rolling concurrent; do
  EGO_BACKEND="$mode" bash tools/rack_inspection/ego_probe/execute.sh \
    "$WORK" "$SURVEY" "$ISOLATED" "$HISTORY" "$REG" "dist/ego-$mode"
  python3 tools/rack_inspection/ego_probe/check_virtual.py "dist/ego-$mode"
done
EGO_SCENARIOS=1 EGO_BACKEND=concurrent bash tools/rack_inspection/ego_probe/execute.sh \
  "$WORK" "$SURVEY" "$ISOLATED" "$HISTORY" "$REG" dist/ego-scenarios
```

常规逐点回放用远离检查点的稀疏合成射线维持时序，滚动模式会移动传感器以覆盖候选点。检查点之间的跳转不代表真实飞行速度。场景回放另用理想跟踪模拟 10 m 航段，注入一次起点占用和两次终点占用，最后停发定位和点云检查就绪撤销。每次连接或计算超时均按失败处理。

`summary.json` 保存样条与状态间隔、内存、初始化、点云更新、滑窗、射线、增量膨胀、快照提交及占用翻转统计。点云更新包含滑窗、射线和膨胀，不含单列的并发提交时间。时间单位为 ms，`flips` 为次数。各阶段分位数不能直接相加。多进程同时跑图只适合比对功能，性能对照应串行运行。
