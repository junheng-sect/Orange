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
