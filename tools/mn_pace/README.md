# MN 调平巡检的离线提速对照

`compare.py` 使用 EGO 回环轨迹、当前仓库的 M65 控制器和 Orange-Sim 底盘响应模型，估算右排 15、56、42 点的进站与巡检时间。复算不连接 ROS 或设备。现场任务的适用范围见 [MN 终端](../warehouse_monitor/README.md#mn-155642-点提速对照)。

## 用已有轨迹复算

本机需要 Python 3.11+、NumPy、PyYAML 和支持 C++14 的 g++。`SIM` 指向含 `src/orange_sim_bringup/m65_response.py` 的 Orange-Sim 工作区，`OUTPUT` 指向保存 `loops` 的目录。建议每次使用新的输出目录，避免覆盖旧的 CSV。

```bash
python3 -B -m unittest tools.mn_pace.test_compare
python3 -B tools/mn_pace/compare.py --sim "$SIM" --loops "$OUTPUT/loops" --out "$OUTPUT/model"
```

`loops` 下的 `standard`、`shadow`、`s0` 至 `s4` 和 `velocity` 各提供一份 `trace.json`。每份依次包含上升和下降 0.76 m、上升和下降 1.52 m 的同列轨迹。第五段用于验证普通航段恢复，不进入同列预算。若需重新生成，先按 [Noetic 验收说明](../../docker/noetic-build/README.md) 编译，在断网容器的工作空间根目录运行 `bash docker/noetic-build/test_mn_pace_loop.sh /out/loops`。该步骤使用独立回环 Master 及合成反馈。

## 怎么比较

每条路线按三组传感器采样相位运行以下 16 个情景。同一组内使用相同车姿、轮速采样条件和指令反馈延迟。

| 情景 | 计时内容 |
| --- | --- |
| `standard`、`shadow` | 标准流程与旁路计时。先用两组独立采样分别做同轨迹等时检查。正式表中两者都用 s0 样条，避免把独立采样差异算作节时 |
| `A4`、`B1`、`B2` | 分别只复用中间站停稳证据、提前累计同列升降稳定时间、缩短额外悬停。仅用于离线拆分贡献 |
| `timing`、`motion` | 合并三项计时优化，再加入连续进站和动作衔接。仍使用 s0 样条 |
| `S1` 至 `S4`、`velocity` | 小车保持 C0，比较同列升降速度和加速度同时提高，或只将升降速度翻倍 |
| `S4C1` 至 `S4C4` | 同列升降使用 S4，比较四种小车速度档和对应随动参数 |

连续进站和专用换列复用 `ugv::mnProfile`，普通车令保留原值。随动参考用 `Pace.follow_config` 和 `follow_step` 计算。C4 的车端速度和加速度上限为 0.60 m/s、0.60 m/s²，水平随动为 0.90 m/s、0.80 m/s²。单测另核对只提车速的 V4，车端与随动加速度保持 0.30 和 0.40 m/s²。底盘响应仍使用独立的实测标定，高于 C0 的表现属于模型外推。

## 输出和局限

- `runs.csv` 共 144 行数据。`home_s` 单列地面进站，`inspection_s` 从首点动作到末点作业完成，包含升降、换列、停稳和各点停留。各项节时均相对同路线、同试次的标准档计算。
- `points.csv` 共 5,424 行数据。每个目标只记一次，换列时间记在新列首点。每组的 `air_s`、`drive_s` 和 `dwell_s` 合计应等于该组的 `inspection_s`。
- 车端按 50 Hz 控制、25 Hz 轮速和约 15 Hz 车姿更新。空中使用合成的 10 Hz 延迟反馈。计时不含起降、人工操作和整机调度延迟，也未模拟真实 PX4、绳张力、负载或无线链路。模型误差和节时需用独立实测验证。
