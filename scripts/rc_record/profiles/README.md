# 新增录包与分析专题

`base.yaml` 定义通用 ROS 话题和时间轴，`builtins.yaml` 列出原有分析的输入。每个新增专题可单独放一个 `.yaml` 文件。文件名不决定专题 ID。启动时会合并并校验全部配置，拒绝重复键、重名专题、错误消息类型格式、未知依赖及错误字段路径。

## 最短路径

1. 仅画数值曲线时，复制 [张力示例](../../../tools/bag_review/examples/tether_tension.yaml) 到本目录，按真实话题、消息类型、字段、单位和实测频率修改。模板是假设接口，默认未启用。复用已有话题时删除模板的 `topics` 段，只在 `sections` 引用原有名称。
2. 需要计算倾角、误差、时延等指标时，参考 [系留端点倾角](tether_angle.yaml)。把计算函数放在 [extensions](../../../tools/bag_review/extensions) 下的同名 Python 模块内，不用改网页、路由或菜单。使用已有图表与导出接口，算法自行处理掩码、时钟、坐标系和断流。
3. 在仓库根目录运行以下命令检查配置和测试。将示例 ID 换成实际专题 ID。如果需要新增 ROS 消息，先在板端构建对应的消息包，确保录包器能导入。已有 bag 可以直接重分析。
4. 将同一套 profiles 同步到录包和复盘检出，分别重启对应程序。仅为历史包新增分析时可只更新复盘侧。修改配置或扩展文件会改变分析缓存键，原报告不删除。修改其他共享计算逻辑后另更新 Bag Review 的 `VERSION`。

```bash
python3 scripts/rc_record/recording_registry.py --prefix tether_test5 --sections tether_angle --json
python3 -B -m unittest discover -s scripts/rc_record -p 'test_recording_*.py'
python3 -B -m unittest discover -s tools/bag_review/tests
```

## 配置约定

每份文件以 `schema_version: 1` 开始。YAML 需由本机维护，分析服务不接受在线上传配置或可执行代码。

| 话题项 | 含义 |
|---|---|
| `type` | ROS1 的 `包名/消息名`，例如 `geometry_msgs/Vector3Stamped` |
| `record` | `true` 加入默认轻量机包，按专题录制时仅保留选中依赖与公共话题。省略为 `false` |
| `latched` | 开包时补写最近的静态消息，默认关闭 |
| `label`、`hz` | 监控标签和最低诊断频率。0 表示事件流，仅检查是否收到 |
| `required_for` | 任一匹配即为该任务必录。可用 `always`、`flight`、`mavros`、`nav`、`lio`、`imu`、`tether`、`car`、`motion`、`follow`、`raw` 或精确前缀 `task:tether_test5` |
| `source` | 默认 `bag`。内置车包字段使用 `car`，不会订阅到机包 |

| 专题项 | 含义 |
|---|---|
| `name`、`description`、`hint` | 中文标题、用途、缺失时如何补齐 |
| `groups` | 菜单和图表分组。扩展应使用独立组名 |
| `required` | 每项都需要，内层列表任选一项，例如 `[[/a, /b], /c]` 代表有 A 或 B 且有 C |
| `optional` | 可选输入，缺少不会单独判定不可用 |
| `partial` | 缺少必要输入时，仍能提供部分分析的信号。必须已在前两项声明 |
| `module` | `fields` 表示按字段绘图；其他扩展使用本地 Python 文件名，不带后缀 |
| `plots` | 只用于 `fields`。每张指定 `topic`、`title`、`unit` 及 `fields`。例如 `fields: {vector.x: X, vector.y: Y}`。同图各字段须使用相同单位 |

显式按专题录制时，单项必需话题会参与本段检查。多个可替代输入由离线预检按组合判断。实际下发目标仅在已解锁且连续 OFFBOARD 时检查。点云与图像不允许自动订阅。当前通用扩展读取机包轻量数值消息。内置专题还可以声明 `'@ulog'`、`'@flight'`、`'@goal'`、`'@car'` 及 `ulog` 数据集列表，沿用文件校验和对时流程。

## Python 接口

`analyze(report, rows, spec)` 只收到本专题声明的话题。每项是按时间排序的 `(相对机包起点的秒数, 消息对象)` 列表。优先使用有效的非零消息头时间，缺少话题时用 `rows.get(topic, ())`。不要修改传入的消息。结果写入独立的 `Report`，信号名建议以专题 ID 加点开头，图表分组须与 `groups` 一致。可用 `add`、`plot`、`heatmap`、`metric`、`span`、`event`、`warn`。单个扩展抛出异常时丢弃该扩展未完成的输出，保留其他专题。
