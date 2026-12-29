# 场地管理

每次底座启动只选择一个场地。优先级为 `--site`、`ORANGE_SITE`、`indoor_fly`。固定手飞跳过场地加载。室外示例 `outdoor` 只提供 UAV 定位验证，不派发移动锚点任务。

## 配置与预览

以 [室内配置](../../../config/sites/indoor_fly.yaml) 为模板。地图目录名、地图 SHA-256、重定位参数、UGV 地图 ID 和楼层、联合标定、栅格与路线一起核对。长度用米，配置中的偏航用度，车轨第三列用弧度。场地文件名必须与 site_id 相同。变更场地或标定后先在地面停止底座。重启前同步桌面地图索引和任务版本。

```bash
python3 -B tools/uav/missions/mission_test7.py --site indoor_fly --dry-run
```

仅预览不连接设备。自定义 `--route` 和 `--track` 仍须绑定同一份地图、楼层、标定指纹和独立栅格。旧路线标签 Z 与飞行观察高度不同，按站配置时应使用实际飞行坐标。

## 地图导入

在有工作空间环境的设备中，用下列离线命令将旧地图导入一个不存在的目录。保留目录末级的地图 ID。

```bash
id=20261114_101654_indoor_fly_raw_000001
rosrun uav_mapping import_map "$HOME/test_data/mapping/$id" "$HOME/test_data/migrated/$id"
rosrun uav_mapping build_prior_grid "$HOME/test_data/migrated/$id" --verify
```

导入后查看 migration.json，确认点云和栅格载荷校验值。切换发布版本时保留原目录备份，将验证过的副本放在 test_data/mapping 下。原包、旧地图和缓存均不原地改写。旧命名仅供离线导入及历史包解码。

## 节点与标定

普通底座检查默认静态先验，签名虚拟墙任务核对墙模型和场地绑定。只有 `mn_four_level` 的调平上锁地面往返允许底座内部传入 `--level-roundtrip`。该模式要求受管会话、场地签名、定位点云和匹配的重定位缓存，不读取飞行先验文件，不能与导入巡检、虚拟墙或飞行会话混用。

底座先启动 map_manager，待 /map/site_config 锁存后，再以同一 session 启动 [tf_bridge](../tf_bridge/README.md)。/map/status 汇总 /map/frame_status、/ugv/status 和 /uav_reloc/status。先等待 ugv_ready 及轮速，再等待重定位与联合 ready。任务还须核对独立的上锁、停车、录包、飞控和随动反馈。管理进程失联后不派发新任务。

车载底座默认只核对车图和楼层。仅在地面启动时显式传入 `--auto-set-map`，确认错图后才尝试切换。若车端 UGV 未运行，底座先启动它以取得反馈，退出时只回收本会话启动的进程。切图前并行检查车桥、运动状态、轮速及飞控连接、着地和上锁状态。连接换代、车辆运动或停车反馈中断均取消切图。每次启动最多请求一次，受理后仍须核对实际车图、楼层和定位，失败不自动重试。

室内校准使用 `rosrun map_manager calibrate_ugv_map --site indoor_fly`，默认只采样预览。先确保静止、同位、楼层与地图身份正确。只有显式传入 `--write` 才写入场地标定，写入后需要独立复核车轨与标定的一致性。不能通过直接更换哈希来代替现场复核。

## 部署顺序

1. 保留原发布版本和地图，使用同一次检出的全部包干净构建。先验证新地图和 test7 预览，核对 map_manager、tf_bridge、uav_msgs 的 MD5 与门限摘要。
2. 停止底座并确认地面已上锁、无人车静止、绞盘 OFF 及关包。一起切换设备端工作区、地图、独立绞盘程序、监控工具及私有配置。运行时使用 UGV_HOST 或 UGV_ROSBRIDGE_URL。保留设备端私有绞盘地址和端口，使用新 winch.yaml 坐标及话题契约。底座加载 ~/.local/share/winch/current/tools/winch/node.py。
3. 地面重启受影响的常驻桥和 MAVROS，核对新帧及服务进程来源。切换前不能与旧节点混用。网页使用新版协议，旧页面需刷新。
4. 依次检查固定、纯 UAV 定位、车载端点，再按授权范围验收实际运动。车载模式完成检查会自动收线。首次运动在 test7 主包确认后自动开始。回退需同时恢复原工作区、地图、绞盘、常驻服务与桌面发布。
