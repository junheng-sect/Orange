# 车顶巡检动作与相对随动

自动任务只保留 `test7`。网页准备本趟时用 `relative_follow:=true` 启动控制节点，正式派发才执行任务。运行新版底座前须已编译 `map_manager`、`tf_bridge`、`uav_msgs` 并加载工作区环境。

## 执行顺序

1. 底座负责 FAST-LIO 初始化、重定位和停车检查。正式派发前复核着地上锁、绞盘 OFF 和写零。
2. 每次正式派发先预紧一次，沿用 `tools/winch/winch.yaml` 中的 `prewind`。保持 CH6 低位，归零静置后切回 OFF。预紧在本趟主包之外。
3. 等待 `WAIT_RECORD`，确认全程净空与现场急停监护，保持上锁。拨高 CH6 后，本趟开包一经确认，小车就会自动归位 P1。单点归位与固定车轨均走自研 UGV，经常驻车桥转发。
4. 到站停稳后绑定车顶位置和相对航向。等 `WAIT_ARM` 后在 POSCTL 人工解锁。起飞悬停后切 AUTO，左站扫码，回当前车顶上方并保持扫码朝向，确认随动激活后发车。到 P2 停稳后结束随动，再扫右站。
5. 经右下观察点返顶，恢复起飞相对航向。对准后锁定 XY 慢降，确认着地上锁、POSCTL，绞盘切 OFF。按提示拨低 CH6 封包。

## 复用动作

`skills.MissionContext` 传入本趟设备客户端、反馈回调和取消查询。动作同步执行，成功时返回动作结果，取消抛出 `InterruptedError`。外层 `mission_guard` 仅在异常和取消时请求停车、停止无人机任务并关闭绞盘。它不做运行判定。任务被强杀时无法执行这段清理，随动租约只保护飞机，不能据此认定小车已停。

- `prewind`、`home_ugv` 和开包确认由任务决定顺序。`takeoff_from_ugv` 返回本趟 `RoofBinding`，保留车体系三维偏置和航向偏置。
- `follow_leg` 执行单段车顶转场，包括回顶、确认随动、发车、监护、到站和结束会话。高度默认在 `uav_map`，可选相对 `ugv_base` 原点。航向默认保持起飞相对车头角度，可指定 `map_fixed` 和 `yaw_frame`。
- `ShelfScan.decode_once(tag_id=1, yaw_deg=0.)` 只触发相机服务，沿用标签 ROI 条件。`scan_here()` 可能飞往读码点。`scan_station` 依次执行本站观察点。各站共用同一台扫码客户端。
- `return_to_roof` 可单独返顶。`land_on_roof` 包含一次返顶，默认使用显式精准对准和慢降。普通降落不能接管已对准的目标。

## 仅预览

在仓库根目录执行下列命令。预览不启动 ROS、不创建设备连接。

```bash
python3 -B tools/uav/missions/mission_test7.py --site indoor_fly --dry-run
```

可用 `--route`、`--track`、`--takeoff-z`、`--transfer-z`、`--return-z` 覆盖任务数据。旧四点路线保留原飞行高度，标签高度不作飞行目标。新路线 YAML 的 `stations` 是分站列表，每站是若干 `{name, xyz, yaw_deg}`。xyz 为 uav_map 飞行坐标（米），航向为度，可继承路线的 yaw_deg。车轨 JSON 的 points 为车图下 [x, y, yaw_rad]，breaks 为各站在 points 中的索引，相邻段共享端点，单站只需一个归位点。保留 map_id 和 floor_id，车轨声明的 uav_map_sha256 必须与路线 map_sha256 匹配。替换路线不会切换底座地图或标定。

## ROS 接口

`UAVClient(relative_follow=True)` 使用 `/uav/follow` 和 `/uav/follow_status`。每段新建租约，前台持续调用 `guard('FOLLOWING')`，发送线程以 10 Hz 取最新授权，每次授权只用一次。失去授权后不再续租。控制节点按现有 0.30 s 与 0.50 s 分别停止前馈和制动，断连时制动，旧租约不能重新激活。`/uav/follow_pose` 只发布 map 目标供监控和回放。

`goto(..., precision=True)` 与 `land(..., precision=True)` 分别使用 `/uav/align_goal` 和 `/uav/align_land`，不依赖任务节点名称。所有新话题都进入简化主包，离线仍可读取 `/uav/follow_target`。
