# M65 常驻车桥

板端开机启动 `roscore.service`、`mavros.service` 和 `ugv_bridge.service`。两个桥依赖 roscore，独立于任务和采集进程。底座、终端及网页派发的 test7 共用一条板端 rosbridge WebSocket。桌面小车面板的直连和急停仍然独立。

## 板端安装与观察

在地面上锁、没有任务、定位或录包进程时执行。安装会重启 ROS Master 和两个桥。安装器会备份现有单元及启用状态，停用旧名称，核对服务、节点和状态话题，切换失败时恢复备份。移动检出后需要重装。可用 `scripts/resident/install.sh --render /tmp/orange-units` 单独检查三份单元。

```bash
scripts/build.sh ugv_bridge
scripts/resident/install.sh
source /opt/ros/noetic/setup.bash
source devel/setup.bash
source scripts/ros_net.sh
systemctl status roscore mavros ugv_bridge
rosnode list
rostopic list | grep '^/ugv/'
rosservice list | grep '^/ugv/'
rostopic echo -n 2 /ugv/status
journalctl -u ugv_bridge -n 50
```

## 同一辆车使用多个 Wi-Fi

在板端工作空间私有 `.env` 中用英文逗号分隔同一辆 M65 的地址。保留原有的单地址供独立工具使用。

```dotenv
UGV_ROSBRIDGE_URLS=ws://ugv-a.local:9090,ws://ugv-b.local:9090
```

常驻服务依次读取进程环境、工作空间 `.env`、`~/.local/share/ugv/env.sh`、兼容目录 `~/.local/share/ugv_pnc/env.sh`。每处优先使用 `UGV_ROSBRIDGE_URLS`，其次是 `UGV_HOST`、`UGV_ROSBRIDGE_URL`，全部缺省时使用 `spirit.local:9090`。支持主机名、主机与端口、WebSocket URL。手动启动也可通过 `ugv_host:=` 传入相同的列表。

车桥启动和断线重连时会并行尝试所有候选地址。只有最先完成 WebSocket 握手的连接能订阅话题和发送指令，其余连接完成握手后立即关闭。在线期间不主动切换。地址列表不校验车身身份，请只配置同一辆车的已知地址。车桥不会切换 Wi-Fi 或修改路由。

首次修改配置后，在地面上锁、车已停稳且没有底座或录包任务时，只需重启 `ugv_bridge.service`。用 `ss -tn` 核对实际连接，再检查 `/ugv/status` 的地图、楼层和定位。之后在已配置的网络之间切换无需重启服务。断线后仍须复核任务和停车状态，车桥不会重发旧指令。

## 接口和断线行为

- 查看 [UGVStatus](msg/UGVStatus.msg) 中的 `ws_connected`、`ugv_alive`、车图、定位与时效。小车关机时状态及 `/ugv/motor_lock` 仍按默认 2 Hz 发布，运动节点未启动时可以先读取地图及定位状态。驱动语义未现场核实前保持 `trust_driver_info=false`，锁止值 0 表示未知。
- `/ugv/pose` 使用 `ugv_map`，`/ugv/odom` 保留原始父子坐标系，二者使用板端接收时间。`/ugv/state` 和 `/ugv/loc_score` 只转发有效样本。地图、楼层和定位身份变化时主动发状态。独立的 tf_bridge 在验证通过后提供联合地图位姿、速度和 TF。
- `/ugv/goal` 和 `/ugv/path` 要求板端当前时间戳、`ugv_map` 坐标系。桥转发时改为车端 `map`。`/ugv/stop` 清除排队中的运动目标，不能撤回已写出的数据。断线清空缓存并拒绝写入，每 2 秒尝试重连。本次任务客户端失效，禁止自动续发。断网时不能通过车桥保证车端已停车，须现场核实。
- `/ugv/set_map` 的受理结果仅代表远程调用返回，加载状态需单独核对。`/ugv/manage_node` 仅供底座按会话启停已安装的车端进程，停止时核验会话、可执行文件、PID 与启动时刻。独立维护仍用 `tools/ugv/deploy.py`。
- test7 派发后等 `WAIT_RECORD` 提示，保持上锁，确认净空并安排急停监护后拨高 CH6。主包确认后小车会自动归位 P1。见到 `WAIT_ARM` 提示后再在 POSCTL 人工解锁。录包记录本地指令，车端是否执行还需结合运动状态和里程计核实。

## 右排载机行车

- `/ugv/mn_roof_path` 仅供右排载机巡检，沿用两点 `nav_msgs/Path` 和指令时间戳。旧 `/ugv/roof_path` 继续单帧遇障取消。两者共用同一个行车状态机和停止入口，不能并发。普通 `/ugv/path`、`/ugv/goal` 仍按原规则停等。
- 车桥从不可变全局门限读取 `ugv.mn_obstacle_frames`，启动车端进程时一并传入门限指纹。车端回报 `/ugv/mn_roof_state`，格式为 `mn1 token result frames sha256 count first_ns last_ns`。最后三项分别为本段连续命中数、该串首帧和最近有效扫描的源时间戳。无命中时首帧字段为零，未收到本段首帧时末帧字段为零。回执周期重发不代表激光更新。
- 车端按新扫描计数，清空后重新计数，达到门限立即取消。激光发布者断开会取消，未新增扫描静默超时。车端与板端均需更新，在空闲时重启车桥并重新启动车端节点。缺少专用回执、帧数或指纹不符时禁止派发，不能降级到旧车轨通道。

## 离线验收

```bash
python3 -B -m unittest discover -s src/drivers/ugv_bridge/test -v
```

[Noetic 隔离验收](../../../docker/noetic-build/README.md) 在断网容器内用独立 ROS Master、模拟车端和 CH6 检查连接、录包及断线恢复。
