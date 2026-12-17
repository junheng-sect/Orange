# M65 常驻车桥

板端开机启动 `roscore.service`、`mavros.service` 和 `ugv_bridge.service`。两个桥依赖 roscore，独立于任务和采集进程。底座、终端及网页派发的 test7 共用一条板端 rosbridge WebSocket。桌面小车面板的直连、急停和旧任务客户端仍然独立。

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

只调整车端地址时可在地面重启 `ugv_bridge.service`。地址按进程环境、工作空间 `.env`、`~/.local/share/ugv/env.sh`、兼容目录 `~/.local/share/ugv_pnc/env.sh` 依次查找，每处优先 `CAR_HOST`，其次 `CAR_ROSBRIDGE_URL`，默认 `spirit.local:9090`。支持主机名、主机与端口、WebSocket URL。旧任务独立使用的地址应与常驻桥指向同一台车。

## 接口和断线行为

- 查看 [UGVStatus](msg/UGVStatus.msg) 中的 `ws_connected`、`ugv_alive`、车图、定位与时效。小车关机时状态及 `/ugv/motor_lock` 仍按默认 2 Hz 发布，运动节点未启动时可以先读取地图及定位状态。驱动语义未现场核实前保持 `trust_driver_info=false`，锁止值 0 表示未知。
- `/ugv/pose` 使用 `car_map`，`/ugv/odom` 保留原始父子坐标系，二者使用板端接收时间。`/ugv/state` 和 `/ugv/loc_score` 只转发有效样本。底座的坐标转换节点继续提供 `/car/*` 和 TF。
- `/ugv/goal` 和 `/ugv/path` 要求板端当前时间戳、`car_map` 坐标系。桥转发时改为车端 `map`。`/ugv/stop` 清除排队中的运动目标，不能撤回已写出的数据。断线清空缓存并拒绝写入，每 2 秒尝试重连。本次任务客户端失效，禁止自动续发。断网时不能通过车桥保证车端已停车，须现场核实。
- `/ugv/set_map` 的受理结果仅代表远程调用返回，加载状态需单独核对。`/ugv/manage_node` 仅供底座按会话启停已安装的车端进程，停止时核验会话、可执行文件、PID 与启动时刻。独立维护仍用 `tools/ugv/deploy.py`。
- test7 派发后等 `WAIT_RECORD` 提示，保持上锁，确认净空并安排急停监护后拨高 CH6。主包确认后小车会自动归位 P1。见到 `WAIT_ARM` 提示后再在 POSCTL 人工解锁。录包记录本地指令，车端是否执行还需结合运动状态和里程计核实。

## 离线验收

```bash
python3 -B -m unittest discover -s src/drivers/ugv_bridge/test -v
```

[Noetic 隔离验收](../../../docker/noetic-build/README.md) 在断网容器内用独立 ROS Master、模拟车端和 CH6 检查连接、录包及断线恢复。
