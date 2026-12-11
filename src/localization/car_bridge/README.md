# car_bridge

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

把 M65 小车的位姿接进板端 TF 树。只读车端 rosbridge（`${CAR_HOST}:9090`），**不给车发任何指令**。
板端只做这一件事；二维车图、标签这类显示都在本地 docker RViz（`docker/ros-noetic-rviz`，`run_rviz.sh --reloc`）。

```bash
roslaunch car_bridge car_bridge.launch          # 单独起
roslaunch drone_relocalization relocalize.launch  # 重定位默认带上它（car:=false 关）
```

## TF 和话题

```
map ──静态──> drone_map ──重定位──> drone_odom ──> camera_init ──> body ──> drone_base
 └───静态──> car_map ──/tracked_pose──> car_base
```

| 输出 | 说明 |
|---|---|
| `/tf_static` `map→drone_map`、`map→car_map` | 统一 map 标定，来自 `config/map_frame.yaml`；`--drone-map` 不是标定用的那张图时不发 `map→drone_map` |
| `/tf` `car_map→car_base` | 车 `/tracked_pose`（Cartographer 纯定位，`base_footprint`）的 x、y、yaw，z 固定 `car_base_height`=0.20 m（车激光高度），按源频率发布 |
| `/car/pose` | `PoseStamped`，`map` 系下的 `car_base`，和 TF 同一时间戳 |
| `/car/status` | latched JSON，1 Hz：`online`、`age_s`（距上一帧车位姿的秒数）、`map_id`/`map_name`/`map_ok`、`score`（车 `/local_global_score` 最后一项）、`valid`、`why` |

- 桥接器在独立连接上读取 M65 的 `/rosapi/get_time`。每批 8 次，剔除 RTT 超过 40 ms 的样本，在至少 3 个有效收发区间的交集取中点。钟差方向为板端减车端，`clock.offset_s` 为估计值，`uncertainty_s` 为本批区间半宽，`min_rtt_s` 为最小往返时间（单位均为秒）。正常每 10 s 更新，估计可沿用 20 s。遥测重连、源戳回退和超过 25 ms 的钟差变化触发重测。
- 动态 TF 与 `/car/pose` 共用换算后的源戳，`/tracked_pose` 取消节流。源戳重复、换算到未来、到达时超过 0.5 s 或缺少有效钟差时停发该帧。`age_s` 及 `receive_age_s` 衡量距最近收包的时间，`pose_age_at_receive_s` 衡量最新一帧到达时的年龄，`pose_age_s` 衡量最后一次发布的位姿到当前的年龄。任务可按速度及位置误差预算配置更短的可用年龄。
- 小车录包器复用同一测量函数，元数据保留起止探针、误差区间和钟差。探针失败仍保存 bag，整包钟差不可用时 `clock_offset_s` 为 `null`。
- 车的 `/current_floormap` mapId 不是标定时的 `1792549441088`（车换了图）时，不发 `car_base` 和 `/car/pose`，`/car/status` 写原因。
- 车断线后 TF 停在最后一帧，用位姿前先看 `/car/status` 的 `valid` 和 `age_s`。
- 无人机和车的相对位姿直接查 TF：`drone_base` ↔ `car_base`（无人机需已重定位，`drone_map→drone_odom` 存在）。

## 统一 map 和标定

- 旧室内场地配置的原点是车 App 的「充电桩」点，z=0 在地面；x 是车停在桩上时的车头方向（从桩指向房间里），y 朝左。
- `config/map_frame.yaml`：map←drone_map、map←car_map，来自 10-21 车图「10.21」和无人机图 `20261021_110311_indoor`
  的离线配准（car_map←drone_map = (0.6803, 0.8924, −1.8151°)，约 2 cm / 0.3°）。换了任一张图都要重新配准。
- `car_base_height`：car_base 离地高度，取车激光高度 0.20 m（车 TF 里 `base_footprint→scan`）。用相对位姿时注意它比车的
  `base_footprint` 高 0.20 m。

### 室内飞扫图的一次标定

`map_frame_indoor_fly.yaml` 对应无人机图 `20261114_101654_indoor_fly_raw_000001` 和 M65 车图 `1792549441088`。已有初值来自地图离线配准。统一地图沿用飞扫图 XY，地面位于 Z=0。重定位状态中的 `map` 与车桥状态中的地图对、已加载外参签名用于核对正在运行的组件。

1. 把飞机定位原点（雷达 IMU）放在车中心正上方，机头与车头对齐。若安装点偏离中心，量取车体系前、左方向偏移和相对航向，传入 `--relative-xy X Y --relative-yaw-deg DEG`。
2. 双方完成定位后运行下列命令。已配准场地可在 `--handheld --mock` 中标定。新场地先运行 `scripts/start_mid360s_fastlio.sh`，另开终端运行 `roslaunch drone_relocalization relocalize.launch map_dir:=<地图目录> car:=false`，即可通过小车原始 rosbridge 采集未知车图。
3. 核对输出的地图 ID、水平外参变动和静止窗口质量。加上 `--write` 保存，结束本次联调后重新启动以加载新外参。同一地图对持续复用该外参，每次开机分别执行定位即可。
4. 原地转动飞机 90°、180°，再把车机移至第二个位置，比较实测水平偏差和高度差。单点摆放的航向误差会随距标定点的距离放大。

```bash
source devel/setup.bash
source scripts/ros_net.sh
frames="$(rospack find car_bridge)/config/map_frame_indoor_fly.yaml"
rosrun car_bridge calibrate_car_map --frames "$frames"
rosrun car_bridge calibrate_car_map --frames "$frames" --write
```

两条命令各自采集新的静止窗口，每侧至少 5 帧，默认持续 1 s，三维位置峰峰跨度小于 3 cm、航向峰峰值小于 2°。高度差由地图地面和安装参数给定。标定器和车桥使用同一套 M65 定位状态判据（兼容 `/androidmsg_locationstatus` 10 正常/9 丢失与 `/location_status` 3、13 正常，任一侧异常即拒绝），断开 rosbridge 后清除旧地图身份。如需指定连接，标定命令可加入 `--car <主机>:9090`。

### 室外（`config/map_frame_outdoor.yaml`，无人机图 `20261105_114605_outdoor`）

- map 就是建图时无人机机头为 x 的 FLU 系：x、y、yaw 和 drone_map 相同，只把 z=0 放到起点下方的地面（起点 1 m 内地面拟合
  z=−0.151，所以 map←drone_map = (0, 0, 0.151, 0°)）。
- 室外还没有车图，`car_map_id`、`map_from_car_map` 写 `null`：不发 `map→car_map`、`car_base` 和 `/car/pose`，
  `/car/status` 的 why 是 `no car map registered for this site`。车建好室外图后按室内的做法配准再填上（两项要同时填）。
- 重定位时带上：

```bash
roslaunch drone_relocalization relocalize.launch map_dir:=$HOME/test_data/mapping/20261105_114605_outdoor \
  config:=$(rospack find drone_relocalization)/config/outdoor.yaml map_frame:=$(rospack find car_bridge)/config/map_frame_outdoor.yaml
```

## 测试

```bash
python3 -B -m unittest discover -s "$ORANGE_ROOT"/src/localization/car_bridge/test -v
```
