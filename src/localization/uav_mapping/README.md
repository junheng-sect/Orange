# uav_mapping

在当前 Orange 检出中执行 `export ORANGE_ROOT="$(git rev-parse --show-toplevel)"`，下文命令以此定位仓库。

无人机先验地图建图。实机：拉起 MID-360S 驱动、FAST-LIO2 和重力对齐桥接，录原始包；按 Ctrl+C 结束后，
离线对原始包跑 **Voxel-SLAM**（带局部 BA、回环和全局 BA），再用它的轨迹把原始点拼成地图（地图系就是建图那次的 `uav_odom`，10-21 改名前叫 `world`）。
产出放在 `~/test_data/mapping/<时间>[_名字]/`，`map_world.pcd` + `meta.json` 的格式和以前一样，`uav_reloc.py --map` 直接用。

为什么换成 Voxel-SLAM（10-19/20，同样三个原始包离线对比）：

| 指标 | FAST-LIO | Voxel-SLAM |
|---|---|---|
| 闭环差（两次手持回到起点） | 114 / 78 mm | 2 / 2 mm |
| 面厚度中位 | 11.2–11.7 mm | 5.6–7.0 mm |
| 跨次一致性 p90 | 16–23 mm | 约 7 mm |

实时 FAST-LIO 在起点静止的十几秒里就会漂 3–5 cm、yaw 约 1°，用它建的旧图整体偏了约 9 cm。
Voxel-SLAM 不发 `nav_msgs/Odometry`，**飞行定位仍用 FAST-LIO**；实机建图时 FAST-LIO 照样跑（给 `raw.bag` 录 `/Odometry`、
终端里报走了多远），只是不再存它的点云。

## 用法

```bash
source /opt/ros/noetic/setup.bash && source "$ORANGE_ROOT"/devel/setup.bash
rosrun uav_mapping build_map                      # 实机：等提示「初始化完成」再走，回到起点按 Ctrl+C
rosrun uav_mapping build_map --name lab           # 输出目录名加后缀
rosrun uav_mapping build_map --no-build           # 手持只录 raw.bag，检查帧数并落盘后退出
rosrun uav_mapping build_map --bag RAW.bag        # 用录好的原始包离线重建（map_flight.sh 落地后就是这样调的）
rosrun uav_mapping build_map --post DIR           # 只重新拼图（比如换 --voxel），不重跑 SLAM
rosrun uav_mapping build_map --post DIR --carve 0 # 重新拼图但不去人（默认去掉设备走过空间里的人，见下）
rosrun uav_mapping build_map --algo fastlio ...   # 旧做法：FAST-LIO 存 scans.pcd 再摆正
```

`scripts/build_map.py`（工作空间根目录下）是转发到这里的兼容入口，老命令照样能用。
没 source 也可以直接执行 `src/localization/uav_mapping/scripts/build_map`，它会自己套一层环境。

### 仅有局域网 Wi-Fi 时建图

从板端仓库根目录运行。出发前在板端装好 `tmux` 并完成 ROS 工作空间配置。两个采集入口都先打印板端时间和剩余磁盘空间，再以 `--allow-unsynced-clock` 检查一次 chrony。未同步时立即继续，包内绝对时间可能有偏差。录制期间沿用原链路暂停 chronyd，收尾后恢复。

```bash
# 现场按采集方式任选一条。加 --no-build 适合连续采多趟，省略则收尾后自动建图。
./scripts/map_offline.sh handheld --name hall --no-build
./scripts/map_offline.sh flight --name hall --no-build

# 重新 SSH 后查看进度和最近 20 行输出，再接回操作终端
./scripts/map_offline.sh status
./scripts/map_offline.sh attach

# 填入采集结束时打印的实际原始包路径，可通过 -- 追加 build_map 参数
./scripts/map_offline.sh rebuild "/path/to/raw.bag" --name hall_v2 -- --voxel 0.05
```

- **手持**。标记起点，雷达离地高于 0.12 m，等「初始化完成」再慢走。回到起点静止 3–5 s 后按一次 `Ctrl+C`。原始包在 `~/test_data/mapping/<时间>_hall/raw.bag`。只录包成功时，`meta.json` 中的 `recorded_only` 为 `true`，`lidar_msgs` 记录雷达帧数。
- **手飞**。CH6 先关闭，等融合链路就绪再开 CH6，每段在地面静止录 5–10 s 再起飞。落地上锁后关闭 CH6，等原始包收尾再按 `Ctrl+C`。重建使用 `~/test_data/mapping/hall_raw_<序号>.bag`。同序号的 `hall_rc_<序号>.bag` 是轻量包。`--prefix` 与 `--name` 等效，可按需加 `--no-winch` 或 `--no-camera`。
- **断线与收尾**。默认会话是 `orange_map_offline`。按 `Ctrl+B` 再按 `D` 可以暂离，重新 SSH 后用 `status` 或 `attach`。任务结束后可查看退出码，下一次启动会清理已结束的会话。用 `--session NAME` 自定义会话名时，查看和接回也要带上它。从已有 tmux 窗口启动会直接在该窗口运行，按横幅给出的命令接回原会话。缺少 tmux 时脚本会提示退出，显式加 `--no-tmux` 可在前台运行，此时 SSH 断开可能中断任务。

### Orange Monitor 手持采集

桌面通过板端网关调用 `uav_mapping.build.monitor_preflight` 和 `monitor_capture`。前者只读检查雷达网络、磁盘、环境和冲突占用。后者在独立工作进程中重新检查，沿用手持入口的 `--allow-unsynced-clock --no-build`。采集期间不执行离线建图或发布地图。首次收到里程计后继续静止，等界面明确提示可以开始走。

目录为 `~/test_data/mapping/<时间>_<会话编号>/`。保存原始包、配置和日志，本机存在 Voxel-SLAM 配置时另存 `voxelslam.yaml`。录制时显示经过时间，收尾以包内首末消息时间差为准。路径和离起点距离来自采集期间 FAST-LIO 里程计。

- 正常停止后复核 `raw.bag`，雷达至少 50 帧且有 IMU 数据才标为 `saved`。这只确认录包结果。
- 初始化前停止、采集进程异常、收尾异常或数据不完整时，可读包标为 `partial`，保留实测计数和文件大小。没有已关闭的原始包或包不可读时标为 `failed`。
- 从界面请求停止后，等待录包、定位和时钟收尾。断开 SSH 后原工作进程继续运行，重新连接时核对原会话。

### 建图流程（默认 `--algo voxelslam`）

1. 前置检查：雷达网口和 ping、没有冲突进程（11311 上开机常驻的 master 和 MAVROS 照用）、磁盘、进程锁、等 chrony 对上；
   `--bag` 离线 Voxel-SLAM 不碰 11311，用自己的 master。
2. 实机：驱动 + FAST-LIO + 重力桥 + `rosbag record` 录 `raw.bag`；FAST-LIO 初始化完成后再静止 3 s 才提示可以走。
3. Ctrl+C（SIGTERM、直接运行时 SSH 断开的 SIGHUP 也一样）：先停录包，再停 roslaunch，`raw.bag` 落盘。实机默认算法加 `--no-build` 时，确认至少有 50 帧雷达、写入 `meta.json` 后结束；以后可用 `--bag` 重建。
4. 离线 Voxel-SLAM（`uav_mapping/voxelslam.py`）：在 127.0.0.1 的空闲端口上起独立 roscore，
   `roslaunch uav_mapping voxelslam.launch`，1 倍速 `rosbag play`，回放结束后逐帧输出 10 s 不再增加就置 `/finish`，
   等全局 BA 存出位姿 `alidarState.txt`。存下的位姿少于雷达帧数的 90% 当作丢帧失败。
   这一步再按 Ctrl+C（或 SIGTERM）就放弃建图，`raw.bag` 保留；SIGHUP 不打断。
5. 拼图（`uav_mapping/assemble.py`）：原始点按和预处理一样的规则取点，按 Voxel-SLAM 轨迹逐点插值去畸变，
   按它估的重力摆正，去人（`--carve`，见下），0.05 m 体素降采样；地面拟合、首尾位姿差、预览图。

离线建图耗时 ≈ 原始包时长 + 约 30 s（起节点、处理完再等 10 s、全局 BA、拼图 7–11 s；106 s 的包 136 s，155 s 的包 192 s），
板端约占 1 个核。
**只要不丢消息，回放倍速不改变结果**：Voxel-SLAM 只按消息顺序处理，0.5 / 1 倍速三个包逐位相同。
`--rate` 可以加快回放，但处理跟不上时订阅队列（雷达 1000 帧）会溢出丢帧，长包慎用。

### 去人（`--carve`，10-21 加）

手持建图时，拿设备的人会被扫进图里（10-21 室内图离轨迹 15 cm 内有 1201 个点，静止物体不可能在设备走过的地方）。
拼图时按 0.1 m 格子判断：格子中心离轨迹**水平 0.25 m、上下 0.12 m 以内**（扁椭球），并且在**不到 5 个不同的秒里**被看到，
整格的原始点都去掉，再做 0.05 m 体素降采样。`--carve R` 改水平半径，`--carve 0` 关闭；上下半高、秒数、格子大小是
`assemble.py` 里的 `CARVE_H` / `CARVE_SECS` / `CARVE_CELL`，结果记在 `meta.json` 的 `carve`。

- 为什么要看秒数：只按距离判断会误删。10-21 那次设备从一个约 1 m 高的静止物体旁边擦过，它全程 144 s 都看得到，
  按秒数就留下了。格子用 0.1 m 而不是 0.05 m：静止物体边缘的 0.05 m 小格只偶尔被扫到，会被削掉约 35 个点。
- 为什么上下只取 ±0.12 m：起点时雷达 IMU 离地约 0.16 m，地面不能切；比设备低的东西受 MID-360 视场（−7°～52°）限制，
  本来就只在走近时短暂可见，没法按秒数区分人和物。**要求起点时雷达离地高于 0.12 m**，否则起点附近的地面可能被切掉。
- 10-21 室内图（`20261021_110311_indoor`）：去掉 1341 个体素（1.4%），被去掉的点 z 0.91–1.61 m，离墙最近 0.21 m；
  离轨迹 15 cm 内的点 1201 → 200，擦边的静止物体保留；地面拟合和首尾差不变。上午同一房间的图（10:39）按同样规则去掉 410 个体素。
- 只能去掉人在设备高度、贴着轨迹的部分（手臂、肩、头）。人的身体大多在设备后面 0.3–0.5 m，那部分还留着。
  加大范围试过，效果有限还会误删：

  | 水平 / 上下 | 去掉 | 疑似误删静止点 | 削到地面 | 离轨迹 0.6 m 内短暂可见点剩余（原 6617） |
  |---|---|---|---|---|
  | 0.25 / 0.12 m（默认） | 1341 | 25 | 0 | 5307 |
  | 0.40 / 0.20 m | 2433 | 37 | 66 | 4327 |
  | 0.50 / 0.30 m | 3585 | 129 | 195 | 3394 |
  | 0.60 / 0.40 m | 4653 | 238 | 252 | 2590 |

  疑似误删是拿上午那张图交叉检查的：被删的点 7 cm 内在上午那次有持续可见（≥ 6 s）的点。
  要把人整个去掉，得按激光有没有穿过那块空间来判断（自由空间检测），不能只看离轨迹多远。
- 飞行包（`map_flight.sh` 落地后 `--bag`）没有人，轨迹附近本来就空，默认也开着：10-19 那次飞行包
  （`flight_raw_000001`，86 s）实测轨迹附近一个格子都没有，地图一点不变。

### 去静止旁人（11-05 加，跟着 `--carve` 开关）

设备放在地上不动的时候（开头等初始化、结尾放回起点），操作者常在旁边站着、走过来走过去。人离轨迹远，上一节去不掉。
11-05 室外图起点西侧 0～5.5 m 留了一片人影（约 1.25 万个原始点，离地 0.4～1.7 m，一半在起飞圆柱里）。
按自由空间判断，0.1 m 格子满足下面全部条件才整格去掉：

1. 设备静止 ≥ 3 s（前后 0.5 s 位移 < 3 cm）的时段前后各放宽 5 s（拿起、放下那几秒人就在旁边），
   格子**只在这些时段里**被看到过；
2. 离静止位置水平 8 m 以内，离当地地面（0.5 m 柱子里最低 1% 的点）0.25～2.2 m；
3. 其余时间里至少 5 次（每 0.05 s 一组）激光**穿过**它、打在它后面 0.15 m 以外（这块空间后来是空的）；
4. 26 邻域里没有其余时间也看得到的格子。

参数是 `assemble.py` 里的 `STILL_*`，结果记在 `meta.json` 的 `carve_still`。

- 只靠第 3 条会误删：贴着地面、墙面掠射的射线和透光的树丛都能「穿过」真东西。室外图第一版只用 1、2、3 条中的「其余时间最多看到 2 帧」，
  删了 1.3 万格，连地面和 6 m 高的树冠都删了；收紧成「一次都没看到过」，再加离地高度和第 4 条后，只剩人。
- 三张图实测（在上一节去人之后再做；删的都是人，墙、绿篱、天花板不动）：

  | 图 | 静止时段 | 去掉格子 / 原始点 | 去掉的是什么 |
  |---|---|---|---|
  | 11-05 室外 `20261105_114605_outdoor` | 0–19.8、256.1–285.1 s | 1935 / 12031 | 起点西侧的人，另有约 30 点零星 |
  | 10-20 园区 `20261020_130740_campus` | 0–21.7、302.2–317.7 s | 179 / 2741 | 起点房间里人的上半身，另有门框边 3 点 |
  | 10-21 室内 `20261021_110311_indoor` | 0–38.9、115.0–144.4 s | 585 / 19746 | 从起点斜着走开的人，下沿被桌子挡住 |

  两张旧图没有重拼，要用的话 `build_map --post DIR`（会覆盖 `map_world.pcd`，10-21 室内图换了以后重定位缓存也会重建）。

- 走动中一闪而过的孤立动态噪点 / 短时人影由 `carve_transient`（随 `--carve` 开关启用）处理：仅针对出现 `< 3` 个不同秒、跨度 `≤ 3 s`、所在 0.5 m 柱有可靠地面支撑且离地 `0.20–2.2 m`、26 邻域不接触静态格的孤立 0.1 m 格子，要求在自身窗口 ±1 s 之外被持续可见静态点射线跨 `≥ 2` 个不同秒且 `≥ 5` 个 0.05 s 窗打穿至后方 `≥ 0.15 m` 才整格剔除，避免误删贴墙物、地面或无地面柱的高空树冠。
- `carve_still` 下界放宽至离地 `0.15 m`（保持其余时间被穿通 ≥ 5 次与 26 邻域保护不变），以覆盖从地面拿起设备时操作者脚部/小腿残留。

### 离线生成调平副本

在仓库根目录设置 `SOURCE_MAP` 指向原建图目录，`OUTPUT_DIR` 指向另一处输出目录。原图保持只读。
下面的向量和采样范围仅适用于 MN 的 `20261219_175804_warehouse`，源点云 SHA-256 为
`49fe54968fd39a7c0512322cbc0b8e55dd285741fe32a32af9f2599ac015c8ca`。

```bash
export PYTHONPATH="$PWD/src/localization/uav_mapping/src${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m uav_mapping.level "$SOURCE_MAP" "$OUTPUT_DIR/1224_MN_single_aisle_leveled" \
  --up 0.011945037486949247 -0.0061577184599957095 0.9999096952139243 \
  --basis '6c19cead trips, uav_map <- uav_odom, S29-S01' \
  --aisle config/routes/mn_follow/level/aisle.json
```

`--up` 是**原生机图**中的向上方向。省略 `--aisle` 时直接将这个方向旋到 +Z。
可选的 [走廊参数](../../../config/routes/mn_follow/level/aisle.json) 给出原图 XY 起点、正向、站距和站数。
各站横纵半宽按原图平面采样，`z_band` 按 IMU 初步调平后的 Z 取地面候选，长度均以米计。
先求每站中位数，再取两两站间纵坡的中位数。保留 IMU 的横向基准，修正一半的剩余纵向倾角。
每次采样须覆盖全部站位。保留出口坡度和局部起伏，现场水平需用独立水准复核。

工具绕机图原点旋转整张点云，保留点序和强度，写入 `meta.json` 的 `leveling` 记录来源、变换和统计。
位姿文件保持 Voxel-SLAM 原生值，读取时使用更新后的 `world_from_voxelslam`。
禁止向已有目录写入或叠加调平。若更换向上方向，请从原图生成新副本。

副本不继承栅格或重定位缓存。重建先验时用 `--bag` 明确指定原始包，先在源图坐标下复现动态点过滤，
再同步旋转射线两端。机图、先验、缓存、外参和航线指纹必须成套更新。

如果在基础过滤后离线复核了残留人影，生成清理版 PCD 时，同时保留被补充剔除的原始射线行号。
`carve_extra.npy` 保存按 `iter_scan_points` 拼接顺序从零开始、严格递增的一维小端 int64 数组。
行号指向降采样前的射线，不能直接使用 PCD 行号。`meta.json` 的 `carve_extra` 记录
`indices_sha256`、`bag_sha256`、基础过滤布尔数组原始字节的 `base_keep_sha256` 和新增的
`points_dropped`。调平时复制索引。默认先验和任务专用先验重放时均核对索引及来源，
将这些射线按原有动态点规则处理，穿透证据不足的栅格保留未知状态。

### 先验栅格（`build_prior_grid`）

```bash
rosrun uav_mapping build_prior_grid ~/test_data/mapping/<目录> --auto-bounds
```

- 与 `assemble.filter_dynamic` 共用同一套动态点过滤掩码：`carve`、`carve_still`、`carve_transient` 剔除的动态点不再永久封死其终点体素，且动态点自身射线不参与空闲雕刻；只有当该体素在最终 `map_world.pcd` 中无占用，且被静态射线跨 `≥ 2` 个不同整数秒、穿出后余量 `≥ 0.15 m` 穿通时，才恢复为空闲（`1`），否则仍保持未知（`0`）。所有未剔除的静态终点仍严格禁止判为空闲。
- 新增 `--auto-bounds`：按世界系轨迹包围盒外扩安全余量（默认水平 ±3 m、下界 1.2 m、上界 3.8 m，超总体素上限时按安全下限自动收窄）并自动对齐到 5 cm 网格，适合长走廊等大场地；原有 `--bounds` 显式指定与 `EGO_PRIOR_1` 二进制格式完全兼容不变。
- 每张图多花约 10–25 s（板端，单核）。

## 产出

| 文件 | 内容 |
|---|---|
| `raw.bag` | 实机：`/livox/lidar` `/livox/imu` `/tf_static` `/fastlio/gravity_init` `/Odometry` |
| `map_world.pcd` | 地图系，即建图那次的 `uav_odom`（z 朝上，原点 = 起点时的雷达 IMU，yaw 不动），0.05 m 体素，字段 `x y z intensity` |
| `preview.png` | 俯视、侧视和轨迹 |
| `meta.json` | `algo`、点数、地面拟合（起点离地高度、残余倾斜）、首尾位姿差、Voxel-SLAM 帧数和各段耗时、去人（`carve`）、git 版本 |
| `voxelslam_state.txt` | Voxel-SLAM 位姿（每行 `t x y z qx qy qz qw …`，第 18–20 列是重力）；`--post` 靠它重新拼图 |
| `voxelslam.yaml` / `voxelslam.log` | 本次实际加载的参数、节点和回放的输出 |
| `build_map.launch` / `params.yaml` / `roslaunch.log` / `rosbag.log` / `build_map.log` | 实机链路 |

`--algo fastlio` 时另有 `scans.pcd`（FAST-LIO 原样输出，`camera_init` 系，稠密），离线时录 `odom.bag`（只有后三个话题），没有 `voxelslam_*`。
`--keep-frames` 保留 Voxel-SLAM 的逐帧点云 `voxelslam_tmp/`（默认成功后删掉）；失败时一律保留，方便排查。

## 文件

```
config/voxelslam_mid360s.yaml   Voxel-SLAM 参数（上游 mid360.yaml，数值未改；拼图也从这里读外参、blind、point_filter_num）
launch/voxelslam.launch         起 voxelslam 节点，save_path / bagname / is_save_map 在这里覆盖
scripts/build_map               入口
src/uav_mapping/build.py      命令行、实机录包、FAST-LIO 那一路的后处理
src/uav_mapping/voxelslam.py  离线跑 Voxel-SLAM
src/uav_mapping/assemble.py   轨迹 + 原始点 → map_world.pcd / meta.json / preview.png
src/uav_mapping/mapio.py      PCD 读写、体素降采样、地面拟合、预览图（uav_reloc.py 也用）
test/test_mapping.py            单元测试
```

依赖 `src/localization/voxel_slam`（Voxel-SLAM 源码）和 `third_party/gtsam-4.0.3`，由 `scripts/build.sh` 一起编译。

## 测试

```bash
cd "$ORANGE_ROOT" && python3 -B -m unittest discover -s src/localization/uav_mapping/test
```

## 已知限制

- 设备几乎不动的包建不了图：上游在全局 BA 里平面体素太少时直接 `exit(0)`（`Too Less Voxel`），不存位姿。
  10-20 实机冒烟（设备静止 30 s）就是这样；脚本会报这个原因并保留 `raw.bag`。正常走一圈、只在起飞点附近小范围飞的包都没问题。
- 没有真值，精度结论都来自自洽指标（闭环差、面厚度、跨次一致性）；只在一个约 6.3 × 3.5 m 的房间验证过。
- Voxel-SLAM 摆正后，地面稳定地倾约 0.6°（三次建图同一方向），是地面真有坡还是设备误差还没量；地图不按地面二次摆正，
  因为 10-20 试过摆正版，uav_reloc 的可信次数反而变少。
- uav_reloc 的门限是 10-18 用 FAST-LIO 旧图调的；换新图后飞行包的「有对应的内点率」最低 0.82，离门限 0.80 很近。
- 去人只去掉贴着轨迹、和设备同高的那部分人，以及设备静止时旁边的人；走动中拿设备的人身体其余部分还在图里
  （见「去人」「去静止旁人」两节）。
