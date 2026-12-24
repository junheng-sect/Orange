# Ubuntu 上的 ROS Noetic 干净构建

在 Orange 根目录执行。基础镜像为固定摘要的 Ubuntu 20.04 / ROS Noetic Desktop Full，验收平台为 Linux amd64。镜像构建时下载依赖，工作空间编译和测试在断网容器内进行。

```bash
docker build -t orange/noetic-build:noetic docker/noetic-build

work="$(mktemp -d)"
git archive HEAD | tar -xf - -C "$work"
docker run --rm --pull=never --network none --cap-drop=ALL \
  --security-opt=no-new-privileges --user "$(id -u):$(id -g)" \
  --cpuset-cpus=0-7 --memory=13g -e HOME=/tmp -e GTSAM_JOBS=4 \
  --mount "type=bind,src=$work,dst=/ws" -w /ws \
  --entrypoint /bin/bash orange/noetic-build:noetic -ec \
  'scripts/build.sh -j4 -p3 --no-status && docker/noetic-build/test.sh'
```

`git archive HEAD` 只导出指定提交的受跟踪文件，新检出没有 `build/`、`devel/`、`.deps/`、个人 `.env` 或板端配置。CPU 编号和并发数可按主机资源调整。产物、catkin 日志和各包的 `build/<pkg>/test_results/` 留在 `$work`，下次干净验收重新创建目录。

## 依赖来源

- `scripts/build.sh` 从仓库 `third_party/` 编译 Livox-SDK2 和 GTSAM 4.0.3，安装到该检出的 `.deps/`，再调用 `catkin build`。
- Dockerfile 从官方源码构建只读 ZXing-C++ 3.0.0 和 AprilTag 3.4.5，分别校验 SHA-256。ZXing 的实现需要支持 `<format>` 的 C++20 标准库，镜像只为 ZXing 指定 GCC 13；catkin 包使用 Focal 默认编译器。Noetic 软件源的 AprilTag 3.2.0 在现有合成标签 ROI 位移回归上与板端版本的输出不同。
- 基础桌面镜像提供 Noetic、catkin、OpenCV、PCL 等。Dockerfile 另装 catkin-tools、MAVROS、Ceres、GStreamer 和 v4l-utils。隔离测试使用 `qrencode` 生成扫码样本、`tmux` 验证断开重连、`pdfinfo` 检查标签文件。Ubuntu Toolchain PPA 的密钥按指纹核验，仅用于容器环境。
- Focal 的 rosdep 键 `libzxing-dev` 会解析为旧包 `libzxingcore-dev`，Noetic 的 `apriltag` 二进制包也低于本项目要求。原生 Noetic 环境应先按 Dockerfile 安装这两个源码版本，再用 rosdep 安装其他依赖；对应跳过项为 `--skip-keys "libzxing-dev apriltag"`。

## 验收范围

默认发现 22 个包。catkin 在干净构建中另生成内部包 `catkin_tools_prebuild`。

`test_uav_independent.sh` 先解析新版扫码相机入口并核对参数。它在禁止导入旧导航、绞盘和 nav_test 模块的条件下加载网页遥测和底座，检查实时订阅、录包 launch 与旧参数拒绝行为，再使用模拟进程验证同底座多趟任务的准备和释放。随后在临时目录中仅保留新版车机所需的脚本、工具、配置及基础依赖，执行手飞与test7 预览、UAV 单测、净空路径构造和模拟的 fusion 预检。

`test_ugv_bridge.py` 仅在没有外部网络的容器内运行，使用独立 Master、模拟 M65 和 CH6 验证 test7 控车、重连、相对随动租约、精准返顶与主包。

测试入口运行 `catkin test` 和 `catkin_test_results build`，并补跑未注册的定位、导航与板端监控单元测试、RC 录包、无人机、独立 UGV 控制器和绕线器测试。需要真实地图、飞行 bag、摄像头、雷达、PX4 或 RK3588 专有插件的实机验收另行进行。电脑端监控使用 Python 3.11+，其路径与 SSH 模拟测试可在 Ubuntu 开发机运行：

```bash
python3 -B -m unittest discover -s tools/warehouse_monitor -p 'test_board*.py'
```

### MN 右排激光回归

在已构建的断网 Noetic 容器中运行。模拟测试自行创建环回 Master，直接运行编译出的车端控制器，替换 WebSocket 传输，核对合成扫描、车桥转换、零速、回执与旧通道。此测试不测实车制动距离。

```bash
cmake -S tools/ugv -B /tmp/ugv-tests -DM65_ROS=ON
cmake --build /tmp/ugv-tests
/tmp/ugv-tests/test_control
timeout -k 10 45 python3 -Bu docker/noetic-build/test_mn_obstacles.py /tmp/ugv-tests/devel/lib/ugv/ugv
```

### MN 站位与控线回归

下列命令在已构建并加载环境的断网 Noetic 容器中执行。使用临时套接字、私有 Master、模拟机车反馈和仅监听环回地址的 TCP 接收端。不会启动实机服务。

```bash
python3 -B -m unittest discover -s tools/uav -p 'test_station_gate.py'
python3 -B -m unittest discover -s tools/uav -p 'test_mn_four.py'
python3 -B -m unittest discover -s tools/warehouse_monitor -p 'test_winch_custody.py'
export ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
roscore -p 11431 &
master=$!
trap 'kill -INT "$master" 2>/dev/null || true' EXIT
until rosparam list >/dev/null 2>&1; do sleep .2; done
timeout 40 python3 -Bu docker/noetic-build/test_mn_winch.py
```

### MN 调平外部定位隔离测试

使用已构建的 Noetic 工作空间，包含 fastlio_gravity_bridge、uav_relocalization、map_manager 和录包所需的消息类型。仅在断网 Docker 内执行。只读挂入调平机图目录和 120713 静止包，给定未使用的输出目录。

```bash
bash docker/noetic-build/test_mn_level_ev.sh /input-map /static.bag /out/synthetic
```

测试实际重力桥、双窗解算和 CH6 录包器。静止输入来自归档点云，运动和 PX4 反馈为合成数据，故意加入大的相对高度和航向差。检查锁定前隔离、错误会话和时间戳、首帧、重复解、速度和协方差、关包读回、节点退出、重复帧及时间回退。没有 MAVROS、PX4、底盘、绞盘或传感器硬件。输出只能验证坐标链和软件处理。旧入口及中断流程另由 test_mn_roundtrip、test_mn_roundtrip_cli 和 test_board_uav_adapter 验证。
