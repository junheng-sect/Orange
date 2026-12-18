# Orange 离线轨迹回放

独立的桌面程序，仅读取归档实验、拖入的 ROS1 主包和地图。无需启动主站、Bag Review、ROS 或 SSH。程序只监听本机，不连接设备。

## 启动与使用

使用 Python 3.11 或更新版本，在仓库或发布目录根执行以下命令。启动后打开 [本机回放页](http://127.0.0.1:8768/)，按 Ctrl+C 退出。

```bash
python3 -m pip install -r tools/warehouse_replay/requirements.txt
tools/warehouse_replay/warehouse-replay
```

可用 `--port` 指定端口，用 `--cache` 指定本机缓存根目录。默认沿用 `~/.cache/warehouse-monitor`，读取其中的 `display/`，只向回放专用子目录写入。可选安装命令为 `ln -s "$PWD/tools/warehouse_replay/warehouse-replay" "$HOME/.local/bin/warehouse-replay"`。

1. 实验盘未连接时可以直接拖入单份录包。
2. 在环境变量或仓库、发布目录根部的私有 `.env` 设置 `LOG_ANALYSIS_DIR`，指向包含 `log` 子目录的实验库根目录。含空格的路径用双引号包裹。环境变量优先。首次设置后重启本机服务，重新挂载同一路径的实验盘后点「刷新」即可。
3. 点「选择实验」，按日期、任务或文件名筛选。列表只索引 `log/YYYY-MM-DD/<实验 ID>/manifest.json`，支持旧版 `bag_reference`。列表中显示清单登记的配套记录，打开时再校验 SHA-256。缺失、校验失败或不唯一的配套文件会跳过并提示。也可直接拖入一个已封包的 ROS1 bag v2。单文件只有在哈希唯一匹配归档时才补充飞行和航点记录。
4. 打开后在首个可用位置暂停。点播放或按空格，左右方向键按无人机采样逐帧查看，只有车姿时按车姿步进。可拖动进度、循环、切换 0.1–8 倍速，点击时间轴或「事件」定位。图层可隐藏车机、目标、起降标记和各面墙，打开「未来轨迹」查看全程。
5. 「数据来源」可查看源话题、坐标系与文件哈希。飞控离地和着地取 `/mavros/extended_state` 状态变化，阶段和固定目标取当趟 `flight_*.json`、`goal_*.json`。金色虚线连接固定航点，新版读取 `/uav/goal`、`/uav/follow_pose` 和 `/winch/endpoints`，兼容旧 `/uav_nav/roof_follow_command` 及旧端点。速度为相邻位姿差分估计。系留线取录包端点，间距和夹角按两点直线计算，弯曲仅为示意。

支持 `/uav/pose_map`、`/uav/pose`、`/uav/odom` 和旧版 `/uav_nav/odom`。降级到 `/uav_reloc/pose` 或 `/fastlio/odom_world` 时参考点可能不同。主包 `/ugv/pose_map` 已按板端时钟记录，和系留端点一起经当趟静态 TF 转入点云坐标系。只读主包，不拼接车端单独录制的包。缺一端时只显示另一端，采样断档、定位失效和变换切换处不连线。

优先复用已同步的点云，再查找实验库 `log/orange/test_data/mapping/<地图 ID>/` 的 `map_world.pcd` 和 `meta.json`。重定位指纹包含配置及元数据，与 PCD 的 SHA-256 分开核对。版本未核验时可手动选图。已知冲突版本不可选。缺少可信变换时仅在原坐标系显示轨迹。

原始文件只读。上传文件在本机分块写入并于解析后清理，精简轨迹与历史点云分别缓存于 `~/.cache/warehouse-monitor/replay/` 和 `replay-maps/`。缓存含位置信息，按实验数据管理。

## 独立发布与开发

从完整仓库根执行以下命令。运行包包含预构建页面、地图处理模块、历史消息兼容和重定位指纹依赖，清单见 [package_desktop.py](../../scripts/package_desktop.py)。新目录不会带入本机 `.env`。仅使用发布包时不需要 Node.js。

```bash
python3 -B scripts/package_desktop.py replay dist/replay
dist/replay/tools/warehouse_replay/warehouse-replay
```

修改前端后在完整仓库根重新构建。共享图层和 Three.js 组件在 `tools/warehouse_common/`。浏览器测试还需要 Chrome 和可由 Node.js 加载的 Playwright。

```bash
npm install --prefix tools --no-save --no-package-lock three@0.180.0 esbuild@0.25.12
python3 -B tools/warehouse_replay/build_web.py
python3 -B -m unittest discover -s tools/warehouse_common
python3 -B -m unittest discover -s tools/warehouse_replay
node --test --test-concurrency=1 tools/warehouse_replay/test_*.cjs tools/warehouse_replay/test_*.mjs
```
