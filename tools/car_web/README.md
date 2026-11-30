# 小车网页控制台（car_web）

小车地图、导航和行车控制由浏览器直连车端 rosbridge。绕线器由提供网页的电脑通过 TCP 单次下发，HTTP 服务只依赖 Python 标准库。

## 启动方式

```bash
tools/car_web/serve.sh [端口] [--host 监听地址] [--winch-host 主机] [--winch-port 端口] [--winch-timeout 秒]
```

默认监听所有网口的 8080 端口，兼容原来的 `car-web` 入口。也可直接打开 `index.html` 使用小车功能，此时绕线器面板提示使用 HTTP 服务。

## 切换车上保存的地图

点击顶部的 **当前地图**，按楼层选择目标，点击 **切换**。车端会加载目标地图，同时将它设为默认地图。小车停稳并结束导航、回充对桩、重定位或建图后即可切换。

网页收到目标地图 ID、加载成功状态和新栅格后，会刷新点位并提示核对定位。需要调整车的位置或朝向时，使用 **辅助维护 → 重定位**。手机 App 发起的地图切换也会同步到网页。

若显示 **切换结果待确认**，可点 **重新核对** 读取车端实际状态，连接恢复后网页也会自动核对。这两种核对都只读取地图。

## 系留绕线器

- 行车控制的 **紧急停止** 向小车发出停止指令。绕线器面板独立控制线盘。
- 快捷档位 **0 / 10 / 100 / 220 / 300** 分别对应零力矩、放线、默认、收线、强收，点击即下发。也可拖动滑块或输入 0～500 的整数后按回车或点击 **下发 DUTY**。
- 可见页面每 3 秒查询一次。服务端串行访问绕线器，普通查询复用 2 秒内的结果，点击 **探测** 立即进行 TCP 握手并关闭连接，探测发送 0 字节。
- **在线** 表示 TCP 可连接，延迟是建连耗时。**最近下发** 为本服务最近成功写出的值。协议没有电机反馈；板端自动节点运行时会按其周期再次下发自己的值，默认周期为 1 秒。
- 服务端按字段依次读取命令行、环境变量 `WINCH_HOST` / `WINCH_PORT`、同目录私有文件 `winch.local.json`（如 `{"host":"winch.local","port":8080}`）、仓库根目录 `.env`、驱动配置 `src/drivers/tether_winch_control/config/winch.yaml` 的 `tcp.host` 和 `tcp.port`。修改配置后重启服务。
- `GET /api/winch/status` 查询状态，`?probe=1` 强制探测。`POST /api/winch/duty` 接受 JSON 对象（如 `{"duty":100}`），每次只发送一帧。输入错误返回 400，设备未配置返回 503，TCP 失败返回 502。

### 固定绕线器地址

1. 在路由器的在线设备列表中核对绕线器控制板的 MAC 和当前 IPv4 地址。在 DHCP 静态分配中为这块控制板保留该地址。
2. 在运行控制台的电脑上创建 `tools/car_web/winch.local.json`，将 `host` 填为保留的地址，`port` 填为控制板的 TCP 端口。这个文件已由 Git 忽略。如果启动服务时指定了 `--winch-host` 或 `WINCH_HOST`，需要同步更新该设置。
3. 重启网页服务，点击绕线器面板的「探测」。也可以请求 `/api/winch/status?probe=1`，核对返回的 `host`、`port` 和 `online`。探测只做 TCP 握手。

香橙派的 `tether_winch_control` 自动节点从自己的 ROS 配置读取 `tcp.host` 和 `tcp.port`。启用自动绕线前，在板端核对这两个字段与保留地址一致。

## rosbridge 端点配置

连接地址按以下优先级决定（支持直接打开 HTML）：

1. URL 查询参数 `?ws=ws://<host>:9090`（单次覆盖）。
2. 同目录私有文件 `config.local.js`（已由 `.gitignore` 忽略），可配置多个候选端点同时探测：
   ```js
   window.CAR_ROSBRIDGE_URLS = ["ws://car-a.local:9090", "ws://car-b.local:9090"];
   ```
   注意：其中的地址对访问页面的浏览器可见。
3. 未配置时默认使用 `ws://spirit.local:9090`。

## 回归测试

在仓库根目录执行 `python3 -m unittest discover -s tools/car_web -p 'test_*.py' -v` 验证静态服务、配置优先级和回环 TCP 协议。开发机已安装 Chrome、Node.js 和 Node 可加载的 `playwright` 包时，执行 `node --test tools/car_web/test_map_switch.cjs` 验证切图、画布操作、桌面与窄屏布局和绕线器交互。浏览器测试使用模拟 rosbridge 与 HTTP 回执。
