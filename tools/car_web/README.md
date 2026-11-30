# 小车网页控制台（car_web）

浏览器直连车端 rosbridge 的纯前端控制台，无后端依赖。

## 启动方式

```bash
tools/car_web/serve.sh [端口]   # 默认 8080
```

也可直接用浏览器打开 `index.html`。

## 切换车上保存的地图

点击顶部的 **当前地图**，按楼层选择目标，点击 **切换**。车端会加载目标地图，同时将它设为默认地图。小车停稳并结束导航、回充对桩、重定位或建图后即可切换。

网页收到目标地图 ID、加载成功状态和新栅格后，会刷新点位并提示核对定位。需要调整车的位置或朝向时，使用底部的 **重定位**。手机 App 发起的地图切换也会同步到网页。

若显示 **切换结果待确认**，可点 **重新核对** 读取车端实际状态，连接恢复后网页也会自动核对。这两种核对都只读取地图。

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

在仓库根目录执行 `python3 tools/car_web/test_serve.py` 验证静态服务。开发机已安装 Chrome、Node.js 和 Node 可加载的 `playwright` 包时，执行 `node --test tools/car_web/test_map_switch.cjs` 验证切图流程。浏览器测试使用模拟 rosbridge。
