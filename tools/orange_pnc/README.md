# OrangePNC 车端模块

取自 `orange-pnc@93377fe` 的固定路线控制器及其必要依赖。主仓保留当前 test6、test7 对接和停车凭证。运行门限由 [thresholds.yaml](../../config/thresholds.yaml) 提供，修改后需要重新构建。

## 离线验证

在仓库根目录运行。此构建只编译控制器测试和回放程序。

```bash
out=$(mktemp -d)
cmake -S tools/orange_pnc -B "$out"
cmake --build "$out" -j2
ctest --test-dir "$out" --output-on-failure
python3 -B tools/orange_pnc/test_bundle.py
```

`threshold_header.py` 读取 orange_gates 校验后的快照。构建目录中的 thresholds.hpp 与安装包内的头文件均由此生成。安装包同时绑定车图、固定转场路径和 thresholds_sha256。板端按版本检查二进制和 site.json 的摘要，车端每次状态回显配置摘要。缺失或不一致须在地面重新核验，旧版只允许释放既有进程。

运行中循环间隔超过 60 ms 只计 0304。控制和应答超时共用 500 ms。输出线程独立置零并锁存，过期后不能被迟到更新复活。该变动延长了可能持续输出旧速度的时间。障碍、定位、控制权竞争、人工急停和驾驶模式检查独立有效。已触发 HELD 后必须重新确认停稳、清障并由现场人员明确请求恢复。

本机离线编译与模拟车不能替代 M65 Melodic 编译、驱动验证或停车距离实测。
