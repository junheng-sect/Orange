# drone_flight_skills

这是供 Orange 任务调用的 Noetic Python 功能包。它复用已经连接的任务上下文、监护回调和导航网关，不创建新的控制发布者。用现有的工作空间构建流程构建后加载 devel 环境。

## 调用方式

任务完成地面预检、冻结坐标参考并观察到本趟人工解锁后，使用已有的 `MissionContext`。起飞高度需与本趟网关装参一致。下面是接口示意，实际任务仍须提供场景对应的检查。

```python
flight = context.skills
flight.takeoff(height=height, expected_map_z=expected_map_z,
               pre_takeoff_check=winch.require_ready,
               clearance_check=check_entry)
```

任务完成并停稳后按目标选择一个接口。

- 普通慢降使用 `flight.land(pre_land_check=check_return)`。默认要求正常航段结束，并调用 `reprepare`。已经处于 READY 的悬停任务使用 `prepare_mode='ready_only'`。
- 车顶使用 `flight.land_on_roof(roof_target, landing_yaw, check_parked=car.landing_allowed, roof_map_z=roof_z)`。须先完成停车和随动交接，使网关处于 READY。可用 `before_descent` 追加本趟车位或任务检查。

`roof_target()` 每次根据本趟起飞偏置和当前车姿返回 `drone_odom` 中的车顶上方对准点 XYZ，单位为米。Z 是首次下降前的悬停高度。`roof_map_z` 是车顶平面在 `drone_map` 中的高度。`landing_yaw` 为 `drone_odom` 航向弧度。检查回调在拒绝时抛出任务异常，不能用历史许可替代本次核验。

## 运行约束

- [统一配置](../../../config/thresholds.yaml) 的 `takeoff`、`landing`、`roof_landing` 管理对应参数。一个任务只使用一份加载快照。修改配置后，在落地上锁且车停稳时重载相关模块。
- 车顶偏心恢复只处理已确认的 `DESCENDING`。回位通过规划器执行，暂停请求包含 `run_seq`、`land_session` 和状态时间戳。暂停回执须更新且属于同一会话。重试次数不包含首次下降。
- `landing_attempts` 保存各次偏差、暂停、回位及结局。`landing_anchor` 记录锚定，`handover` 记录需人工接管的原因。超时不重放结果未知的服务调用。只在收到着地和上锁证据后认定降落成功。
- 无规划器的固定锚点、普通地面慢降和独立 PX4 AUTO.LAND 测试不使用车顶偏心回位。
- 控制权、有效定位、净空、车位许可和触地保护仍由对应模块验证。地面联调和实飞必须独立验收。

## V4 事件

起飞和降落等待超时分别记 0810、0819。常规对准等待超时记 0828，车顶慢降水平偏心记 0846。确认偏心后先暂停当前会话。仅双路高度、实际停稳、车位和返回路径仍可信才允许恢复。三次重试耗尽且已确认保持时记 0865，等待接管。无法确认可暂停、网关明确拒绝和回执超时分别查 0850、0854、0855。着地后未上锁不得判成功。
