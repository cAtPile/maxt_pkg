# MavKit 飞行参数

`MavKit::mavInit(nh)` 调用私有函数 `loadParams()`，从传入的 ROS 句柄读取
`heartbeat_rate` 和 `config/nav.yaml` 中的七组参数。当前入口使用私有句柄。

初始化成功后，`const MavParams& MavKit::params() const` 返回只读引用，
引用的有效期随所属的 `MavKit` 实例结束。

```cpp
const auto& cfg = mav.params();
const double timeout = cfg.takeoff.timeout;
```

| 成员 | 内容 |
|---|---|
| `heartbeat_rate` | 心跳频率，单位 Hz |
| `nav` | 速度、加速度、悬停超时、减速停车和 PID 增益 |
| `reach_check` | 高度、位置和速度的到达容差 |
| `connect_check` | 连接超时 |
| `takeoff` | 上升速度、稳定时间和超时 |
| `touch_down` | 下降速度、超时及着陆判定容差 |
| `guidance` | 引导容差、相机方向和比例增益 |
| `re_heading` | 偏航角速度、角加速度和角度容差 |

各组字段与 ROS 参数同名，缺省值见 `include/maxt_pkg/mavkit/mav_params.hpp`。
额外字段 `nav.pid_configured` 表示三个 PID 增益是否全部读取成功。
缺少增益不会阻止初始化。`loadParams()` 要求 `nav` 组的 `slow_down_time`、
`stop_acceleration`、`stop_velocity_tolerance` 和 `stop_settle_time` 均为有限正数。
校验失败时，`loadParams()` 和 `mavInit()` 均返回 `false`。

快照不会随 ROS 参数服务器的变化自动更新。`ConnectCheck` 使用启动快照中的
`mav_.params().connect_check.timeout`（默认 60 秒），重新进入节点时不会重读 ROS 参数。
尚未迁移的任务仍按原有逻辑读取参数，实际值可能与启动快照不同。
