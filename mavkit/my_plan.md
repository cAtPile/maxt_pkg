| 当前需求 | 建议替代方案 |
|---|---|
| header.stamp.isZero() | mav_.hasValidPose() |
| 判断数据是否过期 | mav_.hasFreshNavigationData() |
| 获取坐标系 | mav_.getFrameId() 返回 std::string |
| 获取采样时间 | 使用 t_time 定义的时间类型 |
| 构造 ROS 消息 | 交给 adaptor_r1 |
| 保存悬停位姿 | 直接使用 Pose |


| 控制场景 | Px | Py | Pz | Vx | Vy | Vz | 加速度 | Yaw | YawRate |
|---|---|---|---|---|---|---|---|---|---|
| 悬停 | ✓ | ✓ | ✓ |  |  |  |  | ✓ |  |
| 起飞/降落 | ✓ | ✓ |  |  |  | ✓ |  | ✓ |  |
| 视觉引导 |  |  | ✓ | ✓ | ✓ |  |  | ✓ |  |
| 航向调整 | ✓ | ✓ | ✓ |  |  |  |  | ✓ | ✓ |
| 航向角速度控制(取消) | ✓ | ✓ | ✓ |  |  |  |  |  | ✓ |
| 避障规划 | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| 五次曲线 | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |  |
| 精确降落     |   |   |   | ✓  | ✓  | ✓  |   |   |  |

需要梳理
| 模式 | 实际行为 |
|---|---|
| STANDBY | 停止发布设定值 |
| HEARTBEAT | 持续发布当前实测位姿 |
| CONTROL | 发布经过标定转换的目标位置 |
| RAW_CTRL | 直接发布局部原始控制目标 |
| GLOBAL_RAW_CTRL | 发布全球控制目标 |
| CURVE_CTRL | 定时采样五次曲线 |
| PID_CTRL | 定时计算 PID 控制输出 |
| SLOW_DOWN | 生成减速曲线，稳定后进入 HEARTBEAT |