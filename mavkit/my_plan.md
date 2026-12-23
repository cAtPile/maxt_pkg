| 当前需求 | 建议替代方案 |
|---|---|
| header.stamp.isZero() | mav_.hasValidPose() |
| 判断数据是否过期 | mav_.hasFreshNavigationData() |
| 获取坐标系 | mav_.getFrameId() 返回 std::string |
| 获取采样时间 | 使用 t_time 定义的时间类型 |
| 构造 ROS 消息 | 交给 adaptor_r1 |
| 保存悬停位姿 | 直接使用 Pose |