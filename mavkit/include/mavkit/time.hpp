#pragma once

#include <ros/time.h>

namespace mavkit::time {

// 保持与 ROS 消息、TF 查询和回调队列的时间类型兼容。
using Time = ros::Time;
using Duration = ros::Duration;
using WallTime = ros::WallTime;
using WallDuration = ros::WallDuration;
using SteadyTime = ros::SteadyTime;

Time now();              // ROS 时间，启用仿真时跟随 /clock
WallTime wallNow();      // 系统时间
SteadyTime steadyNow();  // 单调时间

} // namespace mavkit::time
