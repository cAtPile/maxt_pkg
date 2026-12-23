#pragma once

#include <mavkit/maxt_mav.hpp>

// 保留现有 BT 节点使用的 maxt 名称，独立模块仅定义 mavkit 类型。
namespace maxt {
using mavkit::MavKit;
using mavkit::SetpointMode;
using mavkit::CurveState;
using mavkit::Pose;
using mavkit::GlobalPose;
using mavkit::Twist;
using mavkit::PIDController;
using mavkit::QuinticCurve;
using mavkit::GlobalNavCurve;
using mavkit::CalibrateTools;
namespace pose_tools = mavkit::pose_tools;
} // namespace maxt
