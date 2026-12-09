#include <maxt_pkg/maxt_nodes/nav/nav_raw_node.hpp>
#include <cmath>

namespace maxt {

static constexpr double DT_MIN = 1e-6;

BT::PortsList NavRawNode::providedPorts() {
    return {
        BT::OutputPort<double>("breakpoint_x"),
        BT::OutputPort<double>("breakpoint_y"),
        BT::OutputPort<double>("breakpoint_z"),
        BT::OutputPort<bool>("breakpoint_valid"),
        BT::InputPort<double>("x"),
        BT::InputPort<double>("y"),
        BT::InputPort<double>("z"),
        BT::InputPort<double>("timeout", 60.0, "timeout (s)")
    };
}

NavRawNode::NavRawNode(const std::string& name,
                               const BT::NodeConfiguration& config,
                               MavKit& mav, const ros::NodeHandle& nh)
    : MavActionNode(name, config, mav), nav_nh_(nh, "nav")
{
    nh.param<double>("reach_check/position_pose_tolerance", tolerance_, 0.1);
}

BT::NodeStatus NavRawNode::onStart() {
    waiting_for_stop_ = false;
    nav_nh_.param<double>("hold_timeout", hold_timeout_, 3.0);

    //获取bt参数
    if (!getInput<double>("x", tx_) ||
        !getInput<double>("y", ty_) ||
        !getInput<double>("z", tz_)) {
        ROS_ERROR("[NavRaw] Missing target coordinates!");
        return BT::NodeStatus::FAILURE;
    }
    getInput<double>("timeout", timeout_);

    //等待减速
    waiting_for_stop_ = mav_.isSlowingDown();
    if (waiting_for_stop_) {
        ROS_INFO("[NavRaw] Waiting for slowdown to complete before navigation.");
        return BT::NodeStatus::RUNNING;
    }
    return startNavigation();
}

BT::NodeStatus NavRawNode::startNavigation() {
    // x/y/z 直接使用 MAVROS 原始 local 坐标，不叠加 Home 或标定旋转。
    mav_.setQuinticCurveTarget(Eigen::Vector3d(tx_, ty_, tz_), true);
    T_ = mav_.getCurveTime();
    mav_.setSetpointMode(SetpointMode::CURVE_CTRL);

    start_time_ = ros::Time::now();
    traj_start_ = start_time_;
    last_time_ = start_time_;
    holding_ = false;

    ROS_INFO("[NavRaw] START: target=(%.2f,%.2f,%.2f) T=%.2f", tx_, ty_, tz_, T_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavRawNode::onRunning() {

    //等待减速
    if (waiting_for_stop_) {
        if (mav_.isSlowingDown()) return BT::NodeStatus::RUNNING;
        waiting_for_stop_ = false;
        return startNavigation();
    }

    ros::Time now = ros::Time::now();
    double dt = (now - last_time_).toSec();
    if (dt <= DT_MIN) return BT::NodeStatus::RUNNING;
    last_time_ = now;

    //超时失败
    double elapsed = (now - start_time_).toSec();
    if (elapsed > timeout_) {
        ROS_ERROR("[NavRaw] Timeout! elapsed=%.1f", elapsed);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::FAILURE;
    }

    //曲线控制
    const double t = (now - traj_start_).toSec();
    if (t < T_) {
        return BT::NodeStatus::RUNNING;
    }

    //TODO：使用mavkit的到达检查
    // 曲线结束后检查到达情况，按配置的末端对齐超时强制完成。
    auto pose = mav_.GetRawPose();
    double err_x = tx_ - pose.pose.position.x;
    double err_y = ty_ - pose.pose.position.y;
    double err_z = tz_ - pose.pose.position.z;
    double err = std::sqrt(err_x*err_x + err_y*err_y + err_z*err_z);

    //末端对齐
    if (!holding_) {
        holding_ = true;
        hold_start_ = now;
        // 仅在进入末端阶段时设置，避免每个 tick 清除积分。
        mav_.setPIDTarget(Eigen::Vector3d(tx_, ty_, tz_), true);
        mav_.setSetpointMode(SetpointMode::PID_CTRL);
    }

    //正常成功
    if (err < tolerance_) {
        ROS_INFO("[NavRaw] REACHED: pos=(%.3f, %.3f, %.3f) pos_err=%.3f elapsed=%.2fs",
                 pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
                 err, elapsed);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::SUCCESS;
    }

    //强制成功
    double hold_elapsed = (now - hold_start_).toSec();
    if (hold_elapsed > hold_timeout_) {
        ROS_WARN("[NavRaw] Hold timeout (%.1fs), err=%.3f. Forcing SUCCESS.",
                 hold_elapsed, err);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}



void MavActionNode::recordBreakpointAndSlowDown() {
    const auto pose = mav_.GetRawPose();
    const auto& p = pose.pose.position;
    const bool valid = !pose.header.stamp.isZero() &&
        std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    setOutput("breakpoint_valid", false);
    if (valid) {
        setOutput("breakpoint_x", p.x);
        setOutput("breakpoint_y", p.y);
        setOutput("breakpoint_z", p.z);
        setOutput("breakpoint_valid", true);
        ROS_WARN("[%s] Halted: breakpoint=(%.3f, %.3f, %.3f). Slowing down.",
                 name().c_str(), p.x, p.y, p.z);
    } else {
        ROS_WARN("[%s] Halted without valid pose; breakpoint unavailable. Slowing down.",
                 name().c_str());
    }
    mav_.setSetpointMode(SetpointMode::SLOW_DOWN);
}

void NavRawNode::onHalted() {
    recordBreakpointAndSlowDown();
}

} // namespace maxt
