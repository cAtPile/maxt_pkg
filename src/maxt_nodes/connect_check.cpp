#include <maxt_pkg/maxt_nodes/connect_check_node.hpp>
#include <Eigen/Geometry>
#include <cmath>

namespace maxt {

BT::PortsList ConnectCheckNode::providedPorts() {
    return {};
}

ConnectCheckNode::ConnectCheckNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MavActionNode(name, config, mav) {
}

BT::NodeStatus ConnectCheckNode::onStart() {
    start_time_ = ros::WallTime::now();
    mav_.info(name(), "Waiting for drone connection...");
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ConnectCheckNode::onRunning() {
    const double timeout = mav_.params().connect_check.timeout;
    if ((ros::WallTime::now() - start_time_).toSec() > timeout) {
        mav_.error(name(), "Connection timeout!");
        return BT::NodeStatus::FAILURE;
    }

    if (mav_.isConnected()) {
        const auto pose = mav_.GetCalibratePose();
        const auto& orientation = pose.pose.orientation;
        Eigen::Quaterniond q(orientation.w, orientation.x, orientation.y, orientation.z);
        const double norm = q.norm();
        if (!std::isfinite(norm) || norm < 1e-6) {
            ROS_INFO_THROTTLE(1.0, "ConnectCheckNode: Waiting for valid local pose...");
            return BT::NodeStatus::RUNNING;
        }
        q.normalize();
        const double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        // 将任务 +X 固定到连接时的机头水平朝向，只标定一次。
        mav_.mavCalibrate(1.0, 0.0, std::cos(yaw), std::sin(yaw));
        mav_.info(name(), "Drone connected.");
        // 本次连接检查成功时提交一次提示，不等待播放结果。
        mav_.playAudio("cn-ready.wav");
        return BT::NodeStatus::SUCCESS;
    }

    ROS_INFO_THROTTLE(1.0, "ConnectCheckNode: Waiting for drone connection...");
    return BT::NodeStatus::RUNNING;
}

void ConnectCheckNode::onHalted() {
    mav_.warn(name(), "Halted during connection check!");
}

} // namespace maxt
