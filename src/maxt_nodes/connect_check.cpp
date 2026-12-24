#include <mavkit/params.hpp>
#include <maxt_pkg/maxt_nodes/connect_check_node.hpp>
#include <Eigen/Geometry>
#include <cmath>

namespace maxt {
BT::PortsList ConnectCheckNode::providedPorts() {
    return {};
}

ConnectCheckNode::ConnectCheckNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MavActionNode(name, config, mav) {}

BT::NodeStatus ConnectCheckNode::onStart() {
    timeout_ = mavkit::params::connectTimeout();

    start_time_ = mavkit::time::wallNow();
    logger_.info("Waiting for drone connection (timeout {:.1f} s)", timeout_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ConnectCheckNode::onRunning() {
    const auto now = mavkit::time::wallNow();
    if ((now - start_time_).toSec() > timeout_) {
        logger_.error("Connection check timed out after {:.1f} s", timeout_);
        return BT::NodeStatus::FAILURE;
    }

    if (mav_.isConnected()) {
        const auto pose = mav_.GetCalibratePose();
        Eigen::Quaterniond q = pose.orientation;
        const double norm = q.norm();
        if (!std::isfinite(norm) || norm < 1e-6) {
            logger_.info_throttle(1.0, "Waiting for valid local pose...");
            return BT::NodeStatus::RUNNING;
        }
        q.normalize();
        const double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        // 将任务 +X 固定到连接时的机头水平朝向，只标定一次。
        mav_.mavCalibrate(1.0, 0.0, std::cos(yaw), std::sin(yaw));
        logger_.info("Drone connected, heading calibrated");
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void ConnectCheckNode::onHalted() {
    logger_.warn("Connection check halted");
}

} // namespace maxt
