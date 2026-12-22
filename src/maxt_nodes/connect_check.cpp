#include <maxt_pkg/maxt_nodes/connect_check_node.hpp>
#include <t_logger/logger.hpp>
#include <Eigen/Geometry>
#include <cmath>

namespace maxt {
namespace {
const t_logger::Logger& node_logger() {
    static const auto logger = t_logger::get_logger("NODE", "ConnectCheck");
    return logger;
}

} // namespace

BT::PortsList ConnectCheckNode::providedPorts() {
    return {};
}

ConnectCheckNode::ConnectCheckNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MavActionNode(name, config, mav) {
    status_subscription_ = subscribeToStatusChange(
        [log = t_logger::get_logger("BT", "ConnectCheck")](
            BT::TimePoint, const BT::TreeNode& node, BT::NodeStatus from, BT::NodeStatus to) {
            log.info("{}: {} -> {}", node.name(), BT::toStr(from), BT::toStr(to));
        });
}

BT::NodeStatus ConnectCheckNode::onStart() {
    // 每次启动从节点私有命名空间读取本模块的 ROS 参数。
    ros::NodeHandle params("~connect_check");
    params.param("timeout", timeout_, 60.0);

    start_time_ = ros::WallTime::now();
    node_logger().info("Waiting for drone connection (timeout {:.1f} s)", timeout_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ConnectCheckNode::onRunning() {
    const auto now = ros::WallTime::now();
    if ((now - start_time_).toSec() > timeout_) {
        node_logger().error("Connection check timed out after {:.1f} s", timeout_);
        return BT::NodeStatus::FAILURE;
    }

    if (mav_.isConnected()) {
        const auto pose = mav_.GetCalibratePose();
        const auto& orientation = pose.pose.orientation;
        Eigen::Quaterniond q(orientation.w, orientation.x, orientation.y, orientation.z);
        const double norm = q.norm();
        if (!std::isfinite(norm) || norm < 1e-6) {
            node_logger().info("Waiting for valid local pose...");
            return BT::NodeStatus::RUNNING;
        }
        q.normalize();
        const double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                      1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        // 将任务 +X 固定到连接时的机头水平朝向，只标定一次。
        mav_.mavCalibrate(1.0, 0.0, std::cos(yaw), std::sin(yaw));
        node_logger().info("Drone connected, heading calibrated");
        // 本次连接检查成功时提交一次提示，不等待播放结果。
        mav_.playAudio("cn-ready.wav");
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void ConnectCheckNode::onHalted() {
    node_logger().warn("Connection check halted");
}

} // namespace maxt
