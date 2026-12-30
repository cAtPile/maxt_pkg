#include <mavkit/params.hpp>
#include <maxt_pkg/maxt_nodes/connect_check_node.hpp>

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
        logger_.fatal("Connection check timed out after {:.1f} s", timeout_);
        return BT::NodeStatus::FAILURE;
    }

    if (mav_.isConnected()) {
        logger_.succeed("Drone connected");
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void ConnectCheckNode::onHalted() {
    logger_.warn("Connection check halted");
}

} // namespace maxt
