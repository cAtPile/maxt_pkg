#include <maxt_pkg/maxt_nodes/hover_node.hpp>

namespace maxt {
BT::PortsList HoverNode::providedPorts() {
    return {
        BT::InputPort<double>("hover_duration", 1.0, "hover duration (s)")
    };
}

HoverNode::HoverNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MavActionNode(name, config, mav) {}

BT::NodeStatus HoverNode::onStart() {
    if (!getInput<double>("hover_duration", hover_duration_)) {
        hover_duration_ = 1.0;
        logger_.warn("Invalid hover duration, defaulting to 1.0 s");
    }

    //判断是否减速
    waiting_for_stop_ = mav_.isSlowingDown();
    if (waiting_for_stop_) return BT::NodeStatus::RUNNING;

    const auto sample = mav_.getPoseSample();
    const auto& position = sample.pose.position;
    if (!sample.valid || !mav_.setHoverTarget(position, mav_.getHoldYaw())) {
        logger_.error("Missing pose or hover target rejected.");
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::FAILURE;
    }
    start_time_ = mavkit::time::now();

    logger_.info("holding at ({:.2f}, {:.2f}, {:.2f}) for {:.2f} s",
             position.x(), position.y(), position.z(), hover_duration_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus HoverNode::onRunning() {
    if (waiting_for_stop_) {
        if (mav_.isSlowingDown()) return BT::NodeStatus::RUNNING;
        return onStart();
    }
    if ((mavkit::time::now() - start_time_).toSec() >= hover_duration_) {
        logger_.info("hover completed.");
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void HoverNode::onHalted() {
    logger_.warn("hover halted!");
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
}

} // namespace maxt
