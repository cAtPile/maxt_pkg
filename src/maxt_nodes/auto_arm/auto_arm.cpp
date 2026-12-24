#include <maxt_pkg/maxt_nodes/auto_arm/auto_arm_node.hpp>

namespace maxt {
BT::PortsList AutoArmNode::providedPorts() {
    return {};
}

BT::NodeStatus AutoArmNode::onStart() {
    observed_arm_ = false;
    next_request_ = mavkit::time::SteadyTime();
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AutoArmNode::onRunning() {
    if (!mav_.isArmed()) {
        if (observed_arm_) {
            logger_.warn("{}: disarmed during OFFBOARD transition.", name());
            return BT::NodeStatus::FAILURE;
        }
        const auto now = mavkit::time::steadyNow();
        if (now >= next_request_) {
            next_request_ = now + mavkit::time::WallDuration(1.0);
            mav_.requestArm(true);
        }
        return BT::NodeStatus::RUNNING;
    }
    observed_arm_ = true;
    if (mav_.getMode() == "OFFBOARD") return BT::NodeStatus::SUCCESS;
    mav_.updateHomePose();
    mav_.requestMode("OFFBOARD");
    return BT::NodeStatus::RUNNING;
}

void AutoArmNode::onHalted() {
    // The heartbeat remains active when the tree stops waiting.
}

} // namespace maxt
