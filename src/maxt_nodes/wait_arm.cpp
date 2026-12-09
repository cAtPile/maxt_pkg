#include <maxt_pkg/maxt_nodes/wait_arm_node.hpp>

namespace maxt {

BT::PortsList WaitArmNode::providedPorts() {
    return {};
}

BT::NodeStatus WaitArmNode::onStart() {
    observed_arm_ = false;
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitArmNode::onRunning() {
    if (!mav_.isArmed()) {
        if (observed_arm_) {
            ROS_WARN("%s: disarmed during OFFBOARD transition.", name().c_str());
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    if (!observed_arm_) {
        observed_arm_ = true;
        mav_.playAudio("cn-armed.wav");
    }
    if (mav_.getMode() == "OFFBOARD") return BT::NodeStatus::SUCCESS;
    mav_.updateHomePose();
    mav_.requestMode("OFFBOARD");
    return BT::NodeStatus::RUNNING;
}

void WaitArmNode::onHalted() {
    // The heartbeat remains active when the tree stops waiting.
}

} // namespace maxt
