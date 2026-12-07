#include <maxt_pkg/maxt_nodes/auto_arm/auto_arm_node.hpp>

namespace maxt {

BT::PortsList AutoArmNode::providedPorts() {
    return {};
}

BT::NodeStatus AutoArmNode::onStart() {
    observed_arm_ = false;
    next_request_ = ros::SteadyTime();
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AutoArmNode::onRunning() {
    if (!mav_.isArmed()) {
        if (observed_arm_) {
            ROS_WARN("%s: disarmed during OFFBOARD transition.", name().c_str());
            return BT::NodeStatus::FAILURE;
        }
        const auto now = ros::SteadyTime::now();
        if (now >= next_request_) {
            next_request_ = now + ros::WallDuration(1.0);
            mav_.requestArm(true);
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

void AutoArmNode::onHalted() {
    // The heartbeat remains active when the tree stops waiting.
}

} // namespace maxt
