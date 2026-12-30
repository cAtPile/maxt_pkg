#include <maxt_pkg/maxt_nodes/nav/nav_raw_node.hpp>
#include <cmath>

namespace maxt {


BT::PortsList NavRawNode::providedPorts() {
    return {
        BT::OutputPort<double>("breakpoint_x"),
        BT::OutputPort<double>("breakpoint_y"),
        BT::OutputPort<double>("breakpoint_z"),
        BT::OutputPort<bool>("breakpoint_valid"),
        BT::InputPort<double>("x"),
        BT::InputPort<double>("y"),
        BT::InputPort<double>("z"),
        BT::InputPort<double>("timeout", 60.0, "timeout (s)"),
        BT::InputPort<bool>("accept_hold_timeout", true, "Treat alignment timeout as success")
    };
}

NavRawNode::NavRawNode(const std::string& name,
                               const BT::NodeConfiguration& config,
                               MavKit& mav, const mavkit::params::Mission& params)
    : MavActionNode(name, config, mav), params_(params)
{
    tolerance_ = params_.positionTolerance();
}

BT::NodeStatus NavRawNode::onStart() {
    mavkit::NavigationGoal goal;
    goal.tolerance = tolerance_;
    goal.hold_timeout = params_.holdTimeout();
    if (!getInput("x", goal.target.x()) || !getInput("y", goal.target.y()) ||
        !getInput("z", goal.target.z()) || !getInput("timeout", goal.timeout) ||
        !getInput("accept_hold_timeout", accept_hold_timeout_)) {
        logger_.error("Invalid navigation inputs");
        return BT::NodeStatus::FAILURE;
    }
    goal_id_ = mav_.startNavigation(goal);
    if (!goal_id_) {
        logger_.error("Invalid navigation goal or motion limits");
        return BT::NodeStatus::FAILURE;
    }
    logger_.info("START: target=({:.2f},{:.2f},{:.2f})",
                 goal.target.x(), goal.target.y(), goal.target.z());
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavRawNode::onRunning() {
    using Status = mavkit::NavigationStatus;
    switch (mav_.navigationStatus(goal_id_)) {
        case Status::WaitingForStop:
        case Status::Tracking:
        case Status::Aligning:
            return BT::NodeStatus::RUNNING;
        case Status::Reached:
            logger_.info("Navigation reached target");
            return BT::NodeStatus::SUCCESS;
        case Status::HoldTimedOut:
            logger_.warn("Alignment timed out, accepted={}", accept_hold_timeout_);
            return accept_hold_timeout_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        case Status::TimedOut:
            logger_.error("Navigation timed out");
            return BT::NodeStatus::FAILURE;
        case Status::Canceled:
            logger_.warn("Navigation canceled or superseded");
            return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::FAILURE;
}

void NavRawNode::onHalted() {
    const auto pose = mav_.getPoseSample();
    const auto& p = pose.pose.position;
    const bool valid = pose.valid &&
        std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
    setOutput("breakpoint_valid", false);
    if (valid) {
        setOutput("breakpoint_x", p.x());
        setOutput("breakpoint_y", p.y());
        setOutput("breakpoint_z", p.z());
        setOutput("breakpoint_valid", true);
        logger_.warn("[{}] Halted: breakpoint=({:.3f}, {:.3f}, {:.3f}).",
                 name(), p.x(), p.y(), p.z());
    } else {
        logger_.warn("[{}] Halted without valid pose; breakpoint unavailable.",
                 name());
    }
    mav_.cancelNavigation(goal_id_);
}

} // namespace maxt
