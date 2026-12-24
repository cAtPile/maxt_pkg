#include <maxt_pkg/maxt_nodes/disarm_wait_node.hpp>

#include <cmath>

namespace maxt {
BT::PortsList DisarmWaitNode::providedPorts() {
    return {BT::InputPort<double>("time", "wait time (s)")};
}

BT::NodeStatus DisarmWaitNode::onStart() {
    if (!getInput("time", seconds_) || !std::isfinite(seconds_) || seconds_ < 0) {
        logger_.error("{}: time must be a finite, non-negative duration in seconds.", name());
        return BT::NodeStatus::FAILURE;
    }
    start_ = mavkit::time::now();
    return onRunning();
}

BT::NodeStatus DisarmWaitNode::onRunning() {
    mav_.requestArm(false);
    const mavkit::time::Duration elapsed = mavkit::time::now() - start_;
    return elapsed.toSec() >= seconds_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

void DisarmWaitNode::onHalted() {}

} // namespace maxt
