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
    logger_.info("Keep disarm time={:.3f} s", seconds_);
    start_ = mavkit::time::now();
    return onRunning();
}

BT::NodeStatus DisarmWaitNode::onRunning() {
    mav_.requestArm(false);
    const mavkit::time::Duration elapsed = mavkit::time::now() - start_;
    if (elapsed.toSec() >= seconds_) {
        logger_.warn("Keep disarm end");
        return BT::NodeStatus::SUCCESS;
    }
    logger_.info_throttle(1.0, "Keep disarm ... {:.1f}/{:.1f} s", elapsed.toSec(), seconds_);
    return BT::NodeStatus::RUNNING;
}

void DisarmWaitNode::onHalted() {
    logger_.warn("Keep disarm halted");
}

} // namespace maxt
