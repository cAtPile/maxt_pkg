#include <maxt_pkg/maxt_nodes/nav/nav_avoide_node.hpp>
#include <maxt_pkg/mavkit/maxt_mav.hpp>
#include <maxt_pkg/adaptor_r1/planner_debug.hpp>
#include <cmath>

namespace maxt {
NavAvoideNode::NavAvoideNode(const std::string& name, const BT::NodeConfiguration& config,
                             MavKit& mav, const mavkit::Topics& topics)
    : MaxtStatefulActionNode(name, config), mav_(mav), planner_(topics) {
    targets_ = adaptor_r1::advertisePlannerDebug(planner_.topics());
}

BT::PortsList NavAvoideNode::providedPorts() {
    return {
        BT::InputPort<double>("x"),
        BT::InputPort<double>("y"),
        BT::InputPort<double>("z"),
        BT::InputPort<double>("timeout", 60.0, "timeout (s)"),
        BT::InputPort<double>("tolerance", 0.1, "endpoint tolerance (m)")
    };
}

BT::NodeStatus NavAvoideNode::onStart() {
    auto& p = goal_;
    if (!getInput("x", p.x()) || !getInput("y", p.y()) || !getInput("z", p.z()) ||
        !getInput("timeout", timeout_) || !getInput("tolerance", tolerance_) ||
        !std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()) ||
        !std::isfinite(timeout_) || timeout_ <= 0 ||
        !std::isfinite(tolerance_) || tolerance_ <= 0) {
        logger_.error("Invalid goal, timeout or tolerance.");
        return BT::NodeStatus::FAILURE;
    }
    target_rejected_ = sent_ = endpoint_commanded_ = false;
    start_ = mavkit::time::wallNow();
    planner_.start(
        [this](const mavkit::PlannerCommand& msg) { command(msg); },
        [this] { return mav_.getFrameId(); },
        [this](const std::string& frame, const std::string& error) {
            logger_.warn_throttle(1.0, "Cannot transform lidar cloud to {}: {}",
                                  frame.c_str(), error.c_str());
        });
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavAvoideNode::onRunning() {
    if ((mavkit::time::wallNow() - start_).toSec() >= timeout_) {
        logger_.warn("Timed out before reaching the goal.");
        onHalted();
        return BT::NodeStatus::FAILURE;
    }
    const auto pose = mav_.getPoseSample();
    if (!sent_ && !pose.frame_id.empty() && planner_.ready()) {
        goal_frame_ = pose.frame_id;
        goal_stamp_ = mavkit::time::now();
        planner_.publishGoal(goal_, goal_frame_, goal_stamp_);
        sent_ = true;
        const auto& p = goal_;
        logger_.info("Published /goal in {}: pos=({:.3f}, {:.3f}, {:.3f}), stamp={:.3f}",
                 goal_frame_, p.x(), p.y(), p.z(), goal_stamp_.toSec());
    }
    planner_.poll();
    if (target_rejected_) {
        logger_.error("Avoidance target rejected.");
        onHalted();
        return BT::NodeStatus::FAILURE;
    }
    if (!endpoint_commanded_) return BT::NodeStatus::RUNNING;
    const auto& p = pose.pose.position;
    if (!(std::hypot(p.x() - goal_.x(), p.y() - goal_.y(), p.z() - goal_.z()) <= tolerance_)) {
        return BT::NodeStatus::RUNNING;
    }
    onHalted();
    return BT::NodeStatus::SUCCESS;
}

void NavAvoideNode::command(const mavkit::PlannerCommand& msg) {
    if (target_rejected_) return;
    const char* rejection = nullptr;
    if (!sent_) {
        rejection = "goal not published";
    } else if (msg.stamp < goal_stamp_) {
        rejection = "command predates goal";
    } else if (!msg.ready) {
        rejection = "trajectory status is not READY";
    }
    if (!rejection) {
        const auto& sample = msg.sample;
        if (!mav_.setAvoidanceTarget(sample, msg.yaw, msg.yaw_dot)) {
            endpoint_commanded_ = false;
            target_rejected_ = !mav_.isSlowingDown();
            rejection = target_rejected_ ? "target rejected" : "slowing down";
        }
    }
    logger_.info_throttle(1.0,
        "/position_cmd {}: trajectory_id={} flag={} frame={} stamp={:.3f} "
        "pos=({:.3f}, {:.3f}, {:.3f}) vel=({:.3f}, {:.3f}, {:.3f}) acc=({:.3f}, {:.3f}, {:.3f}) "
        "yaw={:.3f} yaw_rate={:.3f}",
        rejection ? rejection : "accepted",
        static_cast<unsigned>(msg.trajectory_id), static_cast<unsigned>(msg.trajectory_flag),
        msg.frame_id.c_str(), msg.stamp.toSec(),
        msg.sample.position.x(), msg.sample.position.y(), msg.sample.position.z(),
        msg.sample.velocity.x(), msg.sample.velocity.y(), msg.sample.velocity.z(),
        msg.sample.acceleration.x(), msg.sample.acceleration.y(), msg.sample.acceleration.z(),
        msg.yaw, msg.yaw_dot);
    if (rejection) return;

    adaptor_r1::publishPlannerDebug(targets_, msg, goal_frame_);
    const auto& p = goal_;
    endpoint_commanded_ = std::hypot(p.x() - msg.sample.position.x(), p.y() - msg.sample.position.y(),
                                     p.z() - msg.sample.position.z()) <= tolerance_;
}

void NavAvoideNode::onHalted() {
    planner_.stop();
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
}

} // namespace maxt
