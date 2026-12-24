#include <maxt_pkg/maxt_nodes/re_heading_node.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>

namespace maxt {
namespace {
double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
double yawOf(const Pose& pose) {
    const auto& q = pose.orientation;
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(q.x(), q.y(), q.z(), q.w())).getRPY(roll, pitch, yaw);
    return yaw;
}
}

ReHeadingNode::ReHeadingNode(const std::string& name, const BT::NodeConfiguration& config,
                           MavKit& mav, const ros::NodeHandle& nh)
    : MavActionNode(name, config, mav), nh_(nh) {}

BT::PortsList ReHeadingNode::providedPorts() {
    return {BT::InputPort<double>("azimuth_angle", "absolute compass heading (degrees clockwise from north)"),
            BT::InputPort<double>("timeout", 60.0, "timeout (s)")};
}

BT::NodeStatus ReHeadingNode::onStart() {
    double angle, rate, acceleration, tolerance_deg, kp, ki, kd;
    if (!getInput("azimuth_angle", angle)) {
        logger_.error("Missing or invalid azimuth_angle input (degrees).");
        return BT::NodeStatus::FAILURE;
    }
    nh_.param<double>("nav/hold_timeout", hold_timeout_, 3.0);
    nh_.param<double>("re_heading/yaw_rate_max", rate, 0.5);
    nh_.param<double>("re_heading/yaw_acc_max", acceleration, 0.5);
    nh_.param<double>("re_heading/tolerance_deg", tolerance_deg, 2.0);
    getInput("timeout", timeout_);
    if (!nh_.getParam("nav/pid_kp", kp) || !nh_.getParam("nav/pid_ki", ki) ||
        !nh_.getParam("nav/pid_kd", kd)) {
        logger_.error("Missing nav PID configuration; load config/nav.yaml.");
        return BT::NodeStatus::FAILURE;
    }
    if (!std::isfinite(angle) || !std::isfinite(rate) || rate <= 0.0 ||
        !std::isfinite(acceleration) || acceleration <= 0.0 ||
        !std::isfinite(tolerance_deg) || tolerance_deg <= 0.0 ||
        !std::isfinite(timeout_) || timeout_ <= 0.0 ||
        !std::isfinite(hold_timeout_) || hold_timeout_ < 0.0 ||
        !std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd)) {
        logger_.error("Invalid configuration.");
        return BT::NodeStatus::FAILURE;
    }
    waiting_for_stop_ = mav_.isSlowingDown();
    if (waiting_for_stop_) {
        start_time_ = mavkit::time::now();
        return BT::NodeStatus::RUNNING;
    }
    const auto sample = mav_.getPoseSample();
    const auto& pose = sample.pose;
    const auto& q = pose.orientation;
    const double norm2 = q.squaredNorm();
    if (!sample.valid || !std::isfinite(norm2) || norm2 < 1e-12 ||
        !std::isfinite(pose.position.x()) || !std::isfinite(pose.position.y()) ||
        !std::isfinite(pose.position.z())) {
        logger_.error("Invalid raw pose.");
        return BT::NodeStatus::FAILURE;
    }
    position_ = pose.position;
    last_yaw_ = measured_yaw_ = yawOf(pose);
    target_yaw_ = wrap((90.0 - std::remainder(angle, 360.0)) * M_PI / 180.0);
    const double delta = wrap(target_yaw_ - last_yaw_);
    unwrapped_target_ = measured_yaw_ + delta;
    tolerance_ = tolerance_deg * M_PI / 180.0;
    duration_ = 1.2 * std::max({1.875 * std::abs(delta) / (0.9 * rate),
                              std::sqrt(5.774 * std::abs(delta) / acceleration), 0.5});
    QuinticCurve::solveAxis(measured_yaw_, 0.0, 0.0, unwrapped_target_, 0.0, 0.0,
                            duration_, coefficients_);
    start_time_ = last_time_ = mavkit::time::now();
    holding_ = false;
    if (!mav_.setHeadingTarget(position_, last_yaw_, 0.0)) {
        logger_.error("Initial heading target rejected.");
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::FAILURE;
    }
    logger_.info("START: local_yaw={:.2f} deg target_local_yaw={:.2f} deg T={:.2f}s",
             last_yaw_ * 180.0 / M_PI, target_yaw_ * 180.0 / M_PI, duration_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus ReHeadingNode::onRunning() {
    const auto now = mavkit::time::now();
    if (waiting_for_stop_) {
        if ((now - start_time_).toSec() > timeout_) {
            logger_.error("Timeout waiting for slowdown.");
            return BT::NodeStatus::FAILURE;
        }
        if (mav_.isSlowingDown()) return BT::NodeStatus::RUNNING;
        return onStart();
    }
    const double dt = (now - last_time_).toSec();
    if (dt <= 1e-6) return BT::NodeStatus::RUNNING;
    last_time_ = now;
    const double elapsed = (now - start_time_).toSec();
    const double yaw = yawOf(mav_.GetRawPose());
    if (elapsed > timeout_) {
        logger_.error("Timeout! elapsed={:.2f}s", elapsed);
        mav_.setDefaultYaw(yaw);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::FAILURE;
    }
    if (elapsed < duration_) {
        const double reference = wrap(QuinticCurve::evalPos(coefficients_, elapsed));
        const double rate = QuinticCurve::evalVel(coefficients_, elapsed);
        if (!mav_.setHeadingTarget(position_, reference, rate)) {
            logger_.error("Heading target rejected.");
            mav_.setSetpointMode(SetpointMode::HEARTBEAT);
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    if (!holding_) {
        if (!mav_.setPIDYawTarget(position_, target_yaw_)) {
            logger_.error("Heading PID target rejected.");
            mav_.setSetpointMode(SetpointMode::HEARTBEAT);
            return BT::NodeStatus::FAILURE;
        }
        holding_ = true;
        hold_start_ = now;
    }
    const double error = wrap(target_yaw_ - yaw);
    if (std::abs(error) < tolerance_ || (now - hold_start_).toSec() > hold_timeout_) {
        if (std::abs(error) < tolerance_) {
            logger_.info("REACHED: yaw_err={:.2f} deg", error * 180.0 / M_PI);
        } else {
            logger_.warn("Hold timeout, yaw_err={:.2f} deg. Forcing SUCCESS.",
                     error * 180.0 / M_PI);
        }
        mav_.setDefaultYaw(target_yaw_);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void ReHeadingNode::onHalted() {
    if (waiting_for_stop_) return;
    mav_.setDefaultYaw(yawOf(mav_.GetRawPose()));
    mav_.setSetpointMode(SetpointMode::SLOW_DOWN);
}
} // namespace maxt
