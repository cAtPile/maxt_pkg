#include <maxt_pkg/maxt_nodes/takeoff_node.hpp>
#include <cmath>

namespace maxt {
BT::PortsList TakeoffNode::providedPorts() {
    return {
        BT::InputPort<double>("target_alt", 0.5, "takeoff altitude"),
        BT::OutputPort<double>("takeoff_yaw_raw", "Raw local yaw measured immediately before ascent (rad)"),
        BT::OutputPort<double>("takeoff_target_z_raw", "Raw local takeoff target Z"),
        BT::OutputPort<double>("home_raw_x", "takeoff X in raw local frame"),
        BT::OutputPort<double>("home_raw_y", "takeoff Y in raw local frame"),
        BT::OutputPort<double>("home_raw_z", "takeoff Z in raw local frame"),
        BT::OutputPort<double>("return_z", "takeoff Z plus target_alt in raw local frame")
    };
}

TakeoffNode::TakeoffNode(const std::string& name, const BT::NodeConfiguration& config, MavKit& mav)
    : MavActionNode(name, config, mav) {
}

BT::NodeStatus TakeoffNode::onStart() {
    // 每次启动从节点私有命名空间读取本模块的 ROS 参数。
    ros::NodeHandle params("~takeoff");
    params.param("ascent_speed", ascent_speed_, 0.5);
    params.param("timeout", timeout_, 30.0);
    params.param("settle_time", settle_time_, 0.4);
    ros::NodeHandle reach("~reach_check");
    reach.param("vertical_alt_tolerance", altitude_tolerance_, 0.1);
    reach.param("vertical_vel_tolerance", vertical_velocity_tolerance_, 0.2);

    if (!getInput<double>("target_alt", target_alt_)) {
        logger_.error("Invalid target_alt input.");
        return BT::NodeStatus::FAILURE;
    }
    for (double value : {target_alt_, ascent_speed_, timeout_, settle_time_,
                         altitude_tolerance_, vertical_velocity_tolerance_}) {
        if (!std::isfinite(value) || value <= 0.0) {
            logger_.error("height, speed, timeout and settling limits must be finite and positive.");
            return BT::NodeStatus::FAILURE;
        }
    }

    if (!mav_.isArmed() || mav_.getMode() != "OFFBOARD") {
        logger_.error("vehicle must be armed and in OFFBOARD.");
        return BT::NodeStatus::FAILURE;
    }
    phase_ = Phase::INIT;
    start_time_ = ros::SteadyTime::now();
    stable_since_ = ros::SteadyTime();
    target_initialized_ = false;

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TakeoffNode::onRunning() {

    const auto now = ros::SteadyTime::now();
    if (target_initialized_) {
        const auto pose = mav_.getPoseSample();
        const auto& p = pose.pose.position;
        if (pose.valid && std::isfinite(p.x()) &&
            std::isfinite(p.y()) && std::isfinite(p.z())) {
            last_valid_position_.x = p.x();
            last_valid_position_.y = p.y();
            last_valid_position_.z = p.z();
        }
    }

    if ((now - start_time_).toSec() > timeout_) {
        logger_.error("Timeout ({:.1f} s)!", timeout_);
        stopClimb();
        return BT::NodeStatus::FAILURE;
    }

    if (!mav_.isArmed() || mav_.getMode() != "OFFBOARD" ||
        (phase_ != Phase::INIT && !mav_.hasFreshNavigationData())) {
        logger_.error("feedback unavailable, disarmed, or OFFBOARD exited.");
        stopClimb();
        return BT::NodeStatus::FAILURE;
    }

    switch (phase_) {

    //初始化
    case Phase::INIT: {
        const auto current = mav_.getPoseSample();
        // 尚未收到定位时等待，避免将默认零坐标写入黑板；受起飞超时限制。
        if (!current.valid || !mav_.hasFreshNavigationData()) {
            return BT::NodeStatus::RUNNING;
        }
        hold_yaw_ = mav_.get_current_yaw();
        if (!std::isfinite(hold_yaw_)) {
            logger_.error("invalid heading.");
            return BT::NodeStatus::FAILURE;
        }
        mav_.setDefaultYaw(hold_yaw_);
        mav_.playAudio("cn-takeoff.wav");
        // 输出可选，兼容未配置黑板映射的已有任务树。仅在爬升前记录一次。
        const auto write_output = [this](const std::string& port, double value) {
            if (config().output_ports.count(port)) {
                setOutput(port, value);
            }
        };
        write_output("home_raw_x", current.pose.position.x());
        write_output("home_raw_y", current.pose.position.y());
        write_output("home_raw_z", current.pose.position.z());
        write_output("return_z", current.pose.position.z() + target_alt_);
        mav_.RecordRawHomePose();
        last_valid_position_.x = current.pose.position.x();
        last_valid_position_.y = current.pose.position.y();
        last_valid_position_.z = current.pose.position.z();
        aim_altitude_raw_ = current.pose.position.z() + target_alt_;
        if (!std::isfinite(aim_altitude_raw_)) return BT::NodeStatus::FAILURE;
        write_output("takeoff_yaw_raw", hold_yaw_);
        write_output("takeoff_target_z_raw", aim_altitude_raw_);
        if (config().output_ports.count("takeoff_yaw_raw")) {
            logger_.info("survey origin=({:.3f},{:.3f}), fixed yaw={:.2f} deg; X forward, Y left.",
                     current.pose.position.x(), current.pose.position.y(), hold_yaw_*180.0/M_PI);
        }
        goal_raw_.pose.position = last_valid_position_;
        goal_raw_.pose.position.z = aim_altitude_raw_;
        hold_target_ = mavros_msgs::PositionTarget();
        hold_target_.header.frame_id = "map";
        hold_target_.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
        hold_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
            mavros_msgs::PositionTarget::IGNORE_VY | mavros_msgs::PositionTarget::IGNORE_VZ |
            mavros_msgs::PositionTarget::IGNORE_AFX | mavros_msgs::PositionTarget::IGNORE_AFY |
            mavros_msgs::PositionTarget::IGNORE_AFZ | mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        hold_target_.position = goal_raw_.pose.position;
        hold_target_.yaw = hold_yaw_;
        target_initialized_ = true;

        mavros_msgs::PositionTarget takeoff_raw_target;
        takeoff_raw_target.header.frame_id = "map";
        takeoff_raw_target.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;

        takeoff_raw_target.type_mask =
            mavros_msgs::PositionTarget::IGNORE_PZ |
            mavros_msgs::PositionTarget::IGNORE_VX |
            mavros_msgs::PositionTarget::IGNORE_VY |
            mavros_msgs::PositionTarget::IGNORE_AFX |
            mavros_msgs::PositionTarget::IGNORE_AFY |
            mavros_msgs::PositionTarget::IGNORE_AFZ |
            mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        takeoff_raw_target.position.x = current.pose.position.x();
        takeoff_raw_target.position.y = current.pose.position.y();
        takeoff_raw_target.yaw = hold_yaw_;
        takeoff_raw_target.velocity.z = ascent_speed_;
        mav_.setRawTarget(takeoff_raw_target);
        mav_.setSetpointMode(SetpointMode::RAW_CTRL);

        logger_.info("Ascending from z={:.2f} to z={:.2f} at {:.2f} m/s, yaw={:.2f}",
                 current.pose.position.z(), aim_altitude_raw_, ascent_speed_, hold_yaw_);
        mav_.playAudio("sample-6s.wav");
        phase_ = Phase::ASCEND;
        return BT::NodeStatus::RUNNING;
    }

    //上升
    case Phase::ASCEND: {

        if (mav_.GetRawPose().position.z() >= aim_altitude_raw_ - altitude_tolerance_) {
            holdTarget();
            stable_since_ = ros::SteadyTime();
            phase_ = Phase::SETTLE;
            logger_.info("Switching from ascent to target-height hold at z={:.2f}",
                     aim_altitude_raw_);
        }
        return BT::NodeStatus::RUNNING;
    }

    case Phase::SETTLE: {
        holdTarget();
        const auto velocity = mav_.getCurrentTwist().linear;
        if (!mav_.ReachAltitudeCheck(aim_altitude_raw_) || !mav_.ReachPoseCheck(goal_raw_) ||
            std::abs(velocity.z()) > vertical_velocity_tolerance_) {
            stable_since_ = ros::SteadyTime();
            return BT::NodeStatus::RUNNING;
        }
        if (stable_since_.isZero()) stable_since_ = now;
        if ((now-stable_since_).toSec() < settle_time_) return BT::NodeStatus::RUNNING;
        logger_.info("Target height and low velocity stable for {:.2f} s.", settle_time_);
        // Keep the fixed position setpoint active until the next BT action takes over.
        return BT::NodeStatus::SUCCESS;
    }
    }

    return BT::NodeStatus::RUNNING;
}

void TakeoffNode::onHalted() {
    logger_.warn("Halted! Holding position.");
    stopClimb();
}

void TakeoffNode::holdTarget() {
    mav_.setRawTarget(hold_target_, false);
    mav_.setSetpointMode(SetpointMode::RAW_CTRL);
}

void TakeoffNode::stopClimb() {
    if (!target_initialized_) {
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        return;
    }

    hold_target_.position = last_valid_position_;
    holdTarget();
}

} // namespace maxt
