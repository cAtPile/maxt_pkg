#include <maxt_pkg/maxt_nodes/touch_down_node.hpp>
#include <cmath>

namespace maxt {
BT::PortsList TouchDownNode::providedPorts() {
    return {};
}

TouchDownNode::TouchDownNode(const std::string& name,
                             const BT::NodeConfiguration& config,
                             MavKit& mav)
    : MavActionNode(name, config, mav) {
}

BT::NodeStatus TouchDownNode::onStart() {
    // 每次启动从节点私有命名空间读取本模块的 ROS 参数。
    ros::NodeHandle params("~touch_down");
    params.param("descent_speed", descent_speed_, -0.5);
    params.param("timeout", timeout_, 60.0);
    params.param("ground_timeout", ground_timeout_, 3.0);
    params.param("height_tol", height_tol_, 0.3);
    params.param("vel_tol", vel_tol_, 0.2);

    if (!mav_.isArmed()) {
        logger_.info("Already disarmed");
        return BT::NodeStatus::SUCCESS;
    }

    phase_ = Phase::INIT;
    mav_.playAudio("cn-landing.wav");
    start_time_ = ros::Time::now();
    land_confirming_ = false;
    descent_audio_sent_ = false;
    // 接地高度使用起飞前记录的原始 Z，与下降过程的坐标系一致。
    home_z_ = mav_.GetRawHomePose().position.z();

    logger_.info("Start, home_z={:.2f}, descent_speed={:.2f}, timeout={:.1f}, "
             "ground_timeout={:.1f}, height_tol={:.2f}, vel_tol={:.2f}",
             home_z_, descent_speed_, timeout_, ground_timeout_, height_tol_, vel_tol_);
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TouchDownNode::onRunning() {
    ros::Time now = ros::Time::now();

    // 尚未下发下降指令时，等待减速结束。等待超时不触发降落后的上锁逻辑。
    if (phase_ == Phase::INIT) {
        if ((now - start_time_).toSec() > timeout_) {
            logger_.error("Timeout before descent.");
            return BT::NodeStatus::FAILURE;
        }
        if (mav_.isSlowingDown()) return BT::NodeStatus::RUNNING;
    }

    // 下降后的原有超时处理
    if ((now - start_time_).toSec() > timeout_) {
        logger_.error("Timeout ({:.1f} s)! Forced disarm.", timeout_);
        mav_.setSetpointMode(SetpointMode::HEARTBEAT);
        mav_.requestArm(false);
        disarm_request_time_ = now;
        phase_ = Phase::DISARM;
        return BT::NodeStatus::RUNNING;
    }

    switch (phase_) {

    case Phase::INIT: {
        const auto sample = mav_.getPoseSample();
        const auto& current = sample.pose;
        hold_x_ = current.position.x();
        hold_y_ = current.position.y();

        if (!sample.valid ||
            !mav_.setVerticalTarget({hold_x_, hold_y_}, descent_speed_, mav_.getHoldYaw())) {
            logger_.error("Missing pose or descent target rejected.");
            mav_.setSetpointMode(SetpointMode::HEARTBEAT);
            return BT::NodeStatus::FAILURE;
        }

        mav_.playAudio("music-sua.wav");

        logger_.info("Descending from ({:.2f}, {:.2f}) at {:.2f} m/s",
                 hold_x_, hold_y_, descent_speed_);
        start_time_ = now;
        phase_ = Phase::DESCEND;
        return BT::NodeStatus::RUNNING;
    }

    case Phase::DESCEND: {

        auto current = mav_.GetRawPose();
        auto twist = mav_.getCurrentTwist();
        double current_z = current.position.z();
        double vz = twist.linear.z();

        // 联合判断：高度、垂速、extended_state
        bool height_ok = std::fabs(current_z - home_z_) < height_tol_;
        bool vel_ok = std::fabs(vz) < vel_tol_;
        bool land_ok = mav_.isLand();

        if (height_ok && vel_ok && land_ok) {
            if (!land_confirming_) {
                land_confirming_ = true;
                land_confirm_time_ = now;
                logger_.info("Landing candidate: z={:.2f}(home={:.2f}) vz={:.2f} isLand={:d}",
                         current_z, home_z_, vz, land_ok);
            }

            double elapsed = (now - land_confirm_time_).toSec();
            if (elapsed > ground_timeout_) {
                logger_.info("Landing confirmed! Disarm.");
                mav_.setSetpointMode(SetpointMode::HEARTBEAT);
                mav_.requestArm(false);
                disarm_request_time_ = now;
                phase_ = Phase::DISARM;
                return BT::NodeStatus::RUNNING;
            }
        } else {
            land_confirming_ = false;
        }

        return BT::NodeStatus::RUNNING;
    }

    case Phase::DISARM: {
        if (!mav_.isArmed()) {
            logger_.info("Disarmed, touchdown complete.");
            mav_.playAudio("cn-disarmed.wav");
            phase_ = Phase::DONE;
            return BT::NodeStatus::SUCCESS;
        }

        if ((now - disarm_request_time_).toSec() > 2.0) {
            logger_.warn("Retrying disarm...");
            mav_.requestArm(false);
            disarm_request_time_ = now;
        }

        return BT::NodeStatus::RUNNING;
    }

    case Phase::DONE:
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::RUNNING;
}

void TouchDownNode::onHalted() {
    logger_.warn("Halted! Switching to HEARTBEAT.");
    mav_.setSetpointMode(SetpointMode::HEARTBEAT);
}

}  // namespace maxt
