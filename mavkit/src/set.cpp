#include <mavkit/maxt_mav.hpp>
#include <mavkit/transforms.hpp>
#include <algorithm>
#include <cmath>

namespace mavkit {

void MavKit::setDefaultYaw(double yaw) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    default_yaw_ = yaw;
    has_default_yaw_ = true;
    logger_.info("Default yaw locked to {:.4f} rad ({:.2f} deg)",
             yaw, yaw * 180.0 / M_PI);
}

//todo 相对化处理home
void MavKit::setTargetPose(double x, double y, double z) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    target_pose_.header.stamp = ros::Time::now();
    target_pose_.header.frame_id = "map"; // 或者是你的坐标系名称
    target_pose_.pose.position.x = x;
    target_pose_.pose.position.y = y;
    target_pose_.pose.position.z = z;
    target_pose_.pose.orientation = transforms::fromYaw(default_yaw_);
}

void MavKit::setRawTarget(const mavros_msgs::PositionTarget& target, bool apply_default_yaw) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    raw_target_ = target;
    if (apply_default_yaw && has_default_yaw_) {
        raw_target_.yaw = default_yaw_;
        raw_target_.yaw_rate = 0.0;
        raw_target_.type_mask &= ~mavros_msgs::PositionTarget::IGNORE_YAW;
        raw_target_.type_mask |= mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    }
}

void MavKit::setQuinticCurveTarget(const Eigen::Vector3d& position, bool raw_local) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    navigation_.interrupt();
    setQuinticCurveTargetLocked(position, raw_local, ros::Time::now(),
        nh_.param("nav/v_max", 2.5), nh_.param("nav/a_max", 1.2));
}

void MavKit::setQuinticCurveTargetLocked(const Eigen::Vector3d& position, bool raw_local,
                                         ros::Time now, double v_max, double a_max) {
    captureCurveState(now);
    if (curve_raw_local_ != raw_local) {
        const double angle = raw_local ? calib_.offset() : -calib_.offset();
        const auto rotate = [angle](Eigen::Vector3d& v) {
            const double x = v.x(), y = v.y();
            v.x() = x * std::cos(angle) - y * std::sin(angle);
            v.y() = x * std::sin(angle) + y * std::cos(angle);
        };
        rotate(curve_state_.position);
        // RAW_CTRL 中的速度、加速度设点已经是直接发布的 local 值。
        if (!(raw_local && setpoint_mode_ == SetpointMode::RAW_CTRL)) {
            rotate(curve_state_.velocity);
            rotate(curve_state_.acceleration);
        }
    }
    curve_raw_local_ = raw_local;
    velocity_transition_ = false;
    const double distance = (position - curve_state_.position).norm();
    // 沿用 Nav 的时长估算；非零初始导数时并非严格限速求解器。
    const double t_vel = distance * 1.875 / (0.9 * v_max);
    const double t_acc = std::sqrt(distance * 5.774 / a_max);
    curve_time_ = 1.2 * std::max({t_vel, t_acc, 0.5});
    curve_.setBoundaries(
        {curve_state_.position.x(), curve_state_.velocity.x(), curve_state_.acceleration.x()},
        {position.x(), 0.0, 0.0}, curve_time_,
        {curve_state_.position.y(), curve_state_.velocity.y(), curve_state_.acceleration.y()},
        {position.y(), 0.0, 0.0},
        {curve_state_.position.z(), curve_state_.velocity.z(), curve_state_.acceleration.z()},
        {position.z(), 0.0, 0.0});
    curve_start_ = now;
    loadCurveRaw(now);
}

bool MavKit::blocksTakeoverLocked(SetpointMode mode) const {
    return velocity_transition_ && setpoint_mode_ == SetpointMode::SLOW_DOWN &&
           (mode == SetpointMode::HEARTBEAT || mode == SetpointMode::RAW_CTRL ||
            mode == SetpointMode::PID_CTRL);
}

void MavKit::setSetpointMode(SetpointMode mode) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const ros::Time now = ros::Time::now();
    if (mode == SetpointMode::SLOW_DOWN) {
        // 一次停止只生成一条曲线，重复请求不重置计时。
        if (velocity_transition_) return;
        navigation_.interrupt();
        startStopCurve(now);
        return;
    }
    if (blocksTakeoverLocked(mode)) {
        // 减速阶段不接受视觉速度接管；调用者在停止完成后重新请求。
        return;
    }
    navigation_.interrupt();
    if (mode != SetpointMode::CURVE_CTRL) velocity_transition_ = false;
    if (mode == SetpointMode::PID_CTRL && setpoint_mode_ != SetpointMode::PID_CTRL) {
        resetPIDControllers();
        pid_last_time_ = now;
    }
    setpoint_mode_ = mode;
}

} // namespace mavkit
