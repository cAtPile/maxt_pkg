#include <mavkit/local_targets.hpp>

namespace mavkit {

bool MavKit::submitLocalTarget(const mavros_msgs::PositionTarget& target) {
    if (!local_targets::valid(target)) return false;
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (blocksTakeoverLocked(SetpointMode::RAW_CTRL)) return false;
    navigation_.interrupt();
    raw_target_ = target;
    velocity_transition_ = false;
    setpoint_mode_ = SetpointMode::RAW_CTRL;
    return true;
}

bool MavKit::setHoverTarget(const Eigen::Vector3d& position, double yaw) {
    return submitLocalTarget(local_targets::hover(position, yaw));
}

bool MavKit::setVerticalTarget(const Eigen::Vector2d& xy, double vz, double yaw) {
    return submitLocalTarget(local_targets::vertical(xy, vz, yaw));
}

bool MavKit::setGuidanceTarget(double z, const Eigen::Vector2d& vxy, double yaw) {
    return submitLocalTarget(local_targets::guidance(z, vxy, yaw));
}

bool MavKit::setHeadingTarget(const Eigen::Vector3d& position, double yaw, double yaw_rate) {
    return submitLocalTarget(local_targets::heading(position, yaw, yaw_rate));
}

bool MavKit::setAvoidanceTarget(const CurveState& sample, double yaw, double yaw_rate) {
    return submitLocalTarget(local_targets::trajectory(sample, yaw, yaw_rate));
}

bool MavKit::setQuinticSample(const CurveState& sample, double yaw) {
    return submitLocalTarget(local_targets::trajectory(sample, yaw, std::nullopt));
}

bool MavKit::setPrecisionLandingTarget(const Eigen::Vector3d& velocity) {
    return submitLocalTarget(local_targets::precisionLanding(velocity));
}

} // namespace mavkit
