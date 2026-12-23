#include <maxt_pkg/mavkit/maxt_mav.hpp>

namespace maxt {

// --- 线程安全的数据查询接口 (运行在 BT 线程) ---

bool MavKit::isConnected() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return current_state_.connected;
}

bool MavKit::isArmed() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return current_state_.armed;
}

bool MavKit::isLand() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return current_extended_state_.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND;
}

bool MavKit::isReached(double x, double y, double z, double tolerance) const {
    const auto curr = GetCalibratePose();
    return (curr.position - Eigen::Vector3d(x, y, z)).norm() < tolerance;
}

} // namespace maxt
