#include <mavkit/maxt_mav.hpp>
#include <cmath>

namespace mavkit {

NavigationExecutor::Id MavKit::startNavigation(const NavigationGoal& goal) {
    const double v = nh_.param("nav/v_max", 2.5);
    const double a = nh_.param("nav/a_max", 1.2);
    if (!std::isfinite(v) || !std::isfinite(a) || v <= 0 || a <= 0) return 0;

    std::lock_guard<std::mutex> lock(data_mtx_);
    const auto id = navigation_.start(goal);
    if (!id) return 0;
    // Snapshot parameters on submission. No parameter server calls in the timer.
    nav_v_max_ = v;
    nav_a_max_ = a;
    configurePIDControllers();
    updateNavigationLocked(ros::Time::now());
    return id;
}

NavigationStatus MavKit::navigationStatus(NavigationExecutor::Id id) const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return navigation_.status(id);
}

void MavKit::cancelNavigation(NavigationExecutor::Id id) {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (navigation_.cancel(id) && !isSlowingDown()) startStopCurve(ros::Time::now());
}

void MavKit::updateNavigationLocked(ros::Time now) {
    using Status = NavigationStatus;
    const auto before = navigation_.phase();
    if (before == Status::WaitingForStop) {
        if (isSlowingDown()) return;
        setQuinticCurveTargetLocked(navigation_.target(), true, now, nav_v_max_, nav_a_max_);
        navigation_.beginTracking(now);
        setpoint_mode_ = SetpointMode::CURVE_CTRL;
        return;
    }
    if (before != Status::Tracking && before != Status::Aligning) return;
    const auto& p = current_pose_.pose.position;
    navigation_.update(now, curve_time_, Eigen::Vector3d(p.x, p.y, p.z));
    if (navigation_.phase() == before) return;
    if (navigation_.phase() == Status::Aligning) {
        resetPIDControllers();
        pid_last_time_ = now;
        preparePIDTargetLocked(navigation_.target(), true);
        setpoint_mode_ = SetpointMode::PID_CTRL;
    } else {
        setpoint_mode_ = SetpointMode::HEARTBEAT;
    }
}

} // namespace mavkit
