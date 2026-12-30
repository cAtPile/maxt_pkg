#include <mavkit/navigation_executor.hpp>
#include <cmath>

namespace mavkit {
using Status = NavigationStatus;

NavigationExecutor::Id NavigationExecutor::start(const NavigationGoal& goal) {
    if (!goal.target.allFinite() || !std::isfinite(goal.tolerance) || goal.tolerance <= 0 ||
        !std::isfinite(goal.timeout) || goal.timeout < 0 ||
        !std::isfinite(goal.hold_timeout) || goal.hold_timeout < 0) return 0;
    goal_ = goal;
    status_ = Status::WaitingForStop;
    return ++id_;
}

bool NavigationExecutor::cancel(Id id) {
    if (id != id_ || (status_ != Status::WaitingForStop &&
        status_ != Status::Tracking && status_ != Status::Aligning)) return false;
    status_ = Status::Canceled;
    return true;
}

void NavigationExecutor::beginTracking(ros::Time now) {
    if (status_ != Status::WaitingForStop) return;
    started_ = now;
    status_ = Status::Tracking;
}

void NavigationExecutor::update(ros::Time now, double duration, const Eigen::Vector3d& position) {
    if (status_ != Status::Tracking && status_ != Status::Aligning) return;
    const double elapsed = (now - started_).toSec();
    if (elapsed > goal_.timeout) {
        status_ = Status::TimedOut;
        return;
    }
    if (status_ == Status::Tracking) {
        if (elapsed < duration) return;
        aligning_ = now;
        status_ = Status::Aligning;
    }
    if ((goal_.target - position).norm() < goal_.tolerance)
        status_ = Status::Reached;
    else if ((now - aligning_).toSec() > goal_.hold_timeout)
        status_ = Status::HoldTimedOut;
}

} // namespace mavkit
