#pragma once

#include <Eigen/Core>
#include <ros/time.h>
#include <cstdint>

namespace mavkit {

enum class NavigationStatus {
    WaitingForStop, Tracking, Aligning, Reached, TimedOut, HoldTimedOut, Canceled
};

struct NavigationGoal {
    Eigen::Vector3d target;  // MAVROS raw local, metres
    double tolerance;
    double timeout;
    double hold_timeout;
};

// MavKit serializes all access with data_mtx_. Only the current goal owns control.
class NavigationExecutor {
public:
    using Id = std::uint64_t;
    Id start(const NavigationGoal& goal);
    NavigationStatus status(Id id) const {
        return id == id_ ? status_ : NavigationStatus::Canceled;
    }
    bool cancel(Id id);
    void interrupt() { cancel(id_); }
    const Eigen::Vector3d& target() const { return goal_.target; }
    NavigationStatus phase() const { return status_; }
    void beginTracking(ros::Time now);
    void update(ros::Time now, double duration, const Eigen::Vector3d& position);

private:
    Id id_{0};
    NavigationGoal goal_{Eigen::Vector3d::Zero(), 0, 0, 0};
    NavigationStatus status_{NavigationStatus::Canceled};
    ros::Time started_, aligning_;
};

} // namespace mavkit
