#include <navigation_executor/navigation_executor.hpp>
#include <cmath>
#include <stdexcept>

namespace maxt {

NavigationExecutor::NavigationExecutor(NavigationConfig config) : config_(config) {
    if (config.v_max <= 0 || config.a_max <= 0 ||
        config.slow_down_time <= 0 || config.stop_acceleration <= 0) {
        throw std::invalid_argument("Navigation speed, acceleration and braking time must be positive");
    }
    for (auto& pid : pid_) {
        pid.setGains(config.pid_kp, config.pid_ki, config.pid_kd);
        if (config.pid_ki != 0) {
            pid.setIntegralClamp(config.v_max / std::abs(config.pid_ki));
        }
    }
}

bool NavigationExecutor::StartTarget(const NavigationGoal& goal) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (phase_ == NavPhase::STOPPING) return false;
    if (!goal.position.allFinite() || (goal.yaw && !std::isfinite(*goal.yaw))) {
        beginStop(NavStatus::FAILED);
        return false;
    }
    goal_ = goal;
    phase_ = NavPhase::PREPARING;
    status_ = NavStatus::RUNNING;
    return true;
}

NavStatus NavigationExecutor::Status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void NavigationExecutor::Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_.reset();
    phase_ = NavPhase::IDLE;
    status_ = NavStatus::WAITING;
}

bool NavigationExecutor::Hold(std::optional<NavigationGoal> goal) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (phase_ == NavPhase::STOPPING) return false;
    if (goal && (!goal->position.allFinite() || (goal->yaw && !std::isfinite(*goal->yaw)))) {
        return false;
    }
    goal_ = goal;
    phase_ = NavPhase::HOLDING;
    status_ = NavStatus::STOPPED;
    return true;
}

void NavigationExecutor::Cancel() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (phase_ == NavPhase::PREPARING || phase_ == NavPhase::TRACKING ||
        phase_ == NavPhase::ALIGNING) {
        beginStop(NavStatus::CANCELED);
    }
}

}  // namespace maxt
