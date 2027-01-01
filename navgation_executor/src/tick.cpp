#include <navigation_executor/navigation_executor.hpp>
#include <algorithm>
#include <cmath>

namespace maxt {

std::optional<NavigationSetpoint> NavigationExecutor::tick(const NavigationState& state, double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    update(state, now);
    last_tick_ = now;
    return load();
}

void NavigationExecutor::update(const NavigationState& state, double now) {
    if ((phase_ == NavPhase::TRACKING || phase_ == NavPhase::ALIGNING) &&
        now - started_ >= config_.nav_timeout) {
        beginStop(NavStatus::NAV_TIMEOUT);
    }

    switch (phase_) {
        case NavPhase::IDLE:
            return;
        case NavPhase::PREPARING:
            prepare(state, now);
            sample(0);
            return;
        case NavPhase::TRACKING:
            updateTracking(state, now);
            return;
        case NavPhase::ALIGNING:
            updateAligning(state, now);
            return;
        case NavPhase::STOPPING:
            updateStopping(state, now);
            return;
        case NavPhase::HOLDING:
            updateHolding(state);
            return;
    }
}

void NavigationExecutor::updateTracking(const NavigationState& state, double now) {
    const double elapsed = now - started_;
    if (curve_.duration() > config_.curve_timeout && elapsed >= config_.curve_timeout) {
        beginStop(NavStatus::CURVE_TIMEOUT);
        updateStopping(state, now);
        return;
    }
    if (elapsed < curve_.duration()) {
        sample(elapsed);
        return;
    }

    // 曲线结束当拍即判断到达，首次 PID 更新的时间步长为零。
    phase_ = NavPhase::ALIGNING;
    status_ = NavStatus::ALIGNING;
    last_tick_ = now;
    updateAligning(state, now);
}

void NavigationExecutor::updateAligning(const NavigationState& state, double now) {
    if (now - started_ - curve_.duration() >= config_.aligning_timeout) {
        beginStop(NavStatus::ALIGNING_TIMEOUT);
        updateStopping(state, now);
        return;
    }
    const double dt = now - last_tick_;
    constexpr double pi = 3.141592653589793;
    const bool yaw_ok = !goal_->yaw ||
        std::abs(std::remainder(*goal_->yaw - state.yaw, 2 * pi)) <=
            config_.yaw_tolerance_deg * pi / 180;
    if (state.velocity_fresh &&
        (goal_->position - state.position).norm() <= config_.position_tolerance &&
        state.velocity.norm() <= config_.velocity_tolerance && yaw_ok) {
        phase_ = NavPhase::HOLDING;
        status_ = NavStatus::REACHED;
        return;
    }
    for (int i = 0; i < 3; ++i) {
        velocity_[i] = pid_[i].update(goal_->position[i], state.position[i], dt);
    }
    const double speed = velocity_.norm();
    if (speed > config_.v_max) velocity_ *= config_.v_max / speed;
}

void NavigationExecutor::beginStop(NavStatus reason) {
    phase_ = NavPhase::STOPPING;
    status_ = reason;
    stop_started_.reset();
    stable_since_.reset();
}

void NavigationExecutor::updateStopping(const NavigationState& state, double now) {
    if (!stop_started_) {
        stop_started_ = now;
        // 该终点使速度按三次曲线降至零，峰值减速度为 1.5 |v0| / T。
        const double duration = std::max(config_.slow_down_time,
            1.5 * state.velocity.norm() / config_.stop_acceleration);
        goal_ = NavigationGoal{state.position + 0.5 * duration * state.velocity, state.yaw};
        plan(state, goal_->position, duration);
    }
    const double elapsed = now - *stop_started_;
    sample(std::min(elapsed, curve_.duration()));
    if (!state.velocity_fresh || elapsed < curve_.duration() ||
        state.velocity.norm() > config_.stop_velocity_tolerance) {
        stable_since_.reset();
        return;
    }
    if (!stable_since_) stable_since_ = now;
    if (now - *stable_since_ >= config_.stop_settle_time) {
        goal_ = NavigationGoal{state.position, state.yaw};
        phase_ = NavPhase::HOLDING;
        // 超时原因保留给低频轮询的行为树。
        if (status_ == NavStatus::CANCELED) status_ = NavStatus::STOPPED;
    }
}

void NavigationExecutor::updateHolding(const NavigationState& state) {
    // Hold() 未指定目标时只锁定一次，避免保持点随实测位置漂移。
    if (!goal_) goal_ = NavigationGoal{state.position, state.yaw};
}

void NavigationExecutor::plan(const NavigationState& state, const Eigen::Vector3d& end,
                              double duration) {
    const auto& p = state.position;
    const auto& v = state.velocity;
    curve_.setBoundaries({p.x(), v.x(), 0}, {end.x(), 0, 0}, duration,
                         {p.y(), v.y(), 0}, {end.y(), 0, 0},
                         {p.z(), v.z(), 0}, {end.z(), 0, 0});
}

void NavigationExecutor::sample(double t) {
    curve_.evaluate(t, position_.x(), position_.y(), position_.z(),
                    velocity_.x(), velocity_.y(), velocity_.z(),
                    acceleration_.x(), acceleration_.y(), acceleration_.z());
}

void NavigationExecutor::prepare(const NavigationState& state, double now) {
    for (auto& pid : pid_) pid.reset();
    started_ = now;
    // 沿用 MavKit 的五次曲线时长估算，并为非零初速预留减速时间。
    const double distance = (goal_->position - state.position).norm();
    const double duration = 1.2 * std::max({
        0.5, distance * 1.875 / (0.9 * config_.v_max),
        std::sqrt(distance * 5.774 / config_.a_max),
        4.0 * state.velocity.norm() / config_.a_max});
    plan(state, goal_->position, duration);
    phase_ = NavPhase::TRACKING;
}

std::optional<NavigationSetpoint> NavigationExecutor::load() const {
    using Mode = NavigationSetpoint::Mode;
    const auto zero = Eigen::Vector3d::Zero();
    switch (phase_) {
        case NavPhase::TRACKING://？？
        case NavPhase::STOPPING:
            return NavigationSetpoint{Mode::TRAJECTORY, position_, velocity_, acceleration_, goal_->yaw};
        case NavPhase::ALIGNING:
            return NavigationSetpoint{Mode::VELOCITY, zero, velocity_, zero, goal_->yaw};
        case NavPhase::HOLDING:
            return NavigationSetpoint{Mode::POSITION, goal_->position, zero, zero, goal_->yaw};
        default:
            return std::nullopt;
    }
}

}  // namespace maxt
