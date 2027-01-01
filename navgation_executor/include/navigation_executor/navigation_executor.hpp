#pragma once

#include <navigation_executor/navigation_config.hpp>
#include <maxt_pkg/pid_controller.hpp>
#include <maxt_pkg/quintic_curve.hpp>
#include <Eigen/Core>
#include <array>
#include <mutex>
#include <optional>

namespace maxt {

struct NavigationGoal {
    Eigen::Vector3d position;
    std::optional<double> yaw;
};

struct NavigationState {
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    double yaw;  // rad
    bool velocity_fresh{true};  // 由心跳根据速度样本时间戳判断
};

enum class NavStatus {
    RUNNING, ALIGNING, WAITING, REACHED, CANCELED, STOPPED, FAILED,
    CURVE_TIMEOUT, ALIGNING_TIMEOUT, NAV_TIMEOUT
};

struct NavigationSetpoint {
    enum class Mode { TRAJECTORY, VELOCITY, POSITION };
    Mode mode;
    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    Eigen::Vector3d acceleration;
    std::optional<double> yaw;
};

class NavigationExecutor {
public:
    explicit NavigationExecutor(NavigationConfig config = {});

    // 减速期间拒绝接管。返回 false 时调用方应检查 Status()。
    bool StartTarget(const NavigationGoal& goal);
    NavStatus Status() const;
    void Reset();
    bool Hold(std::optional<NavigationGoal> goal = std::nullopt);
    void Cancel();

    // 单个心跳线程调用，时间为单调递增的秒数，空结果表示不占用发布通道。
    std::optional<NavigationSetpoint> tick(const NavigationState& state, double now);

private:
    enum class NavPhase { IDLE, PREPARING, TRACKING, ALIGNING, STOPPING, HOLDING };
    void update(const NavigationState& state, double now);
    std::optional<NavigationSetpoint> load() const;
    void prepare(const NavigationState& state, double now);
    void updateTracking(const NavigationState& state, double now);
    void updateAligning(const NavigationState& state, double now);
    void updateStopping(const NavigationState& state, double now);
    void updateHolding(const NavigationState& state);
    void beginStop(NavStatus reason);
    void plan(const NavigationState& state, const Eigen::Vector3d& end, double duration);
    void sample(double t);

    const NavigationConfig config_;
    mutable std::mutex mutex_;
    NavPhase phase_{NavPhase::IDLE};
    NavStatus status_{NavStatus::WAITING};
    std::optional<NavigationGoal> goal_;
    QuinticCurve curve_;
    std::array<PIDController, 3> pid_;
    double started_{0.0};
    double last_tick_{0.0};
    std::optional<double> stop_started_;
    std::optional<double> stable_since_;
    Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d acceleration_{Eigen::Vector3d::Zero()};
};

}  // namespace maxt
