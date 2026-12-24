#pragma once

#include <ros/node_handle.h>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace mavkit::params {

struct Guidance {
    double tolerance;
    bool downward_camera;
    double kp;
};

struct Takeoff {
    double ascent_speed;
    double timeout;
    double settle_time;
    double altitude_tolerance;
    double vertical_velocity_tolerance;
};

struct TouchDown {
    double descent_speed;
    double timeout;
    double ground_timeout;
    double height_tol;
    double vel_tol;
};

struct Heading {
    double hold_timeout;
    double rate;
    double acceleration;
    double tolerance_deg;
    double kp, ki, kd;
};

// 每次调用重新读取对应的私有参数组或全局识别配置。
double connectTimeout();
Guidance guidance();
Takeoff takeoff();
TouchDown touchDown();
bool qrTargets(std::string& primary, std::vector<std::string>& reports);

using Scalar = std::variant<bool, int, double, std::string>;

// 保留任务句柄的命名空间和重映射规则，不缓存参数值。
class Mission {
public:
    explicit Mission(const ros::NodeHandle& nh) : nh_(nh) {}

    double positionTolerance() const;
    double holdTimeout() const;
    std::optional<Heading> heading() const;
    Scalar scalar(const std::string& name) const;

private:
    ros::NodeHandle nh_;
};

} // namespace mavkit::params
