#include <mavkit/local_targets.hpp>
#include <cmath>
#include <limits>

namespace mavkit::local_targets {
namespace {

constexpr auto no_position = Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_PZ;
constexpr auto no_velocity = Target::IGNORE_VX | Target::IGNORE_VY | Target::IGNORE_VZ;
constexpr auto no_acceleration = Target::IGNORE_AFX | Target::IGNORE_AFY | Target::IGNORE_AFZ;

Target make(uint16_t mask, double yaw, double rate = 0.0) {
    Target t;
    t.header.frame_id = "map";
    t.coordinate_frame = Target::FRAME_LOCAL_NED; // MAVROS 负责 ENU 到 NED 的转换
    t.type_mask = mask;
    const auto asFloat = [](double v) {
        return std::abs(v) <= std::numeric_limits<float>::max()
            ? static_cast<float>(v) : std::numeric_limits<float>::quiet_NaN();
    };
    t.yaw = asFloat(yaw);
    t.yaw_rate = asFloat(rate);
    return t;
}

template<class Vector>
void assign(Vector& out, const Eigen::Vector3d& v) {
    out.x = v.x();
    out.y = v.y();
    out.z = v.z();
}

} // namespace

bool valid(const Target& t) {
    const auto finite = [](const auto& v) {
        constexpr double limit = std::numeric_limits<float>::max();
        return std::abs(v.x) <= limit && std::abs(v.y) <= limit && std::abs(v.z) <= limit;
    };
    return finite(t.position) && finite(t.velocity) && finite(t.acceleration_or_force)
        && std::isfinite(t.yaw) && std::isfinite(t.yaw_rate);
}

Target hover(const Eigen::Vector3d& position, double yaw) {
    auto t = make(no_velocity | no_acceleration | Target::IGNORE_YAW_RATE, yaw);
    assign(t.position, position);
    return t;
}

Target vertical(const Eigen::Vector2d& xy, double vz, double yaw) {
    auto t = make(Target::IGNORE_PZ | Target::IGNORE_VX | Target::IGNORE_VY |
                  no_acceleration | Target::IGNORE_YAW_RATE, yaw);
    t.position.x = xy.x();
    t.position.y = xy.y();
    t.velocity.z = vz;
    return t;
}

Target guidance(double z, const Eigen::Vector2d& vxy, double yaw) {
    auto t = make(Target::IGNORE_PX | Target::IGNORE_PY | Target::IGNORE_VZ |
                  no_acceleration | Target::IGNORE_YAW_RATE, yaw);
    t.position.z = z;
    t.velocity.x = vxy.x();
    t.velocity.y = vxy.y();
    return t;
}

Target heading(const Eigen::Vector3d& position, double yaw, double rate) {
    auto t = make(no_velocity | no_acceleration, yaw, rate);
    assign(t.position, position);
    return t;
}

Target trajectory(const CurveState& sample, double yaw, std::optional<double> rate) {
    auto t = make(rate ? 0 : Target::IGNORE_YAW_RATE, yaw, rate.value_or(0.0));
    assign(t.position, sample.position);
    assign(t.velocity, sample.velocity);
    assign(t.acceleration_or_force, sample.acceleration);
    return t;
}

Target precisionLanding(const Eigen::Vector3d& velocity) {
    auto t = make(no_position | no_acceleration | Target::IGNORE_YAW | Target::IGNORE_YAW_RATE, 0);
    assign(t.velocity, velocity);
    return t;
}

} // namespace mavkit::local_targets
