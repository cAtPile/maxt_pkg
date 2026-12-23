#pragma once

#include <mavkit/maxt_mav.hpp>
#include <optional>

namespace mavkit::local_targets {

using Target = mavros_msgs::PositionTarget;

bool valid(const Target& t);
Target hover(const Eigen::Vector3d& position, double yaw);
Target vertical(const Eigen::Vector2d& xy, double vz, double yaw);
Target guidance(double z, const Eigen::Vector2d& vxy, double yaw);
Target heading(const Eigen::Vector3d& position, double yaw, double rate);
Target trajectory(const CurveState& sample, double yaw, std::optional<double> rate);
Target precisionLanding(const Eigen::Vector3d& velocity);

} // namespace mavkit::local_targets
