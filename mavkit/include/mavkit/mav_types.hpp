#pragma once

#include <Eigen/Geometry>

namespace mavkit {

struct Pose {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  // 局部坐标，单位 m
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

struct GlobalPose {
    double latitude{0.0};   // 纬度，单位 °
    double longitude{0.0};  // 经度，单位 °
    double altitude{0.0};   // 相对 Home 点的高度，单位 m
};

struct Twist {
    Eigen::Vector3d linear{Eigen::Vector3d::Zero()};   // m/s
    Eigen::Vector3d angular{Eigen::Vector3d::Zero()};  // rad/s
};

}  // namespace mavkit
