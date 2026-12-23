#include <mavkit/maxt_mav.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <cmath>
#include <limits>

namespace mavkit {
namespace pose_tools {

geometry_msgs::PoseStamped offsetHome(const geometry_msgs::PoseStamped& pose,
                                      const geometry_msgs::PoseStamped& home) {
    auto out = pose;
    out.pose.position.x -= home.pose.position.x;
    out.pose.position.y -= home.pose.position.y;
    out.pose.position.z -= home.pose.position.z;
    return out;
}

} // namespace pose_tools

namespace {
bool validPoseStamp(bool received, const ros::Time& stamp) {
    return received && !stamp.isZero();
}

Pose toPose(const geometry_msgs::PoseStamped& msg) {
    const auto& p = msg.pose.position;
    const auto& q = msg.pose.orientation;
    return {Eigen::Vector3d(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z)};
}
} // namespace

Pose MavKit::GetRawPose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return toPose(current_pose_);
}

bool MavKit::hasValidPose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return validPoseStamp(has_pose_, current_pose_.header.stamp);
}

std::string MavKit::getFrameId() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return current_pose_.header.frame_id;
}

PoseSample MavKit::getPoseSample() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const auto& header = current_pose_.header;
    return {toPose(current_pose_), header.frame_id, header.stamp.toNSec(), header.seq,
            validPoseStamp(has_pose_, header.stamp)};
}

void MavKit::RecordRawHomePose() {
    std::lock_guard<std::mutex> lock(data_mtx_);
    // 完整保留 MAVROS 原始消息，不应用 Home 偏移或角度标定。
    raw_home_pose_ = current_pose_;
}

Pose MavKit::GetRawHomePose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return toPose(raw_home_pose_);
}

Pose MavKit::GetHomeOffsetPose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return toPose(pose_tools::offsetHome(current_pose_, home_pose_));
}

Pose MavKit::GetHomeCalibratePose() const {
    // 当前点、Home 和标定参数在同一把锁内读取，避免混用不同快照。
    std::lock_guard<std::mutex> lock(data_mtx_);
    auto out = pose_tools::offsetHome(current_pose_, home_pose_);
    calib_.untransPose(out);
    return toPose(out);
}

Pose MavKit::GetCalibratePose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    auto out = current_pose_;
    calib_.untransPose(out);
    return toPose(out);
}

//TODO:针对getHomePose 我获得到的 home_pose_ 是golbal的数据home_pose_应该不用经过untrans
Pose MavKit::getHomePose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    geometry_msgs::PoseStamped out = home_pose_;
    calib_.untransPose(out);
    return toPose(out);
}

GlobalPose MavKit::GetGlobalPose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return {global_pose_.latitude, global_pose_.longitude, global_pose_.altitude};
}

std::string MavKit::getMode() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return current_state_.mode;
}

Twist MavKit::getCurrentTwist() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    geometry_msgs::TwistStamped out = current_twist_;
    calib_.untransTwist(out);
    const auto& v = out.twist.linear;
    const auto& w = out.twist.angular;
    return {Eigen::Vector3d(v.x, v.y, v.z), Eigen::Vector3d(w.x, w.y, w.z)};
}

namespace {
double measuredYaw(const geometry_msgs::Quaternion& orientation) {
    tf2::Quaternion q(orientation.x, orientation.y, orientation.z, orientation.w);
    if (!std::isfinite(q.length2()) || q.length2() < 1e-12) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
}
} // namespace

double MavKit::get_current_yaw() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return measuredYaw(current_pose_.pose.orientation);
}

double MavKit::getHoldYaw() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return has_default_yaw_ ? default_yaw_ : measuredYaw(current_pose_.pose.orientation);
}

double MavKit::getCurveTime() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return curve_time_;
}

bool MavKit::hasGlobalPose() const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return has_global_fix_ && has_global_altitude_ && has_pose_;
}

bool MavKit::hasFreshNavigationData(bool global, double max_age) const {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const auto now = ros::Time::now();
    const auto fresh = [&](const ros::Time& stamp) {
        const double age = (now-stamp).toSec();
        return !stamp.isZero() && age >= -0.05 && age <= max_age;
    };
    const auto& p = current_pose_.pose.position;
    const auto& v = current_twist_.twist.linear;
    const auto& q = current_pose_.pose.orientation;
    const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!current_state_.connected || !has_pose_ ||
        !fresh(current_pose_.header.stamp) || !fresh(current_twist_.header.stamp) ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
        !std::isfinite(norm) || norm < 1e-12) return false;
    return !global || (has_global_fix_ && has_global_altitude_ && fresh(global_pose_.header.stamp) &&
        !global_altitude_received_.isZero() &&
        (ros::SteadyTime::now()-global_altitude_received_).toSec() <= max_age);
}

} // namespace mavkit
