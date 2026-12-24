#include <mavkit/transforms.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_listener.h>
#include <cmath>

namespace mavkit::transforms {
namespace {
tf2::Quaternion quaternion(const geometry_msgs::Quaternion& q) {
    return tf2::Quaternion(q.x, q.y, q.z, q.w);
}

double yawRadians(const tf2::Quaternion& q) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
}
} // namespace

double yawOf(const Pose& pose) {
    const auto& q = pose.orientation;
    return yawRadians(tf2::Quaternion(q.x(), q.y(), q.z(), q.w()));
}

double yawOf(const geometry_msgs::Quaternion& orientation) {
    return yawRadians(quaternion(orientation));
}

geometry_msgs::Quaternion fromYaw(double yaw) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    geometry_msgs::Quaternion result;
    result.x = q.x();
    result.y = q.y();
    result.z = q.z();
    result.w = q.w();
    return result;
}

bool rotateVector(const geometry_msgs::Quaternion& orientation, geometry_msgs::Vector3& vector) {
    const auto q = quaternion(orientation);
    if (!std::isfinite(q.length2()) || q.length2() <= 0) return false;
    const auto rotated = tf2::quatRotate(q.normalized(), tf2::Vector3(vector.x, vector.y, vector.z));
    vector.x = rotated.x();
    vector.y = rotated.y();
    vector.z = rotated.z();
    return true;
}

struct FrameTransformer::Impl {
    tf2_ros::Buffer buffer;
    tf2_ros::TransformListener listener{buffer};
};

FrameTransformer::FrameTransformer() : impl_(std::make_unique<Impl>()) {}
FrameTransformer::~FrameTransformer() = default;

bool FrameTransformer::transformCloud(const sensor_msgs::PointCloud& input, const std::string& target,
                                      time::Duration timeout, sensor_msgs::PointCloud& output,
                                      std::string& error) const {
    try {
        const auto stamped = impl_->buffer.lookupTransform(target, input.header.frame_id,
                                                           input.header.stamp, timeout);
        const auto& t = stamped.transform.translation;
        const tf2::Transform transform(quaternion(stamped.transform.rotation), tf2::Vector3(t.x, t.y, t.z));
        output = input;
        output.header.frame_id = target;
        for (auto& point : output.points) {
            const auto p = transform * tf2::Vector3(point.x, point.y, point.z);
            point.x = p.x();
            point.y = p.y();
            point.z = p.z();
        }
        return true;
    } catch (const tf2::TransformException& e) {
        error = e.what();
        return false;
    }
}

} // namespace mavkit::transforms
