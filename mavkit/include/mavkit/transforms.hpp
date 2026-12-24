#pragma once

#include <mavkit/mav_types.hpp>
#include <mavkit/time.hpp>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Vector3.h>
#include <sensor_msgs/PointCloud.h>
#include <memory>

namespace mavkit::transforms {

// 航向角单位为弧度。
double yawOf(const Pose& pose);
double yawOf(const geometry_msgs::Quaternion& orientation);
geometry_msgs::Quaternion fromYaw(double yaw);

// 只旋转方向向量。四元数无效时返回 false，向量保持不变。
bool rotateVector(const geometry_msgs::Quaternion& orientation, geometry_msgs::Vector3& vector);

// 每个实例维护独立的 TF 缓存和监听器。
class FrameTransformer {
public:
    FrameTransformer();
    ~FrameTransformer();

    // 按输入点云时间戳查询变换，失败时通过 error 返回原因。
    bool transformCloud(const sensor_msgs::PointCloud& input, const std::string& target,
                        time::Duration timeout, sensor_msgs::PointCloud& output,
                        std::string& error) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mavkit::transforms
