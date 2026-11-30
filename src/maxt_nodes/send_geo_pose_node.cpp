#include <maxt_pkg/maxt_nodes/send_geo_pose_node.hpp>
#include <cmath>
#include <maxt_pkg/QrServoResult.h>

namespace maxt {

SendGeoPoseNode::SendGeoPoseNode(const std::string& name,
                               const BT::NodeConfiguration& config, ros::NodeHandle& nh)
    : BT::SyncActionNode(name, config) {
    publisher_ = nh.advertise<maxt_pkg::QrServoResult>("/QRCode_pose/servo_result", 10);
    subscriber_ = nh.subscribe("/mavros/global_position/global", 1,
                               &SendGeoPoseNode::onFix, this);
}

BT::PortsList SendGeoPoseNode::providedPorts() {
    return {BT::InputPort<std::string>("msg")};
}

void SendGeoPoseNode::onFix(const sensor_msgs::NavSatFix::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    fix_ = *message;
    received_at_ = ros::WallTime::now();
    valid_ = message->status.status >= sensor_msgs::NavSatStatus::STATUS_FIX &&
        std::isfinite(message->latitude) && std::isfinite(message->longitude) &&
        std::abs(message->latitude) <= 90.0 && std::abs(message->longitude) <= 180.0;
}

BT::NodeStatus SendGeoPoseNode::tick() {
    const auto qr_id = getInput<std::string>("msg");
    if (!qr_id) {
        ROS_WARN("SendGeoPose: missing QR message: %s", qr_id.error().c_str());
        return BT::NodeStatus::FAILURE;
    }

    maxt_pkg::QrServoResult result;
    result.qr_id = qr_id.value();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        // 同步 tick 不等待回调；拒绝无效或超过两秒未更新的定位。
        if (!valid_ || (ros::WallTime::now() - received_at_).toSec() > 2.0) {
            ROS_WARN("SendGeoPose: no valid recent GPS, skipping send");
            return BT::NodeStatus::FAILURE;
        }
        result.fix = fix_;
    }
    publisher_.publish(result);
    ROS_INFO("SendGeoPose: sent latitude=%.9f longitude=%.9f altitude=%.3f",
             result.fix.latitude, result.fix.longitude, result.fix.altitude);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
