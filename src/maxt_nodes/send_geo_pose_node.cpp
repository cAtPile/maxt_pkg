#include <maxt_pkg/maxt_nodes/send_geo_pose_node.hpp>
#include <cmath>
#include <maxt_pkg/QrServoResult.h>

namespace maxt {
SendGeoPoseNode::SendGeoPoseNode(const std::string& name,
                               const BT::NodeConfiguration& config, mavkit::Topics topics)
    : MaxtSyncActionNode(name, config) {
    publisher_ = topics.advertise<maxt_pkg::QrServoResult>("/QRCode_pose/servo_result", 10);
    pose_subscriber_ = topics.subscribe("/mavros/local_position/pose", 1, &SendGeoPoseNode::onPose, this);
    subscriber_ = topics.subscribe("/mavros/global_position/global", 1,
                               &SendGeoPoseNode::onFix, this);
}

BT::PortsList SendGeoPoseNode::providedPorts() {
    return {BT::InputPort<std::string>("msg")};
}

void SendGeoPoseNode::onPose(const geometry_msgs::PoseStamped::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& p = message->pose.position;
    pose_valid_ = !message->header.frame_id.empty() && std::isfinite(p.x) &&
                  std::isfinite(p.y) && std::isfinite(p.z);
    local_pose_ = *message;
    pose_received_at_ = mavkit::time::wallNow();
}

void SendGeoPoseNode::onFix(const sensor_msgs::NavSatFix::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    fix_ = *message;
    received_at_ = mavkit::time::wallNow();
    valid_ = message->status.status >= sensor_msgs::NavSatStatus::STATUS_FIX &&
        std::isfinite(message->latitude) && std::isfinite(message->longitude) &&
        std::abs(message->latitude) <= 90.0 && std::abs(message->longitude) <= 180.0;
}

BT::NodeStatus SendGeoPoseNode::tick() {
    const auto qr_id = getInput<std::string>("msg");
    if (!qr_id) {
        logger_.warn("missing QR message: {}", qr_id.error());
        return BT::NodeStatus::FAILURE;
    }

    maxt_pkg::QrServoResult result;
    result.qr_id = qr_id.value();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        // 同步 tick 不等待回调；拒绝无效或超过两秒未更新的定位。
        if (!valid_ || (mavkit::time::wallNow() - received_at_).toSec() > 2.0) {
            logger_.warn("no valid recent GPS, skipping send");
            return BT::NodeStatus::FAILURE;
        }
        if (!pose_valid_ || (mavkit::time::wallNow() - pose_received_at_).toSec() > 2.0) {
            logger_.warn("no valid recent local position, skipping send");
            return BT::NodeStatus::FAILURE;
        }
        result.local_position.header = local_pose_.header;
        result.local_position.point = local_pose_.pose.position;
        result.fix = fix_;
    }
    publisher_.publish(result);
    logger_.info("sent latitude={:.9f} longitude={:.9f} altitude={:.3f}",
             result.fix.latitude, result.fix.longitude, result.fix.altitude);
    return BT::NodeStatus::SUCCESS;
}

} // namespace maxt
