#include <maxt_pkg/maxt_nodes/qr_center_reciver.hpp>
#include <cmath>

namespace maxt {
QrCenterReciver::QrCenterReciver(const std::string& name, const BT::NodeConfiguration& config,
                                 ros::NodeHandle nh, MavKit& mav, std::shared_ptr<QrScanRecords> records)
    : BT::StatefulActionNode(name, config), nh_(nh), mav_(mav), records_(records) {}

BT::NodeStatus QrCenterReciver::onStart() {
    subscriber_ = nh_.subscribe("/qr_center/content", 32, &QrCenterReciver::record, this);
    return BT::NodeStatus::RUNNING;
}

void QrCenterReciver::record(const std_msgs::String::ConstPtr& message) {
    if (message->data.empty()) return;
    const auto pose = mav_.GetRawPose();
    const auto& p = pose.pose.position;
    if (pose.header.stamp.isZero() || !std::isfinite(p.x) || !std::isfinite(p.y)) return;

    // 每条有效消息采一次飞机位置，按 ID 累计均值，跨航段保留。
    std::lock_guard<std::mutex> lock(records_->mutex);
    auto& mean = records_->entries[message->data];
    ++mean.count;
    mean.x += (p.x - mean.x) / mean.count;
    mean.y += (p.y - mean.y) / mean.count;
}

void QrCenterReciver::onHalted() {
    subscriber_.shutdown();
}
}
