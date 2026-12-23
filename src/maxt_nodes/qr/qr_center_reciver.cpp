#include <maxt_pkg/maxt_nodes/qr/qr_center_reciver.hpp>
#include <cmath>
#include <maxt_pkg/QrScanSnapshot.h>

namespace maxt {
QrCenterReciver::QrCenterReciver(const std::string& name, const BT::NodeConfiguration& config,
                                 ros::NodeHandle nh, MavKit& mav, std::shared_ptr<QrScanRecords> records)
    : MaxtStatefulActionNode(name, config), nh_(nh), mav_(mav), records_(records) {
    scan_publisher_ = nh_.advertise<maxt_pkg::QrScanSnapshot>("/mission_table/qr_scan_records", 1, true);
}

BT::NodeStatus QrCenterReciver::onStart() {
    subscriber_ = nh_.subscribe("/qr_center/content", 32, &QrCenterReciver::record, this);
    return BT::NodeStatus::RUNNING;
}

void QrCenterReciver::record(const std_msgs::String::ConstPtr& message) {
    if (message->data.empty()) return;
    const auto pose = mav_.rawPoseStamped();
    const auto& p = pose.pose.position;
    if (pose.header.stamp.isZero() || !std::isfinite(p.x) || !std::isfinite(p.y)) return;

    // 每条有效消息采一次飞机位置，按 ID 累计均值，跨航段保留。
    maxt_pkg::QrScanSnapshot snapshot;
    snapshot.header = pose.header;
    {
        std::lock_guard<std::mutex> lock(records_->mutex);
        auto& mean = records_->entries[message->data];
        ++mean.count;
        mean.x += (p.x - mean.x) / mean.count;
        mean.y += (p.y - mean.y) / mean.count;
        snapshot.points.reserve(records_->entries.size());
        for (const auto& entry : records_->entries) {
            maxt_pkg::QrScanPoint point;
            point.id = entry.first;
            point.x = entry.second.x;
            point.y = entry.second.y;
            point.count = entry.second.count;
            snapshot.points.push_back(point);
        }
    }
    scan_publisher_.publish(snapshot);
}

void QrCenterReciver::onHalted() {
    subscriber_.shutdown();
}
}
